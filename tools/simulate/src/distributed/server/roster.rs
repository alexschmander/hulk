//! A reservation is issued before the worker creates publishers. A candidate
//! receives a fresh instance, but no match traffic until atomic handover.
use super::{Match, Playback, Running, identity};
use crate::{
    RobotId,
    bevy_mujoco::SimulationMode,
    distributed::{
        compatibility,
        connections::Claim,
        manifest::{Pins, valid_hash, valid_host},
        peer::Peer,
        wire::Ticket,
    },
    match_world::MatchWorld,
    simulation::PhysicsWorker,
    team::Team,
};
use color_eyre::eyre::{Result, ensure, eyre};
use simulator_protocol::{
    Build, Deployment, DeploymentPlan, Replacement as Preview, TeamId, scene::Placement,
};
use std::collections::{BTreeMap, BTreeSet};
use std::{
    net::{Shutdown, TcpStream},
    time::{Duration, Instant},
};

pub(super) struct Attempt {
    pub instance: String,
    pub build: Build,
    deadline: Instant,
    stream: TcpStream,
}

impl Attempt {
    pub fn cancel(&self) {
        let _ = self.stream.shutdown(Shutdown::Both);
    }
}

pub(super) struct Replacement {
    slots: BTreeMap<RobotId, Slot>,
    started: Instant,
    // Manual replacement stays paused until the operator explicitly resumes.
    resume: Option<Playback>,
}

struct Slot {
    preview: Preview,
    old: String,
    claimed: bool,
    staged: Option<Peer>,
}

impl Replacement {
    pub fn preview(&self) -> Option<Preview> {
        self.resume
            .is_none()
            .then(|| self.slots.values().next().unwrap().preview.clone())
    }
    pub fn manual(&self) -> bool {
        self.resume.is_none()
    }
    pub fn keep_paused(&mut self) {
        if self.resume.is_some() {
            self.resume = Some(Playback::Paused);
        }
    }
}

impl Match {
    pub(super) fn register(&mut self, claim: &Claim, stream: TcpStream) -> Result<Ticket> {
        let id = claim.id;
        ensure!(
            self.failure.is_none() && !self.stopped,
            "The match is closed"
        );
        ensure!(claim.session == self.session, "Wrong match session");
        let host = self
            .assigned
            .get(&id)
            .ok_or_else(|| eyre!("Unknown player {id}"))?;
        ensure!(valid_host(&claim.host), "Invalid host name");
        ensure!(!self.pending.contains_key(&id), "Already preparing {id}");
        if let Some(token) = &claim.replace {
            let swap = self
                .replacement
                .as_ref()
                .and_then(|r| r.slots.get(&id))
                .ok_or_else(|| eyre!("No replacement pending for {id}"))?;
            ensure!(
                swap.preview.id == id
                    && &swap.preview.token == token
                    && !swap.claimed
                    && self.active[&id].name() == swap.old,
                "Invalid or spent replacement ID for {id}"
            );
            self.paused()?;
        } else {
            ensure!(
                !self.active.contains_key(&id),
                "Player {id} is occupied. Prepare a replacement first"
            );
            ensure!(host == &claim.host, "Player {id} is assigned to {host}");
        }
        let build = &claim.build;
        compatibility::validate_build(build, &self.field_digest)
            .map_err(|error| eyre!("Rejecting {id}: {error:#}"))?;
        if let Some(deployment) = self.deployment.as_ref().filter(|d| d.pending) {
            let plan = &deployment.plan;
            ensure!(
                plan.targets
                    .iter()
                    .any(|target| target.id == id && target.host == claim.host),
                "Unexpected deployment host for {id}"
            );
            ensure!(
                build.binary == plan.binary && build.models == plan.models,
                "Unexpected deployment build for {id}"
            );
        } else if claim.replace.is_some() {
            ensure!(
                self.manifest.workspace(id)
                    || Pins::from(self.active[&id].build()) == Pins::from(build),
                "Reference binary or model digest mismatch for {id}. Use Deploy code for a new build"
            );
        } else if !self.manifest.workspace(id) {
            let pins = Pins::from(build);
            ensure!(
                self.pins.get_or_insert_with(|| pins.clone()) == &pins,
                "Reference binary or model digest mismatch for {id}"
            );
        }
        let ticket = Ticket {
            id,
            session: self.session.clone(),
            instance: identity(),
            tick: self.tick(),
            origin_ns: self.origin_ns,
            router: self.router.clone(),
            relay: self.relay.clone(),
            ball: self.ball.clone(),
        };
        if claim.replace.is_some() {
            let swap = self
                .replacement
                .as_mut()
                .unwrap()
                .slots
                .get_mut(&id)
                .unwrap();
            swap.claimed = true;
            swap.preview.stage = "Warming up".into();
            swap.preview.candidate = Some(build.clone());
        }
        self.index.reserve(&ticket.instance, claim);
        self.pending.insert(
            id,
            Attempt {
                instance: ticket.instance.clone(),
                build: build.clone(),
                stream,
                deadline: Instant::now() + Duration::from_secs(45),
            },
        );
        Ok(ticket)
    }

    pub(super) fn prepared(&mut self, instance: &str, result: Result<Peer, String>) {
        let Some((&id, _)) = self
            .pending
            .iter()
            .find(|(_, attempt)| attempt.instance == instance)
        else {
            if let Ok(peer) = result {
                self.retire(peer);
            }
            return;
        };
        self.pending.remove(&id);
        let result = result
            .map_err(|message| eyre!("{message}"))
            .and_then(|peer| {
                if let Err(error) = self.gateway.check(id, instance, peer.address()) {
                    self.retire(peer);
                    return Err(error);
                }
                if let Some(swap) = self.replacement.as_mut().and_then(|r| r.slots.get_mut(&id)) {
                    swap.staged = Some(peer);
                    swap.preview.ready = true;
                    swap.preview.stage = "Ready".into();
                    return Ok(());
                }
                self.ball_versions.insert(id, peer.health().ball.clone());
                self.index.joined(instance, self.tick());
                self.active.insert(id, peer);
                if self.active.len() == self.assigned.len() {
                    self.start()?;
                }
                Ok(())
            });
        if let Err(error) = result {
            let reason = format!("Starting {id}: {error:#}");
            self.index.failed(instance, reason.clone());
            if self.deploying() {
                self.abort_deployment(reason);
            } else if let Some(swap) = self.replacement.as_mut().and_then(|r| r.slots.get_mut(&id))
            {
                swap.preview.stage = reason;
            } else {
                self.fail(reason);
            }
        }
        self.checkpoint();
    }

    fn start(&mut self) -> Result<()> {
        let team = Team::distributed(
            self.configuration.clone(),
            self.clock.clone(),
            self.referee.take(),
            self.ball.clone(),
            self.active.clone(),
        );
        let world = MatchWorld::new(team.clone())?;
        for peer in self.active.values() {
            self.gateway
                .activate(peer.id(), &peer.name(), peer.address())?;
        }
        let physics = PhysicsWorker::start_team(world.shared(), team.clone());
        physics.set_speed(crate::simulation::Speed::from_factor(
            self.manifest.settings.speed,
        )?);
        self.model = Some(Running {
            physics,
            world,
            team,
        });
        self.revision += 1;
        Ok(())
    }

    pub(super) fn maintain(&mut self) -> Result<()> {
        // A per-read socket timeout is insufficient for a partial message.
        // Bound the entire claim including warm-up and all frame fragments.
        if let Some(attempt) = self
            .pending
            .values()
            .find(|attempt| Instant::now() >= attempt.deadline)
        {
            attempt.cancel();
            let instance = attempt.instance.clone();
            self.prepared(&instance, Err("Timed out preparing worker".into()));
            if self.failure.is_some() {
                return Ok(());
            }
        }
        if let Some(error) = self.gateway.poll() {
            return Err(eyre!("UDP gateway: {error}"));
        }
        if let Some(batch) = &mut self.replacement {
            for swap in batch.slots.values_mut() {
                if let Some(candidate) = &swap.staged
                    && let Some(error) = candidate.failure()
                {
                    self.index.observe(candidate);
                    swap.preview.ready = false;
                    swap.preview.stage = format!("Candidate disconnected: {error}");
                    swap.staged = None;
                }
            }
        }
        self.poll_deployment();
        if let Some(model) = &mut self.model {
            if let Some(error) = model.physics.poll() {
                return Err(eyre!("{error}"));
            }
            if model.physics.ready() && self.startup.is_none() {
                self.startup = Some(self.started.elapsed());
            }
        }
        for (&id, peer) in &self.active {
            if let Some(error) = peer.failure() {
                self.gateway.remove(id, &peer.name());
                let Some(model) = &self.model else {
                    return Err(eyre!("Player {id} failed during startup: {error}"));
                };
                if model.world.shared().lock().mode == SimulationMode::Running {
                    return Err(eyre!(
                        "Player {id} at last acknowledged tick {}: {error}",
                        self.tick()
                    ));
                }
            }
        }
        if self.replacement.is_none() && self.gesture.is_none() && self.startup.is_some() {
            self.sync_parameters()?;
        }
        Ok(())
    }

    fn sync_parameters(&mut self) -> Result<()> {
        // Resolve simultaneous edits in stable roster order. An unrelated
        // change to this worker's camera settings never overwrites the ball.
        let mut edited = None;
        for (&id, peer) in &self.active {
            let current = peer.health().ball.clone();
            let previous = self.ball_versions.get_mut(&id).unwrap();
            if current.0 != previous.0 && peer.failure().is_none() {
                if current.1 != previous.1 {
                    edited = Some(current.1.clone());
                }
                *previous = current;
            }
        }
        let Some(ball) = edited else { return Ok(()) };
        ball.validate().map_err(|error| eyre!(error))?;
        let resume = self.pause()?;
        let model = self.model.as_mut().unwrap();
        model.team.set_ball_parameters(ball.clone());
        let changed = model.world.sync_ball_parameters()?;
        self.ball = ball;
        for (&id, peer) in &self.active {
            let seen = self.ball_versions.get_mut(&id).unwrap();
            if seen.1 != self.ball && peer.failure().is_none() {
                if let Err(error) = peer.mirror_ball(seen.0, self.ball.clone()) {
                    peer.vacate(format!("Mirroring the shared ball settings: {error:#}"));
                    continue;
                }
                let mirrored = peer.health().ball.clone();
                if mirrored.1 == self.ball {
                    *seen = mirrored;
                }
            }
        }
        if changed {
            self.revision += 1;
            self.resample()?;
        }
        self.restore(resume)
    }

    fn slot(&self, placement: Placement, token: String) -> Slot {
        let id = placement.id;
        Slot {
            old: self.active[&id].name(),
            claimed: false,
            staged: None,
            preview: Preview {
                id,
                token,
                placement,
                stage: "Waiting for candidate".into(),
                ready: false,
                candidate: None,
            },
        }
    }

    pub(super) fn prepare_replacement(&mut self, id: RobotId) -> Result<()> {
        ensure!(self.active.contains_key(&id), "Unknown player {id}");
        ensure!(
            !self.pinned_teams.contains(&id.team),
            "Unpin this team first"
        );
        self.pause()?;
        self.release_inputs();
        let placement = self.running()?.world.preview(id, false)?;
        self.replacement = Some(Replacement {
            slots: BTreeMap::from([(id, self.slot(placement, identity()))]),
            started: Instant::now(),
            resume: None,
        });
        Ok(())
    }

    pub(super) fn pin_team(&mut self, team: TeamId, pin: bool) -> Result<()> {
        if pin {
            let mut builds = self
                .active
                .iter()
                .filter(|(id, _)| id.team == team)
                .map(|(_, p)| Pins::from(p.build()));
            let reference = builds
                .next()
                .ok_or_else(|| eyre!("No players on this team"))?;
            ensure!(
                builds.all(|build| build == reference),
                "Deploy one build to the team before pinning"
            );
            self.pinned_teams.insert(team);
        } else {
            self.pinned_teams.remove(&team);
        }
        Ok(())
    }

    pub(super) fn deploying(&self) -> bool {
        self.deployment.as_ref().is_some_and(|d| d.pending)
    }

    pub(super) fn prepare_deployment(&mut self, plan: DeploymentPlan) -> Result<()> {
        ensure!(
            valid_hash(&plan.binary) && valid_hash(&plan.models),
            "Invalid deployment fingerprints"
        );
        ensure!(
            uuid::Uuid::parse_str(&plan.token).is_ok()
                && !self
                    .deployment
                    .as_ref()
                    .is_some_and(|d| d.plan.token == plan.token),
            "Invalid or spent deployment ID"
        );
        ensure!(!plan.targets.is_empty(), "No robots selected");
        let mut ids = BTreeSet::new();
        for target in &plan.targets {
            let id = target.id;
            ensure!(
                ids.insert(id) && valid_host(&target.host),
                "Duplicate player or invalid host for {id}"
            );
            ensure!(
                !self.pinned_teams.contains(&id.team),
                "Team of {id} is pinned"
            );
            let peer = self
                .active
                .get(&id)
                .ok_or_else(|| eyre!("Unknown player {id}"))?;
            ensure!(
                target.instance == peer.failure().is_none().then(|| peer.name()),
                "{id} changed during the build"
            );
        }
        let resume = self.pause()?;
        let ids = ids.into_iter().collect::<Vec<_>>();
        let placements = match self.running()?.world.preview_group(&ids) {
            Ok(placements) => placements,
            Err(error) => {
                self.restore(resume)?;
                return Err(error);
            }
        };
        self.release_inputs();
        self.replacement = Some(Replacement {
            slots: placements
                .into_iter()
                .map(|p| (p.id, self.slot(p, plan.token.clone())))
                .collect(),
            started: Instant::now(),
            resume: Some(resume),
        });
        self.deployment = Some(Deployment {
            plan,
            tick: self.tick(),
            ready: 0,
            pending: true,
            error: None,
        });
        Ok(())
    }

    pub(super) fn reject_claim(&mut self, claim: &Claim, reason: &str) {
        if let Some(d) = &self.deployment
            && d.pending
            && claim.session == self.session
            && claim.replace.as_ref() == Some(&d.plan.token)
        {
            self.abort_deployment(format!("Registering {}: {reason}", claim.id));
        }
    }

    fn poll_deployment(&mut self) {
        let Some(deployment) = self.deployment.as_mut().filter(|d| d.pending) else {
            return;
        };
        let batch = self.replacement.as_ref().unwrap();
        deployment.ready = batch.slots.values().filter(|s| s.staged.is_some()).count();
        if let Some((id, slot)) = batch.slots.iter().find(|(id, slot)| {
            slot.claimed && slot.staged.is_none() && !self.pending.contains_key(id)
        }) {
            self.abort_deployment(format!("{id}: {}", slot.preview.stage));
        } else if batch.started.elapsed() > Duration::from_secs(90) {
            self.abort_deployment("Timed out waiting for all candidates".into());
        } else if deployment.ready == batch.slots.len()
            && let Err(error) = self.commit_replacement()
        {
            self.abort_deployment(format!("{error:#}"));
        }
    }

    fn abort_deployment(&mut self, reason: String) {
        self.cancel_replacement();
        if let Some(d) = &mut self.deployment {
            d.pending = false;
            d.error = Some(reason);
        }
    }

    pub(super) fn manual(&self) -> bool {
        self.replacement.as_ref().is_some_and(Replacement::manual)
    }

    pub(super) fn reposition(&mut self, reposition: bool) -> Result<()> {
        ensure!(self.manual(), "No single replacement pending");
        let id = *self
            .replacement
            .as_ref()
            .unwrap()
            .slots
            .keys()
            .next()
            .unwrap();
        let placement = self.running()?.world.preview(id, reposition)?;
        self.replacement
            .as_mut()
            .unwrap()
            .slots
            .get_mut(&id)
            .unwrap()
            .preview
            .placement = placement;
        Ok(())
    }

    pub(super) fn commit_replacement(&mut self) -> Result<()> {
        self.paused()?;
        let batch = self
            .replacement
            .as_ref()
            .ok_or_else(|| eyre!("No replacement pending"))?;
        let mut routes = Vec::new();
        let mut endpoints = BTreeSet::new();
        for (&id, slot) in &batch.slots {
            let next = slot
                .staged
                .as_ref()
                .ok_or_else(|| eyre!("Candidate is not ready"))?;
            ensure!(
                next.failure().is_none() && self.active[&id].name() == slot.old,
                "The staged or current instance has changed for {id}"
            );
            let status = &next.health().status;
            ensure!(
                status.primary == "Initial"
                    && status.clock_ns == self.clock.now().as_nanos()
                    && next.accepted().tick == self.tick(),
                "{id} must be in Initial at the paused match tick"
            );
            ensure!(
                endpoints.insert(next.address()),
                "Duplicate UDP address for {id}"
            );
            routes.push(self.gateway.check(id, &next.name(), next.address())?);
        }
        let model = self.running()?;
        let shared = model.world.shared();
        let mut world = shared.lock();
        let placements = if let Some(preview) = batch.preview() {
            model.world.commit_locked(&mut world, &preview.placement)?;
            vec![preview.placement]
        } else {
            model
                .world
                .commit_group_locked(&mut world, &batch.slots.keys().copied().collect::<Vec<_>>())?
        };
        // All fallible validation is complete. Switch every controller at this
        // barrier and make the entire routing change visible under one lock.
        for (&id, slot) in &batch.slots {
            model
                .team
                .replace(id, slot.staged.as_ref().unwrap().clone());
        }
        self.gateway.commit_routes(routes);
        let batch = self.replacement.take().unwrap();
        let mut retired = Vec::new();
        for (placement, (id, slot)) in placements.into_iter().zip(batch.slots) {
            let next = slot.staged.unwrap();
            self.ball_versions.insert(id, next.health().ball.clone());
            self.index
                .handover(slot.old, next.name(), self.tick(), placement);
            retired.push(self.active.insert(id, next).unwrap());
        }
        self.revision += 1;
        drop(world);
        self.last_replacement = Some(batch.started.elapsed());
        for old in retired {
            self.retire(old);
        }
        self.checkpoint();
        self.resample()
            .map_err(|e| eyre!("Handover committed but resampling failed: {e:#}"))?;
        if let Some(resume) = batch.resume {
            self.restore(resume)
                .map_err(|e| eyre!("Handover committed but playback failed: {e:#}"))?;
            self.deployment.as_mut().unwrap().pending = false;
        }
        Ok(())
    }

    fn retire(&mut self, peer: Peer) {
        peer.stop();
        self.retiring.push(peer);
    }

    pub(super) fn cancel_replacement(&mut self) {
        if let Some(batch) = self.replacement.take() {
            for (id, slot) in batch.slots {
                if let Some(attempt) = self.pending.remove(&id) {
                    attempt.cancel();
                    self.index
                        .failed(&attempt.instance, "Cancelled during warm-up".into());
                }
                if let Some(peer) = slot.staged {
                    self.retire(peer);
                }
            }
            if let Some(d) = self.deployment.as_mut().filter(|d| d.pending) {
                d.pending = false;
                d.error = Some("Deployment cancelled. Original players retained".into());
            }
        }
    }
}
