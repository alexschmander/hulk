//! A reservation is issued before the worker creates publishers. A candidate
//! receives a fresh instance, but no match traffic until atomic handover.
use super::{Match, Running, identity};
use crate::{
    RobotId,
    bevy_mujoco::SimulationMode,
    distributed::{
        compatibility,
        connections::Claim,
        manifest::{Pins, valid_host},
        peer::Peer,
        wire::Ticket,
    },
    match_world::MatchWorld,
    simulation::PhysicsWorker,
    team::Team,
};
use color_eyre::eyre::{Result, ensure, eyre};
use simulator_protocol::{Build, Replacement as Preview};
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
    pub preview: Preview,
    started: Instant,
    old: String,
    claimed: bool,
    staged: Option<Peer>,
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
                .ok_or_else(|| eyre!("No replacement pending"))?;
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
        if !self.manifest.workspace(id) {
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
            let swap = self.replacement.as_mut().unwrap();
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
                if let Some(swap) = &mut self.replacement {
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
            if let Some(swap) = &mut self.replacement {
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
        if let Some(swap) = &mut self.replacement
            && let Some(peer) = &swap.staged
            && let Some(error) = peer.failure()
        {
            self.index.observe(peer);
            swap.preview.ready = false;
            swap.preview.stage = format!("Candidate disconnected: {error}");
            swap.staged = None;
        }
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

    pub(super) fn prepare_replacement(&mut self, id: RobotId) -> Result<()> {
        let old = self
            .active
            .get(&id)
            .ok_or_else(|| eyre!("Unknown player {id}"))?
            .name();
        self.pause()?;
        self.release_inputs();
        let placement = self.running()?.world.preview(id, false)?;
        self.replacement = Some(Replacement {
            old,
            started: Instant::now(),
            claimed: false,
            staged: None,
            preview: Preview {
                id,
                token: identity(),
                placement,
                stage: "Waiting for candidate".into(),
                ready: false,
                candidate: None,
            },
        });
        Ok(())
    }

    pub(super) fn reposition(&mut self, reposition: bool) -> Result<()> {
        let id = self
            .replacement
            .as_ref()
            .ok_or_else(|| eyre!("No replacement pending"))?
            .preview
            .id;
        let placement = self.running()?.world.preview(id, reposition)?;
        self.replacement.as_mut().unwrap().preview.placement = placement;
        Ok(())
    }

    pub(super) fn commit_replacement(&mut self) -> Result<()> {
        self.paused()?;
        let swap = self
            .replacement
            .as_ref()
            .ok_or_else(|| eyre!("No replacement pending"))?;
        let id = swap.preview.id;
        let next = swap
            .staged
            .as_ref()
            .ok_or_else(|| eyre!("Candidate is not ready"))?;
        ensure!(
            next.failure().is_none() && self.active[&id].name() == swap.old,
            "The staged or current instance has changed"
        );
        let route = self.gateway.check(id, &next.name(), next.address())?;
        let model = self.running()?;
        let shared = model.world.shared();
        let mut world = shared.lock();
        model
            .world
            .commit_locked(&mut world, &swap.preview.placement)?;
        // Everything after placement validation is infallible. Never rebind
        // the retired controller, even on a failed post-commit resample.
        model.team.replace(id, next.clone());
        route.commit();
        self.ball_versions.insert(id, next.health().ball.clone());
        let old = self.active.insert(id, next.clone()).unwrap();
        self.revision += 1;
        drop(world);
        let swap = self.replacement.take().unwrap();
        self.index.handover(
            swap.old,
            self.active[&id].name(),
            self.tick(),
            swap.preview.placement,
        );
        self.last_replacement = Some(swap.started.elapsed());
        self.retire(old);
        self.checkpoint();
        self.resample()
    }

    fn retire(&mut self, peer: Peer) {
        peer.stop();
        self.retiring.push(peer);
    }

    pub(super) fn cancel_replacement(&mut self) {
        if let Some(swap) = self.replacement.take() {
            if let Some(attempt) = self.pending.remove(&swap.preview.id) {
                attempt.cancel();
                self.index
                    .failed(&attempt.instance, "Cancelled during warm-up".into());
            }
            if let Some(peer) = swap.staged {
                self.retire(peer);
            }
        }
    }
}
