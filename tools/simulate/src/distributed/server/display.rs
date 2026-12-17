use super::Match;
use crate::{bevy_mujoco::SimulationMode, distributed::metrics};
use color_eyre::Result;
use simulator_protocol::{Phase, Player, Snapshot};
use std::{collections::BTreeMap, sync::Arc};

impl Match {
    pub(super) fn refresh(&mut self) {
        self.sequence += 1;
        if self.failure.is_some()
            && let Some(last) = &mut self.last
        {
            let frame = Arc::make_mut(last);
            frame.sequence = self.sequence;
            frame.phase = if self.stopped {
                Phase::Stopped
            } else {
                Phase::Failed
            };
            frame.error = self.failure.clone();
            frame.operator = self.operator.client();
            frame.replacement = None;
            frame.deployment = self.deployment.clone();
            // Keep the accepted scene and motor sequences frozen. Recording
            // acknowledgements may still arrive while the workers drain.
            for player in &mut frame.players {
                if let Some(peer) = self.active.get(&player.id) {
                    // A worker can report a terminal failure before the
                    // physics thread reports the failed barrier. In that case
                    // the last scene already showed it as disconnected.
                    player.instance.get_or_insert_with(|| peer.name());
                    player.scope = None;
                    let status = player
                        .status
                        .get_or_insert_with(|| peer.health().status.clone());
                    if let Some(recording) = peer.finalized() {
                        status.recording = recording;
                    }
                    if let Some(error) = peer.failure() {
                        player.state = format!("Disconnected: {error}");
                    } else if peer.ended() {
                        player.state = "Stopped".into();
                    }
                }
            }
            return;
        }
        match self.snapshot() {
            Ok(Some(frame)) => self.last = Some(Arc::new(frame)),
            Ok(None) => (), // retain the previous complete scene
            Err(error) => {
                self.fail(format!("Publishing the scene: {error:#}"));
                self.refresh();
            }
        }
    }

    pub(super) fn snapshot(&self) -> Result<Option<Snapshot>> {
        let mut scene = None;
        let mut phase = Phase::Waiting;
        let mut remaining_steps = None;
        let mut speed = self.manifest.settings.speed;
        let mut actual_speed = 0.;
        let mut tick = self.tick();
        let mut controls = BTreeMap::new();
        if let Some(model) = &self.model {
            speed = model.physics.speed().factor();
            actual_speed = model.physics.actual_speed();
            if model.physics.ready() {
                let shared = model.world.shared();
                let world = if self.stopped || self.failure.is_some() {
                    // The barrier has been interrupted. Publish the exact
                    // final boundary even if restoring it takes longer.
                    shared.lock()
                } else if let Some(world) = shared.display_boundary() {
                    world
                } else {
                    return Ok(None);
                };
                tick = self.tick();
                phase = match world.mode {
                    // The final paced interval finishes outside the mutex.
                    // Publish Paused only when all timing counters cover it.
                    SimulationMode::Paused if !model.physics.progress.accounted(tick) => {
                        Phase::Running
                    }
                    SimulationMode::Paused => Phase::Paused,
                    SimulationMode::Running => Phase::Running,
                };
                remaining_steps = world.remaining_steps;
                scene = Some(model.world.scene(&world)?);
                controls.extend(
                    self.active
                        .iter()
                        .map(|(&id, peer)| (id, peer.control_metrics())),
                );
            }
        }
        // Per-player histograms, filesystem statistics and JSON serialization
        // stay outside the world lock. A running display may lag worker health.
        let (mut metrics, limiting) = self
            .model
            .as_ref()
            .map(|model| model.physics.progress.metrics())
            .unwrap_or_default();
        metrics.startup_ns = self
            .startup
            .unwrap_or_else(|| self.started.elapsed())
            .as_nanos() as u64;
        metrics.replacement_ns = self
            .last_replacement
            .map(|duration| duration.as_nanos() as u64);
        metrics.process = metrics::process();
        let mut players = Vec::new();
        for (&id, host) in &self.assigned {
            let mut player = Player {
                id,
                instance: None,
                scope: None,
                status: None,
                build: None,
                host: host.clone(),
                last_tick: 0,
                state: "Missing".into(),
                workspace: self.manifest.workspace(id),
                metrics: Default::default(),
            };
            if let Some(peer) = self.active.get(&id) {
                player.host = peer.host().to_string();
                player.build = Some(peer.build().clone());
                let (accepted, control) = controls
                    .remove(&id)
                    .unwrap_or_else(|| peer.control_metrics());
                player.last_tick = accepted;
                player.metrics = peer.metrics(control);
                if let Some(error) = peer.failure() {
                    player.state = format!("Disconnected: {error}");
                } else {
                    player.instance = Some(peer.name());
                    player.scope = Some(simulator_protocol::scope(id, &peer.name()));
                    player.status = Some(peer.health().status.clone());
                    player.state = if phase == Phase::Waiting {
                        "Warmed up"
                    } else {
                        "Active"
                    }
                    .into();
                }
            } else if let Some(attempt) = self.pending.get(&id) {
                player.build = Some(attempt.build.clone());
                player.state = "Warming up".into();
            }
            players.push(player);
        }
        if self.stopped {
            phase = Phase::Stopped;
        } else if self.failure.is_some() {
            phase = Phase::Failed;
        }
        Ok(Some(Snapshot {
            server_binary: self.binary.clone(),
            settings: serde_json::to_value(&self.manifest.settings)?,
            session: self.session.clone(),
            router: self.router.clone(),
            sequence: self.sequence,
            tick,
            sample_tick: scene.as_ref().map_or(0, |scene| scene.sampled_tick),
            origin_ns: self.origin_ns,
            revision: self.revision,
            phase,
            remaining_steps,
            speed,
            actual_speed,
            limiting,
            players,
            scene,
            replacement: self.replacement.as_ref().and_then(|swap| swap.preview()),
            deployment: self.deployment.clone(),
            pinned_teams: Some(self.pinned_teams.iter().copied().collect()),
            error: self.failure.clone().or_else(|| self.index_error.clone()),
            metrics,
            operator: self.operator.client(),
        }))
    }
}
