use super::{Gesture, Match, Playback, Running};
use crate::{bevy_mujoco::SimulationMode, distributed::connections::Viewer, simulation::Speed};
use color_eyre::eyre::{Result, ensure, eyre};
use simulator_protocol::{
    Command, Input, Outcome, Request,
    scene::{Pose, SceneEdit},
};
use std::{
    thread,
    time::{Duration, Instant},
};

impl Match {
    pub(super) fn command(&mut self, viewer: &Viewer, message: Request) -> Option<Outcome> {
        let Request::Apply {
            session,
            request,
            revision,
            command,
        } = &message
        else {
            return None;
        };
        let mut remember = false;
        let result = (|| -> Result<Option<Outcome>> {
            ensure!(session == &self.session, "Wrong match session");
            ensure!((1..=128).contains(&request.len()), "Invalid request ID");
            if let Some(outcome) = self.operator.lookup(viewer, request, &message)? {
                return Ok(Some(outcome));
            }
            remember = true;
            ensure!(
                !command.needs_revision() || revision.is_some(),
                "Specify the displayed scene revision"
            );
            ensure!(
                revision.is_none_or(|value| value == self.revision),
                "Stale scene revision"
            );
            self.operator.authorize(viewer, command)?;
            self.apply(command)?;
            Ok(None)
        })();
        if let Ok(Some(outcome)) = result {
            return Some(outcome);
        }
        let outcome = Outcome {
            request: request.clone(),
            tick: self.tick(),
            revision: self.revision,
            error: result.err().map(|error| format!("{error:#}")),
        };
        if remember {
            self.operator.remember(viewer, &message, outcome.clone());
        }
        Some(outcome)
    }

    fn apply(&mut self, command: &Command) -> Result<()> {
        use Command::*;
        match command {
            Acquire => return Ok(()),
            Release => {
                self.detach();
                return Ok(());
            }
            Stop => {
                self.stopped = true;
                if let Some(model) = &self.model {
                    // Interrupt before the final snapshot tries to acquire
                    // the world held by an in-flight network exchange.
                    model.physics.interrupt();
                }
                return Ok(());
            }
            _ => (),
        }
        ensure!(
            self.failure.is_none(),
            "This match failed. Start a new session"
        );
        self.running()?;
        ensure!(
            self.replacement.is_none()
                || matches!(
                    command,
                    Reposition(_)
                        | CommitReplacement
                        | CancelReplacement
                        | CancelDeployment(_)
                        | Pause
                ),
            "Finish or cancel the pending replacement"
        );
        ensure!(
            self.gesture.is_none() || matches!(command, Update(_) | Commit(_) | Cancel),
            "Finish or cancel the current drag"
        );
        match *command {
            Acquire | Release | Stop => unreachable!(),
            Pause => {
                self.pause()?;
                if let Some(batch) = &mut self.replacement {
                    batch.keep_paused();
                }
            }
            Resume => self.play(None)?,
            Advance(count) => self.play(Some(count))?,
            SetSpeed(factor) => self
                .running()?
                .physics
                .set_speed(Speed::from_factor(factor)?),
            Button(id, input) => {
                if let Input::Press(n) | Input::Release(n) = input {
                    ensure!(n < 3, "Unknown button {n}");
                }
                let peer = self
                    .active
                    .get(&id)
                    .ok_or_else(|| eyre!("Unknown player {id}"))?;
                if matches!(input, Input::Press(_)) {
                    self.held.insert(id);
                }
                peer.input_confirmed(input)?;
                if input == Input::Cancel {
                    self.held.remove(&id);
                }
            }
            Whistle => {
                for peer in self.active.values() {
                    peer.input_confirmed(Input::Whistle)?;
                }
            }
            Referee(call) => {
                let model = self.running()?;
                let shared = model.world.shared();
                let _boundary = shared.lock();
                model.world.referee(&call)?;
            }
            Edit(edit) => {
                edit.validate().map_err(|error| eyre!(error))?;
                let resume = self.pause()?;
                self.edit(edit)?;
                self.restore(resume)?;
            }
            Begin(object) => {
                let resume = self.pause()?;
                let original = self.running()?.world.pose(object)?;
                self.gesture = Some(Gesture {
                    original,
                    object,
                    resume,
                });
            }
            Update(pose) => self.move_object(pose, false)?,
            Commit(pose) => {
                self.move_object(pose, true)?;
                let resume = self.gesture.take().unwrap().resume;
                self.restore(resume)?;
            }
            Cancel => self.cancel_gesture()?,
            PrepareReplacement(id) => self.prepare_replacement(id)?,
            Reposition(value) => self.reposition(value)?,
            CommitReplacement => {
                ensure!(self.manual(), "No single replacement pending");
                self.commit_replacement()?;
            }
            CancelReplacement => {
                ensure!(self.manual(), "No single replacement pending");
                self.cancel_replacement();
            }
            PrepareDeployment(ref plan) => self.prepare_deployment(plan.clone())?,
            CancelDeployment(ref token) => {
                ensure!(
                    self.deployment
                        .as_ref()
                        .is_some_and(|d| d.pending && &d.plan.token == token),
                    "Deployment changed"
                );
                self.cancel_replacement();
            }
            PinTeam(team, pin) => self.pin_team(team, pin)?,
            ResetMetrics => {
                self.paused()?;
                let progress = &self.running()?.physics.progress;
                let deadline = Instant::now() + Duration::from_millis(100);
                while !progress.accounted(self.tick()) {
                    ensure!(Instant::now() < deadline, "Final step was not measured");
                    thread::sleep(Duration::from_micros(100));
                }
                progress.reset();
                for peer in self.active.values() {
                    peer.reset_metrics();
                }
            }
        }
        Ok(())
    }

    pub(super) fn running(&self) -> Result<&Running> {
        self.model
            .as_ref()
            .filter(|model| model.physics.ready())
            .ok_or_else(|| eyre!("Waiting for all players to warm up"))
    }

    pub(super) fn paused(&self) -> Result<()> {
        ensure!(
            self.running()?.world.shared().lock().mode == SimulationMode::Paused,
            "Pause the match first"
        );
        Ok(())
    }

    pub(super) fn pause(&self) -> Result<Playback> {
        let shared = self.running()?.world.shared();
        let mut world = shared.lock();
        let remaining = world.remaining_steps;
        if world.pause() {
            world.forward();
            return Ok(Playback::Running(remaining));
        }
        Ok(Playback::Paused)
    }

    /// Internal pauses for editing must not turn a bounded advance into
    /// unlimited playback. A newly vacant slot always stays paused.
    pub(super) fn restore(&self, before: Playback) -> Result<()> {
        if let Playback::Running(steps) = before
            && self.active.values().all(|peer| peer.failure().is_none())
        {
            self.play(steps)?;
        }
        Ok(())
    }

    pub(super) fn play(&self, steps: Option<u64>) -> Result<()> {
        let shared = self.running()?.world.shared();
        let mut world = shared.lock();
        for (&id, peer) in &self.active {
            ensure!(
                peer.failure().is_none(),
                "Replace disconnected player {id} first"
            );
            ensure!(
                peer.accepted().tick == self.tick(),
                "{id} has not acknowledged this tick"
            );
        }
        world.play(steps).map_err(|error| eyre!(error))
    }

    /// The replacement and scene editor need one new observation at the
    /// frozen time. A normal pause or advance never injects an extra sample.
    pub(super) fn resample(&mut self) -> Result<()> {
        let model = self.model.as_mut().unwrap();
        let request = model.physics.progress.request_sample();
        let deadline = Instant::now() + Duration::from_secs(1);
        while !model.physics.progress.sampled(request) {
            if let Some(error) = model.physics.poll() {
                return Err(eyre!("{error}"));
            }
            ensure!(Instant::now() < deadline, "Stationary sample timed out");
            thread::sleep(Duration::from_micros(250));
        }
        Ok(())
    }

    fn edit(&mut self, edit: SceneEdit) -> Result<()> {
        self.model.as_mut().unwrap().world.edit(&edit)?;
        self.revision += 1;
        self.resample()
    }

    fn move_object(&mut self, pose: Pose, clear_velocity: bool) -> Result<()> {
        let object = self
            .gesture
            .as_ref()
            .ok_or_else(|| eyre!("No active drag"))?
            .object;
        self.edit(SceneEdit::Move {
            object,
            pose,
            clear_velocity,
        })
    }

    fn cancel_gesture(&mut self) -> Result<()> {
        if let Some(gesture) = self.gesture.take() {
            self.edit(SceneEdit::Move {
                object: gesture.object,
                pose: gesture.original,
                clear_velocity: false,
            })?;
        }
        Ok(())
    }

    pub(super) fn release_inputs(&mut self) {
        for id in std::mem::take(&mut self.held) {
            if let Some(peer) = self.active.get(&id) {
                let _ = peer.input(Input::Cancel);
            }
        }
    }

    pub(super) fn detach(&mut self) {
        self.release_inputs();
        self.operator.release();
        self.cancel_replacement();
        if self.failure.is_none()
            && let Err(error) = self.cancel_gesture()
        {
            self.fail(format!("Cancelling drag: {error:#}"));
        }
    }
}
