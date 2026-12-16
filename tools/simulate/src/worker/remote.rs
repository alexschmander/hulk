//! One worker owns one stack, private clock, simulator inputs and recording segment.
//! The caller owns the sockets and wraps each message in the negotiated identity.
use super::{STARTUP_WARMUP, bootstrap};
use crate::{
    Configuration,
    buttons::BodyButtons,
    exchange::{Input, Recording, Status, Step, StepResult, validate_observation},
    observations::Frame,
    parameters::BallParameters,
    robot_io::{Observation, SensorDemand},
    robotics::{RobotSettings, Robotics},
    telemetry,
};
use color_eyre::eyre::{Result, ensure, eyre};
use hsl_network_messages::TeamColor;
use ros_z::time::{Clock, Time};
use simulator_protocol::worker::Localization;
use std::{
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};
use tokio::runtime::Handle;
use types::{
    fall_detection::Posture, filtered_game_state::FilteredGameState, motion_command::MotionCommand,
    primary_state::PrimaryState,
};

pub(crate) struct Worker {
    // Drop the stack before the finalizer on error and disconnect.
    frame_geometry: Option<crate::robotics::FrameGeometry>,
    io: Robotics,
    measured_pose: Option<nalgebra::Isometry3<f32>>,
    player: u8,
    buttons: BodyButtons,
    tick: Option<u64>,
    last_sequence: u64,
    requested: SensorDemand,
    last_camera: u64,
    last_epoch: u64,
    samples: u64,
    camera_frames: u64,
    skipped_frames: u64,
    recording: Recording,
    _drain: DrainRecordings,
}

/// One worker process owns all finalizers. A failed handshake or transport error
/// may skip the explicit Finish message and must still wait for local file close.
struct DrainRecordings;
impl Drop for DrainRecordings {
    fn drop(&mut self) {
        for error in telemetry::finish_recordings() {
            eprintln!("Robot recording finalizer failed: {error}");
        }
    }
}

impl Worker {
    /// Called off the Tokio runtime. Settings include the already reserved
    /// namespace, private UDP ports and a fresh instance-specific directory.
    pub(crate) fn start(
        runtime: &Handle,
        configuration: Configuration,
        settings: RobotSettings,
        target_ns: i64,
        held: &Observation,
        cancelled: &AtomicBool,
    ) -> Result<Self> {
        validate_observation(held, SensorDemand::ALL).map_err(|error| eyre!(error))?;
        let target = Time::from_nanos(target_ns);
        let start = settings.clock.now();
        ensure!(
            start + STARTUP_WARMUP == target,
            "Invalid private startup clock"
        );
        ensure!(
            configuration.router.is_some(),
            "Worker requires a private router"
        );
        ensure!(
            !cancelled.load(Ordering::Acquire),
            "Worker startup cancelled"
        );
        let player = settings.player as u8 + 1;
        let mut recording = Recording {
            directory: settings.recording_directory.to_string_lossy().into_owned(),
            start_ns: start.as_nanos(),
            join_ns: target_ns,
            ..Recording::default()
        };
        let drain = DrainRecordings;
        let io = runtime.block_on(Robotics::new_robot(configuration, settings))?;
        ensure!(io.router_connected(), "Match router unavailable");
        bootstrap(&io, &Clock::logical(target), held, cancelled)?;
        ensure!(io.now() == target, "Robot missed the join clock");
        ensure!(
            io.primary.get_latest().as_deref() == Some(&PrimaryState::Initial),
            "Expected Initial before activation, got {:?}",
            io.primary.get_latest()
        );
        // The high-level RobotCommand may be delivered before the corresponding
        // raw SDK packet. Drain the final catch-up command without ticking again.
        let deadline = Instant::now() + Duration::from_millis(100);
        loop {
            let control = io.actuator_control_ref();
            if control.supports_standing() && control.received_ns == target_ns {
                break;
            }
            ensure!(
                !cancelled.load(Ordering::Acquire),
                "Worker startup cancelled"
            );
            ensure!(
                Instant::now() < deadline,
                "No fresh standing control at join (received {}, target {target_ns})",
                control.received_ns
            );
            drop(control);
            std::thread::sleep(Duration::from_micros(100));
        }
        recording.mcap_enabled = io.mcap_enabled();
        if recording.mcap_enabled {
            // Include the held sample at exactly target_ns in the private prefix.
            // A time range alone could not distinguish it from the first match sample.
            let warmup = runtime.block_on(io.recording_checkpoint())?;
            std::fs::write(
                Path::new(&recording.directory).join("warmup.json"),
                serde_json::to_vec_pretty(&warmup)?,
            )?;
            recording.segments = serde_json::from_value(warmup["files"].clone())?;
            recording.warmup_segments = recording.segments.len().try_into()?;
        }
        ensure!(
            !cancelled.load(Ordering::Acquire),
            "Worker startup cancelled"
        );
        Ok(Self {
            frame_geometry: io.frame_geometry()?,
            io,
            measured_pose: None,
            player,
            buttons: BodyButtons::default(),
            tick: None,
            last_sequence: 0,
            requested: SensorDemand::ALL,
            last_camera: 0,
            last_epoch: 0,
            samples: 0,
            camera_frames: 0,
            skipped_frames: 0,
            recording,
            _drain: drain,
        })
    }

    pub(crate) fn initial(&mut self, tick: u64) -> Result<StepResult> {
        ensure!(self.tick.is_none(), "Worker has already joined");
        self.check()?;
        ensure!(
            !self.io.emergency_stopped(),
            "Emergency stop before joining the match"
        );
        let result = self.result(tick, 0, 0, 0);
        result
            .validate(tick, self.recording.join_ns, None, false)
            .map_err(|error| eyre!(error))?;
        self.tick = Some(tick);
        self.last_sequence = result.control.command_sequence();
        self.requested = result.sensors;
        Ok(result)
    }

    pub(crate) fn step(&mut self, step: Step, stopped: &AtomicBool) -> Result<StepResult> {
        let tick = self.tick.ok_or_else(|| eyre!("Worker has not joined"))?;
        let now = self.io.now();
        let advanced = step
            .validate(
                tick,
                now.as_nanos(),
                self.last_camera,
                self.last_epoch,
                self.requested,
            )
            .map_err(|error| eyre!(error))?;
        ensure!(!stopped.load(Ordering::Acquire), "Worker stopped");
        self.check()?;
        for event in step.events {
            self.input(event)?;
        }
        let started = Instant::now();
        self.io.publish_observation(&step.sample, now)?;
        self.measured_pose = Some(step.sample.robot_to_world);
        if let Some(camera) = step.camera {
            let sequence = camera.sequence;
            self.skipped_frames = self.io.publish_and_confirm_frame(
                Frame {
                    time: now,
                    sequence,
                    epoch: step.epoch,
                    sample: step.sample,
                    balls: camera.balls,
                    robots: camera.robots,
                    detections: camera.detections,
                    field: self.io.field_dimensions,
                },
                self.frame_geometry.as_ref(),
            )?;
            self.last_camera = sequence;
            self.camera_frames += 1;
        }
        let publication_ns = started.elapsed().as_nanos() as u64;
        // A small roster can outrun the asynchronous localization solver.
        // Give it bounded wall time, never an extra logical clock grant.
        let estimate_wait_ns = if advanced && step.tick.is_multiple_of(4) {
            pace_estimator(step.capture_ns, stopped, || {
                Some(self.io.estimate()?.0.as_nanos())
            })
        } else {
            0
        };
        let waiting = Instant::now();
        if advanced {
            // Waking logical sleepers before waiting is essential. In Custom mode,
            // even a stationary posture requires a new serial command every tick.
            self.io.synchronize_time(Time::from_nanos(step.next_ns))?;
            self.io
                .finish_actuator_cycle(self.last_sequence, stopped)
                .map_err(|error| eyre!(error))?;
            ensure!(!stopped.load(Ordering::Acquire), "Worker stopped");
        }
        let wait_ns = waiting.elapsed().as_nanos() as u64;
        let result = self.result(step.tick, publication_ns, estimate_wait_ns, wait_ns);
        ensure!(result.clock_ns == step.next_ns, "Worker clock diverged");
        ensure!(
            !advanced || result.control.actuator_cycle_ready(self.last_sequence),
            "Stale Custom command after actuator wait"
        );
        self.tick = Some(step.tick);
        self.last_sequence = result.control.command_sequence();
        self.requested = result.sensors;
        self.last_epoch = step.epoch;
        self.samples += 1;
        Ok(result)
    }

    fn result(
        &self,
        tick: u64,
        publication_ns: u64,
        estimate_wait_ns: u64,
        wait_ns: u64,
    ) -> StepResult {
        StepResult {
            tick,
            clock_ns: self.io.now().as_nanos(),
            control: self.io.actuator_control(),
            penalized: self.io.primary.get_latest().as_deref() == Some(&PrimaryState::Penalized),
            away: self.io.away(),
            needs_detections: self.io.needs_detections(),
            sensors: self.io.sensor_demand(),
            publication_ns,
            estimate_wait_ns,
            wait_ns,
        }
    }

    fn check(&mut self) -> Result<()> {
        if let Some(error) = self.io.poll() {
            return Err(eyre!(error));
        }
        self.buttons.poll(&self.io)
    }

    pub(crate) fn input(&mut self, input: Input) -> Result<()> {
        match input {
            Input::Whistle => self.io.whistle(),
            Input::Press(button) => self.buttons.down(&self.io, button.into())?,
            Input::Release(button) => self.buttons.up(&self.io, button.into())?,
            Input::Cancel => self.buttons.cancel(&self.io)?,
        }
        Ok(())
    }

    pub(crate) fn ball_parameters(&self) -> (u64, BallParameters) {
        let snapshot = self.io.parameters.snapshot();
        (snapshot.revision, snapshot.typed().ball.clone())
    }

    /// Mirror the backend's shared physics into the existing writable panel.
    /// If this worker was edited concurrently, let its next status carry the
    /// new local value instead of losing it to an older server update.
    pub(crate) fn update_ball(&self, revision: u64, value: BallParameters) -> Result<()> {
        use ros_z::parameter::{ParameterError, ParameterJsonWrite};
        let snapshot = self.io.parameters.snapshot();
        if snapshot.revision != revision || snapshot.typed().ball == value {
            return Ok(());
        }
        let write = ParameterJsonWrite {
            path: "ball".into(),
            value: serde_json::to_value(value)?,
            target_layer: snapshot.layers.last().unwrap().clone(),
        };
        match self
            .io
            .parameters
            .set_json_atomically(vec![write], Some(revision))
        {
            Ok(_) | Err(ParameterError::RevisionMismatch { .. }) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }

    fn recording_status(&self) -> Recording {
        let mut recording = self.recording.clone();
        recording.end_ns = self.io.now().as_nanos();
        recording.error = self.io.recording_status().and_then(|(_, error)| error);
        (recording.dropped_logs, recording.dropped_samples) = self.io.recording_drops();
        recording
    }

    pub(crate) fn status(&mut self) -> Result<Status> {
        self.check()?;
        let io = &self.io;
        ensure!(io.router_connected(), "Match router disconnected");
        let clock_ns = io.now().as_nanos();
        let control = io.actuator_control();
        let filtered = io.filtered_game();
        let game = io.raw_game();
        let raw = game.as_deref().and_then(Option::as_ref);
        let mut status = Status {
            clock_ns,
            process_id: std::process::id(),
            primary: io
                .primary
                .get_latest()
                .map_or_else(String::new, |state| format!("{state:?}")),
            filtered_game_state: filtered.as_ref().map(|state| match state.game_state {
                FilteredGameState::Playing { .. } => "Playing".into(),
                other => format!("{other:?}"),
            }),
            raw_game_state: raw.map(|state| format!("{:?}", state.game_state)),
            kicking_team: raw
                .and_then(|state| state.kicking_team)
                .map(|team| format!("{team:?}")),
            penalized: filtered
                .as_ref()
                .map(|state| {
                    state
                        .penalties
                        .iter()
                        .filter_map(|(id, p)| p.is_some().then_some(id as u8 + 1))
                        .collect()
                })
                .unwrap_or_default(),
            remaining_time_s: raw.map(|state| state.remaining_time_in_half.as_secs()),
            remaining_messages: filtered
                .as_ref()
                .map(|state| state.remaining_number_of_messages),
            posture: io.posture.get_latest().map_or_else(String::new, |state| {
                match state.posture {
                    Posture::Fallen { .. } => "Fallen".into(),
                    other => format!("{other:?}"),
                }
            }),
            mode: format!("{:?}", control.mode),
            command_sequence: control.command_sequence(),
            generation: control.generation,
            away: io.away(),
            ready: io.ready(),
            localized: io.localized(),
            detail: io.status(),
            led: control.led.map(|color| [color.r, color.g, color.b]),
            jersey: io.jersey_color(self.player).map(jersey),
            samples: self.samples,
            camera_frames: self.camera_frames,
            skipped_frames: self.skipped_frames,
            localization: self.measured_pose.and_then(|measured| {
                let (stamp, estimate) = io.estimate()?;
                Some(tracking_error(
                    clock_ns,
                    stamp.as_nanos(),
                    estimate.inner.cast(),
                    measured,
                    io.away(),
                ))
            }),
            recording: self.recording_status(),
            ..Status::default()
        };
        status.motion = match io.active_motion() {
            MotionCommand::Damping => "Damping",
            MotionCommand::Prepare => "Prepare",
            MotionCommand::Stand { .. } => "Stand",
            MotionCommand::StandUp => "StandUp",
            MotionCommand::Walk { .. } => "Walk",
            MotionCommand::WalkWithVelocity {
                velocity,
                angular_velocity,
                ..
            } => {
                status.velocity = Some([velocity.x(), velocity.y(), angular_velocity]);
                "WalkWithVelocity"
            }
            MotionCommand::Kick {
                ball_position,
                kick_direction,
                ..
            } => {
                status.kick = Some([ball_position.x(), ball_position.y(), kick_direction.angle()]);
                "Kick"
            }
        }
        .into();
        Ok(status)
    }

    pub(crate) fn finish(mut self) -> Recording {
        let mut recording = self.recording_status();
        if let Err(error) = self.buttons.cancel(&self.io) {
            recording.error.get_or_insert_with(|| error.to_string());
        }
        drop(self.io);
        for error in telemetry::finish_recordings() {
            recording.error.get_or_insert(error);
        }
        if let Err(error) = final_summary(&mut recording) {
            recording
                .error
                .get_or_insert_with(|| format!("Recording manifest: {error:#}"));
        }
        recording.complete = recording.error.is_none()
            && recording.dropped_logs == 0
            && recording.dropped_samples == 0;
        recording
    }
}

fn final_summary(recording: &mut Recording) -> Result<()> {
    #[derive(serde::Deserialize)]
    struct Summary {
        error: Option<String>,
        dropped_samples: u64,
        dropped_logs: u64,
    }
    let directory = Path::new(&recording.directory);
    let summary: Summary =
        serde_json::from_slice(&std::fs::read(directory.join("finished.json"))?)?;
    recording.dropped_samples = summary.dropped_samples;
    recording.dropped_logs = summary.dropped_logs;
    if let Some(error) = summary.error {
        recording.error.get_or_insert(error);
    }
    if recording.mcap_enabled {
        let checkpoint: telemetry::recording::Checkpoint =
            serde_json::from_slice(&std::fs::read(directory.join("recording-segments.json"))?)?;
        ensure!(checkpoint.finalized, "Unfinalized MCAP segment");
        recording.segments = checkpoint
            .files
            .iter()
            .map(|path| path.to_string_lossy().into_owned())
            .collect();
    }
    Ok(())
}

/// Start pacing two camera intervals before the 250 ms accuracy gate.
/// Inside the last interval, allow up to four tick periods of wall time for
/// the solver to publish. Neither wait advances a clock or skips a motor step.
/// A lost or disabled estimator cannot block the match. Do not inspect pose
/// errors here, feed back ground truth or force acquisition during warm-up.
fn pace_estimator(
    capture_ns: i64,
    stopped: &AtomicBool,
    mut stamp: impl FnMut() -> Option<i64>,
) -> u64 {
    if stopped.load(Ordering::Acquire) {
        return 0;
    }
    let mut lag = || {
        stamp()
            .map(|t| capture_ns.saturating_sub(t))
            .unwrap_or_default()
    };
    let budget = match lag() {
        180_000_000..216_000_000 => Duration::from_millis(2),
        216_000_000..500_000_000 => Duration::from_millis(8),
        _ => return 0,
    };
    let started = Instant::now();
    loop {
        std::thread::sleep(Duration::from_micros(100));
        if stopped.load(Ordering::Acquire)
            || started.elapsed() >= budget
            || !(180_000_000..500_000_000).contains(&lag())
        {
            return started.elapsed().as_nanos() as u64;
        }
    }
}

/// Same arrival-time comparison as tests/performance.py. The localization
/// stamp on this stack measures publication time.
fn tracking_error(
    clock_ns: i64,
    stamp_ns: i64,
    estimated: nalgebra::Isometry3<f64>,
    measured: nalgebra::Isometry3<f32>,
    away: bool,
) -> Localization {
    let mut actual = measured.cast::<f64>();
    if away {
        actual = nalgebra::UnitQuaternion::from_axis_angle(
            &nalgebra::Vector3::z_axis(),
            std::f64::consts::PI,
        ) * actual;
    }
    let yaw_delta = estimated.rotation.euler_angles().2 - actual.rotation.euler_angles().2;
    Localization {
        stamp_ns,
        age_ns: clock_ns.saturating_sub(stamp_ns).max(0),
        position_error_m: (estimated.translation.vector - actual.translation.vector).norm() as f32,
        yaw_error_rad: yaw_delta.sin().atan2(yaw_delta.cos()).abs() as f32,
    }
}

fn jersey(color: TeamColor) -> [u8; 3] {
    match color {
        TeamColor::Blue => [35, 105, 220],
        TeamColor::Red => [210, 45, 45],
        TeamColor::Yellow => [245, 210, 35],
        TeamColor::Black => [25, 25, 25],
        TeamColor::White => [240, 240, 240],
        TeamColor::Green => [35, 170, 75],
        TeamColor::Orange => [240, 135, 35],
        TeamColor::Purple => [145, 70, 190],
        TeamColor::Brown => [130, 85, 50],
        TeamColor::Gray => [145, 145, 145],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pacing_only_waits_for_an_acquired_recently_lagging_estimator() {
        let stopped = AtomicBool::new(false);
        const NOW: i64 = 1_000_000_000;
        for stamp in [None, Some(NOW), Some(NOW - 179_999_999), Some(0)] {
            assert_eq!(pace_estimator(NOW, &stopped, || stamp), 0);
        }
        let mut stamps = [NOW - 180_000_000, NOW - 1].into_iter();
        assert!(pace_estimator(NOW, &stopped, || stamps.next()) > 0);
        assert!(pace_estimator(NOW, &stopped, || Some(NOW - 200_000_000)) >= 2_000_000);
        // A solver delayed by four milliseconds needs a chance to publish
        // before the next four tick grants take it past the age limit.
        let started = Instant::now();
        pace_estimator(NOW, &stopped, || {
            Some(if started.elapsed() < Duration::from_millis(4) {
                NOW - 244_000_000
            } else {
                NOW
            })
        });
        assert!(started.elapsed() >= Duration::from_millis(4));
        stopped.store(true, Ordering::Release);
        assert_eq!(pace_estimator(NOW, &stopped, || Some(NOW - 200_000_000)), 0);
    }
    #[test]
    fn localization_metrics_include_capture_delay_and_rotate_the_opposing_field() {
        let measured = nalgebra::Isometry3::<f32>::translation(1., -2., 0.6);
        let estimate = nalgebra::Isometry3::<f64>::new(
            nalgebra::vector![-1.01, 2., 0.6],
            nalgebra::vector![0., 0., -std::f64::consts::PI + 0.02],
        );
        let error = tracking_error(1_000_000_000, 750_000_000, estimate, measured, true);
        assert_eq!(error.age_ns, 250_000_000);
        assert!((error.position_error_m - 0.01).abs() < 1e-6);
        assert!((error.yaw_error_rad - 0.02).abs() < 1e-6);
    }
}
