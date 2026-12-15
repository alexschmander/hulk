//! Robot initialization shared by in-process sessions and independently placed players.
//! Only the backend needs MuJoCo to construct the held observation.
use crate::{robot_io::Observation, robotics::Robotics};
use color_eyre::eyre::{Result, ensure, eyre};
use ros_z::time::Clock;
use std::{
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant},
};

#[cfg(feature = "distributed")]
mod remote;
#[cfg(feature = "distributed")]
pub(crate) use remote::Worker;

// Before startup completes the robot consumes at most 2 ms of logical time per
// 2 ms of wall sleep. Reserve the entire startup budget before the join point.
pub(crate) const STARTUP_WARMUP: Duration = crate::buttons::STARTUP_TIMEOUT;

const POLICY_PERIOD: Duration = Duration::from_millis(20);

/// Motion publishes a new RobotCommand every cycle, even when it is still
/// using an old behavior request. Leave two policy periods before the
/// production 100 ms limit so that catch-up cannot outrun that producer.
fn can_advance_startup(
    complete: bool,
    command_current: bool,
    behavior_age: Option<Duration>,
) -> bool {
    (!complete || command_current)
        && match behavior_age {
            Some(age) => age <= 3 * POLICY_PERIOD,
            None => !complete,
        }
}

/// Start the real Damping → Prepare → Initial pipeline against a held sample.
/// A local dynamic addition can chase a moving clock. A distributed worker
/// receives a frozen target, so startup costs a single observation on the wire.
pub(crate) fn bootstrap(
    io: &Robotics,
    clock: &Clock,
    observation: &Observation,
    cancelled: &AtomicBool,
) -> Result<()> {
    let mut startup = crate::buttons::Startup::default();
    let commands = io.startup_commands()?;
    let deadline = Instant::now() + Duration::from_secs(20);
    let mut last_sample = None;
    loop {
        ensure!(
            !cancelled.load(Ordering::Acquire),
            "Robot startup cancelled"
        );
        ensure!(
            Instant::now() < deadline,
            "Robot startup timed out: {}",
            io.status()
        );
        if let Some(error) = io.poll() {
            return Err(eyre!(error));
        }
        ensure!(
            !io.emergency_stopped(),
            "Emergency stop during robot warm-up before joining the match"
        );
        let current = io.now();
        // Avoid flooding the robot queues while its logical clock is frozen.
        if last_sample != Some(current) {
            io.publish_observation(observation, current)?;
            last_sample = Some(current);
        }
        let initialized = io.inference.get_latest().is_some_and(|status| {
            matches!(status.state, motion_inference::node::State::Initialized)
        });
        let complete = initialized && startup.advance(io).map_err(|error| eyre!(error))?;
        let command_current = commands
            .latest_stamp()
            .is_some_and(|stamp| stamp >= current);
        let target = clock.now();
        let behavior_age = io
            .behavior_stamp()
            .map(|stamp| current.duration_since(stamp));
        let can_advance = can_advance_startup(complete, command_current, behavior_age);
        if complete && can_advance && current == target {
            return Ok(());
        }
        if initialized && current < target && can_advance {
            // After startup, catch up in policy-sized steps. Wait for each
            // command cycle before proceeding so timers cannot outrun motion.
            let period = if complete {
                POLICY_PERIOD
            } else {
                Duration::from_millis(2)
            };
            io.advance_time(period.min(target.duration_since(current)))?;
        }
        thread::sleep(Duration::from_millis(if complete { 1 } else { 2 }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn held_pose_does_not_run_ahead_of_behavior() {
        // The first timer tick may be needed to produce the first command.
        assert!(can_advance_startup(false, false, None));
        assert!(can_advance_startup(
            true,
            true,
            Some(Duration::from_millis(20))
        ));
        assert!(!can_advance_startup(true, false, Some(Duration::ZERO)));
        // A fresh RobotCommand alone let catch-up advance from 100 to
        // 120 ms of behavior lag, tripping the production emergency stop.
        assert!(!can_advance_startup(
            true,
            true,
            Some(Duration::from_millis(100))
        ));
        assert!(can_advance_startup(
            false,
            true,
            Some(Duration::from_millis(60))
        ));
        assert!(!can_advance_startup(
            false,
            true,
            Some(Duration::from_millis(80))
        ));
        assert!(!can_advance_startup(true, true, None));
    }
}
