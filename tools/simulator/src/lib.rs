//! Twix's simulator. All hardware substitutes and node wiring live in this tool.

use std::sync::atomic::{AtomicBool, Ordering};

mod controller;
mod demand;
mod field;
mod headless;
pub use headless::run_headless;
mod network;
mod team;
pub use field::{BallSize, FieldConfiguration};
pub use team::{RobotId, TeamId, robot_id, robot_namespace, transport_scope};
mod autoref;
mod behavior_inputs;
mod bevy_mujoco;
mod buttons;
mod observations;
mod parameters;
pub use autoref::{Competition, Division, RefereeMode};
mod profiles;
mod readiness;
mod reference;
mod robot_io;
mod robotics;
mod scene;
mod sensors;
mod simulated_sdk;
mod simulation;
mod telemetry;
mod theme;
pub mod transport;
mod whistle;

pub use profiles::{Estimators, Profile};
pub use robotics::Configuration;
pub use telemetry::finish_recordings;

/// Global transport scope, including the otherwise unnamespaced Booster SDK.
pub const ZENOH_NAMESPACE: &str = "hulk_simulator";

static RUNNING: AtomicBool = AtomicBool::new(false);
struct Lease;
impl Drop for Lease {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Release);
    }
}
