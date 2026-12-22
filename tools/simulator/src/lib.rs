//! Twix's simulator. All hardware substitutes and node wiring live in this tool.

mod bevy_mujoco;
mod parameters;
mod robot_io;
mod robotics;
mod scene;
mod sensors;
mod simulated_sdk;
pub mod transport;

/// Global transport scope, including the otherwise unnamespaced Booster SDK.
pub const ZENOH_NAMESPACE: &str = "hulk_simulator";
