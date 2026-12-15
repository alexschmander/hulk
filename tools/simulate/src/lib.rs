//! One match implementation, with a composite local adapter and separately
//! installable Linux physics and robot roles.
#[cfg(all(test, target_os = "linux"))]
#[global_allocator]
static ALLOCATOR: tikv_jemallocator::Jemalloc = tikv_jemallocator::Jemalloc;

use std::path::PathBuf;
mod assets;
mod competition;
mod cpu_affinity;
mod field;
mod network;
mod observations;
mod parameters;
mod profiles;
mod robot_io;
mod simulated_sdk;

pub use competition::{Competition, Division, RefereeMode};
pub use field::{BallSize, FieldConfiguration};
pub use profiles::{Estimators, Profile};
pub use simulator_protocol::{ROOT as ZENOH_NAMESPACE, RobotId, TeamId, robot_id, robot_namespace};

pub fn transport_scope(id: RobotId) -> String {
    format!("{ZENOH_NAMESPACE}{}", robot_namespace(id))
}

#[derive(Clone)]
pub struct Configuration {
    pub referee: crate::RefereeMode,
    pub competition: crate::Competition,
    pub parameter_root: PathBuf,
    pub model_directory: PathBuf,
    pub router: Option<String>,
    pub namespace: String,
    pub location: Option<String>,
    pub robot_count: u8,
    pub opponent_count: u8,
    pub field_configuration: Option<crate::FieldConfiguration>,
    pub profile: Profile,
    /// Overrides the recording parameter for this session; None uses the parameter layers.
    pub mcap_enabled: Option<bool>,
}

#[cfg(feature = "robot")]
struct Lease;

#[cfg(feature = "physics")]
mod autoref;
#[cfg(feature = "physics")]
mod bevy_mujoco;
#[cfg(feature = "physics")]
mod scene;
#[cfg(feature = "physics")]
mod simulation;
#[cfg(feature = "physics")]
mod team;
#[cfg(feature = "physics")]
mod timing;

#[cfg(feature = "robot")]
mod behavior_inputs;
#[cfg(feature = "robot")]
mod buttons;
#[cfg(feature = "robot")]
mod demand;
#[cfg(feature = "robot")]
mod readiness;
#[cfg(feature = "robot")]
mod reference;
#[cfg(feature = "robot")]
mod robotics;
#[cfg(feature = "robot")]
mod sensors;
#[cfg(feature = "robot")]
mod telemetry;
#[cfg(feature = "robot")]
mod whistle;
#[cfg(feature = "robot")]
mod worker;
#[cfg(feature = "robot")]
pub use telemetry::finish_recordings;

#[cfg(feature = "local")]
mod controller;
#[cfg(feature = "local")]
mod local;
#[cfg(feature = "local")]
pub use local::{PreparedSimulator, Simulator, configure_renderer};
#[cfg(feature = "local")]
pub mod mcp;
#[cfg(feature = "local")]
mod viewport;
#[cfg(feature = "local")]
pub mod widgets;

#[cfg(feature = "distributed")]
pub mod distributed;
#[cfg(feature = "distributed")]
mod exchange;
#[cfg(all(feature = "distributed", feature = "physics"))]
mod match_world;
#[cfg(any(feature = "distributed", all(test, feature = "local")))]
mod relay;
