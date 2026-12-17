//! Trusted-LAN simulator control and display protocol. No robot runtime or graphics dependencies.
//!
//! The first frame always identifies the role and protocol version. Viewer requests and
//! snapshots use bounded, length-prefixed JSON. A worker switches to its dedicated
//! binary tick stream only after its roster assignment and build have been validated.
mod client;
pub mod framing;
mod identity;
pub mod scene;
pub mod worker;

pub use client::Client;
pub use identity::{RobotId, TeamId, robot_id, robot_namespace};
use serde::{Deserialize, Serialize};

pub const VERSION: u32 = 1;
pub const STEP_NS: i64 = 2_000_000;
pub const SPEEDS: [f64; 7] = [0.25, 0.5, 1., 2., 4., 8., 16.];
pub const ROOT: &str = "hulk_simulator";

/// Distributed roles must use only the router and scope issued for this match.
pub fn transport_override() -> Option<&'static str> {
    [
        "ROS_Z_NAMESPACE",
        "ROS_Z_ROUTER",
        "ZENOH_CONFIG",
        "ZENOH_CONFIG_OVERRIDE",
        "ZENOH_ROUTER",
        "ZENOH_LISTEN",
    ]
    .into_iter()
    .find(|name| std::env::var_os(name).is_some())
}

pub fn scope(id: RobotId, instance: &str) -> String {
    format!("{ROOT}/instances/{instance}/{id}")
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hello {
    pub version: u32,
    pub role: Role,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Role {
    Viewer {
        client: String,
    },
    /// Get assignments and compatibility information without reserving any player.
    Manifest,
    Worker {
        session: String,
        id: RobotId,
        host: String,
        replace: Option<String>,
        build: Box<Build>,
    },
}

/// Values reported by each executable, including workspace overrides.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Build {
    #[serde(default)]
    pub model_digests: std::collections::BTreeMap<String, String>,
    pub revision: String,
    pub dirty: bool,
    pub binary: String,
    pub models: String,
    pub parameters: String,
    pub contract: String,
    pub field: String,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum Phase {
    Waiting,
    Paused,
    Running,
    Failed,
    Stopped,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Player {
    pub id: RobotId,
    pub instance: Option<String>,
    pub scope: Option<String>,
    pub status: Option<worker::Status>,
    pub build: Option<Build>,
    pub host: String,
    pub last_tick: u64,
    pub state: String,
    pub workspace: bool,
    pub metrics: PlayerMetrics,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Replacement {
    pub id: RobotId,
    pub token: String,
    pub placement: scene::Placement,
    pub stage: String,
    pub ready: bool,
    pub candidate: Option<Build>,
}

/// Bind every slot to the exact instance seen before the build started.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DeploymentTarget {
    pub id: RobotId,
    pub instance: Option<String>,
    pub host: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DeploymentPlan {
    pub token: String,
    pub binary: String,
    pub models: String,
    pub targets: Vec<DeploymentTarget>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Deployment {
    pub plan: DeploymentPlan,
    pub tick: u64,
    /// Candidates admitted in PrimaryState::Initial at this tick, before
    /// the first stationary observation of the live match.
    pub ready: usize,
    pub pending: bool,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Distribution {
    pub count: u64,
    pub p50_ns: u64,
    pub p95_ns: u64,
    pub p99_ns: u64,
    pub p999_ns: u64,
    pub max_ns: u64,
    pub total_ns: u64,
}

/// One robot's framed TCP traffic per advancing tick. Excludes link, IP and TCP headers.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PayloadSizes {
    pub p50_bytes: u64,
    pub p95_bytes: u64,
    pub p99_bytes: u64,
    pub p999_bytes: u64,
    pub max_bytes: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PlayerMetrics {
    pub round_trip: Distribution,
    /// Blocking TCP send and receive time, excluding server-side serialization.
    /// Contains the remote worker's own compute time.
    #[serde(default)]
    pub socket: Distribution,
    pub publication: Distribution,
    /// Bounded worker wall time waiting for a lagging localization solver.
    #[serde(default)]
    pub estimate_wait: Distribution,
    pub sdk_wait: Distribution,
    pub command_age: Distribution,
    pub codec: Distribution,
    pub sent_bytes: u64,
    pub received_bytes: u64,
    #[serde(default)]
    pub observation_sizes: PayloadSizes,
    #[serde(default)]
    pub result_sizes: PayloadSizes,
    pub limiting_ticks: u64,
    pub last_sequence: u64,
    pub last_generation: u64,
    pub last_motor_tick: Option<u64>,
    pub process: Process,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Process {
    pub host: String,
    pub sample_wall_ns: u64,
    pub pid: u32,
    pub cpu_ns: u64,
    pub rss_bytes: u64,
    pub net_rx_bytes: u64,
    pub net_tx_bytes: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Metrics {
    /// From the start of the first advancing step since reset to the end of
    /// the latest one. Includes scheduler delays and any intervening pauses.
    #[serde(default)]
    pub elapsed_ns: u64,
    pub step: Distribution,
    pub physics: Distribution,
    pub camera: Distribution,
    pub barrier: Distribution,
    pub missed_budgets: u64,
    pub watchdogs: u64,
    pub startup_ns: u64,
    pub replacement_ns: Option<u64>,
    pub process: Process,
}

/// Every delivered snapshot is self-contained, including after a dropped display frame.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Snapshot {
    pub server_binary: String,
    pub settings: serde_json::Value,
    pub session: String,
    pub router: String,
    pub sequence: u64,
    pub tick: u64,
    pub sample_tick: u64,
    pub origin_ns: i64,
    pub revision: u64,
    pub phase: Phase,
    pub remaining_steps: Option<u64>,
    pub speed: f64,
    pub actual_speed: f32,
    pub limiting: Option<RobotId>,
    pub players: Vec<Player>,
    pub scene: Option<scene::Scene>,
    pub replacement: Option<Replacement>,
    #[serde(default)]
    pub deployment: Option<Deployment>,
    /// Absent on servers predating selective deployment.
    #[serde(default)]
    pub pinned_teams: Option<Vec<TeamId>>,
    pub error: Option<String>,
    pub metrics: Metrics,
    pub operator: Option<String>,
}

/// Button IDs match the simulated SDK (0 = F1, 1 = Stand, 2 = Walk).
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum Input {
    Press(u8),
    Release(u8),
    Cancel,
    Whistle,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Command {
    Acquire,
    Release,
    Pause,
    Resume,
    Advance(u64),
    SetSpeed(f64),
    Stop,
    Button(RobotId, Input),
    Whistle,
    Edit(scene::SceneEdit),
    Referee(scene::RefereeCall),
    Begin(scene::ObjectId),
    Update(scene::Pose),
    Commit(scene::Pose),
    Cancel,
    PrepareReplacement(RobotId),
    Reposition(bool),
    CommitReplacement,
    CancelReplacement,
    PrepareDeployment(DeploymentPlan),
    CancelDeployment(String),
    PinTeam(TeamId, bool),
    ResetMetrics,
}

impl Command {
    pub fn needs_revision(&self) -> bool {
        matches!(
            self,
            Self::Edit(_)
                | Self::Begin(_)
                | Self::PrepareReplacement(_)
                | Self::PrepareDeployment(_)
        )
    }
}

/// A viewer sends Poll to receive the latest published frame and renew its lease.
/// A retry keeps both the request ID and the original arguments unchanged.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Request {
    Poll,
    Apply {
        session: String,
        request: String,
        revision: Option<u64>,
        command: Command,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Outcome {
    pub request: String,
    pub tick: u64,
    pub revision: u64,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Reply {
    pub snapshot: Snapshot,
    pub outcome: Option<Outcome>,
}
