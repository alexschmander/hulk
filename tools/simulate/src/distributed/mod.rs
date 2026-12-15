//! Trusted-LAN registration, transport and lifecycle for an independently owned match.
/// Wall time for one outstanding distributed grant. The server measures this
/// from dispatch to the entire roster, including transport and worker waits.
pub(crate) const STEP_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(2);

#[cfg(feature = "physics")]
pub(crate) mod barrier;
mod compatibility;
#[cfg(feature = "physics")]
mod connections;
#[cfg(feature = "physics")]
mod index;
mod launch;
mod manifest;
mod metrics;
#[cfg(feature = "physics")]
mod operator;
#[cfg(feature = "physics")]
pub(crate) mod peer;
#[cfg(feature = "robot")]
pub mod robot;
mod wire;

#[cfg(feature = "physics")]
pub mod server;
