//! Trusted-LAN registration, transport and lifecycle for an independently owned match.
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
