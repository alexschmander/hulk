//! Runtime asset paths. Installed roles need only their own subtree.
use std::path::PathBuf;

pub(crate) fn simulator_root() -> PathBuf {
    std::env::var_os("HULK_SIMULATOR_ROOT")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")))
}

#[cfg(feature = "distributed")]
pub(crate) fn data_root() -> PathBuf {
    std::env::var_os("HULK_DATA_ROOT")
        .map(PathBuf::from)
        .unwrap_or_else(|| simulator_root().join("../../etc"))
}
