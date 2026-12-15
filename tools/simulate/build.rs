//! Record the checkout that produced a worker. The server independently checks
//! the executable and model digests, including for dirty development builds.
use std::{path::Path, process::Command};

fn git(args: &[&str]) -> Option<String> {
    let output = Command::new("git")
        .arg("--no-optional-locks")
        .args(args)
        .output()
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

fn main() {
    if std::env::var_os("CARGO_FEATURE_DISTRIBUTED").is_some() {
        // A behavior change often touches only a path dependency. Cargo
        // otherwise reuses the simulator's previous revision and dirty flag
        // when relinking a newly edited robot stack.
        for path in [
            "src",
            "build.rs",
            "parameters",
            "assets",
            "Cargo.toml",
            "../../Cargo.toml",
            "../../Cargo.lock",
            "../../crates",
            "../../etc/parameters",
            "../../etc/neural_networks",
        ] {
            if Path::new(path).exists() {
                println!("cargo:rerun-if-changed={path}");
            }
        }
        let branch = git(&["symbolic-ref", "-q", "HEAD"]);
        for name in ["HEAD", "index", "packed-refs"]
            .into_iter()
            .chain(branch.as_deref())
        {
            if let Some(path) = git(&["rev-parse", "--git-path", name])
                && Path::new(&path).exists()
            {
                println!("cargo:rerun-if-changed={path}");
            }
        }
        let revision = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "unknown".into());
        let dirty = git(&["ls-files", "--error-unmatch", "Cargo.toml"]).is_none()
            || git(&["status", "--porcelain"]).is_none_or(|status| !status.is_empty());
        println!("cargo:rustc-env=SIMULATOR_REVISION={revision}");
        println!("cargo:rustc-env=SIMULATOR_DIRTY={dirty}");
    }
}
