//! Simulator-owned diagnostics. No robotics node needs to know about capture or recording.
mod logs;
pub(crate) mod recording;

use color_eyre::{
    Result,
    eyre::{ensure, eyre},
};
use ros_z::{prelude::*, time::Clock};
use serde::{Deserialize, Serialize};
#[cfg(feature = "local")]
use std::path::Path;
use std::{
    cell::RefCell,
    fs::File,
    path::PathBuf,
    sync::{Arc, Mutex, atomic::Ordering},
};
use tracing_subscriber::prelude::*;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, ros_z::Message)]
#[serde(deny_unknown_fields)]
pub struct Parameters {
    #[serde(default = "default_mcap_enabled")]
    pub mcap_enabled: bool,
    pub topics: Vec<String>,
    pub queue_capacity: usize,
    /// Error=1, Warn=2, Info=3, Debug=4, Trace=5.
    pub capture_level: u8,
}
fn default_mcap_enabled() -> bool {
    true
}
#[derive(Clone, Default)]
pub struct Health(Arc<Mutex<Option<String>>>);
impl Health {
    pub fn error(&self, error: impl Into<String>) {
        self.0.lock().unwrap().get_or_insert_with(|| error.into());
    }
    pub fn get(&self) -> Option<String> {
        self.0.lock().unwrap().clone()
    }
}
thread_local! { static DISPATCH: RefCell<Option<tracing::dispatcher::DefaultGuard>> = const { RefCell::new(None) }; }
pub struct RobotRuntime(Option<tokio::runtime::Runtime>);
impl RobotRuntime {
    pub fn new(capture: logs::Capture) -> Result<Self> {
        let dispatcher = tracing::Dispatch::new(tracing_subscriber::registry().with(capture));
        Ok(Self(Some(
            tokio::runtime::Builder::new_multi_thread()
                // CPU-heavy nodes use block_in_place; keep sensor callbacks on one worker.
                .worker_threads(1)
                .thread_name("simulator-robot")
                .enable_all()
                .on_thread_start(move || {
                    crate::cpu_affinity::worker();
                    DISPATCH.with(|guard| {
                        *guard.borrow_mut() = Some(tracing::dispatcher::set_default(&dispatcher))
                    })
                })
                .on_thread_stop(|| {
                    DISPATCH.with(|guard| {
                        guard.borrow_mut().take();
                    })
                })
                .build()?,
        )))
    }
    pub fn handle(&self) -> tokio::runtime::Handle {
        self.0.as_ref().unwrap().handle().clone()
    }
}
impl Drop for RobotRuntime {
    fn drop(&mut self) {
        let Some(runtime) = self.0.take() else { return };
        // Aborting a Tokio task cannot cancel an in-progress native ONNX
        // load. Join the blocking pool before process exit can destroy its
        // registries. A failed startup can drop the last owner on Tokio itself.
        if tokio::runtime::Handle::try_current().is_ok() {
            finalize(move || {
                drop(runtime);
                None
            });
        } else {
            drop(runtime);
        }
    }
}
pub struct Startup {
    pub capture: logs::Capture,
    receiver: tokio::sync::mpsc::Receiver<logs::LogRecord>,
    file: File,
    pub directory: PathBuf,
}
impl Startup {
    pub fn new(directory: PathBuf, clock: Clock) -> Result<Self> {
        std::fs::create_dir_all(&directory)?;
        let file = File::options()
            .read(true)
            .write(true)
            .create_new(true)
            .open(directory.join("logs.jsonl"))?;
        let (capture, receiver) = logs::Capture::new(clock);
        Ok(Self {
            capture,
            receiver,
            file,
            directory,
        })
    }
}
pub struct Telemetry {
    capture: logs::Capture,
    logs: logs::Logs,
    recording: Option<recording::Recording>,
    pub health: Health,
    pub directory: PathBuf,
}
impl Telemetry {
    pub async fn start(
        startup: Startup,
        context: &Arc<Context>,
        namespace: &str,
        layers: &[PathBuf],
        runtime: Arc<RobotRuntime>,
    ) -> Result<Self> {
        let node = Arc::new(context.create_node("simulator_recording").build().await?);
        let parameters = node.bind_parameter_as::<Parameters>("simulator_recording")?;
        let configured = parameters.snapshot().typed().clone();
        let expected = configured.clone();
        parameters.add_validation_hook(move |candidate| {
            if *candidate == expected { Ok(()) } else { Err("Recording settings are fixed for this session; edit the location overlay before starting".into()) }
        })?;
        let parameters = configured;
        ensure!(
            (1..=5).contains(&parameters.capture_level),
            "capture_level must be 1 through 5"
        );
        ensure!(
            (1..=65536).contains(&parameters.queue_capacity),
            "queue_capacity must be 1 through 65536"
        );
        startup
            .capture
            .level
            .store(parameters.capture_level, Ordering::Relaxed);
        for (index, layer) in layers.iter().enumerate() {
            if !layer.is_dir() {
                continue;
            }
            let destination = startup.directory.join("parameters").join(index.to_string());
            std::fs::create_dir_all(&destination)?;
            for entry in std::fs::read_dir(layer)? {
                let entry = entry?;
                if entry.path().extension().is_some_and(|e| e == "json5") {
                    std::fs::copy(entry.path(), destination.join(entry.file_name()))?;
                }
            }
        }
        let health = Health::default();
        let recording = if parameters.mcap_enabled {
            Some(
                recording::Recording::start(
                    context,
                    node.clone(),
                    namespace,
                    &startup.directory,
                    &parameters,
                    health.clone(),
                    runtime,
                )
                .await?,
            )
        } else {
            None
        };
        let logs = logs::Logs::start(&node, startup.file, startup.receiver, health.clone()).await?;
        Ok(Self {
            capture: startup.capture,
            logs,
            recording,
            health,
            directory: startup.directory,
        })
    }
    pub fn mcap_enabled(&self) -> bool {
        self.recording.is_some()
    }
    pub(crate) async fn recording_checkpoint(&self) -> Result<recording::Checkpoint> {
        self.recording
            .as_ref()
            .ok_or_else(|| eyre!("MCAP recording is disabled"))?
            .checkpoint()
            .await
    }
    pub(crate) fn drops(&self) -> (u64, u64) {
        let logs = self.capture.dropped.load(Ordering::Relaxed);
        let samples = self
            .recording
            .as_ref()
            .map_or(0, |recording| recording.dropped.load(Ordering::Relaxed));
        (logs, samples)
    }

    pub fn status(&self) -> Option<String> {
        if let Some(error) = self.health.get() {
            return Some(error);
        }
        if self
            .recording
            .as_ref()
            .is_some_and(|recording| recording.is_finished())
        {
            return Some("MCAP recording stopped unexpectedly".into());
        }
        let (logs, samples) = self.drops();
        (logs + samples > 0)
            .then(|| format!("Dropped {logs} log entries and {samples} recording samples"))
    }
    pub async fn finish(self) -> Option<String> {
        self.capture.level.store(0, Ordering::Relaxed);
        let mcap_enabled = self.mcap_enabled();
        let dropped_samples = self
            .recording
            .as_ref()
            .map(|recording| recording.dropped.clone());
        if let Err(error) = self.logs.finish().await {
            self.health.error(format!("Log finalization: {error:#}"));
        }
        if let Some(recording) = self.recording
            && let Err(error) = recording.finish().await
        {
            self.health.error(format!("MCAP finalization: {error:#}"));
        }
        let summary = serde_json::json!({"error": self.health.get(), "mcap_enabled": mcap_enabled, "dropped_samples": dropped_samples.map_or(0, |dropped| dropped.load(Ordering::Relaxed)), "dropped_logs": self.capture.dropped.load(Ordering::Relaxed)});
        if let Err(error) = std::fs::write(
            self.directory.join("finished.json"),
            serde_json::to_vec_pretty(&summary).unwrap(),
        ) {
            self.health
                .error(format!("Saving final recording status: {error}"));
        }
        self.health.get()
    }
}

#[cfg(feature = "local")]
pub fn session(configuration: &crate::Configuration, clock: &Clock) -> Result<PathBuf> {
    let root = std::env::var_os("SIMULATOR_RECORDING_ROOT")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("logs/simulator"));
    std::fs::create_dir_all(&root)?;
    let directory = tempfile::Builder::new()
        .prefix(&format!("{}-", clock.now().as_nanos()))
        .tempdir_in(root)?
        .keep();
    let git = |arguments: &[&str]| {
        std::process::Command::new("git")
            .current_dir(crate::assets::simulator_root())
            .args(arguments)
            .output()
            .ok()
            .filter(|output| output.status.success())
    };
    let revision = git(&["rev-parse", "HEAD"])
        .map(|output| String::from_utf8_lossy(&output.stdout).trim().to_owned());
    let dirty = git(&["status", "--porcelain"])
        .map(|output| String::from_utf8_lossy(&output.stdout).into_owned());
    if let Some(changes) = git(&["diff", "HEAD", "--binary"]) {
        std::fs::write(directory.join("source.patch"), changes.stdout)?;
    }
    let mut models = std::collections::BTreeMap::new();
    for entry in std::fs::read_dir(&configuration.model_directory)? {
        let entry = entry?;
        if entry
            .path()
            .extension()
            .is_some_and(|extension| extension == "onnx")
        {
            models.insert(
                entry.file_name().to_string_lossy().into_owned(),
                sha256(&entry.path())?,
            );
        }
    }
    std::fs::write(
        directory.join("session.json"),
        serde_json::to_vec_pretty(&serde_json::json!({
            "revision": revision, "dirty": dirty, "model_sha256": models, "profile": configuration.profile, "location": configuration.location,
            "initial_robot_count": configuration.robot_count, "initial_opponent_count": configuration.opponent_count,
            "model_directory": configuration.model_directory, "simulation_start": clock.now().as_nanos(),
            "field": configuration.field_configuration, "referee": configuration.referee, "competition": configuration.competition,
            "mcap_enabled_override": configuration.mcap_enabled,
            "clock": "MCAP log_time is simulation time; publish_time preserves each publisher's clock; _recording/receipt preserves wall arrival times",
        }))?,
    )?;
    Ok(directory)
}

#[cfg(feature = "local")]
pub fn robot_directory(session: &Path, namespace: &str) -> PathBuf {
    session.join(namespace.trim_matches('/'))
}

static FINALIZERS: Mutex<Vec<std::thread::JoinHandle<Option<String>>>> = Mutex::new(Vec::new());
pub(crate) fn finalize(work: impl FnOnce() -> Option<String> + Send + 'static) {
    FINALIZERS.lock().unwrap().push(std::thread::spawn(work));
}
/// Wait for outstanding recording writers. Call off the UI thread after dropping the simulator.
pub fn finish_recordings() -> Vec<String> {
    let mut errors = Vec::new();
    loop {
        // A recorder can drop the last reference to the robot runtime while
        // finalizing. Never hold the list lock while joining either thread.
        let handles = std::mem::take(&mut *FINALIZERS.lock().unwrap());
        if handles.is_empty() {
            return errors;
        }
        errors.extend(
            handles
                .into_iter()
                .filter_map(|handle| match handle.join() {
                    Ok(error) => error,
                    Err(_) => Some("Recording finalizer panicked".into()),
                }),
        );
    }
}

#[cfg(test)]
mod tests;

#[cfg(feature = "local")]
fn sha256(path: &Path) -> Result<String> {
    use sha2::{Digest, Sha256};
    use std::io::Read;
    let mut file = File::open(path)?;
    let mut hash = Sha256::new();
    let mut buffer = [0_u8; 65536];
    loop {
        let count = file.read(&mut buffer)?;
        if count == 0 {
            break;
        }
        hash.update(&buffer[..count]);
    }
    Ok(format!("{:x}", hash.finalize()))
}
