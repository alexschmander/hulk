//! Match management shared by the simulator command line and remote Twix.
mod deploy;
mod host;
mod live;
pub mod scenario;
mod workspace;
pub use deploy::{DeploymentResult, Destination, Selection, connect};
use eyre::{Result, ensure, eyre};
pub use host::serve;
pub use scenario::Scenario;
use serde::{Deserialize, Serialize};
use simulator_protocol::{Build, Deployment, Snapshot, TeamId};
use std::{
    collections::BTreeMap,
    env, fs,
    io::{self, IsTerminal},
    path::{Path, PathBuf},
    sync::Arc,
};
use uuid::Uuid;

const BASE: &str = "target/managed-simulator";

#[derive(Clone, Debug, Default)]
pub struct Workspaces {
    pub remote: Option<String>,
    pub workers: BTreeMap<String, String>,
    pub package: Option<PathBuf>,
}

pub fn default_workspace(root: &Path) -> Option<String> {
    std::env::var("REMOTE_WORKSPACE")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .or_else(|| workspace_file(root))
}

fn workspace_file(root: &Path) -> Option<String> {
    fs::read_to_string(root.join(".REMOTE_WORKSPACE"))
        .ok()
        .map(|value| value.trim().to_owned())
}

#[derive(Clone)]
pub struct Manager {
    root: PathBuf,
    workspaces: Workspaces,
    progress: Arc<dyn Fn(String) + Send + Sync>,
    cargo_color: &'static str,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PlayerInfo {
    pub host: String,
    pub instance: Option<String>,
    pub build: Option<Build>,
    pub primary: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Report {
    pub phase: String,
    pub server: Option<String>,
    pub session: Option<String>,
    pub router: Option<String>,
    pub relay: Option<String>,
    pub directory: Option<PathBuf>,
    pub tick: Option<u64>,
    pub scenario: Option<Scenario>,
    pub error: Option<String>,
    pub players: BTreeMap<String, String>,
    pub roster: BTreeMap<String, PlayerInfo>,
    pub pinned_teams: Option<Vec<TeamId>>,
    pub deployment: Option<Deployment>,
}

impl Report {
    fn snapshot(&mut self, frame: &Snapshot) {
        self.phase = format!("{:?}", frame.phase);
        self.tick = Some(frame.tick);
        self.error = frame.error.clone();
        self.pinned_teams = frame.pinned_teams.clone();
        self.deployment = frame.deployment.clone();
        for p in &frame.players {
            self.players.insert(p.id.to_string(), p.state.clone());
            self.roster.insert(
                p.id.to_string(),
                PlayerInfo {
                    host: p.host.clone(),
                    instance: p.instance.clone(),
                    build: p.build.clone(),
                    primary: p.status.as_ref().map(|s| s.primary.clone()),
                },
            );
        }
    }
}

fn token() -> String {
    Uuid::new_v4().simple().to_string()
}

impl Manager {
    pub fn new(
        root: PathBuf,
        workspaces: Workspaces,
        progress: impl Fn(String) + Send + Sync + 'static,
    ) -> Self {
        Self {
            root,
            workspaces,
            progress: Arc::new(progress),
            cargo_color: "never",
        }
    }

    /// Resolve Cargo's color mode at the terminal before piping build output
    /// through the workspace transport. GUI callbacks receive plain text.
    pub fn with_stderr(root: PathBuf, workspaces: Workspaces) -> Self {
        let mut manager = Self::new(root, workspaces, |line| eprintln!("{line}"));
        manager.cargo_color = match env::var("CARGO_TERM_COLOR").as_deref() {
            Ok("always") => "always",
            Ok("never") => "never",
            _ if io::stderr().is_terminal()
                && env::var("TERM").as_deref() != Ok("dumb")
                && env::var_os("NO_COLOR").is_none_or(|value| value.is_empty()) =>
            {
                "always"
            }
            _ => "never",
        };
        manager
    }

    fn log(&self, msg: impl Into<String>) {
        (self.progress)(msg.into());
    }

    pub fn status(&self, session: Option<&str>) -> Result<Report> {
        self.control("status", session)
    }
    pub fn stop(&self, session: Option<&str>) -> Result<Report> {
        self.control("stop", session)
    }
    pub fn previous(&self, session: Option<&str>) -> Result<(String, Scenario)> {
        let report = self.control("previous", session)?;
        report
            .session
            .zip(report.scenario)
            .ok_or_else(|| eyre!("No previous managed match. Run ./simulator start first"))
    }
    pub fn start(&self, scenario: &Scenario) -> Result<Report> {
        self.launch(scenario, None)
    }
    pub fn restart(&self, scenario: &Scenario, session: &str) -> Result<Report> {
        ensure!(
            !session.is_empty(),
            "A restart requires the previous session"
        );
        self.launch(scenario, Some(session))
    }
}
