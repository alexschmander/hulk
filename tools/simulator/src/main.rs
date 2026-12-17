//! The terminal frontend. All match operations live in simulator_manager.
use clap::{Args, Parser, Subcommand};
use eyre::{Result, ensure, eyre};
use serde_json::json;
use simulator_manager::{
    Destination, Manager, Report, Scenario, Selection, Workspaces, connect, default_workspace,
    scenario::{ESTIMATORS, Profile},
};
use simulator_protocol::{TeamId, robot_id};
use std::{
    collections::BTreeMap,
    io,
    path::{Path, PathBuf},
    sync::atomic::AtomicBool,
};

#[derive(Parser)]
#[command(
    name = "simulator",
    about = "Manage distributed matches through scripts/remote_workspace",
    after_help = "Use dedicated remote workspaces. Source synchronization uses rsync --delete."
)]
struct Cli {
    #[command(subcommand)]
    action: Action,
    /// Print machine-readable results on stdout.
    #[arg(long, global = true)]
    json: bool,
    /// Server workspace overriding REMOTE_WORKSPACE and .REMOTE_WORKSPACE.
    #[arg(long, global = true, value_name = "USER@HOST:PATH")]
    remote: Option<String>,
    /// Only manage this match session.
    #[arg(long, global = true)]
    session: Option<String>,
}

#[derive(Subcommand)]
enum Action {
    /// Resolve and validate a scenario locally.
    Plan {
        #[command(flatten)]
        plan: Options,
        /// Create a new local TOML file.
        #[arg(long)]
        save: Option<PathBuf>,
    },
    /// Deploy and start a paused match.
    Start(Launch),
    /// Replace the managed match with a fresh one.
    Restart(Launch),
    /// Inspect the current match without syncing files.
    Status,
    /// Stop the managed server and finalize recordings.
    Stop,
    /// Replace all unpinned robots, one team or selected players in a running session.
    Deploy {
        #[command(flatten)]
        build: Build,
        /// Live match address instead of the managed session.
        #[arg(long)]
        server: Option<String>,
        #[arg(long,value_parser=parse_team,conflicts_with="player")]
        team: Option<TeamId>,
        /// Select a player such as hulks/3, repeatable.
        #[arg(long, value_parser=parse_player)]
        player: Vec<simulator_protocol::RobotId>,
        /// Move the selection to this compute group.
        #[arg(long, conflicts_with = "local")]
        host: Option<String>,
        /// Build and run the selection in this checkout.
        #[arg(long)]
        local: bool,
    },
    /// Keep a team on its current build for this match.
    Pin(Pin),
    /// Allow deployments to a previously pinned team.
    Unpin(Pin),
}

fn parse_team(value: &str) -> Result<TeamId, String> {
    TeamId::ALL
        .into_iter()
        .find(|t| t.name() == value)
        .ok_or_else(|| "Expected hulks or opponents".into())
}
fn parse_player(value: &str) -> Result<simulator_protocol::RobotId, String> {
    robot_id(value).ok_or_else(|| "Expected a player such as hulks/3".into())
}

#[derive(Args)]
struct Pin {
    #[arg(value_parser=parse_team)]
    team: TeamId,
    #[arg(long)]
    server: Option<String>,
}

#[derive(Args)]
struct Launch {
    #[command(flatten)]
    plan: Options,
    #[command(flatten)]
    build: Build,
}
#[derive(Args, Default)]
struct Build {
    /// Additional compute workspace, repeatable.
    #[arg(long, value_name = "GROUP=USER@HOST:PATH")]
    worker: Vec<String>,
    /// Existing role package directory on the build host.
    #[arg(long)]
    package: Option<PathBuf>,
}

#[derive(Args)]
struct Options {
    /// Preset name, local TOML path or - for JSON on stdin.
    #[arg(long)]
    scenario: Option<String>,
    #[arg(long,value_parser=clap::value_parser!(u8).range(1..=5))]
    hulks: Option<u8>,
    #[arg(long,value_parser=clap::value_parser!(u8).range(0..=5))]
    opponents: Option<u8>,
    #[arg(long, conflicts_with = "estimators")]
    profile: Option<String>,
    /// Comma-separated filtering,body_state,localization or none.
    #[arg(long)]
    estimators: Option<String>,
    #[arg(long)]
    location: Option<String>,
    #[arg(long)]
    referee: Option<String>,
    #[arg(long)]
    competition: Option<String>,
    #[arg(long)]
    speed: Option<f64>,
    #[arg(long)]
    ball: Option<String>,
    #[arg(long, conflicts_with = "no_record")]
    record: bool,
    #[arg(long)]
    no_record: bool,
    /// Total MuJoCo threads.
    #[arg(long)]
    threads: Option<usize>,
    /// Server IPv4:port or auto:port.
    #[arg(long)]
    listen: Option<String>,
    #[arg(long)]
    router_port: Option<u16>,
    #[arg(long)]
    relay_port: Option<u16>,
    /// Allow a different build for manual replacement of e.g. hulks/3, or none.
    #[arg(long)]
    workspace_player: Option<String>,
    #[arg(long, value_name = "PLAYER=HOST")]
    place: Vec<String>,
    #[arg(long, value_name = "PLAYER=X,Y,YAW_DEG")]
    pose: Vec<String>,
    #[arg(long, value_name = "X,Y", allow_hyphen_values = true)]
    ball_at: Option<String>,
}

fn pair(value: &str) -> Result<(&str, &str)> {
    value
        .split_once('=')
        .ok_or_else(|| eyre!("Expected NAME=VALUE in {value}"))
}

fn coordinates<const N: usize>(value: &str) -> Result<[f64; N]> {
    value
        .split(',')
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>()?
        .try_into()
        .map_err(|_| eyre!("Expected {N} coordinates"))
}

impl Options {
    fn resolve(self, root: &Path, base: Option<Scenario>) -> Result<Scenario> {
        let mut plan = match self.scenario.as_deref() {
            Some("-") => serde_json::from_reader(io::stdin().lock())?,
            Some(name) => Scenario::load(root, name)?,
            None => match base {
                Some(scenario) => scenario,
                None => Scenario::load(root, "colocated")?,
            },
        };
        plan.normalize()?;
        let settings = &mut plan.settings;
        if let Some(value) = self.location {
            settings.location = value;
        }
        if let Some(value) = self.ball {
            settings.ball = value;
        }
        if let Some(value) = self.competition {
            settings.competition = value;
        }
        if let Some(value) = self.referee {
            settings.referee = value;
        }
        if let Some(value) = self.speed {
            settings.speed = value;
        }
        if self.record || self.no_record {
            settings.record_mcap = self.record;
        }
        if let Some(value) = self.profile {
            settings.profile = Profile::Preset(value);
        }
        if let Some(value) = self.estimators {
            let enabled: Vec<_> = if value == "none" {
                Vec::new()
            } else {
                value.split(',').collect()
            };
            ensure!(
                enabled.iter().all(|n| ESTIMATORS.contains(n)),
                "Invalid estimator name"
            );
            settings.profile = Profile::Custom {
                custom: ESTIMATORS.map(|k| (k.into(), enabled.contains(&k))).into(),
            };
        }
        if let Some(value) = self.threads {
            plan.server.threads = value;
        }
        if let Some(value) = self.listen {
            plan.server.listen = value;
        }
        if let Some(value) = self.router_port {
            plan.server.router_port = value;
        }
        if let Some(value) = self.relay_port {
            plan.server.relay_port = value;
        }

        let mut players = plan.players();
        let primary = plan.placement.keys().next().unwrap();
        for (team, count) in [("hulks", self.hulks), ("opponents", self.opponents)] {
            if let Some(count) = count {
                players.retain(|name, _| {
                    !name.starts_with(team) || robot_id(name).is_some_and(|id| id.number <= count)
                });
                for number in 1..=count {
                    players
                        .entry(format!("{team}/{number}"))
                        .or_insert_with(|| primary.clone());
                }
            }
        }
        for item in self.place {
            let (id, group) = pair(&item)?;
            *players
                .get_mut(id)
                .ok_or_else(|| eyre!("Unknown player {id}"))? = group.to_string();
        }
        plan.set_players(&players);
        if let Some(player) = self.workspace_player {
            plan.build = BTreeMap::from([("default".into(), "reference".into())]);
            if player != "none" {
                plan.build.insert(player, "workspace".into());
            }
        }
        if let Some(ball) = self.ball_at {
            plan.scene.ball = Some(coordinates(&ball)?);
        }
        for item in self.pose {
            let (id, coords) = pair(&item)?;
            plan.scene
                .robots
                .insert(id.to_string(), coordinates(coords)?);
        }
        plan.normalize()?;
        Ok(plan)
    }
}

fn display(report: &Report, status: bool) {
    if report.phase == "Stopped" {
        println!("Stopped");
        return;
    }
    let active = report
        .players
        .values()
        .filter(|s| s.as_str() == "Active")
        .count();
    println!(
        "{} at tick {} ({active}/{} active) session {}",
        report.phase,
        report.tick.unwrap_or_default(),
        report.players.len(),
        report.session.as_deref().unwrap_or_default()
    );
    if let Some(path) = &report.directory {
        println!("Remote output {}", path.display());
    }
    if status {
        for (slot, p) in &report.roster {
            let digest = p
                .build
                .as_ref()
                .and_then(|b| b.binary.get(..10))
                .unwrap_or_default();
            let state = p
                .primary
                .as_ref()
                .or_else(|| report.players.get(slot))
                .map_or("", String::as_str);
            let pinned = robot_id(slot).is_some_and(|id| {
                report
                    .pinned_teams
                    .as_ref()
                    .is_some_and(|t| t.contains(&id.team))
            });
            let mark = if pinned { " (pinned)" } else { "" };
            println!("{slot}  {}  {state}  {digest}{mark}", p.host);
        }
    }
    if let Some(error) = &report.error {
        eprintln!("{error}");
    }
    if let Some(server) = &report.server {
        println!("./twix --connect-simulator {server}");
    }
}

fn run() -> Result<()> {
    let cli = Cli::parse();
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let mut workspaces = Workspaces {
        remote: cli.remote.or_else(|| default_workspace(&root)),
        ..Default::default()
    };
    if let Action::Start(Launch { build, .. })
    | Action::Restart(Launch { build, .. })
    | Action::Deploy { build, .. } = &cli.action
    {
        workspaces.package = build.package.clone();
        for entry in &build.worker {
            let (name, path) = pair(entry)?;
            ensure!(
                workspaces
                    .workers
                    .insert(name.into(), path.into())
                    .is_none(),
                "Duplicate assignment {name}"
            );
        }
    }
    let manager = Manager::new(root.clone(), workspaces, |line| eprintln!("{line}"));
    let status = matches!(cli.action, Action::Status);
    let pin = matches!(cli.action, Action::Pin(_));
    let report = match cli.action {
        Action::Plan { plan, save } => {
            let scenario = plan.resolve(&root, None)?;
            if let Some(path) = save {
                scenario.save(&path)?;
            }
            if cli.json {
                println!("{}", serde_json::to_string(&scenario)?);
            } else {
                print!("{}", toml::to_string_pretty(&scenario)?);
            }
            return Ok(());
        }
        Action::Start(launch) => manager.start(&launch.plan.resolve(&root, None)?)?,
        Action::Restart(launch) => {
            let (session, base) = manager.previous(cli.session.as_deref())?;
            manager.restart(&launch.plan.resolve(&root, Some(base))?, &session)?
        }
        Action::Status => manager.status(cli.session.as_deref())?,
        Action::Stop => manager.stop(cli.session.as_deref())?,
        Action::Pin(args) | Action::Unpin(args) => {
            let (server, session) = manager.address(args.server, cli.session)?;
            let (session, teams) = manager.pin(&server, session.as_deref(), args.team, pin)?;
            let message = format!(
                "{} {}",
                args.team.name(),
                if pin { "pinned" } else { "unpinned" }
            );
            if cli.json {
                println!(
                    "{}",
                    json!({"message":message,"session":session,"pinned_teams":teams})
                );
            } else {
                println!("{message}");
            }
            return Ok(());
        }
        Action::Deploy {
            server,
            team,
            player,
            host,
            local,
            ..
        } => {
            let (address, session) = manager.address(server, cli.session)?;
            let (client, frame) = connect(&address, session.as_deref())?;
            let scope = if !player.is_empty() {
                Selection::Players(player)
            } else {
                team.map_or(Selection::All, Selection::Team)
            };
            let destination = if local {
                Destination::Laptop
            } else {
                host.map_or(Destination::Current, Destination::Group)
            };
            let result = manager.deploy(
                &address,
                &client,
                &frame,
                &scope,
                &destination,
                &AtomicBool::new(false),
            )?;
            if cli.json {
                println!("{}", serde_json::to_string(&result)?);
            } else {
                println!("{}", result.message);
            }
            return Ok(());
        }
    };
    if cli.json {
        println!("{}", serde_json::to_string(&report)?);
    } else {
        display(&report, status);
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{error:#}");
        std::process::exit(1);
    }
}
