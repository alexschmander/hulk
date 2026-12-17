use crate::{
    BASE, Manager, Scenario, live,
    scenario::{Pins, label},
    token,
};
use eyre::{Result, bail, ensure, eyre};
use serde::Serialize;
use serde_json::{Value, json};
use simulator_protocol::{
    Client, Command, Deployment, DeploymentPlan, DeploymentTarget, Phase, RobotId, Snapshot,
    TeamId, VERSION,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    sync::atomic::{AtomicBool, Ordering},
    thread,
};

const LOCAL: &str = "laptop";

#[derive(Clone, Debug, Default)]
pub enum Selection {
    #[default]
    All,
    Team(TeamId),
    Players(Vec<RobotId>),
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum Destination {
    #[default]
    Current,
    Laptop,
    Group(String),
}

impl Destination {
    pub fn host<'a>(&'a self, current: &'a str) -> &'a str {
        match self {
            Self::Current => current,
            Self::Laptop => LOCAL,
            Self::Group(name) => name.trim(),
        }
    }
    pub fn remote_groups(&self, frame: &Snapshot) -> BTreeSet<String> {
        let mut names: BTreeSet<_> = frame.players.iter().map(|p| p.host.clone()).collect();
        if let Self::Group(group) = self {
            names.insert(group.trim().to_owned());
        }
        names.remove(LOCAL);
        names
    }
}

#[derive(Serialize)]
pub struct DeploymentResult {
    pub message: String,
    pub session: String,
    pub deployment: Option<Deployment>,
}

struct Staged {
    plan: DeploymentPlan,
    routes: BTreeMap<String, Option<String>>,
}

impl Manager {
    pub fn address(
        &self,
        address: Option<String>,
        session: Option<String>,
    ) -> Result<(String, Option<String>)> {
        if let Some(address) = address {
            return Ok((address, session));
        }
        let report = self.status(session.as_deref())?;
        let server = report.server.ok_or_else(|| {
            eyre!("No running managed match. Run ./simulator start first, or specify --server ADDRESS for a manually started match")
        })?;
        Ok((server, report.session))
    }

    pub fn pin(
        &self,
        address: &str,
        session: Option<&str>,
        team: TeamId,
        pin: bool,
    ) -> Result<(String, Vec<TeamId>)> {
        let (client, first) = live::connect(address, session)?;
        ensure!(
            first.pinned_teams.is_some(),
            "Update the server to support team pins"
        );
        let frame = live::acquire(&client, &first)?;
        live::apply(&client, &frame, Command::PinTeam(team, pin))?;
        let pinned = live::wait(&client, Some(&frame.session), 5, "team pin", |f| {
            Ok(f.pinned_teams
                .as_ref()
                .is_some_and(|teams| teams.contains(&team) == pin))
        })?;
        live::apply(&client, &pinned, Command::Release)?;
        Ok((pinned.session.clone(), pinned.pinned_teams.clone().unwrap()))
    }

    fn targets(
        &self,
        frame: &Snapshot,
        scope: &Selection,
        destination: &Destination,
    ) -> Result<Vec<DeploymentTarget>> {
        let pinned = frame
            .pinned_teams
            .as_ref()
            .ok_or_else(|| eyre!("Update the server to support deployment"))?;
        ensure!(
            !matches!(destination,Destination::Group(name) if name.trim()==LOCAL),
            "Use --local to move players to this laptop"
        );
        let mut targets = Vec::new();
        for player in &frame.players {
            let id = player.id;
            let selected = match scope {
                Selection::All => !pinned.contains(&id.team),
                Selection::Team(team) => *team == id.team,
                Selection::Players(ids) => ids.contains(&id),
            };
            if !selected {
                continue;
            }
            ensure!(!pinned.contains(&id.team), "Unpin the team of {id} first");
            let host = destination.host(&player.host);
            ensure!(label(host), "Invalid host name");
            if host == LOCAL && *destination == Destination::Current {
                // Never move another operator's laptop player to this machine
                // just because they used the same placement label.
                let owned = player.instance.as_ref().is_some_and(|instance| {
                    let path = format!("players/{}/{id}/{instance}", frame.session);
                    fs::read_dir(self.root.join(BASE))
                        .into_iter()
                        .flatten()
                        .flatten()
                        .any(|entry| entry.path().join(&path).is_dir())
                });
                ensure!(owned, "Cannot locate {id} here. Choose --local or --host");
            }
            targets.push(DeploymentTarget {
                id,
                instance: player.instance.clone(),
                host: host.to_owned(),
            });
        }
        if let Selection::Players(ids) = scope {
            ensure!(ids.len() == targets.len(), "Unknown or duplicate player");
        }
        ensure!(!targets.is_empty(), "No unpinned players selected");
        Ok(targets)
    }

    fn prepare(
        &self,
        frame: &Snapshot,
        scope: &Selection,
        destination: &Destination,
    ) -> Result<Staged> {
        let targets = self.targets(frame, scope, destination)?;
        let run = token();
        let scenario = Scenario {
            version: VERSION,
            settings: serde_json::from_value(frame.settings.clone())?,
            placement: BTreeMap::from([(
                "roster".to_owned(),
                frame.players.iter().map(|p| p.id.to_string()).collect(),
            )]),
            build: Default::default(),
            server: Default::default(),
            scene: Default::default(),
            reference: None,
        };
        scenario.validate()?;
        let remote = targets.iter().any(|t| t.host != LOCAL);
        let mut routes = BTreeMap::new();
        if remote {
            self.validate_groups(
                destination
                    .remote_groups(frame)
                    .iter()
                    .map(String::as_str)
                    .collect(),
            )?;
        }
        for target in &targets {
            let path = if target.host == LOCAL {
                None
            } else {
                Some(
                    self.workspaces
                        .workers
                        .get(&target.host)
                        .map(String::as_str)
                        .unwrap_or(self.remote()?)
                        .to_owned(),
                )
            };
            routes.insert(target.host.clone(), path);
        }
        let noun = if targets.len() == 1 {
            "player"
        } else {
            "players"
        };
        self.log(format!("Preparing code for {} {noun}", targets.len()));
        let pins = if !remote {
            self.stage(&run, &scenario, false)?
        } else {
            let primary = self.remote()?;
            let transfer = routes
                .iter()
                .filter(|(_, path)| path.as_deref() != Some(primary))
                .collect::<Vec<_>>();
            let request = json!({
                "run": run,
                "package": self.workspaces.package,
                "scenario": scenario,
                "archive": !transfer.is_empty(),
            });
            if transfer.is_empty() {
                self.request(primary, "stage", request, None)?
            } else {
                let archive = self.archive(&run);
                let result = (|| -> Result<Pins> {
                    let pins = self.request(primary, "stage", request, Some(&archive))?;
                    for (group, workspace) in transfer {
                        self.log(format!("Staging robot package on {group}"));
                        match workspace {
                            Some(path) => self.transfer(path, "unpack", &[&run], &archive)?,
                            None => {
                                crate::host::unpack_local(archive.0.parent().unwrap(), &archive.0)?
                            }
                        }
                    }
                    Ok(pins)
                })();
                if let Err(e) =
                    self.request::<Value>(primary, "discard-archive", json!({"run":run}), None)
                {
                    self.log(format!("Archive cleanup failed. {e}"));
                }
                result?
            }
        };
        Ok(Staged {
            plan: DeploymentPlan {
                token: run,
                targets,
                binary: pins.binary,
                models: pins.models,
            },
            routes,
        })
    }

    fn start_candidates(&self, address: &str, stage: &Staged) -> Result<()> {
        thread::scope(|scope| {
            let mut jobs = Vec::new();
            for (group, workspace) in &stage.routes {
                let run = &stage.plan.token;
                let players = stage
                    .plan
                    .targets
                    .iter()
                    .filter(|t| &t.host == group)
                    .map(|t| t.id.to_string())
                    .collect::<Vec<_>>();
                jobs.push(scope.spawn(move || -> Result<()> {
                    self.log(format!("Starting {} on {group}", players.join(", ")));
                    if let Some(remote) = workspace {
                        self.request::<Value>(
                            remote,
                            "candidates",
                            json!({"run":run,"server":address,"host":group,"players":players}),
                            None,
                        )?;
                    } else {
                        self.candidates(run, address, group, &players)?;
                    }
                    Ok(())
                }));
            }
            for job in jobs {
                job.join()
                    .map_err(|_| eyre!("Worker launch thread stopped"))??;
            }
            Ok(())
        })
    }

    /// The CLI borrows control only for the handover. Twix keeps its own
    /// existing lease and connection throughout the operation.
    pub fn deploy(
        &self,
        address: &str,
        client: &Client,
        frame: &Snapshot,
        scope: &Selection,
        destination: &Destination,
        cancel: &AtomicBool,
    ) -> Result<DeploymentResult> {
        ensure!(
            matches!(frame.phase, Phase::Running | Phase::Paused),
            "Match must be running or paused"
        );
        let borrowed = client.has_lease();
        ensure!(
            borrowed || frame.operator.is_none(),
            "Another viewer has control. Deploy there or release control first"
        );
        let stage = self.prepare(frame, scope, destination)?;
        let session = frame.session.clone();
        if cancel.load(Ordering::Relaxed) {
            return Ok(DeploymentResult {
                session,
                message: "Deployment cancelled before handover. No players changed.".into(),
                deployment: None,
            });
        }
        if !borrowed {
            live::acquire(client, frame)?;
        }
        let result = self.handover(address, client, frame, &stage, cancel);
        if !borrowed {
            let _ = live::apply(client, frame, Command::Release);
        }
        result
    }

    fn handover(
        &self,
        address: &str,
        client: &Client,
        frame: &Snapshot,
        stage: &Staged,
        cancel: &AtomicBool,
    ) -> Result<DeploymentResult> {
        let token = &stage.plan.token;
        live::apply(
            client,
            frame,
            Command::PrepareDeployment(stage.plan.clone()),
        )?;
        let mut cancelled = false;
        let mut ready = None;
        let result = thread::scope(|scope| {
            let mut startup = None;
            let mut started = false;
            let current = live::wait(client, Some(&frame.session), 100, "robot handover", |f| {
                ensure!(client.has_lease(), "Lost control during deployment");
                let Some(status) = f.deployment.as_ref().filter(|d| &d.plan.token == token) else {
                    return Ok(false);
                };
                if !status.pending {
                    return Ok(true);
                }
                if cancel.load(Ordering::Relaxed) && !cancelled {
                    client
                        .send_at(f, Command::CancelDeployment(token.clone()))
                        .map_err(|e| eyre!(e))?;
                    cancelled = true;
                }
                if !cancelled && !started {
                    started = true;
                    startup = Some(scope.spawn(|| self.start_candidates(address, stage)));
                }
                if ready != Some(status.ready) {
                    self.log(format!(
                        "{} of {} robots in Initial",
                        status.ready,
                        status.plan.targets.len()
                    ));
                    ready = Some(status.ready);
                }
                if !cancelled && startup.as_ref().is_some_and(|job| job.is_finished()) {
                    let job = startup.take().unwrap();
                    job.join()
                        .map_err(|_| eyre!("Candidate launch stopped"))??;
                }
                Ok(false)
            })?;
            let report = current.deployment.as_ref().unwrap();
            let message = if let Some(error) = &report.error {
                if !cancelled {
                    bail!("{error}");
                }
                error.clone()
            } else {
                let noun = if report.ready == 1 { "robot" } else { "robots" };
                format!("Deployed {} {noun} at tick {}", report.ready, report.tick)
            };
            Ok(DeploymentResult {
                message,
                session: frame.session.clone(),
                deployment: Some(report.clone()),
            })
        });
        if result.is_err()
            && !cancelled
            && client.snapshot().is_some_and(|f| {
                f.deployment
                    .as_ref()
                    .is_some_and(|d| &d.plan.token == token && d.pending)
            })
        {
            let _ = live::apply(client, frame, Command::CancelDeployment(token.clone()));
        }
        result
    }
}

pub fn connect(address: &str, session: Option<&str>) -> Result<(Client, std::sync::Arc<Snapshot>)> {
    live::connect(address, session)
}
