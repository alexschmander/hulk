//! Twix owns the live connection. The CLI stages the package and starts the
//! processes only after the server acknowledges our pause and reservation.
use super::{Action, Event, Invocation, Manager};
use crate::remote::Session;
use eframe::egui::{self, Context, RichText, Ui};
use simulator_protocol::{
    Client, Command, DeploymentPlan, Phase, RobotId, Snapshot, TeamId, robot_id,
};
use simulator_ui::referee::team_color;
use std::{
    collections::BTreeSet,
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStdin},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::Sender,
    },
    time::{Duration, Instant},
};

fn request_id() -> egui::Id {
    egui::Id::unique("deploy_robot_code")
}

pub fn request_deploy(context: &Context) {
    context.data_mut(|d| d.insert_temp(request_id(), true));
    context.request_repaint();
}

#[derive(Default, PartialEq, Eq)]
enum Scope {
    #[default]
    All,
    Team(TeamId),
    Selection,
}

#[derive(Default, PartialEq, Eq)]
enum Destination {
    #[default]
    Current,
    Laptop,
    Group(String),
}

#[derive(Default)]
pub(super) struct Deploy {
    pub active: bool,
    scope: Scope,
    selection: BTreeSet<RobotId>,
    destination: Destination,
    package: String,
    cancelled: Arc<AtomicBool>,
}

impl Deploy {
    fn targets(&self, frame: &Snapshot) -> Vec<RobotId> {
        frame
            .players
            .iter()
            .map(|p| p.id)
            .filter(|id| {
                !frame
                    .pinned_teams
                    .as_ref()
                    .is_some_and(|teams| teams.contains(&id.team))
                    && match self.scope {
                        Scope::All => true,
                        Scope::Team(team) => team == id.team,
                        Scope::Selection => self.selection.contains(id),
                    }
            })
            .collect()
    }

    fn destination(&self, current: &str) -> String {
        match &self.destination {
            Destination::Current => current.to_owned(),
            Destination::Laptop => "laptop".into(),
            Destination::Group(group) => group.clone(),
        }
    }

    fn remote_groups(&self, frame: &Snapshot) -> BTreeSet<String> {
        let mut names: BTreeSet<_> = frame.players.iter().map(|p| p.host.clone()).collect();
        if let Destination::Group(group) = &self.destination {
            names.insert(group.clone());
        }
        names.remove("laptop");
        names
    }

    fn uses_remote(&self, frame: &Snapshot) -> bool {
        let targets = self.targets(frame);
        frame
            .players
            .iter()
            .any(|p| targets.contains(&p.id) && self.destination(&p.host) != "laptop")
    }

    pub(super) fn cancel_button(&self, ui: &mut Ui) {
        let pending = self.cancelled.load(Ordering::Relaxed);
        let label = if pending {
            "Cancelling…"
        } else {
            "Cancel deployment"
        };
        if ui
            .add_enabled(!pending, egui::Button::new(label))
            .on_hover_text(
                "An ongoing build may finish. The server can cancel until the robots switch.",
            )
            .clicked()
        {
            self.cancelled.store(true, Ordering::Relaxed);
        }
    }

    fn roster(&mut self, ui: &mut Ui, frame: &Snapshot, session: &Session) {
        ui.heading("Players");
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.scope, Scope::All, "All unpinned");
            ui.selectable_value(&mut self.scope, Scope::Team(TeamId::Hulks), "HULKs");
            ui.selectable_value(&mut self.scope, Scope::Team(TeamId::Opponents), "Opponents");
            ui.selectable_value(&mut self.scope, Scope::Selection, "Selected");
        });
        let targets = self.targets(frame);
        for (team, title) in [(TeamId::Hulks, "HULKs"), (TeamId::Opponents, "Opponents")] {
            let pinned = frame
                .pinned_teams
                .as_ref()
                .is_some_and(|teams| teams.contains(&team));
            if !frame.players.iter().any(|p| p.id.team == team) {
                continue;
            }
            ui.add_space(6.);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(title)
                        .size(16.)
                        .color(team_color(ui.visuals(), team)),
                );
                let mut pin = pinned;
                if ui
                    .add_enabled(
                        session.client.has_lease(),
                        egui::Checkbox::new(&mut pin, "Pin current build"),
                    )
                    .on_hover_text("Keep this team on its current binary and models for this match")
                    .changed()
                    && let Err(error) = session.client.send_at(frame, Command::PinTeam(team, pin))
                {
                    ui.colored_label(ui.visuals().error_fg_color, error);
                }
            });
            ui.separator();
            for p in frame.players.iter().filter(|p| p.id.team == team) {
                ui.horizontal_wrapped(|ui| {
                    let mut included = targets.contains(&p.id);
                    if ui
                        .add_enabled(
                            !pinned,
                            egui::Checkbox::new(&mut included, format!("/{}", p.id)),
                        )
                        .changed()
                    {
                        self.selection = targets.iter().copied().collect();
                        if included {
                            self.selection.insert(p.id);
                        } else {
                            self.selection.remove(&p.id);
                        }
                        self.scope = Scope::Selection;
                    }
                    let to = self.destination(&p.host);
                    if included && to != p.host {
                        ui.label(format!("{} → {to}", p.host));
                    } else {
                        ui.label(&p.host);
                    }
                    if let Some(build) = &p.build {
                        ui.monospace(build.binary.get(..10).unwrap_or(&build.binary))
                            .on_hover_text(format!(
                                "Binary {}\nModels {}\nRevision {}",
                                build.binary, build.models, build.revision
                            ));
                    }
                    if let Some(status) = &p.status {
                        ui.weak(&status.primary);
                    } else {
                        ui.colored_label(ui.visuals().warn_fg_color, &p.state);
                    }
                });
            }
        }
    }
}

impl Manager {
    pub fn open_setup(&mut self) {
        self.open = true;
        self.deploy.active = false;
        self.confirm = false;
    }

    pub fn open_requested_deploy(&mut self, context: &Context, namespace: &str) -> bool {
        if !context
            .data_mut(|d| d.remove_temp::<bool>(request_id()))
            .unwrap_or_default()
        {
            return false;
        }
        self.open = true;
        if self.pending.is_none() {
            self.notice.clear();
            self.error = None;
            self.deploy = Deploy {
                selection: robot_id(namespace).into_iter().collect(),
                ..Default::default()
            };
        }
        self.deploy.active = true;
        true
    }

    pub(super) fn deploy_editor(&mut self, ui: &mut Ui) {
        let Some(session) = Session::get(ui.ctx()) else {
            return;
        };
        let Some(frame) = session.client.snapshot() else {
            ui.spinner();
            return;
        };
        ui.horizontal_wrapped(|ui| {
            ui.strong(&session.address);
            ui.label(format!("{:?}", frame.phase));
            ui.monospace(format!("Tick {}", frame.tick));
        });
        if let Some(error) = session.client.error() {
            ui.colored_label(ui.visuals().error_fg_color, error);
        }
        if frame.pinned_teams.is_none() {
            ui.label("Update the simulator server to use selective deployment.");
            return;
        }
        ui.add_space(8.);
        if ui.available_width() >= 880. {
            ui.spacing_mut().item_spacing.x = 32.;
            ui.columns(2, |cols| {
                for col in &mut *cols {
                    col.spacing_mut().item_spacing.x = 8.;
                }
                self.deploy.roster(&mut cols[0], &frame, &session);
                self.destinations(&mut cols[1], &frame);
            });
        } else {
            self.deploy.roster(ui, &frame, &session);
            ui.separator();
            self.destinations(ui, &frame);
        }
    }

    fn destinations(&mut self, ui: &mut Ui, frame: &Snapshot) {
        ui.heading("Run on");
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.deploy.destination,
                Destination::Current,
                "Current hosts",
            );
            ui.selectable_value(
                &mut self.deploy.destination,
                Destination::Laptop,
                "This laptop",
            );
            let change = matches!(self.deploy.destination, Destination::Group(_));
            if ui.selectable_label(change, "Compute group").clicked() && !change {
                let first = self
                    .deploy
                    .remote_groups(frame)
                    .into_iter()
                    .next()
                    .unwrap_or_else(|| "compute_a".into());
                self.deploy.destination = Destination::Group(first);
            }
        });
        if let Destination::Group(name) = &mut self.deploy.destination {
            ui.horizontal_wrapped(|ui| {
                ui.label("Group name");
                ui.text_edit_singleline(name);
            });
        }
        ui.add_space(6.);
        if self.deploy.uses_remote(frame) {
            ui.heading("Server workspace");
            ui.add(
                egui::TextEdit::singleline(&mut self.workspace)
                    .desired_width(f32::INFINITY)
                    .hint_text("user@host:dedicated/path"),
            );
            let groups = self.deploy.remote_groups(frame);
            let separate = groups.len() > 1
                || groups
                    .iter()
                    .any(|g| self.workers.get(g).is_some_and(|s| !s.is_empty()));
            egui::CollapsingHeader::new("Compute workspaces")
                .id_salt(&groups)
                .default_open(separate)
                .show(ui, |ui| {
                    ui.label("Leave the group that runs on the server blank.");
                    for group in groups {
                        ui.horizontal_wrapped(|ui| {
                            ui.monospace(&group);
                            ui.add(
                                egui::TextEdit::singleline(self.workers.entry(group).or_default())
                                    .hint_text("user@host:dedicated/path"),
                            );
                        });
                    }
                });
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "Use dedicated workspaces. Sync deletes remote-only source files.",
            );
        } else {
            ui.label("Build and run the selected robot stacks from this checkout. Physics stays on the server.");
        }
        ui.collapsing("Use an existing robot package", |ui| {
            ui.label(
                "Leave blank to build the current source. Use a package path on the build host.",
            );
            ui.add(
                egui::TextEdit::singleline(&mut self.deploy.package)
                    .desired_width(f32::INFINITY)
                    .hint_text("target/roles"),
            );
        });
        ui.separator();
        ui.heading("Handover");
        ui.label("The match can run during the build. It pauses once while the new robots start in Initial.");
        ui.label("Each selected robot stands upright at its current position and heading. The score, referee and match clock stay intact.");
        ui.label("Playback resumes only if it was running before the handover.");
    }

    pub(super) fn deploy_action(&mut self, ui: &mut Ui) {
        let Some(session) = Session::get(ui.ctx()) else {
            ui.label("Connect to a match first.");
            return;
        };
        let Some(frame) = session.client.snapshot() else {
            return;
        };
        ui.ctx().request_repaint_after(Duration::from_millis(100));
        let targets = self.deploy.targets(&frame);
        let reason = if frame.pinned_teams.is_none() {
            return;
        } else if !matches!(frame.phase, Phase::Running | Phase::Paused) || session.stale() {
            Some("Waiting for a live match.")
        } else if !session.client.has_lease() {
            Some("Take control in the simulator first.")
        } else if frame.replacement.is_some()
            || frame.deployment.as_ref().is_some_and(|d| d.pending)
        {
            Some("Finish the pending handover first.")
        } else if targets.is_empty() {
            Some("Select at least one unpinned player.")
        } else if self.deploy.uses_remote(&frame) && self.workspace.trim().is_empty() {
            Some("Enter a dedicated server workspace.")
        } else {
            None
        };
        ui.horizontal_wrapped(|ui| {
            let count = targets.len();
            let text = if count == 1 {
                "Deploy 1 robot".into()
            } else {
                format!("Deploy {count} robots")
            };
            let button = egui::Button::new(RichText::new(text).strong())
                .fill(ui.visuals().selection.bg_fill)
                .min_size(egui::vec2(152., 34.));
            if ui.add_enabled(reason.is_none(), button).clicked() {
                self.deploy.cancelled = Arc::default();
                self.run(Action::Deploy, self.deploy_invocation(&session, frame));
            }
            if let Some(message) = reason {
                ui.label(message);
            }
        });
    }

    fn deploy_invocation(
        &self,
        session: &Session,
        frame: Arc<Snapshot>,
    ) -> Result<Invocation, String> {
        let root = self
            .root
            .clone()
            .ok_or("Launch Twix from a checkout or set --repository-root.")?;
        let mut args = vec![
            "deploy".into(),
            "--twix".into(),
            "--server".into(),
            session.address.clone(),
            "--session".into(),
            frame.session.clone(),
        ];
        for id in self.deploy.targets(&frame) {
            args.extend(["--player".into(), id.to_string()]);
        }
        match &self.deploy.destination {
            Destination::Laptop => args.push("--local".into()),
            Destination::Group(name) => args.extend(["--host".into(), name.trim().to_owned()]),
            Destination::Current => (),
        }
        if self.deploy.uses_remote(&frame) {
            args.extend(["--remote".into(), self.workspace.trim().into()]);
            for group in self.deploy.remote_groups(&frame) {
                if let Some(path) = self
                    .workers
                    .get(&group)
                    .map(|p| p.trim())
                    .filter(|p| !p.is_empty())
                {
                    args.extend(["--worker".into(), format!("{group}={path}")]);
                }
            }
        }
        if !self.deploy.package.trim().is_empty() {
            args.extend(["--package".into(), self.deploy.package.trim().into()]);
        }
        Ok(Invocation {
            root,
            args,
            input: None,
            handoff: Some(Handoff {
                client: session.client.clone(),
                frame,
                cancelled: self.deploy.cancelled.clone(),
            }),
        })
    }
}

pub(super) struct Handoff {
    client: Client,
    frame: Arc<Snapshot>,
    cancelled: Arc<AtomicBool>,
}

impl Handoff {
    pub(super) fn run(
        self,
        child: &mut Child,
        mut input: ChildStdin,
        events: &Sender<Event>,
    ) -> Result<Vec<u8>, String> {
        let roster = self
            .frame
            .players
            .iter()
            .map(|p| serde_json::json!({"id":p.id,"instance":p.instance,"host":p.host}))
            .collect::<Vec<_>>();
        let request = serde_json::json!({
            "session": self.frame.session,
            "phase": self.frame.phase,
            "settings": self.frame.settings,
            "players": roster,
            "pinned_teams": self.frame.pinned_teams,
        });
        writeln!(input, "{request}").map_err(|e| e.to_string())?;
        let mut plan = String::new();
        BufReader::new(child.stdout.take().unwrap())
            .read_line(&mut plan)
            .map_err(|e| e.to_string())?;
        if self.cancelled.load(Ordering::Relaxed) {
            return Ok(b"Deployment cancelled before handover. No players changed.".to_vec());
        }
        if plan.is_empty() {
            return Err("Could not stage robot code".into());
        }
        let plan: DeploymentPlan = serde_json::from_str(&plan).map_err(|e| e.to_string())?;
        let token = plan.token.clone();
        let before = self.client.last_outcome().map(|o| o.request);
        self.client
            .send_at(&self.frame, Command::PrepareDeployment(plan))?;
        let mut started = false;
        let mut cancel_sent = false;
        let mut ready = None;
        let deadline = Instant::now() + Duration::from_secs(100);
        let result = (|| loop {
            if Instant::now() > deadline || !self.client.has_lease() {
                return Err("Lost control or timed out. Check the match roster.".into());
            }
            let current = self.client.snapshot().ok_or("Lost connection")?;
            if current.session != self.frame.session {
                return Err("Match changed during deployment".into());
            }
            if let Some(status) = current
                .deployment
                .as_ref()
                .filter(|d| d.plan.token == token)
            {
                if let Some(error) = &status.error {
                    if cancel_sent {
                        return Ok(error.as_bytes().to_vec());
                    }
                    return Err(error.clone());
                }
                if !status.pending {
                    let noun = if status.ready == 1 { "robot" } else { "robots" };
                    return Ok(
                        format!("Deployed {} {noun} at tick {}", status.ready, status.tick)
                            .into_bytes(),
                    );
                }
                // Wait for the server's acknowledgement. A switch that
                // finished just before Cancel must still report success.
                if self.cancelled.load(Ordering::Relaxed) && !cancel_sent {
                    self.client
                        .send_at(&current, Command::CancelDeployment(token.clone()))?;
                    cancel_sent = true;
                }
                if !cancel_sent && !started {
                    writeln!(input, "start").map_err(|e| e.to_string())?;
                    started = true;
                }
                if ready != Some(status.ready) {
                    let _ = events.send(Event::Progress(format!(
                        "{} of {} robots in Initial",
                        status.ready,
                        status.plan.targets.len()
                    )));
                    ready = Some(status.ready);
                }
                if !cancel_sent
                    && let Some(exit) = child.try_wait().map_err(|e| e.to_string())?
                    && !exit.success()
                {
                    return Err("Starting the robot processes failed".into());
                }
            } else if let Some(outcome) = self.client.last_outcome()
                && Some(outcome.request) != before
                && let Some(reason) = outcome.error
            {
                return Err(reason);
            }
            std::thread::sleep(Duration::from_millis(40));
        })();
        if result.is_err()
            && !cancel_sent
            && self.client.snapshot().is_some_and(|f| {
                f.session == self.frame.session
                    && f.deployment
                        .as_ref()
                        .is_some_and(|d| d.plan.token == token && d.pending)
            })
        {
            let _ = self
                .client
                .send_at(&self.frame, Command::CancelDeployment(token));
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remote::tests::snapshot;

    #[test]
    fn default_scope_keeps_hosts_and_respects_pins_in_every_selection() {
        let mut frame = snapshot();
        let home = frame.players[0].id;
        let mut opponent = frame.players[0].clone();
        opponent.id.team = TeamId::Opponents;
        opponent.host = "away".into();
        let away = opponent.id;
        frame.players.push(opponent);
        let mut deploy = Deploy::default();
        assert_eq!(deploy.targets(&frame), [home, away]);
        assert_eq!(deploy.destination("away"), "away");
        frame.pinned_teams = Some(vec![TeamId::Opponents]);
        assert_eq!(deploy.targets(&frame), [home]);
        deploy.scope = Scope::Team(TeamId::Opponents);
        assert!(deploy.targets(&frame).is_empty());
        deploy.scope = Scope::Selection;
        deploy.selection.extend([home, away]);
        deploy.destination = Destination::Laptop;
        assert_eq!(deploy.targets(&frame), [home]);
        assert!(!deploy.uses_remote(&frame));
        frame.pinned_teams = Some(vec![]);
        assert_eq!(deploy.targets(&frame), [home, away]);
    }
}
