//! Use shared simulator management directly on worker threads. Keep the
//! egui thread responsive during synchronization, builds and handovers.
mod deploy;
mod form;
pub use deploy::request_deploy;

use eframe::egui::{self, Context, Ui};
use simulator_manager::{Manager as MatchManager, Report, Scenario, Workspaces, default_workspace};
use std::{
    collections::BTreeMap,
    path::PathBuf,
    sync::mpsc::{self, Receiver},
    time::{Duration, Instant},
};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    Load,
    Save,
    Status,
    Start,
    Restart,
    Deploy,
}
impl Action {
    fn label(self) -> &'static str {
        match self {
            Self::Load => "Loading scenario",
            Self::Save => "Saving scenario",
            Self::Status => "Checking status",
            Self::Start => "Starting match",
            Self::Restart => "Restarting match",
            Self::Deploy => "Deploying robots",
        }
    }
}

struct Pending {
    action: Action,
    started: Instant,
    events: Receiver<Event>,
}

enum Event {
    Progress(String),
    Done(Result<Completed, String>),
}

enum Completed {
    Scenario(Box<Scenario>),
    Match(Box<Report>),
    Deployment(String),
}

pub struct Manager {
    pub open: bool,
    root: Option<PathBuf>,
    workspace: String,
    workers: BTreeMap<String, String>,
    package: String,
    preset: String,
    destination: String,
    scenario: Option<Scenario>,
    report: Option<Report>,
    confirm: bool,
    pending: Option<Pending>,
    progress: Vec<String>,
    error: Option<String>,
    notice: String,
    initialized: bool,
    fields: form::Fields,
    page: form::Page,
    save_as: bool,
    deploy: deploy::Deploy,
}

impl Manager {
    pub fn new(root: Option<PathBuf>, open: bool) -> Self {
        let workspace = root
            .as_deref()
            .and_then(default_workspace)
            .unwrap_or_default();
        Self {
            open,
            root,
            workspace,
            workers: BTreeMap::new(),
            package: String::new(),
            preset: "colocated".into(),
            destination: String::new(),
            scenario: None,
            report: None,
            confirm: false,
            pending: None,
            progress: vec![],
            error: None,
            notice: String::new(),
            initialized: false,
            fields: BTreeMap::new(),
            page: form::Page::Match,
            save_as: false,
            deploy: Default::default(),
        }
    }

    fn workspaces<'a>(
        &self,
        groups: impl IntoIterator<Item = &'a String>,
        package: &str,
    ) -> Workspaces {
        let workers = groups
            .into_iter()
            .filter_map(|name| {
                let path = self.workers.get(name)?.trim();
                (!path.is_empty()).then(|| (name.clone(), path.to_owned()))
            })
            .collect();
        Workspaces {
            remote: (!self.workspace.trim().is_empty()).then(|| self.workspace.trim().into()),
            workers,
            package: (!package.trim().is_empty()).then(|| package.trim().into()),
        }
    }

    fn launch(&mut self, action: Action) {
        let preset = self.preset.trim().to_owned();
        let destination = self.destination.trim().to_owned();
        let scenario = self.scenario.clone();
        let session = self.report.as_ref().and_then(|r| r.session.clone());
        let workspaces = self.workspaces(
            scenario
                .iter()
                .filter(|s| s.placement.len() > 1)
                .flat_map(|s| s.placement.keys()),
            &self.package,
        );
        self.run(action, workspaces, move |manager, root| {
            let scenario =
                || scenario.ok_or_else(|| color_eyre::eyre::eyre!("Load a scenario first."));
            let report = match action {
                Action::Load => {
                    return Ok(Completed::Scenario(Box::new(Scenario::load(
                        &root, &preset,
                    )?)));
                }
                Action::Save => {
                    let mut scenario = scenario()?;
                    scenario.normalize()?;
                    scenario.save(&root.join(destination))?;
                    return Ok(Completed::Scenario(Box::new(scenario)));
                }
                Action::Status => manager.status(None)?,
                Action::Start => manager.start(&scenario()?)?,
                Action::Restart => manager.restart(
                    &scenario()?,
                    &session.ok_or_else(|| {
                        color_eyre::eyre::eyre!("Check the remote session first.")
                    })?,
                )?,
                Action::Deploy => unreachable!("deploy uses the live session"),
            };
            Ok(Completed::Match(Box::new(report)))
        });
    }

    fn run(
        &mut self,
        action: Action,
        workspaces: Workspaces,
        operation: impl FnOnce(MatchManager, PathBuf) -> color_eyre::Result<Completed> + Send + 'static,
    ) {
        self.error = None;
        self.progress.clear();
        self.notice.clear();
        self.confirm = false;
        let Some(root) = self.root.clone() else {
            self.error = Some("Launch Twix from a checkout or set --repository-root.".into());
            return;
        };
        let (sender, events) = mpsc::channel();
        std::thread::spawn(move || {
            let progress = sender.clone();
            let manager = MatchManager::new(root.clone(), workspaces, move |line| {
                let _ = progress.send(Event::Progress(line));
            });
            let result = operation(manager, root).map_err(|error| format!("{error:#}"));
            let _ = sender.send(Event::Done(result));
        });
        self.pending = Some(Pending {
            action,
            started: Instant::now(),
            events,
        });
    }

    fn complete(&mut self, action: Action, result: Completed) -> Result<Option<String>, String> {
        let report = match result {
            Completed::Deployment(message) => {
                self.notice = message;
                return Ok(None);
            }
            Completed::Scenario(scenario) => {
                self.scenario = Some(*scenario);
                if action == Action::Save {
                    self.save_as = false;
                    self.preset = self.destination.trim().into();
                    self.notice = format!("Saved {}", self.preset);
                }
                return Ok(None);
            }
            Completed::Match(report) => *report,
        };
        let attach = if action != Action::Status {
            Some(
                report
                    .server
                    .clone()
                    .filter(|a| super::valid_address(a))
                    .ok_or("The server did not return a valid address.")?,
            )
        } else {
            None
        };
        self.report = Some(report);
        Ok(attach)
    }

    fn poll(&mut self, context: &Context) -> Option<String> {
        let pending = self.pending.as_ref()?;
        context.request_repaint_after(Duration::from_millis(100));
        let result = loop {
            match pending.events.try_recv() {
                Ok(Event::Progress(line)) => {
                    if self.progress.len() == 12 {
                        self.progress.remove(0);
                    }
                    self.progress.push(line);
                }
                Ok(Event::Done(result)) => break result,
                Err(mpsc::TryRecvError::Disconnected) => {
                    break Err("Simulator management task stopped".into());
                }
                Err(mpsc::TryRecvError::Empty) => return None,
            }
        };
        let action = pending.action;
        self.pending = None;
        match result.and_then(|data| self.complete(action, data)) {
            Ok(attach) => attach,
            Err(error) => {
                self.error = Some(error);
                None
            }
        }
    }

    pub fn show(&mut self, ui: &mut Ui) -> Option<String> {
        let mut attach = self.poll(ui.ctx());
        if !self.open {
            return None;
        }
        if !self.initialized && !self.deploy.active && self.pending.is_none() {
            self.initialized = true;
            if let Some(root) = &self.root {
                self.fields = form::fields(root);
            }
            self.launch(Action::Load);
        }
        let margin = ((ui.available_width() - 1152.) * 0.5).clamp(14., 120.) as i8;
        let frame = egui::Frame::new()
            .fill(ui.visuals().panel_fill)
            .inner_margin(egui::Margin::symmetric(margin, 16));
        egui::CentralPanel::default().frame(frame).show(ui, |ui| {
            if ui.visuals().dark_mode {
                ui.visuals_mut().widgets.noninteractive.fg_stroke.color =
                    egui::Color32::from_gray(202);
            }
            ui.spacing_mut().interact_size.y = 28.;
            ui.spacing_mut().item_spacing.y = 8.;
            ui.horizontal(|ui| {
                let title = if self.deploy.active {
                    "Deploy robot code"
                } else {
                    "Match setup"
                };
                ui.label(egui::RichText::new(title).size(23.).strong());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Back to workspace").clicked() {
                        self.open = false;
                    }
                });
            });
            ui.separator();
            if let Some(name) = simulator_protocol::transport_override() {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!("Unset {name} and restart Twix to use a private match router."),
                );
                return;
            }
            egui::Panel::bottom("match_actions")
                .resizable(false)
                .frame(egui::Frame::new().inner_margin(egui::Margin {
                    top: 10,
                    ..Default::default()
                }))
                .show(ui, |ui| self.footer(ui));
            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    ui.add_enabled_ui(self.pending.is_none(), |ui| {
                        ui.add_space(6.);
                        if self.deploy.active {
                            self.deploy_editor(ui);
                            return;
                        }
                        if ui.available_width() >= 944. {
                            ui.spacing_mut().item_spacing.x = 32.;
                            ui.columns(2, |cols| {
                                for col in &mut *cols {
                                    col.spacing_mut().item_spacing.x = 8.;
                                }
                                self.editor(&mut cols[0]);
                                self.deployment(&mut cols[1], &mut attach, true);
                            });
                        } else {
                            self.editor(ui);
                            ui.separator();
                            self.deployment(ui, &mut attach, false);
                        }
                    });
                });
        });
        if attach.is_some() {
            self.open = false;
        }
        attach
    }

    fn editor(&mut self, ui: &mut Ui) {
        ui.heading("Scenario");
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("scenario_presets")
                .selected_text("Presets")
                .width(96.)
                .show_ui(ui, |ui| {
                    for (name, title) in [
                        ("colocated", "5v5 on one host"),
                        ("match", "5v5 on two hosts"),
                        ("developer", "5v5 with a development player"),
                        ("local", "2v1 with a development player"),
                    ] {
                        if ui.selectable_label(self.preset == name, title).clicked() {
                            self.preset = name.into();
                            self.launch(Action::Load);
                        }
                    }
                });
            ui.add(
                egui::TextEdit::singleline(&mut self.preset)
                    .desired_width((ui.available_width() - 252.).max(105.))
                    .hint_text("Preset or local TOML path"),
            );
            if ui.button("Load").clicked() {
                self.launch(Action::Load);
            }
            ui.toggle_value(&mut self.save_as, "Save as…");
        });
        if self.save_as {
            ui.horizontal_wrapped(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.destination)
                        .desired_width((ui.available_width() - 94.).max(140.))
                        .hint_text("New local .toml file"),
                );
                if ui
                    .add_enabled(
                        !self.destination.trim().is_empty(),
                        egui::Button::new("Save file"),
                    )
                    .clicked()
                {
                    self.launch(Action::Save);
                }
            });
        }
        ui.add_space(6.);
        if let Some(scenario) = &mut self.scenario {
            form::editor(scenario, ui, &mut self.page, &self.fields);
        }
    }

    fn deployment(&mut self, ui: &mut Ui, attach: &mut Option<String>, side_by_side: bool) {
        if let Some(scenario) = &mut self.scenario {
            // Do not change the height above the pointer during a drag on a narrow screen.
            let mut page = self.page;
            form::preview(scenario, ui, &self.fields, &mut page);
            if side_by_side {
                self.page = page;
            }
        }
        ui.add_space(6.);
        ui.heading("Server workspace");
        ui.horizontal_wrapped(|ui| {
            if ui
                .add(
                    egui::TextEdit::singleline(&mut self.workspace)
                        .desired_width((ui.available_width() - 116.).max(148.))
                        .hint_text("user@host:path/to/dedicated/repo"),
                )
                .changed()
            {
                self.report = None;
                self.confirm = false;
            }
            if ui.button("Check status").clicked() {
                self.launch(Action::Status);
            }
        });
        if let Some(report) = &self.report {
            ui.horizontal_wrapped(|ui| {
                ui.strong(&report.phase);
                if let Some(server) = &report.server {
                    ui.monospace(server);
                    ui.label(format!("Tick {}", report.tick.unwrap_or_default()));
                    if ui.button("Attach").clicked() {
                        *attach = Some(server.clone());
                    }
                }
                if let Some(scenario) = &report.scenario
                    && ui.button("Load settings").clicked()
                {
                    self.scenario = Some(scenario.clone());
                    self.preset.clear();
                    self.notice = "Loaded the server's starting configuration".into();
                }
            });
            if let Some(reason) = &report.error {
                ui.colored_label(ui.visuals().error_fg_color, reason);
            }
        }
        if let Some(scenario) = &mut self.scenario {
            if scenario.placement.len() > 1 {
                ui.label("Leave one group blank to run it on the server.");
                for host in scenario.placement.keys() {
                    ui.horizontal_wrapped(|ui| {
                        ui.monospace(host);
                        ui.add(
                            egui::TextEdit::singleline(
                                self.workers.entry(host.to_owned()).or_default(),
                            )
                            .desired_width((ui.available_width() - 128.).max(142.))
                            .hint_text("user@host:path/to/dedicated/repo"),
                        );
                    });
                }
            }
            ui.collapsing("Launch options", |ui| {
                form::server_ui(scenario, ui);
                ui.horizontal_wrapped(|ui| {
                    ui.label("Remote package");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.package)
                            .desired_width((ui.available_width() - 138.).max(138.))
                            .hint_text("Leave blank to build from source"),
                    );
                });
            });
        }
    }

    fn footer(&mut self, ui: &mut Ui) {
        if let Some(error) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
            egui::ScrollArea::vertical()
                .max_height(90.)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for line in &self.progress {
                        ui.monospace(line);
                    }
                });
        }
        if !self.notice.is_empty() {
            ui.label(&self.notice);
        }
        if let Some(job) = &self.pending {
            ui.horizontal(|ui| {
                if job.action == Action::Deploy {
                    self.deploy.cancel_button(ui);
                }
                ui.spinner();
                ui.strong(format!(
                    "{}   {:.0} s",
                    job.action.label(),
                    job.started.elapsed().as_secs_f32()
                ));
                if let Some(line) = self.progress.last() {
                    ui.add(egui::Label::new(line).truncate())
                        .on_hover_text(line);
                }
            });
            return;
        }
        if self.deploy.active {
            self.deploy_action(ui);
            return;
        }
        let active = self
            .report
            .as_ref()
            .is_some_and(|r| r.session.is_some() && r.server.is_some());
        let enabled = self
            .scenario
            .as_ref()
            .is_some_and(Scenario::has_home_player)
            && !self.workspace.trim().is_empty();
        let text = if self.confirm {
            "End this match for everyone and restart at tick zero?"
        } else if self.workspace.trim().is_empty() {
            "Enter a dedicated server workspace to start."
        } else {
            "Use dedicated workspaces. Deployment deletes remote-only source files."
        };
        let narrow = ui.available_width() < 674.;
        ui.horizontal_wrapped(|ui| {
            let label = if self.confirm {
                "Restart and attach"
            } else if active {
                "Restart…"
            } else {
                "Start and attach"
            };
            let action = egui::Button::new(egui::RichText::new(label).strong())
                .fill(ui.visuals().selection.bg_fill)
                .min_size(egui::vec2(152., 34.));
            if ui.add_enabled(enabled, action).clicked() {
                if self.confirm {
                    self.launch(Action::Restart);
                } else if active {
                    self.confirm = true;
                } else {
                    self.launch(Action::Start);
                }
            }
            if self.confirm && ui.button("Cancel").clicked() {
                self.confirm = false;
            }
            if !narrow {
                ui.label(text);
            }
        });
        if narrow {
            ui.label(text);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn configured() -> Manager {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mut manager = Manager::new(Some(root), true);
        manager.workspace = "operator@sim:my checkout".into();
        manager
            .workers
            .insert("away".into(), "operator@sim2:sim".into());
        let scenario = json!({
            "version":1,
            "match":{"location":"hsl_middle","profile":{"custom":{
                "filtering":false,"body_state":true,"localization":true}},
                "competition":"middle","referee":"external","speed":4,"ball":"size4","record_mcap":true},
            "placement":{"home":["hulks/3"],"away":["opponents/1"]},
            "build":{"default":"reference","hulks/3":"workspace"},
            "scene":{"robots":{"hulks/3":[-2.,1.,45.]},"ball":[0.,1.]},
            "server":{"listen":"auto:0","router_port":0,"relay_port":0,"threads":2}
        });
        manager.scenario = Some(serde_json::from_value(scenario).unwrap());
        manager
    }

    #[test]
    fn typed_configuration_preserves_the_roster_and_split_workspaces() {
        let mut manager = configured();
        let scenario = manager.scenario.as_ref().unwrap();
        let launch = manager.workspaces(scenario.placement.keys(), &manager.package);
        assert_eq!(launch.remote.as_deref(), Some("operator@sim:my checkout"));
        assert_eq!(launch.workers["away"], "operator@sim2:sim");
        assert_eq!(scenario.scene.robots["hulks/3"], [-2., 1., 45.]);
        let report = Report {
            session: Some("run-2".into()),
            phase: "Paused".into(),
            server: Some("sim:7600".into()),
            tick: Some(42),
            ..Default::default()
        };
        assert_eq!(
            manager
                .complete(Action::Status, Completed::Match(Box::new(report.clone())))
                .unwrap(),
            None
        );
        assert_eq!(
            manager
                .complete(Action::Restart, Completed::Match(Box::new(report)))
                .unwrap()
                .as_deref(),
            Some("sim:7600")
        );
    }

    fn finish(manager: &mut Manager, action: Action) {
        manager.launch(action);
        let pending = manager.pending.take().unwrap();
        let Event::Done(result) = pending.events.recv_timeout(Duration::from_secs(5)).unwrap()
        else {
            panic!("Unexpected progress for local preset")
        };
        manager.complete(action, result.unwrap()).unwrap();
    }

    #[test]
    fn save_and_load_use_the_library_in_a_directory_without_an_executable() {
        let mut manager = configured();
        let root = tempfile::tempdir().unwrap();
        manager.root = Some(root.path().to_owned());
        manager.workspace.clear();
        manager.destination = "two players.toml".into();
        let original = manager.scenario.clone();
        finish(&mut manager, Action::Save);
        manager.scenario = None;
        finish(&mut manager, Action::Load);
        assert_eq!(manager.scenario, original);
        assert!(root.path().join("two players.toml").is_file());
    }
}
