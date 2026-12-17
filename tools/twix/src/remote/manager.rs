//! Twix only edits a scenario and invokes the checkout's simulator CLI.
//! The existing match client takes over once the CLI reports a ready address.
mod deploy;
mod form;
pub use deploy::request_deploy;

use self::form::Scenario;
use eframe::egui::{self, Context, Ui};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc::{self, Receiver},
    time::{Duration, Instant},
};

#[derive(Deserialize)]
struct Report {
    session: Option<String>,
    server: Option<String>,
    phase: String,
    tick: Option<u64>,
    scenario: Option<Scenario>,
    error: Option<String>,
}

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
    fn command(self) -> &'static str {
        match self {
            Self::Load | Self::Save => "plan",
            Self::Status => "status",
            Self::Start => "start",
            Self::Restart => "restart",
            Self::Deploy => "deploy",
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
    Done(Result<Vec<u8>, String>),
}

struct Invocation {
    root: PathBuf,
    args: Vec<String>,
    input: Option<Vec<u8>>,
    handoff: Option<deploy::Handoff>,
}

impl Invocation {
    fn run(self, events: &mpsc::Sender<Event>) -> Result<Vec<u8>, String> {
        let mut child = Command::new(self.root.join("simulator"))
            .current_dir(&self.root)
            .args(self.args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| format!("Cannot launch ./simulator in {}. {e}", self.root.display()))?;
        let stderr = child.stderr.take().unwrap();
        let stdin = child.stdin.take().unwrap();
        std::thread::scope(|scope| {
            scope.spawn(move || {
                for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                    let _ = events.send(Event::Progress(line));
                }
            });
            if let Some(handoff) = self.handoff {
                let result = handoff.run(&mut child, stdin, events);
                let _ = child.wait();
                return result;
            } else if let Some(data) = self.input {
                scope.spawn(move || {
                    let _ = (&stdin).write_all(&data);
                });
            } else {
                drop(stdin);
            }
            let output = child.wait_with_output().map_err(|e| e.to_string())?;
            if !output.status.success() {
                return Err(format!("Simulator command failed ({})", output.status));
            }
            Ok(output.stdout)
        })
    }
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
        let workspace = std::env::var("REMOTE_WORKSPACE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .or_else(|| std::fs::read_to_string(root.as_ref()?.join(".REMOTE_WORKSPACE")).ok())
            .unwrap_or_default()
            .trim()
            .to_owned();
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

    fn invocation(&self, action: Action) -> Result<Invocation, String> {
        let root = self
            .root
            .clone()
            .ok_or("Launch Twix from a checkout or set --repository-root.")?;
        let mut args = vec![action.command().to_owned(), "--json".to_owned()];
        let mut input = None;
        if matches!(action, Action::Start | Action::Restart | Action::Status) {
            if self.workspace.trim().is_empty() {
                return Err("Specify a dedicated remote workspace.".into());
            }
            args.extend(["--remote".into(), self.workspace.trim().into()]);
        }
        if action == Action::Load {
            args.extend(["--scenario".into(), self.preset.trim().into()]);
        } else if action != Action::Status {
            let scenario = self.scenario.as_ref().ok_or("Load a scenario first.")?;
            input = Some(serde_json::to_vec(scenario).map_err(|e| e.to_string())?);
            args.extend(["--scenario".into(), "-".into()]);
            if action == Action::Save {
                args.extend(["--save".into(), self.destination.trim().into()]);
            } else {
                if action == Action::Restart {
                    let session = self
                        .report
                        .as_ref()
                        .and_then(|report| report.session.clone())
                        .ok_or("Check the remote session first.")?;
                    args.extend(["--session".into(), session]);
                }
                if !self.package.trim().is_empty() {
                    args.extend(["--package".into(), self.package.trim().into()]);
                }
                for name in scenario.placement.keys() {
                    if let Some(workspace) = self
                        .workers
                        .get(name)
                        .map(|s| s.trim())
                        .filter(|s| !s.is_empty() && scenario.placement.len() > 1)
                    {
                        args.extend(["--worker".into(), format!("{name}={workspace}")]);
                    }
                }
            }
        }
        Ok(Invocation {
            root,
            args,
            input,
            handoff: None,
        })
    }

    fn launch(&mut self, action: Action) {
        self.run(action, self.invocation(action));
    }

    fn run(&mut self, action: Action, invocation: Result<Invocation, String>) {
        self.error = None;
        self.progress.clear();
        self.notice.clear();
        self.confirm = false;
        let invocation = match invocation {
            Ok(call) => call,
            Err(error) => {
                self.error = Some(error);
                return;
            }
        };
        let (sender, events) = mpsc::channel();
        std::thread::spawn(move || {
            let result = invocation.run(&sender);
            let _ = sender.send(Event::Done(result));
        });
        self.pending = Some(Pending {
            action,
            started: Instant::now(),
            events,
        });
    }

    fn complete(&mut self, action: Action, bytes: &[u8]) -> Result<Option<String>, String> {
        if action == Action::Deploy {
            self.notice = String::from_utf8_lossy(bytes).into_owned();
            return Ok(None);
        }
        if matches!(action, Action::Load | Action::Save) {
            self.scenario =
                Some(serde_json::from_slice(bytes).map_err(|e| format!("Invalid scenario. {e}"))?);
            if action == Action::Save {
                self.save_as = false;
                self.preset = self.destination.trim().into();
                self.notice = format!("Saved {}", self.preset);
            }
            return Ok(None);
        }
        let report: Report =
            serde_json::from_slice(bytes).map_err(|e| format!("Invalid match result. {e}"))?;
        let attach = if action != Action::Status {
            Some(
                report
                    .server
                    .clone()
                    .filter(|a| super::valid_address(a))
                    .ok_or("The CLI did not return a valid address.")?,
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
                    break Err("Simulator CLI disconnected".into());
                }
                Err(mpsc::TryRecvError::Empty) => return None,
            }
        };
        let action = pending.action;
        self.pending = None;
        match result.and_then(|data| self.complete(action, &data)) {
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
            scenario.editor(ui, &mut self.page, &self.fields);
        }
    }

    fn deployment(&mut self, ui: &mut Ui, attach: &mut Option<String>, side_by_side: bool) {
        if let Some(scenario) = &mut self.scenario {
            // Do not change the height above the pointer during a drag on a narrow screen.
            let mut page = self.page;
            scenario.preview(ui, &self.fields, &mut page);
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
                scenario.server_ui(ui);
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
                    "./simulator {}   {:.0} s",
                    job.action.command(),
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
        manager
            .complete(Action::Load, &serde_json::to_vec(&scenario).unwrap())
            .unwrap();
        manager
    }

    #[test]
    fn cli_uses_separate_arguments_and_sends_the_complete_preset_on_stdin() {
        let mut manager = configured();
        let launch = manager.invocation(Action::Start).unwrap();
        assert_eq!(
            launch.args,
            [
                "start",
                "--json",
                "--remote",
                "operator@sim:my checkout",
                "--scenario",
                "-",
                "--worker",
                "away=operator@sim2:sim"
            ]
        );
        let input: serde_json::Value = serde_json::from_slice(&launch.input.unwrap()).unwrap();
        assert_eq!(input["scene"]["robots"]["hulks/3"], json!([-2., 1., 45.]));
        assert_eq!(input["match"]["profile"]["custom"]["localization"], true);
        assert!(manager.invocation(Action::Restart).is_err());
        let report = br#"{"session":"run-2","phase":"Paused","server":"sim:7600","tick":42}"#;
        assert_eq!(manager.complete(Action::Status, report).unwrap(), None);
        let restart = manager.invocation(Action::Restart).unwrap();
        assert!(restart.args.windows(2).any(|s| s == ["--session", "run-2"]));
        assert_eq!(
            manager
                .complete(Action::Restart, report)
                .unwrap()
                .as_deref(),
            Some("sim:7600")
        );
    }

    #[test]
    fn local_save_round_trips_through_the_checkout_cli_without_a_remote() {
        let mut manager = configured();
        manager.workspace.clear();
        let dir = tempfile::tempdir().unwrap();
        manager.destination = dir.path().join("two players.toml").display().to_string();
        let (sender, _rx) = mpsc::channel();
        let saved = manager
            .invocation(Action::Save)
            .unwrap()
            .run(&sender)
            .unwrap();
        manager.complete(Action::Save, &saved).unwrap();
        let loaded = manager
            .invocation(Action::Load)
            .unwrap()
            .run(&sender)
            .unwrap();
        let parse = |s: &[u8]| serde_json::from_slice::<serde_json::Value>(s).unwrap();
        assert_eq!(parse(&saved), parse(&loaded));
        assert!(manager.invocation(Action::Start).is_err());
    }
}
