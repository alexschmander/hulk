//! Round-trip the CLI's resolved scenario. It owns validation and TOML I/O.
mod pitch;
use eframe::egui::{self, RichText, Ui};
pub(super) use pitch::{Fields, fields};
use serde::{Deserialize, Serialize};
use simulator_protocol::{TeamId, robot_id};
use simulator_ui::referee::team_color;
use std::collections::BTreeMap;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Page {
    Match,
    Scene,
    Hosts,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct Scenario {
    version: u32,
    #[serde(rename = "match")]
    settings: Settings,
    server: Server,
    pub placement: BTreeMap<String, Vec<String>>,
    build: BTreeMap<String, String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    reference: Option<BTreeMap<String, String>>,
    scene: Scene,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Settings {
    location: String,
    competition: String,
    referee: String,
    profile: Profile,
    speed: f64,
    ball: String,
    record_mcap: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
enum Profile {
    Preset(String),
    Custom { custom: BTreeMap<String, bool> },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Server {
    listen: String,
    router_port: u16,
    relay_port: u16,
    threads: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Scene {
    #[serde(skip_serializing_if = "Option::is_none")]
    ball: Option<[f64; 2]>,
    #[serde(default)]
    robots: BTreeMap<String, [f64; 3]>,
}

fn choose(ui: &mut Ui, id: &str, value: &mut String, options: &[&str]) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(value.as_str())
        .width(150.)
        .show_ui(ui, |ui| {
            for option in options {
                ui.selectable_value(value, option.to_string(), *option);
            }
        });
}

fn coordinates(ui: &mut Ui, values: &mut [f64]) {
    for (i, v) in values.iter_mut().enumerate() {
        let (prefix, suffix, speed) =
            [("x ", " m", 0.05), ("y ", " m", 0.05), ("yaw ", "°", 1.)][i];
        ui.add(
            egui::DragValue::new(v)
                .prefix(prefix)
                .suffix(suffix)
                .speed(speed),
        );
    }
}

impl Settings {
    fn ui(&mut self, ui: &mut Ui, fields: &Fields) {
        let stacked = ui.available_width() < 460.;
        egui::Grid::new(ui.scope_id().with(("match_options", stacked)))
            .spacing([12., 6.])
            .show(ui, |ui| {
                ui.label("Profile");
                let mut selected = match &self.profile {
                    Profile::Preset(name) => name.clone(),
                    Profile::Custom { .. } => "custom".to_string(),
                };
                choose(
                    ui,
                    "profile",
                    &mut selected,
                    &[
                        "motion_behavior",
                        "filtering",
                        "body_state_odometry",
                        "localization",
                        "custom",
                    ],
                );
                if selected != "custom" {
                    self.profile = Profile::Preset(selected);
                } else if matches!(self.profile, Profile::Preset(_)) {
                    self.profile = Profile::Custom {
                        custom: ["filtering", "body_state", "localization"]
                            .map(|k| (k.to_owned(), true))
                            .into(),
                    };
                }
                if stacked {
                    ui.end_row();
                }
                ui.label("Field");
                let locations: Vec<_> = fields.keys().map(String::as_str).collect();
                if locations.is_empty() {
                    ui.add(egui::TextEdit::singleline(&mut self.location).desired_width(145.));
                } else {
                    choose(ui, "field", &mut self.location, &locations);
                }
                ui.end_row();
                ui.label("Referee");
                choose(ui, "referee", &mut self.referee, &["automatic", "external"]);
                if stacked {
                    ui.end_row();
                }
                ui.label("Competition");
                choose(
                    ui,
                    "competition",
                    &mut self.competition,
                    &[
                        "small",
                        "middle",
                        "large",
                        "small_foundation",
                        "middle_foundation",
                        "large_foundation",
                    ],
                );
                ui.end_row();
                ui.label("Ball");
                choose(
                    ui,
                    "ball",
                    &mut self.ball,
                    &["location", "mini", "size3", "size4", "size5"],
                );
                if stacked {
                    ui.end_row();
                }
                ui.label("Speed limit");
                egui::ComboBox::from_id_salt("speed")
                    .selected_text(format!("{}×", self.speed))
                    .width(150.)
                    .show_ui(ui, |ui| {
                        for speed in simulator_protocol::SPEEDS {
                            ui.selectable_value(&mut self.speed, speed, format!("{speed}×"));
                        }
                    });
                ui.end_row();
            });
        if let Profile::Custom { custom } = &mut self.profile {
            ui.horizontal_wrapped(|ui| {
                ui.label("Real estimators");
                for (name, enabled) in custom {
                    ui.checkbox(enabled, name.replace('_', " "));
                }
            });
        }
        ui.checkbox(&mut self.record_mcap, "Record MCAP on every worker");
    }
}

impl Scenario {
    pub fn has_home_player(&self) -> bool {
        self.placement
            .values()
            .flatten()
            .any(|slot| slot.starts_with("hulks/"))
    }

    fn players(&self) -> BTreeMap<String, String> {
        self.placement
            .iter()
            .flat_map(|(host, slots)| slots.iter().map(|name| (name.clone(), host.clone())))
            .collect()
    }

    fn set_players(&mut self, players: &BTreeMap<String, String>) {
        self.placement.clear();
        for (slot, host) in players {
            self.placement
                .entry(host.clone())
                .or_default()
                .push(slot.clone());
        }
        self.scene
            .robots
            .retain(|name, _| players.contains_key(name));
        self.build
            .retain(|name, _| name == "default" || players.contains_key(name));
    }

    pub fn editor(&mut self, ui: &mut Ui, page: &mut Page, fields: &Fields) {
        ui.horizontal_wrapped(|ui| {
            for (p, label) in [
                (Page::Match, "Match"),
                (Page::Scene, "Positions"),
                (Page::Hosts, "Compute hosts"),
            ] {
                ui.selectable_value(page, p, RichText::new(label).size(15.));
            }
        });
        ui.separator();
        let players = self.players();
        match page {
            Page::Match => {
                self.roster(ui);
                ui.add_space(10.);
                ui.heading("Match settings");
                self.settings.ui(ui, fields);
            }
            Page::Scene => self.positions(ui, &players, fields),
            Page::Hosts => self.hosts(ui, players),
        }
    }

    fn roster(&mut self, ui: &mut Ui) {
        let mut players = self.players();
        let primary = self
            .placement
            .keys()
            .next()
            .cloned()
            .unwrap_or_else(|| "compute_a".into());
        ui.heading("Lineup");
        for (label, team) in [("HULKs", TeamId::Hulks), ("Opponents", TeamId::Opponents)] {
            let color = team_color(ui.visuals(), team);
            ui.horizontal_wrapped(|ui| {
                ui.add_sized(
                    [92., 26.],
                    egui::Label::new(RichText::new(label).strong().color(color)),
                );
                for n in 1..=5 {
                    let slot = format!("{}/{n}", team.name());
                    let enabled = players.contains_key(&slot);
                    let mut button = egui::Button::new(RichText::new(n.to_string()).strong())
                        .min_size(egui::vec2(40., 29.));
                    if enabled {
                        button = button
                            .fill(color.gamma_multiply(0.25))
                            .stroke(egui::Stroke::new(1., color));
                    }
                    if ui
                        .add(button)
                        .on_hover_text(if enabled {
                            format!("Remove {slot}")
                        } else {
                            format!("Add {slot}")
                        })
                        .clicked()
                    {
                        if enabled {
                            players.remove(&slot);
                        } else {
                            players.insert(slot, primary.clone());
                        }
                    }
                }
            });
        }
        if !players.keys().any(|name| name.starts_with("hulks/")) {
            ui.colored_label(ui.visuals().error_fg_color, "Select at least one HULK.");
        }
        self.set_players(&players);
    }

    fn positions(&mut self, ui: &mut Ui, players: &BTreeMap<String, String>, fields: &Fields) {
        ui.label("Check a position to set it. Uncheck it to restore the normal start.");
        ui.horizontal_wrapped(|ui| {
            let mut placed = self.scene.ball.is_some();
            if ui.checkbox(&mut placed, "Ball position").changed() {
                self.scene.ball = placed.then_some([0.; 2]);
            }
            if let Some(position) = &mut self.scene.ball {
                coordinates(ui, position);
            }
        });

        for slot in players.keys() {
            ui.horizontal_wrapped(|ui| {
                let mut placed = self.scene.robots.contains_key(slot);
                if ui.checkbox(&mut placed, slot).changed() {
                    if placed {
                        let pose = fields
                            .get(&self.settings.location)
                            .zip(robot_id(slot))
                            .map(|(f, id)| pitch::initial(f, id))
                            .unwrap_or_default();
                        self.scene.robots.insert(slot.clone(), pose);
                    } else {
                        self.scene.robots.remove(slot);
                    }
                }
                if let Some(pose) = self.scene.robots.get_mut(slot) {
                    coordinates(ui, pose);
                }
            });
        }
        if ui.button("Reset positions").clicked() {
            self.scene.ball = None;
            self.scene.robots.clear();
        }
    }

    fn hosts(&mut self, ui: &mut Ui, mut players: BTreeMap<String, String>) {
        ui.label("Use a shared host name to run players together. Reserve one slot for a different build.");
        let mut custom = players
            .keys()
            .find(|k| {
                self.build
                    .get(*k)
                    .or_else(|| self.build.get("default"))
                    .is_some_and(|p| p == "workspace")
            })
            .cloned()
            .unwrap_or_default();
        let original = custom.clone();
        for (slot, host) in &mut players {
            ui.horizontal_wrapped(|ui| {
                ui.add_sized([100., 18.], egui::Label::new(slot));
                ui.add(egui::TextEdit::singleline(host).desired_width(140.));
                let mut active = custom == *slot;
                if ui.checkbox(&mut active, "Allow workspace build").changed() {
                    custom = if active { slot.clone() } else { String::new() };
                }
            });
        }
        if custom != original {
            self.build = BTreeMap::from([("default".into(), "reference".into())]);
            if !custom.is_empty() {
                self.build.insert(custom, "workspace".into());
            }
        }
        self.set_players(&players);
    }

    pub fn server_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label("Listen");
            ui.add(egui::TextEdit::singleline(&mut self.server.listen).desired_width(156.))
                .on_hover_text(
                    "auto uses the SSH server's IPv4 address. Port 0 selects a free port.",
                );
            ui.label("MuJoCo threads");
            ui.add(egui::DragValue::new(&mut self.server.threads).range(1..=1024));
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Router TCP");
            ui.add(egui::DragValue::new(&mut self.server.router_port));
            ui.label("Relay UDP");
            ui.add(egui::DragValue::new(&mut self.server.relay_port));
            ui.weak("0 selects a free port");
        });
    }
}
