//! Before kick-off: the chosen field from above with both line-ups, and the match options.
use color_eyre::Result;
use eframe::egui::{
    self, Align2, Color32, Pos2, Rect, Response, RichText, Role, Sense, Stroke, StrokeKind,
    TextStyle, Ui, Vec2, WidgetInfo, vec2,
};
use egui_material_icons::icons;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

use types::field_dimensions::FieldDimensions;

use crate::{
    BallSize, Competition, Configuration, Division, EnvironmentRenderer, FieldConfiguration,
    Profile, RefereeMode, TeamId, autoref, profiles, scene::turf::stripe_edges, team, theme,
};

const MAX_PLAYERS: u8 = 5;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    parameter_root: PathBuf,
    model_directory: PathBuf,
    robot_count: u8,
    opponent_count: u8,
    location: String,
    captured_environment: bool,
    environment_renderer: EnvironmentRenderer,
    environment_directory: PathBuf,
    profile: Profile,
    referee: RefereeMode,
    competition: Competition,
    ball: BallSize,
    mcap_enabled: bool,
    /// Chosen during a match; otherwise the GPU decides.
    pub reduced_graphics: Option<bool>,
}
impl Default for Settings {
    fn default() -> Self {
        let etc = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../etc");
        Self {
            parameter_root: etc.join("parameters"),
            model_directory: etc.join("neural_networks"),
            robot_count: 1,
            opponent_count: 0,
            location: "incheon_small".into(),
            captured_environment: false,
            environment_renderer: EnvironmentRenderer::default(),
            environment_directory: PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../target/environments"),
            profile: Profile::default(),
            referee: RefereeMode::default(),
            competition: Competition::default(),
            ball: BallSize::default(),
            mcap_enabled: true,
            reduced_graphics: None,
        }
    }
}
impl Settings {
    fn environment_path(&self) -> PathBuf {
        self.environment_directory
            .join(format!("{}.json", self.location))
    }

    pub fn environment(&self) -> Option<(PathBuf, EnvironmentRenderer)> {
        self.captured_environment
            .then(|| (self.environment_path(), self.environment_renderer))
    }

    pub fn configuration(&self, router: Option<String>) -> Result<Configuration> {
        let field =
            FieldConfiguration::load(&self.parameter_root, &self.location)?.with_ball(self.ball);
        Ok(Configuration {
            parameter_root: self.parameter_root.clone(),
            model_directory: self.model_directory.clone(),
            robot_count: self.robot_count,
            opponent_count: self.opponent_count,
            location: self.location.clone(),
            field,
            router,
            profile: self.profile,
            referee: self.referee,
            competition: self.competition,
            mcap_enabled: Some(self.mcap_enabled),
        })
    }

    fn count(&mut self, team: TeamId) -> &mut u8 {
        match team {
            TeamId::Hulks => &mut self.robot_count,
            TeamId::Opponents => &mut self.opponent_count,
        }
    }
}

/// HULKs always field a player, because Twix needs a robot to connect to.
fn minimum(team: TeamId) -> u8 {
    match team {
        TeamId::Hulks => 1,
        TeamId::Opponents => 0,
    }
}

/// Every location with its field, loaded once instead of every frame.
struct Locations {
    parameter_root: PathBuf,
    fields: Result<Vec<(String, Result<FieldConfiguration>)>>,
}
impl Locations {
    fn load(root: &Path) -> Self {
        let load = |name: String| {
            let field = FieldConfiguration::load(root, &name);
            (name, field)
        };
        Self {
            parameter_root: root.to_owned(),
            fields: FieldConfiguration::locations(root)
                .map(|names| names.into_iter().map(load).collect()),
        }
    }

    fn field(&self, location: &str) -> Result<&FieldConfiguration, String> {
        let text = |error| format!("{error:#}");
        let mut fields = self.fields.as_ref().map_err(text)?.iter();
        let (_, field) = fields
            .find(|(name, _)| name == location)
            .ok_or("No such location")?;
        field.as_ref().map_err(text)
    }
}

/// Work that the next start has to wait for.
#[derive(Clone, Copy, PartialEq)]
pub enum Busy {
    Starting,
    Saving,
}

pub struct Setup {
    pub settings: Settings,
    locations: Option<Locations>,
    /// Heights of the floating bars in the last frame; the pitch fills the space between.
    bars: [f32; 2],
}
impl Setup {
    pub fn new(settings: Settings) -> Self {
        Self {
            settings,
            locations: None,
            bars: [44.0, 78.0],
        }
    }

    /// Returns whether to start. A starting match also blocks the options.
    pub fn ui(&mut self, ui: &mut Ui, busy: Option<Busy>, error: &mut Option<String>) -> bool {
        theme::show(ui, |ui| self.panel(ui, busy, error)).unwrap_or(false)
    }

    fn panel(&mut self, ui: &mut Ui, busy: Option<Busy>, error: &mut Option<String>) -> bool {
        let bounds = ui.available_rect_before_wrap();
        let open = busy != Some(Busy::Starting);
        ui.painter()
            .rect_filled(bounds, 0.0, Color32::from_rgb(58, 60, 64));
        if busy.is_some() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(50));
        }
        let locations = self
            .locations
            .take()
            .filter(|locations| locations.parameter_root == self.settings.parameter_root)
            .unwrap_or_else(|| Locations::load(&self.settings.parameter_root));

        let free = Rect::from_min_max(
            bounds.min + vec2(theme::MARGIN, self.bars[0] + 2.0 * theme::MARGIN),
            bounds.max - vec2(theme::MARGIN, self.bars[1] + 2.0 * theme::MARGIN),
        );
        match locations.field(&self.settings.location) {
            Ok(field) if free.is_positive() => {
                pitch(ui, free, field, &mut self.settings, open);
            }
            Ok(_) => {}
            Err(message) => {
                let text = format!("{}\n{message}", self.settings.location);
                centered(ui, free.center(), text, TextStyle::Body, theme::MUTED);
            }
        }
        self.locations = Some(locations);

        let top = theme::floating(ui, "line_up", bounds, Align2::CENTER_TOP, |ui| {
            ui.add_enabled_ui(open, |ui| self.line_up(ui, bounds.width() < theme::COMPACT));
        });
        let bottom = theme::floating(ui, "options", bounds, Align2::CENTER_BOTTOM, |ui| {
            let width = bounds.width() - 2.0 * (theme::MARGIN + 8.0);
            let glass = theme::glass();
            glass.show(ui, |ui| self.options(ui, width, busy)).inner
        });
        self.bars = [&top.response, &bottom.response].map(|bar| bar.rect.height());
        if let Some(message) = error {
            let anchor = Align2::CENTER_CENTER;
            let show = |ui: &mut Ui| theme::error(ui, message);
            if theme::floating(ui, "setup_error", bounds, anchor, show).inner {
                *error = None;
            }
        }
        bottom.inner
    }

    /// The fixture with a stepper for each team's size.
    fn line_up(&mut self, ui: &mut Ui, compact: bool) {
        ui.horizontal(|ui| {
            stepper(ui, TeamId::Hulks, &mut self.settings.robot_count);
            let [home, away] = [self.settings.robot_count, self.settings.opponent_count];
            theme::fixture(ui, &format!("{home} v {away}"), None, compact);
            stepper(ui, TeamId::Opponents, &mut self.settings.opponent_count);
        });
    }

    /// The match options and the start button, in cells whose size does not depend on their
    /// content.
    fn options(&mut self, ui: &mut Ui, width: f32, busy: Option<Busy>) -> bool {
        const GAP: f32 = 6.0;
        let columns = [6.0, 3.0]
            .into_iter()
            .find(|columns| width >= columns * (116.0 + GAP))
            .unwrap_or(2.0);
        let cell = (width - (columns - 1.0) * GAP) / columns;
        let cell = vec2(cell.min(158.0).floor(), 62.0);
        // The spare point keeps rounding from wrapping the last column.
        ui.set_width(columns * (cell.x + GAP) - GAP + 1.0);
        let settings = &mut self.settings;
        let locations = self.locations.as_mut().unwrap();
        let (size, radius) = match locations.field(&settings.location) {
            Ok(field) => (dimensions(field), Some(field.dimensions.ball_radius)),
            Err(_) => ("No such field".to_owned(), None),
        };
        let diameter = |radius: Option<f32>| {
            radius.map_or_else(String::new, |radius| format!("{:.1} cm", radius * 200.0))
        };
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::splat(GAP);
            if busy == Some(Busy::Starting) {
                ui.disable();
            }
            let (value, detail) = match settings.referee {
                RefereeMode::External => ("External", "GameController".to_owned()),
                RefereeMode::Automatic => ("Automatic", settings.competition.label()),
            };
            let referee = option(ui, cell, "Referee", value, &detail);
            menu(&referee, 300.0, false, |ui| referee_options(ui, settings));

            let field = option(ui, cell, "Field", &settings.location, &size);
            if field.clicked() {
                // Offer locations that were added or changed meanwhile.
                *locations = Locations::load(&settings.parameter_root);
            }
            menu(&field, 285.0, false, |ui| {
                let path = settings.environment_path();
                let available = path.is_file();
                ui.add_enabled_ui(available || settings.captured_environment, |ui| {
                    theme::toggle(
                        ui,
                        &mut settings.captured_environment,
                        "Captured surroundings",
                    )
                    .on_hover_text(path.display().to_string())
                    .on_disabled_hover_text(format!(
                        "Place a venue manifest at {}",
                        path.display()
                    ));
                });
                if settings.captured_environment {
                    theme::segments(
                        ui,
                        &mut settings.environment_renderer,
                        [
                            (EnvironmentRenderer::Wgpu, "wgpu".into()),
                            (EnvironmentRenderer::Bevy, "Bevy".into()),
                            (EnvironmentRenderer::Nyx, "Nyx".into()),
                        ],
                    );
                    ui.weak(settings.environment_renderer.label());
                }
                ui.separator();
                match &locations.fields {
                    Ok(fields) => {
                        for (location, field) in fields {
                            let size = field
                                .as_ref()
                                .map_or_else(|_| "Invalid".to_owned(), dimensions);
                            if theme::choice(ui, settings.location == *location, location, &size)
                                .clicked()
                            {
                                settings.location.clone_from(location);
                                if !settings.environment_path().is_file() {
                                    settings.captured_environment = false;
                                }
                                ui.close();
                            }
                        }
                    }
                    Err(error) => {
                        ui.colored_label(theme::RED, format!("{error:#}"));
                    }
                }
            });

            let size = |ball: BallSize| diameter(ball.radius().or(radius));
            let (value, detail) = (settings.ball.label(), size(settings.ball));
            let ball = option(ui, cell, "Ball", value, &detail);
            menu(&ball, 240.0, true, |ui| {
                for ball in BallSize::ALL {
                    if theme::choice(ui, settings.ball == ball, ball.label(), &size(ball))
                        .on_hover_text(ball.division().unwrap_or("The ball of the chosen field"))
                        .clicked()
                    {
                        settings.ball = ball;
                    }
                }
            });

            let nodes = format!("{} nodes", settings.profile.nodes().count());
            let profile = option(ui, cell, "Profile", settings.profile.summary(), &nodes);
            menu(&profile, 300.0, false, |ui| {
                profile_options(ui, &mut settings.profile)
            });

            let (value, detail) = if settings.mcap_enabled {
                ("MCAP", "Every robot")
            } else {
                ("Logs only", "No replay")
            };
            let recording = option(ui, cell, "Recording", value, detail);
            menu(&recording, 330.0, false, |ui| {
                recording_options(ui, settings)
            });

            let icon = icons::ICON_PLAY_ARROW.codepoint;
            let (label, text) = match busy {
                Some(Busy::Starting) => ("Starting…", "Starting…".to_owned()),
                Some(Busy::Saving) => ("Saving…", "Saving…".to_owned()),
                None if cell.x < 140.0 => ("Start match", format!("{icon} Start")),
                None => ("Start match", theme::icon_label(icon, "Start match", false)),
            };
            if busy.is_some() {
                ui.disable();
            }
            let text = RichText::new(text).font(theme::display(22.0));
            theme::primary(ui, text, label, cell, 8).clicked()
        })
        .inner
    }
}

fn dimensions(field: &FieldConfiguration) -> String {
    let meters = |value: f32| (value * 100.0).round() / 100.0;
    let FieldDimensions { length, width, .. } = field.dimensions;
    format!("{} × {} m", meters(length), meters(width))
}

/// How many players per team the referee admits; the others start as substitutes.
fn admitted(settings: &Settings) -> u8 {
    match settings.referee {
        RefereeMode::Automatic => settings.competition.players(),
        RefereeMode::External => MAX_PLAYERS,
    }
}

fn stepper(ui: &mut Ui, team: TeamId, count: &mut u8) {
    let name = autoref::name(team);
    let current = *count;
    for (icon, verb, enabled, next) in [
        (
            icons::ICON_REMOVE,
            "Fewer",
            current > minimum(team),
            current.saturating_sub(1),
        ),
        (icons::ICON_ADD, "More", current < MAX_PLAYERS, current + 1),
    ] {
        let button = egui::Button::new(icon.codepoint)
            .fill(theme::INK.gamma_multiply(0.86))
            .min_size(vec2(34.0, 44.0));
        let label = format!("{verb} {name}");
        let response = ui.add_enabled(enabled, button).on_hover_text(&label);
        response.widget_info(|| WidgetInfo::labeled(Role::Button, enabled, &label));
        if response.clicked() {
            *count = next;
        }
    }
}

/// A match option showing its current value.
fn option(ui: &mut Ui, size: Vec2, title: &str, value: &str, detail: &str) -> Response {
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let open = egui::Popup::is_id_open(ui.ctx(), egui::Popup::default_response_id(&response));
    let visuals = if open {
        &ui.visuals().widgets.open
    } else {
        ui.style().interact(&response)
    };
    ui.painter().rect_filled(rect, 8.0, visuals.weak_bg_fill);
    let small = TextStyle::Small.resolve(ui.style());
    let heading = title.to_uppercase();
    for (y, text, font, color) in [
        (6.0, heading.as_str(), theme::display(13.0), theme::MUTED),
        (20.0, value, theme::display(20.0), theme::CHALK),
        (43.0, detail, small, theme::MUTED),
    ] {
        let position = rect.min + vec2(10.0, y);
        theme::line(ui, position, text, font, color, size.x - 20.0);
    }
    let label = format!("{title}: {value}");
    response.widget_info(|| WidgetInfo::labeled(Role::Button, ui.is_enabled(), &label));
    response.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// The choices of an option, above it. Their height must not depend on the selection, or the
/// menu would move below the pointer.
fn menu(option: &Response, width: f32, close: bool, choices: impl FnOnce(&mut Ui)) {
    egui::Popup::menu(option)
        .align(egui::RectAlign::TOP_START)
        .align_alternatives(&[egui::RectAlign::TOP_END, egui::RectAlign::BOTTOM_START])
        .gap(14.0)
        .width(width)
        .close_behavior(if close {
            egui::PopupCloseBehavior::CloseOnClick
        } else {
            egui::PopupCloseBehavior::CloseOnClickOutside
        })
        .show(|ui| {
            ui.set_width(width);
            // Menus otherwise shrink their buttons' padding.
            ui.spacing_mut().button_padding = vec2(8.0, 6.0);
            ui.spacing_mut().item_spacing.y = 4.0;
            // Areas are otherwise at most 400 points high.
            ui.set_max_height(ui.ctx().content_rect().height() * 0.7);
            egui::ScrollArea::vertical().show(ui, choices);
        });
}

fn referee_options(ui: &mut Ui, settings: &mut Settings) {
    ui.label(theme::heading("Referee"));
    theme::segments(
        ui,
        &mut settings.referee,
        [
            (RefereeMode::External, "GameController".to_owned()),
            (RefereeMode::Automatic, "Automatic".to_owned()),
        ],
    );
    let automatic = settings.referee == RefereeMode::Automatic;
    let competition = &mut settings.competition;
    ui.add_enabled_ui(automatic, |ui| {
        ui.add_space(6.0);
        ui.label(theme::heading("Division"));
        theme::segments(
            ui,
            &mut competition.division,
            Division::ALL.map(|division| (division, division.label().to_owned())),
        );
        let levels = [(false, "Foundation"), (true, "Advanced")].map(|(advanced, label)| {
            let players = Competition {
                advanced,
                ..*competition
            }
            .players();
            (advanced, format!("{label}, {players} v {players}"))
        });
        theme::segments(ui, &mut competition.advanced, levels);
    });
}

fn recording_options(ui: &mut Ui, settings: &mut Settings) {
    theme::toggle(ui, &mut settings.mcap_enabled, "Record MCAP")
        .on_hover_text("Topics of every robot for replay. Without it, simulation runs faster.");
    for (label, path) in [
        ("Parameters", &mut settings.parameter_root),
        ("Motion models", &mut settings.model_directory),
        ("Environment directory", &mut settings.environment_directory),
    ] {
        ui.add_space(4.0);
        ui.label(theme::heading(label));
        let mut text = path.to_string_lossy().into_owned();
        let edit = egui::TextEdit::singleline(&mut text)
            .desired_width(f32::INFINITY)
            .margin(egui::Margin::symmetric(8, 6));
        if ui.add(edit).changed() {
            *path = text.into();
        }
    }
}

/// The estimators as switches, each with the nodes that it launches for every robot.
fn profile_options(ui: &mut Ui, profile: &mut Profile) {
    ui.label(theme::heading("Robots estimate"));
    let mut estimators = profile.estimators();
    let [ball, body, position] = [
        &mut estimators.filtering,
        &mut estimators.body_state,
        &mut estimators.localization,
    ];
    for (on, label, nodes) in [
        (ball, "Ball and obstacles", profiles::FILTERING),
        (body, "Body and odometry", profiles::BODY_STATE),
        (position, "Position on the field", profiles::LOCALIZATION),
    ] {
        theme::toggle(ui, on, label)
            .on_hover_text("When off, the simulator supplies exact values instead.");
        // The names keep their place, so that switching moves nothing.
        let color = if *on { theme::CHALK } else { theme::MUTED };
        let names: Vec<_> = nodes.iter().map(|node| node.name).collect();
        let names = RichText::new(names.join(", ")).small().color(color);
        ui.add_space(-8.0);
        egui::Frame::new()
            .inner_margin(egui::Margin::symmetric(10, 0))
            .show(ui, |ui| {
                // Menus justify their content.
                ui.with_layout(egui::Layout::top_down(egui::Align::Min), |ui| {
                    ui.label(names)
                });
            });
        ui.add_space(6.0);
    }
    *profile = Profile::from_estimators(estimators);

    let count = profiles::COMMON.len() + profiles::NETWORK.len();
    let info = icons::ICON_INFO.codepoint;
    theme::fact(ui, "Always running", &format!("{count} nodes  {info}")).on_hover_ui(|ui| {
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 20.0;
            for (title, nodes) in [
                ("Behavior, motion and inputs", profiles::COMMON),
                ("Communication", profiles::NETWORK),
            ] {
                ui.vertical(|ui| {
                    ui.label(theme::heading(title));
                    for node in nodes {
                        ui.label(RichText::new(node.name).small());
                    }
                });
            }
        });
    });
}

/// The field from above with the spawn slots of both teams. Clicking a slot sets how many
/// players start; clicking the last player removes it.
fn pitch(
    ui: &mut Ui,
    free: Rect,
    field: &FieldConfiguration,
    settings: &mut Settings,
    enabled: bool,
) {
    let dimensions = &field.dimensions;
    let goal_depth = dimensions.goal_depth;
    // Grass around the lines, as far as goals and players need it.
    let verge = vec2(dimensions.border_strip_width.max(goal_depth + 0.4), 1.1);
    let extent = vec2(dimensions.length, dimensions.width) + 2.0 * verge;
    let scale = (free.size() / extent).min_elem();
    let rect = Rect::from_center_size(free.center(), extent * scale);
    let at = |x: f32, y: f32| rect.center() + vec2(x, -y) * scale;
    let area = |x0: f32, y0: f32, x1: f32, y1: f32| Rect::from_two_pos(at(x0, y0), at(x1, y1));
    let painter = ui.painter().clone();
    let width = (dimensions.line_width * scale).max(1.0);
    let line = Stroke::new(width, theme::CHALK.gamma_multiply(0.9));
    let (half_length, half_width) = (dimensions.length / 2.0, dimensions.width / 2.0);

    let round = verge.min_elem() * scale;
    let kerb = Stroke::new(3.0, Color32::from_gray(150));
    painter.rect_stroke(rect, round, kerb, StrokeKind::Outside);
    painter.rect_filled(rect, round, Color32::from_rgb(38, 100, 54));
    let mut stripes = stripe_edges(dimensions);
    stripes.push(half_length + verge.x);
    for (index, stripe) in stripes.windows(2).enumerate() {
        // Shades alternate across the halfway line, so each one is light in only one half.
        let side = if index % 2 == 0 { 1.0 } else { -1.0 };
        let edge = half_width + verge.y;
        let stripe = area(side * stripe[0], -edge, side * stripe[1], edge);
        // Clipping the whole lawn keeps its round corners.
        painter
            .with_clip_rect(stripe.intersect(painter.clip_rect()))
            .rect_filled(rect, round, Color32::from_rgb(46, 114, 62));
    }
    let boundary = area(-half_length, -half_width, half_length, half_width);
    painter.rect_stroke(boundary, 0, line, StrokeKind::Middle);
    painter.line_segment([at(0.0, -half_width), at(0.0, half_width)], line);
    let circle = dimensions.center_circle_diameter / 2.0 * scale;
    painter.circle_stroke(at(0.0, 0.0), circle, line);
    let ball = (dimensions.ball_radius * scale).max(3.0);
    painter.circle_filled(at(0.0, 0.0), ball, theme::CHALK);
    let inside = painter.with_clip_rect(boundary.intersect(painter.clip_rect()));
    for sign in [-1.0, 1.0] {
        // Points relative to the middle of this goal line, towards the center.
        let from_goal = |x: f32, y: f32| at(sign * (half_length - x), y);
        let area = |x0, y0, x1, y1| Rect::from_two_pos(from_goal(x0, y0), from_goal(x1, y1));
        for (length, width) in [
            (
                dimensions.penalty_area_length,
                dimensions.penalty_area_width,
            ),
            (
                dimensions.goal_box_area_length,
                dimensions.goal_box_area_width,
            ),
        ] {
            let area = area(0.0, -width / 2.0, length, width / 2.0);
            painter.rect_stroke(area, 0, line, StrokeKind::Middle);
        }
        let marker = (dimensions.penalty_marker_size / 2.0 * scale).max(1.5);
        let position = from_goal(dimensions.penalty_marker_distance, 0.0);
        painter.circle_filled(position, marker, theme::CHALK);
        for y in [-half_width, half_width] {
            let radius = dimensions.corner_arc_radius * scale - line.width / 2.0;
            inside.circle_stroke(from_goal(0.0, y), radius, line);
        }
        let half_goal = dimensions.goal_inner_width / 2.0;
        let net = Stroke::new(1.0, theme::CHALK.gamma_multiply(0.35));
        for step in 1..12 {
            let y = half_goal * (step as f32 / 6.0 - 1.0);
            painter.line_segment([from_goal(0.0, y), from_goal(-goal_depth, y)], net);
        }
        for step in 1..4 {
            let x = -goal_depth * step as f32 / 4.0;
            painter.line_segment([from_goal(x, -half_goal), from_goal(x, half_goal)], net);
        }
        let frame = Stroke::new(line.width.max(2.0), theme::CHALK);
        let goal = area(0.0, -half_goal, -goal_depth, half_goal);
        painter.rect_stroke(goal, 2, frame, StrokeKind::Middle);
    }

    let admitted = admitted(settings);
    if settings.robot_count.max(settings.opponent_count) > admitted {
        let text = format!("Only {admitted} per team may play. The others start on the bench.");
        let position = at(0.0, half_width + verge.y / 2.0);
        centered(ui, position, text, TextStyle::Small, theme::AMBER);
    }
    let size = (0.62 * scale).clamp(20.0, 38.0);
    for team in TeamId::ALL {
        for index in 0..MAX_PLAYERS {
            let pose =
                team::on_field_side(team::spawn_pose(dimensions, index), team.default_away());
            let center = at(pose.translation.x, -pose.translation.z);
            let count = settings.count(team);
            let color = (index < *count).then(|| {
                let bench = if index >= admitted { 0.55 } else { 0.0 };
                theme::team_color(team).lerp_to_gamma(theme::INK, bench)
            });
            let response = slot(ui, center, size, (team, index + 1), color, enabled);
            if response.clicked() {
                let removes = index + 1 == *count;
                *count = (index + u8::from(!removes)).max(minimum(team));
            }
        }
    }
}

fn centered(ui: &Ui, position: Pos2, text: String, style: TextStyle, color: Color32) {
    let font = style.resolve(ui.style());
    ui.painter()
        .text(position, Align2::CENTER_CENTER, text, font, color);
}

/// A player's place, filled with the jersey's `color` when it starts.
fn slot(
    ui: &mut Ui,
    center: Pos2,
    size: f32,
    (team, number): (TeamId, u8),
    color: Option<Color32>,
    enabled: bool,
) -> Response {
    let mut rect = Rect::from_center_size(center, Vec2::splat(size));
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let response = ui.interact(rect, ui.scope_id().with((team, number)), sense);
    if response.hovered() && enabled {
        rect = rect.expand(2.0);
    }
    let painter = ui.painter();
    if let Some(color) = color {
        theme::jersey_badge(painter, rect, color, &number.to_string());
    } else {
        let (fill, white) = (Color32::from_black_alpha(60), Color32::from_white_alpha);
        let edge = Stroke::new(1.0, white(90));
        painter.rect(rect.shrink(2.0), 6.0, fill, edge, StrokeKind::Inside);
        let font = theme::display(size * 0.6);
        painter.text(center, Align2::CENTER_CENTER, number, font, white(140));
    }
    if response.has_focus() {
        let focus = Stroke::new(2.0, theme::AMBER);
        painter.rect_stroke(rect, 6.0, focus, StrokeKind::Outside);
    }
    let label = format!("{} {number}", autoref::name(team));
    response.widget_info(|| WidgetInfo::selected(Role::CheckBox, enabled, color.is_some(), &label));
    response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(label)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capture_is_opt_in_and_resolves_against_the_current_field() {
        let mut settings: Settings = serde_json::from_str("{}").unwrap();
        assert_eq!(settings.environment(), None);
        settings.captured_environment = true;
        settings.location = "leipzig".into();
        let saved: Settings =
            serde_json::from_value(serde_json::to_value(&settings).unwrap()).unwrap();
        assert_eq!(
            saved.environment(),
            Some((
                settings.environment_directory.join("leipzig.json"),
                EnvironmentRenderer::Wgpu
            ))
        );
    }

    #[test]
    fn settings_survive_serialization() {
        for bits in 0..8 {
            let settings = Settings {
                profile: Profile::from_estimators(crate::Estimators {
                    filtering: bits & 1 != 0,
                    body_state: bits & 2 != 0,
                    localization: bits & 4 != 0,
                }),
                competition: Competition {
                    division: Division::Middle,
                    advanced: false,
                },
                ball: BallSize::Size4,
                mcap_enabled: bits & 1 != 0,
                reduced_graphics: (bits & 1 != 0).then_some(bits & 2 != 0),
                ..Settings::default()
            };
            let value = serde_json::to_value(&settings).unwrap();
            let saved: Settings = serde_json::from_value(value.clone()).unwrap();
            assert_eq!(serde_json::to_value(saved).unwrap(), value);
        }
    }

    /// The setup screen with its latest frame.
    struct Screen {
        context: egui::Context,
        setup: Setup,
        output: egui::FullOutput,
    }
    impl Screen {
        fn frame(&mut self, events: Vec<egui::Event>) {
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1200.0, 900.0))),
                events,
                ..Default::default()
            };
            self.output = self.context.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| self.setup.ui(ui, None, &mut None));
            });
        }

        /// Where the text that starts with `label` is.
        fn position(&self, label: &str) -> Pos2 {
            let position = self
                .output
                .shapes
                .iter()
                .find_map(|shape| match &shape.shape {
                    egui::Shape::Text(text) if text.galley.text().starts_with(label) => {
                        Some(text.pos)
                    }
                    _ => None,
                });
            position.unwrap_or_else(|| panic!("missing {label}"))
        }

        /// Click the text that starts with `label` and settle.
        fn click(&mut self, label: &str) {
            let pos = self.position(label) + vec2(8.0, 8.0);
            let button = |pressed| egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            };
            self.frame(vec![
                egui::Event::PointerMoved(pos),
                button(true),
                button(false),
            ]);
            self.frame(vec![]);
            self.frame(vec![]);
        }
    }

    #[test]
    fn choices_update_the_settings_without_moving_anything() {
        let context = egui::Context::default();
        egui_material_icons::initialize(&context);
        context.global_style_mut(|style| style.animation_time = 0.0);
        let mut screen = Screen {
            context,
            setup: Setup::new(Settings::default()),
            output: Default::default(),
        };
        for _ in 0..4 {
            screen.frame(vec![]);
        }
        let bar = |screen: &Screen| {
            ["REFEREE", "FIELD", "BALL", "RECORDING"].map(|label| screen.position(label))
        };
        let before = bar(&screen);
        // The menu stays open and in place while estimators are combined.
        screen.click("PROFILE");
        let menu = screen.position("Ball and obstacles");
        screen.click("Ball and obstacles");
        assert_eq!(screen.setup.settings.profile, Profile::Filtering);
        screen.click("Position on the field");
        assert!(matches!(screen.setup.settings.profile, Profile::Custom(_)));
        screen.click("Body and odometry");
        assert_eq!(screen.setup.settings.profile, Profile::Localization);
        assert_eq!(screen.position("Ball and obstacles"), menu);
        screen.position("32 nodes");
        screen.position("localization_3d");
        assert_eq!(bar(&screen), before);

        screen.click("REFEREE");
        let menu = screen.position("DIVISION");
        screen.click("Automatic");
        screen.click("Foundation");
        assert_eq!(screen.setup.settings.referee, RefereeMode::Automatic);
        assert_eq!(screen.setup.settings.competition.players(), 3);
        assert_eq!(screen.position("DIVISION"), menu);
        assert_eq!(bar(&screen), before);

        // Slot 4 fields players 1 to 4; clicking the last player removes it again.
        screen.click("REFEREE");
        screen.click("4");
        assert_eq!(screen.setup.settings.robot_count, 4);
        screen.click("4");
        assert_eq!(screen.setup.settings.robot_count, 3);
    }
}
