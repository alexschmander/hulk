//! The same scoreboard, referee controls and docked desk in both Twix modes.
//! The caller owns action legality, command delivery and decision arrival times.
use egui::{
    Color32, CornerRadius, Margin, Rect, Response, RichText, Role, Sense, Stroke, Ui, WidgetInfo,
};
use egui_material_icons::icons;
use simulator_protocol::{
    RobotId, TeamId, robot_namespace,
    scene::{Decision, Penalty, Referee, RefereeCall as Call, Restart},
};
use std::time::Duration;

pub trait Controls {
    fn editable(&self) -> bool;
    fn allowed(&mut self, call: Call) -> bool;
    fn submit(&mut self, call: Call);
    fn help(&self, call: Call, allowed: bool) -> String;
    fn decision_age(&self, index: usize) -> Duration;
}

pub struct Desk<'a> {
    pub game: &'a Referee,
    pub controls: &'a mut dyn Controls,
}

pub fn name(team: TeamId) -> &'static str {
    match team {
        TeamId::Hulks => "HULKs",
        TeamId::Opponents => "Opponents",
    }
}

pub fn short(id: RobotId) -> String {
    let team = match id.team {
        TeamId::Hulks => "H",
        TeamId::Opponents => "O",
    };
    format!("{team}{}", id.number)
}

/// How long a new decision stays marked in the log and the scene.
const FRESH: Duration = Duration::from_millis(2500);

/// Jersey colors from the embedded controller's team parameters: HULKs blue, opponents red.
pub fn team_color(visuals: &egui::Visuals, team: TeamId) -> Color32 {
    match (team, visuals.dark_mode) {
        (TeamId::Hulks, true) => Color32::from_rgb(92, 168, 255),
        (TeamId::Hulks, false) => Color32::from_rgb(25, 103, 210),
        (TeamId::Opponents, true) => Color32::from_rgb(255, 112, 112),
        (TeamId::Opponents, false) => Color32::from_rgb(200, 48, 48),
    }
}

/// The GameController's lamp: green while the ball is in play, amber while robots position.
fn state_color(visuals: &egui::Visuals, game: &Referee) -> Color32 {
    let dark = visuals.dark_mode;
    if game.stopped {
        visuals.error_fg_color
    } else {
        match game.state.as_str() {
            "Playing" if dark => Color32::from_rgb(76, 195, 138),
            "Playing" => Color32::from_rgb(28, 138, 82),
            "Ready" | "Set" | "Timeout" if dark => Color32::from_rgb(232, 176, 74),
            "Ready" | "Set" | "Timeout" => Color32::from_rgb(168, 112, 0),
            _ => visuals.weak_text_color(),
        }
    }
}

/// Score, period, match clock, state and restart, followed by the match controls.
pub fn match_strip(ui: &mut Ui, desk: &mut Desk<'_>, open: &mut bool, compact: bool) {
    let game = desk.game;
    ui.horizontal_wrapped(|ui| {
        score_bug(ui, game);
        ui.add_space(6.0);
        let break_time = game.phase == "Halftime";
        ui.weak(&game.phase);
        ui.label(RichText::new(&game.clock).monospace().size(15.0).strong())
            .on_hover_text(if break_time {
                "Time until the second half"
            } else {
                "Match time remaining; it runs with simulation time"
            });
        if !break_time {
            ui.add_space(6.0);
            state_lamp(ui, game, compact);
        }
        // Preserve the desk label longer than the call labels. The remaining
        // width depends on the restart and its clock, not just the pane size.
        let room = ui.available_size_before_wrap().x;
        let compact_desk = compact || room < 205.0;
        let compact_calls = compact_desk || room < 405.0;
        let width = if compact_desk {
            120.0
        } else if compact_calls {
            205.0
        } else {
            405.0
        };
        crate::trailing(ui, width, |ui| {
            let toggle = ui
                .add(
                    egui::Button::selectable(
                        *open,
                        if compact_desk {
                            icons::ICON_VIEW_SIDEBAR.codepoint.to_owned()
                        } else {
                            format!("{} Referee desk", icons::ICON_VIEW_SIDEBAR.codepoint)
                        },
                    )
                    .shortcut_text(if compact_desk { "" } else { "R" }),
                )
                .on_hover_text("Team and player calls with the decision log (R)");
            toggle.widget_info(|| {
                WidgetInfo::selected(Role::Button, true, *open, "Referee desk (R)")
            });
            if toggle.clicked() {
                *open = !*open;
            }
            if let Some(next) = game.next {
                call_button(ui, desk, next, compact_calls, Some("N"));
            }
            let stop = if game.stopped {
                Call::ResumePlay
            } else {
                Call::StopPlay
            };
            call_button(ui, desk, stop, compact_calls, Some("Shift+Space"));
        });
    });
}

/// Team names flank the score; their color rails are the jersey colors robots see.
fn score_bug(ui: &mut Ui, game: &Referee) {
    let visuals = ui.visuals().clone();
    egui::Frame::new()
        .fill(visuals.extreme_bg_color)
        .stroke(visuals.widgets.noninteractive.bg_stroke)
        .corner_radius(4)
        .inner_margin(Margin::symmetric(3, 2))
        .show(ui, |ui| {
            ui.spacing_mut().item_spacing.x = 7.0;
            ui.horizontal(|ui| {
                let rail = |ui: &mut Ui, team: TeamId| {
                    let (rect, _) = ui.allocate_exact_size(egui::vec2(4.0, 22.0), Sense::hover());
                    ui.painter().rect_filled(
                        rect,
                        CornerRadius::same(2),
                        team_color(&visuals, team),
                    );
                };
                let team_name = |ui: &mut Ui, team: TeamId| {
                    let kicking = game.kicking == Some(team) && game.phase != "Shootout";
                    let label = ui.label(RichText::new(name(team)).strong());
                    if kicking {
                        let (rect, response) =
                            ui.allocate_exact_size(egui::vec2(8.0, 8.0), Sense::hover());
                        ui.painter()
                            .circle_filled(rect.center(), 3.5, visuals.strong_text_color());
                        response.on_hover_text(kicking_role(game));
                    }
                    label
                };
                rail(ui, TeamId::Hulks);
                team_name(ui, TeamId::Hulks);
                ui.label(
                    RichText::new(format!("{}  :  {}", game.score[0], game.score[1]))
                        .size(19.0)
                        .strong()
                        .color(visuals.strong_text_color()),
                );
                team_name(ui, TeamId::Opponents);
                rail(ui, TeamId::Opponents);
            });
        })
        .response
        .widget_info(|| {
            WidgetInfo::labeled(
                Role::Label,
                true,
                format!("HULKs {}, Opponents {}", game.score[0], game.score[1]),
            )
        });
}

fn kicking_role(game: &Referee) -> &'static str {
    if game.set_play == "Kickoff" || matches!(game.state.as_str(), "Initial" | "Timeout") {
        "kicks off"
    } else {
        "takes the restart"
    }
}

fn state_lamp(ui: &mut Ui, game: &Referee, compact: bool) {
    let color = state_color(ui.visuals(), game);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.5, color);
    let state = if game.stopped {
        "Stopped"
    } else {
        match game.state.as_str() {
            "Initial" => "Initial",
            "Ready" => "Ready",
            "Set" => "Set",
            "Playing" => "Playing",
            "Finished" if game.phase == "1st half" => "Half finished",
            "Finished" => "Full time",
            "Timeout" => "Timeout",
            state => state,
        }
    };
    let label = ui
        .label(RichText::new(state).color(color).strong())
        .on_hover_text(if game.stopped {
            "A referee stopped play; robots must stand still until it resumes"
        } else {
            "GameController state sent to every robot"
        });
    let secondary = game
        .secondary_clock
        .as_ref()
        .filter(|_| game.state != "Initial");
    if !game.set_play.is_empty() && game.set_play != "Open play" {
        let restart = &game.set_play;
        let description = match game.kicking {
            Some(side) => format!("{restart} for {}", name(side)),
            None => format!("Neutral {}", restart.to_lowercase()),
        };
        let reserve =
            if compact { 120.0 } else { 205.0 } + if secondary.is_some() { 50.0 } else { 0.0 };
        let galley = ui.painter().layout_no_wrap(
            description,
            egui::TextStyle::Body.resolve(ui.style()),
            ui.visuals().text_color(),
        );
        if ui.available_size_before_wrap().x
            >= reserve + galley.size().x + ui.spacing().item_spacing.x
        {
            ui.label(galley);
        } else {
            label.on_hover_text(galley.text());
        }
    }
    if let Some(clock) = secondary {
        ui.label(RichText::new(clock).monospace().weak())
            .on_hover_text(match game.state.as_str() {
                "Ready" => "Time left to reach positions",
                "Timeout" => "Time left in the timeout",
                _ => "Time left for the restart",
            });
    }
}

/// A button for one call, disabled with the core's reason when it is not allowed now.
fn call_button(
    ui: &mut Ui,
    desk: &mut Desk<'_>,
    call: Call,
    compact: bool,
    shortcut: Option<&str>,
) -> Response {
    let allowed = desk.controls.editable() && desk.controls.allowed(call);
    let icon = match call {
        Call::StopPlay => Some(icons::ICON_BACK_HAND.codepoint),
        Call::ResumePlay => Some(icons::ICON_PLAY_ARROW.codepoint),
        Call::Whistle => Some(icons::ICON_SPORTS.codepoint),
        Call::Kickoff | Call::Set | Call::BallFree | Call::SecondHalf => {
            Some(icons::ICON_SKIP_NEXT.codepoint)
        }
        _ => None,
    };
    let label = call.label();
    let text = match (icon, compact) {
        (Some(icon), true) => icon.to_owned(),
        (Some(icon), false) => format!("{icon} {label}"),
        (None, _) => label.to_owned(),
    };
    let mut button = egui::Button::new(text);
    if call == Call::ResumePlay {
        // A stopped match needs attention; make its way out the obvious action.
        button = button.fill(ui.visuals().selection.bg_fill);
    }
    if let Some(shortcut) = shortcut.filter(|_| !compact) {
        button = button.shortcut_text(RichText::new(shortcut).weak());
    }
    let mut hint = desk.controls.help(call, allowed);
    if let Some(shortcut) = shortcut {
        hint.push_str(&format!(" ({shortcut})"));
    }
    let response = ui.add_enabled(allowed, button);
    let response = if allowed {
        response.on_hover_text(hint)
    } else {
        response.on_disabled_hover_text(hint)
    };
    response.widget_info(|| WidgetInfo::labeled(Role::Button, allowed, label));
    if response.clicked() {
        desk.controls.submit(call);
    }
    response
}

/// The desk lists every match, team and player call next to the decision log.
/// Returns a player the operator selected.
pub fn contents(
    ui: &mut Ui,
    desk: &mut Desk<'_>,
    robots: &[RobotId],
    selected: Option<RobotId>,
) -> Option<RobotId> {
    let mut select = None;
    ui.spacing_mut().item_spacing.y = 6.0;
    ui.horizontal(|ui| {
        ui.label(RichText::new("Match").strong());
        crate::trailing(ui, 150.0, |ui| {
            let mut automatic = desk.game.enabled;
            if ui
                .add_enabled(
                    desk.controls.editable(),
                    egui::Checkbox::new(&mut automatic, "Automatic calls"),
                )
                .on_hover_text(
                    "Judge goals, exits, positioning and stuck play from physics.\n\
                     Off keeps penalty handling and the network roundtrip for manual calls.",
                )
                .changed()
            {
                desk.controls.submit(Call::Enable(automatic));
            }
        });
    });
    ui.horizontal_wrapped(|ui| {
        let game = desk.game;
        let stop = if game.stopped {
            Call::ResumePlay
        } else {
            Call::StopPlay
        };
        let next = game.next;
        call_button(ui, desk, stop, false, None);
        if let Some(next) = next {
            call_button(ui, desk, next, false, None);
        }
    });
    ui.horizontal_wrapped(|ui| {
        for call in [
            Call::DroppedBall,
            Call::FinishHalf,
            Call::AddMinute,
            Call::RefereeTimeout,
        ] {
            call_button(ui, desk, call, false, None);
        }
    });
    for team in TeamId::ALL {
        ui.add_space(8.0);
        team_section(ui, desk, team, robots, selected, &mut select);
    }
    ui.add_space(8.0);
    ui.label(RichText::new("Decisions").strong());
    log(ui, desk);
    select
}

fn team_section(
    ui: &mut Ui,
    desk: &mut Desk<'_>,
    team: TeamId,
    robots: &[RobotId],
    selected: Option<RobotId>,
    select: &mut Option<RobotId>,
) {
    let color = team_color(ui.visuals(), team);
    let top = ui.cursor().top();
    let left = ui.cursor().left();
    let inner = ui
        .horizontal(|ui| {
            ui.add_space(10.0);
            ui.label(RichText::new(name(team)).strong().color(color))
                .on_hover_text(format!(
                    "{} messages left",
                    desk.game.budgets[usize::from(team == TeamId::Opponents)]
                ));
            let game = desk.game;
            if game.kicking == Some(team) && game.phase != "Shootout" {
                ui.weak(kicking_role(game));
            }
            crate::trailing(ui, 130.0, |ui| {
                award_menu(ui, desk, team);
                call_button(ui, desk, Call::Goal(team), false, None);
            });
        })
        .response;
    let mut bottom = inner.rect.bottom();
    let mut players: Vec<_> = robots
        .iter()
        .filter(|id| id.team == team)
        .copied()
        .collect();
    players.sort();
    if players.is_empty() {
        ui.horizontal(|ui| {
            ui.add_space(10.0);
            ui.weak("No players on the field");
        });
    }
    for id in players {
        let row = ui.horizontal(|ui| {
            ui.add_space(10.0);
            let badge = badge(ui, id, selected == Some(id));
            if let Some((_, tick)) = desk.game.returns.iter().find(|(robot, _)| *robot == id) {
                badge
                    .clone()
                    .on_hover_text(format!("Last GameController return at tick {tick}"));
            }
            if badge.clicked() {
                *select = Some(id);
            }
            penalty_status(ui, desk.game, id);
            crate::trailing(ui, 110.0, |ui| {
                penalty_menu(ui, desk, id, true);
                release_button(ui, desk, id);
            });
        });
        bottom = row.response.rect.bottom();
    }
    // The team's rail ties its calls and players together.
    ui.painter().rect_filled(
        Rect::from_min_max(egui::pos2(left, top), egui::pos2(left + 3.0, bottom)),
        CornerRadius::same(1),
        color,
    );
}

fn award_menu(ui: &mut Ui, desk: &mut Desk<'_>, team: TeamId) {
    let response = ui.menu_button("Award", |ui| {
        for set_play in Restart::ALL {
            if call_button(ui, desk, Call::Restart(team, set_play), false, None).clicked() {
                ui.close();
            }
        }
        ui.separator();
        if call_button(ui, desk, Call::Timeout(team), false, None).clicked() {
            ui.close();
        }
    });
    response
        .response
        .on_hover_text(format!("Award a restart or timeout to {}", name(team)));
}

/// Robot badge as in the scene; clicking selects the robot in Twix.
fn badge(ui: &mut Ui, id: RobotId, selected: bool) -> Response {
    let size = egui::vec2(30.0, 20.0);
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let visuals = ui.visuals();
    let color = team_color(visuals, id.team);
    let painter = ui.painter();
    painter.rect_filled(rect, CornerRadius::same(4), color.gamma_multiply(0.22));
    painter.rect_stroke(
        rect,
        CornerRadius::same(4),
        Stroke::new(1.0, color),
        egui::StrokeKind::Inside,
    );
    if selected || response.has_focus() {
        painter.rect_stroke(
            rect.expand(2.0),
            CornerRadius::same(6),
            visuals.selection.stroke,
            egui::StrokeKind::Outside,
        );
    }
    painter.text(
        rect.center(),
        egui::Align2::CENTER_CENTER,
        short(id),
        egui::FontId::proportional(13.0),
        visuals.strong_text_color(),
    );
    let response = response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(format!("Select {} in Twix", robot_namespace(id)));
    response.widget_info(|| WidgetInfo::selected(Role::Button, true, selected, short(id)));
    response
}

/// A player's current penalty and the time it still has to serve.
fn penalty_status(ui: &mut Ui, game: &Referee, id: RobotId) {
    let Some(player) = game.penalties.iter().find(|penalty| penalty.id == id) else {
        return;
    };
    let color = if player.label == "Sent off" {
        ui.visuals().error_fg_color
    } else {
        ui.visuals().warn_fg_color
    };
    ui.colored_label(color, &player.label);
    if let Some(clock) = &player.clock {
        ui.label(RichText::new(clock).monospace().weak())
            .on_hover_text("Penalty time left while in Ready or Playing");
    } else if !matches!(player.label.as_str(), "Sent off" | "Substitute") {
        ui.weak("leaving").on_hover_text(
            "The referee moves the robot beside the field, then starts its penalty time",
        );
    }
}

pub fn player_calls(ui: &mut Ui, desk: &mut Desk<'_>, id: RobotId) {
    penalty_status(ui, desk.game, id);
    penalty_menu(ui, desk, id, false);
    release_button(ui, desk, id);
}

/// Penalty calls for one player; calls the core refuses now stay visible but disabled.
fn penalty_menu(ui: &mut Ui, desk: &mut Desk<'_>, id: RobotId, compact: bool) {
    let text = if compact {
        icons::ICON_GAVEL.codepoint.to_owned()
    } else {
        format!("{} Penalize", icons::ICON_GAVEL.codepoint)
    };
    // Cards stay possible for every player still in the match.
    let open = desk.controls.editable()
        && !desk.game.penalties.iter().any(|entry| {
            entry.id == id && matches!(entry.label.as_str(), "Sent off" | "Substitute")
        });
    ui.add_enabled_ui(open, |ui| {
        ui.menu_button(text, |ui| {
            ui.label(RichText::new(format!("Penalize {}", short(id))).strong());
            for call in Penalty::ALL {
                if call == Penalty::Caution {
                    ui.separator();
                }
                if call_button(ui, desk, Call::Penalize(id, call), false, None).clicked() {
                    ui.close();
                }
            }
        })
        .response
        .on_hover_text(format!("Penalize {}", short(id)))
        .on_disabled_hover_text(format!("{} cannot be penalized now", short(id)));
    });
}

/// Release a penalized player early; shown only while it serves a releasable penalty.
fn release_button(ui: &mut Ui, desk: &mut Desk<'_>, id: RobotId) {
    if desk.controls.allowed(Call::Release(id)) {
        call_button(ui, desk, Call::Release(id), false, None);
    }
}

fn origin_icon(ui: &mut Ui, event: &Decision) {
    let (icon, color, hint) = match (event.automatic, event.accepted) {
        (_, false) => (
            icons::ICON_BLOCK.codepoint,
            ui.visuals().error_fg_color,
            "Not applied",
        ),
        (false, true) => (
            icons::ICON_PERSON.codepoint,
            ui.visuals().strong_text_color(),
            "Your call",
        ),
        (true, true) => (
            icons::ICON_SPORTS.codepoint,
            ui.visuals().weak_text_color(),
            "Automatic referee",
        ),
    };
    ui.label(RichText::new(icon).color(color))
        .on_hover_text(hint);
}

fn event_time(event: &Decision) -> String {
    let seconds = event.tick / (1_000_000_000 / simulator_protocol::STEP_NS as u64);
    format!("{}:{:02}", seconds / 60, seconds % 60)
}

/// Newest decisions first; new ones are briefly marked so a click visibly lands.
fn log(ui: &mut Ui, desk: &Desk<'_>) {
    if desk.game.decisions.is_empty() {
        ui.weak("Calls appear here once the match starts.");
        return;
    }
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        for (i, event) in desk.game.decisions.iter().enumerate() {
            let fresh = 1.0 - desk.controls.decision_age(i).as_secs_f32() / FRESH.as_secs_f32();
            let background = ui.painter().add(egui::Shape::Noop);
            let row = ui.horizontal(|ui| {
                ui.label(RichText::new(event_time(event)).monospace().weak())
                    .on_hover_text("Simulation time");
                origin_icon(ui, event);
                let text = RichText::new(&event.text);
                ui.add(
                    egui::Label::new(if event.accepted {
                        text
                    } else {
                        text.color(ui.visuals().error_fg_color)
                    })
                    .wrap(),
                );
            });
            if fresh > 0.0 {
                ui.painter().set(
                    background,
                    egui::Shape::rect_filled(
                        row.response.rect.expand(2.0),
                        CornerRadius::same(3),
                        ui.visuals().selection.bg_fill.gamma_multiply(0.35 * fresh),
                    ),
                );
            }
        }
    });
}

/// Confirms an operator call over the scene, also when the desk is closed.
pub fn toast(ui: &Ui, rect: Rect, event: &Decision, age: Duration) {
    if event.automatic || age >= FRESH || rect.height() < 45.0 {
        return;
    }
    egui::Area::new(ui.scope_id().with("referee_toast"))
        .pivot(egui::Align2::CENTER_TOP)
        .fixed_pos(rect.center_top() + egui::vec2(0.0, 12.0))
        .constrain_to(rect)
        .interactable(false)
        .show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    origin_icon(ui, event);
                    let text = RichText::new(&event.text);
                    ui.label(if event.accepted {
                        text.strong()
                    } else {
                        text.color(ui.visuals().error_fg_color)
                    });
                });
            });
        });
}
