//! Presentation shared by local and remote Twix. No simulator runtime lives here.
pub mod badges;
pub mod referee;
pub mod robot_mesh;

use egui::{Margin, Rect, Response, RichText, Role, Stroke, Ui, WidgetInfo};
use egui_material_icons::icons;

/// A toolbar button whose accessible name stays readable when only its icon is shown.
pub fn action(ui: &mut Ui, icon: &str, label: &str, compact: bool) -> Response {
    let text = if compact {
        icon.to_owned()
    } else {
        format!("{icon} {label}")
    };
    let response = ui.add(egui::Button::new(text));
    let response = if compact {
        response.on_hover_text(label)
    } else {
        response
    };
    response.widget_info(|| WidgetInfo::labeled(Role::Button, ui.is_enabled(), label));
    response
}

/// Reserve the same width for Run and Pause so the rest of the transport stays put.
pub fn primary(ui: &mut Ui, icon: &str, label: &str) -> Response {
    let response = ui.add(
        egui::Button::new(format!("{icon} {label}"))
            .fill(ui.visuals().selection.bg_fill)
            .min_size(egui::vec2(68.0, 26.0)),
    );
    response.widget_info(|| WidgetInfo::labeled(Role::Button, ui.is_enabled(), label));
    response
}

/// Places trailing controls at the right edge, wrapping first when the row is full.
pub fn trailing<R>(ui: &mut Ui, width: f32, content: impl FnOnce(&mut Ui) -> R) -> R {
    if ui.available_size_before_wrap().x < width {
        ui.end_row();
    }
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), content)
        .inner
}

pub fn error_banner(ui: &mut Ui, message: &str) {
    let color = ui.visuals().error_fg_color;
    egui::Frame::new()
        .fill(color.gamma_multiply(0.12))
        .stroke(Stroke::new(1.0, color.gamma_multiply(0.5)))
        .corner_radius(4)
        .inner_margin(Margin::symmetric(8, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_top(|ui| {
                ui.label(RichText::new(icons::ICON_ERROR.codepoint).color(color));
                ui.add(
                    egui::Label::new(
                        RichText::new(message).color(ui.visuals().strong_text_color()),
                    )
                    .wrap(),
                );
            });
        });
}

/// A key legend chip, e.g. for the fly camera's shortcuts.
pub fn keycap(ui: &mut Ui, key: &str) {
    egui::Frame::new()
        .fill(ui.visuals().extreme_bg_color)
        .stroke(ui.visuals().widgets.noninteractive.bg_stroke)
        .corner_radius(3)
        .inner_margin(Margin::symmetric(5, 1))
        .show(ui, |ui| {
            ui.label(RichText::new(key).size(11.0).strong());
        });
}

/// Keep the field and the desk in the same pane. A narrow pane has more
/// room for the field above the desk than next to it.
pub fn referee_panel<R>(ui: &mut Ui, render: impl FnOnce(&mut Ui) -> R) -> R {
    scene_panel(ui, "simulator_referee_desk", 310.0, render)
}

/// Keep long-running tools in a resizable tile alongside the field.
pub fn scene_panel<R>(
    ui: &mut Ui,
    name: &'static str,
    width: f32,
    render: impl FnOnce(&mut Ui) -> R,
) -> R {
    let frame = egui::Frame::new()
        .fill(ui.visuals().panel_fill)
        .inner_margin(egui::Margin::symmetric(10, 8));
    let content = |ui: &mut Ui| {
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, render)
            .inner
    };
    // Beside the scene when there is room, below it in narrow panels.
    if ui.available_width() >= 760.0 {
        egui::Panel::right(name)
            .frame(frame)
            .default_size(width)
            .size_range(260.0..=480.0)
            .show(ui, content)
            .inner
    } else {
        egui::Panel::bottom(format!("{name}_narrow"))
            .frame(frame)
            .resizable(true)
            .default_size(240.0)
            .size_range(120.0..=(ui.available_height() * 0.6).max(140.0))
            .show(ui, content)
            .inner
    }
}

/// Return the space below the pause indicator for referee notifications.
pub fn paused_chip(ui: &Ui, rect: Rect) -> Rect {
    let chip = egui::Area::new(ui.scope_id().with("paused_chip"))
        .pivot(egui::Align2::LEFT_TOP)
        .fixed_pos(rect.left_top() + egui::vec2(10.0, 10.0))
        .constrain_to(rect)
        .interactable(false)
        .show(ui.ctx(), |ui| {
            ui.style_mut().interaction.selectable_labels = false;
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 5.0;
                    ui.label(RichText::new(icons::ICON_PAUSE.codepoint).strong());
                    ui.label(RichText::new("Simulation paused").strong());
                    ui.add_space(4.0);
                    keycap(ui, "Space");
                    ui.weak("to run");
                });
            });
        });
    Rect::from_min_max(
        egui::pos2(rect.left(), chip.response.rect.bottom()),
        rect.max,
    )
}

pub fn fly_camera(ui: &mut Ui, captured: bool, compact: bool) -> Response {
    let icon = egui_material_icons::icons::ICON_3D_ROTATION.codepoint;
    let text = if compact {
        icon.to_owned()
    } else {
        format!("{icon} Fly camera")
    };
    let response = ui
        .add(egui::Button::selectable(captured, text).shortcut_text("M"))
        .on_hover_text(
            "Capture the mouse to fly the camera; M or Esc releases it.\n\
                 Click a ball to drag it, or point at it and press Delete.\n\
                 Click a robot for its translation arrows and rotation rings.",
        );
    response.widget_info(|| {
        egui::WidgetInfo::selected(
            egui::Role::Button,
            ui.is_enabled(),
            captured,
            "Fly camera (M)",
        )
    });
    response
}

/// Shortcut legend while the mouse is captured and the cursor is hidden.
pub fn capture_legend(ui: &Ui, rect: Rect) {
    egui::Area::new(ui.scope_id().with("capture_legend"))
        .pivot(egui::Align2::CENTER_BOTTOM)
        .fixed_pos(rect.center_bottom() - egui::vec2(0.0, 12.0))
        .constrain_to(rect)
        .interactable(false)
        .show(ui.ctx(), |ui| {
            ui.style_mut().interaction.selectable_labels = false;
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (index, (keys, action)) in [
                        (&["W", "A", "S", "D"][..], "move"),
                        (&["Q", "E"], "down and up"),
                        (&["Shift"], "faster"),
                        (&["M", "Esc"], "release"),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        if index > 0 {
                            ui.add_space(10.0);
                        }
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for key in keys {
                            keycap(ui, key);
                        }
                        ui.add_space(2.0);
                        ui.label(action);
                    }
                });
            });
        });
}
/// Keep the clock and its neighbors anchored, even when the minute gains a digit.
/// The full tick and the age of the latest frame belong in the hover details.
pub fn elapsed(ui: &mut Ui, duration: std::time::Duration) -> Response {
    let tenths = duration.as_millis() / 100;
    let label = format!("{}:{:02}.{}", tenths / 600, (tenths / 10) % 60, tenths % 10);
    let font = egui::TextStyle::Monospace.resolve(ui.style());
    let width = ui.fonts_mut(|fonts| fonts.glyph_width(&font, '0')) * 9.0;
    ui.add_sized(
        [width, ui.spacing().interact_size.y],
        egui::Label::new(RichText::new(label).font(font)).truncate(),
    )
}

/// Keep live rates on one line. Both viewers also expose the rate on the clock.
pub fn actual_speed(ui: &mut Ui, actual: f32, limiting: Option<&str>, reserve: f32) {
    let font = egui::TextStyle::Monospace.resolve(ui.style());
    let columns = if limiting.is_some() { 18.0 } else { 13.0 };
    let width = ui.fonts_mut(|fonts| fonts.glyph_width(&font, '0')) * columns;
    if ui.available_size_before_wrap().x < width + reserve + ui.spacing().item_spacing.x {
        return;
    }
    let text = match limiting {
        Some(player) => format!("{actual:5.2}× actual · {player}"),
        None => format!("{actual:5.2}× actual"),
    };
    ui.add_sized(
        [width, ui.spacing().interact_size.y],
        egui::Label::new(RichText::new(text).font(font).weak()).truncate(),
    )
    .on_hover_text(if limiting.is_some() {
        "Achieved speed and slowest player on the last completed tick"
    } else {
        "Simulated seconds per real second, measured over the last half second"
    });
}

pub fn speed_picker(ui: &mut Ui, current: f64) -> Option<f64> {
    let label = |speed| match speed {
        0.25 => "¼×".to_owned(),
        0.5 => "½×".to_owned(),
        _ => format!("{speed}×"),
    };
    let mut selected = current;
    egui::ComboBox::from_id_salt("simulation_speed")
        .width(64.)
        .selected_text(format!("{} speed", label(current)))
        .show_ui(ui, |ui| {
            for speed in simulator_protocol::SPEEDS {
                ui.selectable_value(&mut selected, speed, label(speed));
            }
        }).response.on_hover_text(
            "Physics, robotics and the automatic GameController run at the selected speed. Faster targets depend on available compute.",
        );
    (selected != current).then_some(selected)
}

pub fn led(ui: &mut Ui, rgb: Option<[u8; 3]>) {
    ui.weak("LED");
    let (rect, response) = ui.allocate_exact_size(egui::vec2(28.0, 16.0), egui::Sense::hover());
    let color = rgb.map_or(ui.visuals().faint_bg_color, |[r, g, b]| {
        egui::Color32::from_rgb(r, g, b)
    });
    ui.painter().rect_filled(rect, 2.0, color);
    ui.painter().rect_stroke(
        rect,
        2.0,
        ui.visuals().widgets.noninteractive.bg_stroke,
        egui::StrokeKind::Inside,
    );
    response.on_hover_text(rgb.map_or_else(
        || "LED: no active command".to_owned(),
        |[r, g, b]| format!("LED: RGB ({r}, {g}, {b})"),
    ));
}

pub fn body_buttons(ui: &mut Ui) -> [Response; 3] {
    let spacing = ui.spacing().item_spacing.x;
    ui.spacing_mut().item_spacing.x = 2.;
    let responses = [
        ("F1", "Tap to enter Damping"),
        (
            "Stand",
            "Tap for Prepare. Hold for one second and release to enter Initial.",
        ),
        (
            "Walk",
            "Hold for one second and release to enter Playing from Initial.",
        ),
    ]
    .map(|(label, help)| {
        ui.add(egui::Button::new(label).min_size(egui::vec2(36., 0.)))
            .on_hover_text(help)
    });
    ui.spacing_mut().item_spacing.x = spacing;
    responses
}

pub fn hold_progress(ui: &Ui, rect: egui::Rect, progress: f32) {
    let rect = rect.shrink2(egui::vec2(3.0, 2.0));
    let bar = egui::Rect::from_min_max(
        egui::pos2(rect.left(), rect.bottom() - 2.0),
        egui::pos2(rect.left() + rect.width() * progress.min(1.), rect.bottom()),
    );
    let selection = ui.visuals().selection;
    let color = if progress >= 1. {
        selection.stroke.color
    } else {
        selection.bg_fill
    };
    ui.painter().rect_filled(bar, 1.0, color);
    ui.ctx().request_repaint();
}

/// Referee actions are scoped to the pane under the pointer. Key repeats
/// never issue a second call or take two successive match steps.
pub fn referee_keys(ui: &Ui, captured: bool, desk: &mut bool) -> (bool, bool) {
    if !ui.rect_contains_pointer(ui.max_rect())
        || ui.ctx().text_edit_focused()
        || egui::Popup::is_any_open(ui.ctx())
        || !ui.input(|i| i.focused)
        || captured
    {
        return (false, false);
    }
    let (stop, next, toggle) = ui.input_mut(|input| {
        (
            consume_fresh_key(input, egui::Modifiers::SHIFT, egui::Key::Space),
            consume_fresh_key(input, egui::Modifiers::NONE, egui::Key::N),
            consume_fresh_key(input, egui::Modifiers::NONE, egui::Key::R),
        )
    });
    if toggle {
        *desk = !*desk;
    }
    (stop, next)
}

fn consume_fresh_key(
    input: &mut egui::InputState,
    modifiers: egui::Modifiers,
    key: egui::Key,
) -> bool {
    let fresh = input.events.iter().any(|event| matches!(event,
        egui::Event::Key { key: event_key, modifiers: event_modifiers, pressed: true, repeat: false, .. }
            if *event_key == key && event_modifiers.matches_logically(modifiers)));
    // Consume repeats too, so another handler cannot interpret them as a fresh action.
    input.consume_key(modifiers, key);
    fresh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trailing_controls_wrap_before_overlapping_scoreboard() {
        let context = egui::Context::default();
        let _ = context.run_ui(Default::default(), |ui| {
            ui.set_width(300.);
            ui.horizontal_wrapped(|ui| {
                let score = ui.allocate_space(egui::vec2(240., 24.)).1;
                let buttons = trailing(ui, 100., |ui| ui.allocate_space(egui::vec2(100., 24.)).1);
                assert!(
                    buttons.top() >= score.bottom(),
                    "{buttons:?} overlaps {score:?}"
                );
                assert!(buttons.right() <= ui.max_rect().right());
            });
        });
    }

    #[test]
    fn next_requires_release_before_another_press() {
        let context = egui::Context::default();
        let press = |pressed: bool, repeat: bool| {
            let raw = egui::RawInput {
                events: vec![egui::Event::Key {
                    key: egui::Key::N,
                    physical_key: None,
                    pressed,
                    repeat,
                    modifiers: egui::Modifiers::NONE,
                }],
                ..Default::default()
            };
            let mut advance = false;
            let _ = context.run_ui(raw, |ctx| {
                advance = ctx.input_mut(|input| {
                    consume_fresh_key(input, egui::Modifiers::NONE, egui::Key::N)
                });
            });
            advance
        };
        assert!(press(true, false));
        assert!(
            !press(true, true),
            "OS key repeat must not advance the referee"
        );
        assert!(
            !press(true, false),
            "egui must also detect an unmarked held-key repeat"
        );
        assert!(!press(false, false));
        assert!(press(true, false));
    }
}
