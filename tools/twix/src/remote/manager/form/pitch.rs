//! Local starting positions only. The server validates and applies them while paused.
use super::{Page, Scenario};
use coordinate_systems::Field;
use eframe::egui::{self, Color32, RichText, Ui, vec2};
use linear_algebra::{point, vector};
use simulator_protocol::{RobotId, TeamId, robot_id};
use simulator_ui::referee::team_color;
use std::{collections::BTreeMap, fs, path::Path};
use twix_visualization::twix_painter::{Orientation, TwixPainter};
use types::field_dimensions::FieldDimensions;

pub type Fields = BTreeMap<String, FieldDimensions>;

// Follow FieldConfiguration's layer order without pulling the simulator runtime into Twix.
pub fn fields(root: &Path) -> Fields {
    let parameters = root.join("etc/parameters");
    let Ok(locations) = fs::read_dir(parameters.join("location")) else {
        return Fields::new();
    };
    let mut fields = Fields::new();
    for dir in locations.flatten() {
        let mut values = serde_json::Map::new();
        for path in [
            parameters.join("base"),
            root.join("tools/simulate/parameters"),
            dir.path(),
        ] {
            if let Ok(text) = fs::read_to_string(path.join("global.json5"))
                && let Ok(json) = json5::from_str::<serde_json::Value>(&text)
                && let Some(layer) = json["field_dimensions"].as_object()
            {
                values.extend(layer.clone());
            }
        }
        if let Ok(field) = serde_json::from_value::<FieldDimensions>(values.into())
            && field.length > 0.
            && field.width > 0.
            && field.border_strip_width >= 0.
        {
            fields.insert(dir.file_name().to_string_lossy().into_owned(), field);
        }
    }
    fields
}

// Same touchline slots and away-team rotation as team::spawn_pose and on_field_side.
pub(super) fn initial(field: &FieldDimensions, id: RobotId) -> [f64; 3] {
    let side = if id.team == TeamId::Hulks { 1. } else { -1. };
    let touchline = if id.number.is_multiple_of(2) {
        side
    } else {
        -side
    };
    [
        side * (0.5 - f64::from(field.length) / 2. + f64::from((id.number - 1) / 2) * 0.9),
        touchline * f64::from(field.width) / 2.,
        -touchline * 90.,
    ]
}

impl Scenario {
    pub fn preview(&mut self, ui: &mut Ui, fields: &Fields, page: &mut Page) {
        let Some(field) = fields.get(&self.settings.location) else {
            ui.label("The selected field has no local preview.");
            return;
        };
        ui.horizontal(|ui| {
            ui.heading("Starting scene");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("{} × {} m", field.length, field.width));
            });
        });
        let width = field.length + 2. * field.border_strip_width;
        let height = field.width + 2. * field.border_strip_width;
        let size = ui.available_width().min(560.);
        let (_, rect) = ui.allocate_space(vec2(size, size * height / width));
        ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
            let (_, map) = TwixPainter::<Field>::allocate(
                ui,
                vector![width, height],
                point![width * 0.5, -height * 0.5],
                Orientation::RightHanded,
            );
            map.field(field);
            let painter = ui.painter_at(rect);
            // Keep the field lines in the background so player headings stay legible.
            painter.rect_filled(rect, 0., Color32::from_rgba_unmultiplied(25, 57, 65, 138));
            let marker = |slot: &str, x: f64, y: f64| {
                let center = map.transform_world_to_pixel(point![x as f32, y as f32]);
                let response = ui
                    .interact(
                        egui::Rect::from_center_size(center, vec2(23., 23.)),
                        ui.scope_id().with(slot),
                        egui::Sense::drag(),
                    )
                    .on_hover_cursor(egui::CursorIcon::Grab)
                    .on_hover_text(format!("Drag {slot} to set its starting position"));
                let moved = response
                    .interact_pointer_pos()
                    .filter(|_| response.dragged())
                    .map(|pos| {
                        let p = map.transform_pixel_to_world(rect.clamp(pos));
                        [p.x(), p.y()].map(|v| (f64::from(v) * 100.).round() / 100.)
                    });
                (center, moved, response.hovered() || response.dragged())
            };
            for slot in self.placement.values().flatten() {
                let Some(id) = robot_id(slot) else { continue };
                let pose = self
                    .scene
                    .robots
                    .get(slot)
                    .copied()
                    .unwrap_or_else(|| initial(field, id));
                let (center, moved, hover) = marker(slot, pose[0], pose[1]);
                if let Some([x, y]) = moved {
                    self.scene.robots.insert(slot.clone(), [x, y, pose[2]]);
                    *page = Page::Scene;
                }
                let radius = if hover { 12. } else { 10. };
                let direction = egui::Vec2::angled(-pose[2].to_radians() as f32);
                painter.line_segment(
                    [center, center + direction * (radius + 6.)],
                    egui::Stroke::new(2., Color32::WHITE),
                );
                let color = team_color(ui.visuals(), id.team);
                painter.circle(
                    center,
                    radius,
                    color,
                    egui::Stroke::new(1.5, Color32::WHITE),
                );
                painter.text(
                    center,
                    egui::Align2::CENTER_CENTER,
                    id.number,
                    egui::FontId::proportional(13.),
                    if ui.visuals().dark_mode {
                        Color32::BLACK
                    } else {
                        Color32::WHITE
                    },
                );
            }
            if self.scene.ball.is_some() || self.settings.referee == "automatic" {
                let [x, y] = self.scene.ball.unwrap_or_default();
                let (center, moved, hover) = marker("ball", x, y);
                if moved.is_some() {
                    self.scene.ball = moved;
                    *page = Page::Scene;
                }
                painter.circle(
                    center,
                    if hover { 9. } else { 6. },
                    Color32::WHITE,
                    egui::Stroke::new(2., Color32::BLACK),
                );
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Drag to place").strong());
            ui.label("Use Positions for coordinates and heading.");
        });
    }
}
