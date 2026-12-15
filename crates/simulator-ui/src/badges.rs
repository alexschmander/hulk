//! Screen-space team and player labels shared by both simulator views.
use crate::referee;
use egui::{Color32, Rect, Stroke, Ui};
use simulator_protocol::{RobotId, TeamId, robot_namespace};

/// Shared screen-space badge styling for player numbers and defending team names.
fn paint_badge(painter: &egui::Painter, rect: Rect, color: Color32) -> Color32 {
    painter.rect_filled(rect, 5.0, color);
    // Keep white jerseys legible against field lines and goals.
    painter.rect_stroke(
        rect,
        5.0,
        Stroke::new(1.0, Color32::from_black_alpha(150)),
        egui::StrokeKind::Inside,
    );
    if u16::from(color.r()) + u16::from(color.g()) + u16::from(color.b()) > 380 {
        Color32::BLACK
    } else {
        Color32::WHITE
    }
}

pub fn goal(painter: &egui::Painter, goal: Rect, defending: TeamId, color: Color32) {
    let name = referee::name(defending);
    let font = egui::FontId::proportional(20.0);
    let width = painter
        .layout_no_wrap(name.to_owned(), font.clone(), Color32::WHITE)
        .size()
        .x
        + 16.0;
    let mut position = egui::pos2(goal.center().x, goal.top() - 18.0);
    let clip = painter.clip_rect();
    if clip.contains(position) && clip.width() >= width {
        position.x = position
            .x
            .clamp(clip.left() + width * 0.5, clip.right() - width * 0.5);
    }
    let rect = Rect::from_center_size(position, egui::vec2(width, 28.0));
    let text = paint_badge(painter, rect, color);
    painter.text(position, egui::Align2::CENTER_CENTER, name, font, text);
}

pub struct PlayerBadge {
    pub id: RobotId,
    pub color: Color32,
    pub led: Color32,
    pub selected: bool,
}

impl PlayerBadge {
    /// Anchor each number to its own head, even when badges overlap.
    /// The selection rim leaves the same four-point gap above the head.
    pub fn paint(&self, ui: &Ui, viewport: Rect, head: Rect, interactive: bool) -> Option<Rect> {
        let clearance = if self.selected { 9.0 } else { 4.0 };
        let size = egui::vec2(46.0, 28.0);
        let center = head.center_top() - egui::vec2(0.0, clearance + size.y * 0.5);
        let rect = Rect::from_center_size(center, size);
        let visible = rect.intersect(viewport);
        if !visible.is_positive() {
            return None;
        }
        let painter = ui.painter().with_clip_rect(viewport);
        if self.selected {
            painter.rect_stroke(
                rect.expand(3.0),
                7.0,
                Stroke::new(2.0, ui.visuals().selection.stroke.color),
                egui::StrokeKind::Outside,
            );
        }
        let text = paint_badge(&painter, rect, self.color);
        let accent = Rect::from_min_max(
            egui::pos2(rect.left() + 5.0, rect.bottom() - 5.0),
            egui::pos2(rect.right() - 5.0, rect.bottom() - 2.0),
        );
        painter.rect_filled(accent.expand(1.0), 2.0, Color32::from_black_alpha(180));
        painter.rect_filled(accent, 1.0, self.led);
        painter.text(
            rect.center() - egui::vec2(0.0, 2.0),
            egui::Align2::CENTER_CENTER,
            referee::short(self.id),
            egui::FontId::proportional(20.0),
            text,
        );
        if interactive {
            ui.interact(visible, ui.scope_id().with(self.id), egui::Sense::hover())
                .on_hover_cursor(egui::CursorIcon::PointingHand)
                .on_hover_text(format!("Select {} in Twix", robot_namespace(self.id)));
        }
        interactive.then_some(visible)
    }
}
