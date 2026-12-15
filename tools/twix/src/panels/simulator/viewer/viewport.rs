use super::{
    player_color, short,
    visual::{self, CameraHome, Models, object_pose, pose, transform},
};
use bevy::prelude::*;
use eframe::{
    egui::{self, Color32, Key, Pos2, Rect, Stroke, Ui},
    egui_wgpu::RenderState,
};
use egui_bevy::{
    BevyWidget,
    viewport::{CameraView, DragGeometry, FlyCamera, Handle as HandleKind, gizmo, pick_handle},
};
use simulator_protocol::{
    Command, Phase, RobotId, Snapshot, TeamId,
    scene::{Field, LINKS, ObjectId, Pose, Scene, SceneEdit},
};

#[derive(Default)]
pub(super) struct Action {
    pub selection: Option<RobotId>,
    pub commands: Vec<Command>,
}

struct Drag {
    object: ObjectId,
    geometry: DragGeometry,
    view: CameraView,
    press: Pos2,
    moving: bool,
    last: Pose,
}

pub(super) struct Viewport {
    widget: BevyWidget,
    models: Models,
    fly: FlyCamera,
    labels: Vec<(Rect, RobotId)>,
    inspected: Option<RobotId>,
    selected: Option<ObjectId>,
    drag: Option<Drag>,
}

impl Viewport {
    pub fn new(renderer: RenderState, field: Field, aspect: f32) -> Result<Self, String> {
        let mut widget = BevyWidget::new(renderer);
        widget
            .bevy_app
            .insert_resource(GlobalAmbientLight {
                brightness: 550.,
                ..default()
            })
            .insert_resource(CameraHome {
                field,
                aspect,
                requested: true,
            })
            .add_systems(PreUpdate, visual::camera);
        widget.bevy_app.finish();
        widget.bevy_app.cleanup();
        let models = Models::load(widget.bevy_app.world_mut(), field)?;
        Ok(Self {
            widget,
            models,
            fly: FlyCamera::default(),
            labels: vec![],
            inspected: None,
            selected: None,
            drag: None,
        })
    }

    pub fn field(&self) -> Field {
        self.models.field
    }

    pub fn cancel_drag(&mut self) -> bool {
        self.drag.take().is_some_and(|drag| drag.moving)
    }

    pub fn interacting(&self) -> bool {
        self.drag.is_some() || self.fly.captured()
    }

    pub fn toolbar(&mut self, ui: &mut Ui) {
        if ui.selectable_label(self.fly.captured(), "Fly camera")
            .on_hover_text("M to fly, Esc to release. Use WASD to move, Q/E to descend or rise and Shift for extra speed.")
            .clicked()
        {
            self.fly.capture(ui.ctx(), !self.fly.captured());
        }
        if ui.button("Fit field").clicked() {
            self.widget
                .bevy_app
                .world_mut()
                .resource_mut::<CameraHome>()
                .requested = true;
        }
    }

    pub fn ui(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        frame: &Snapshot,
        scene: &Scene,
        selected: Option<RobotId>,
        enabled: bool,
    ) -> Action {
        let mut action = Action::default();
        let world = self.widget.bevy_app.world_mut();
        world.resource_mut::<CameraHome>().aspect = rect.aspect_ratio();
        self.models.update(world, scene);
        let flying = self.fly.input(ui, rect, world);
        let changed = self.inspected != selected;
        if changed {
            self.inspected = selected;
            if !matches!(self.selected, Some(ObjectId::Robot(id)) if Some(id) == selected) {
                self.selected = None;
            }
        }
        let must_cancel = flying
            || changed
            || !enabled
            || ui.input(|i| !i.focused || i.key_pressed(Key::Escape))
            || self
                .selected
                .is_some_and(|object| object_pose(scene, object).is_none());
        if must_cancel && self.cancel_drag() {
            action.commands.push(Command::Cancel);
        }
        if !flying
            && ui.input(|input| input.focused)
            && let Some(view) = CameraView::new(self.widget.bevy_app.world_mut(), rect)
        {
            self.input(ui, &view, scene, enabled, &mut action);
        }
        ui.add(&mut self.widget);
        if let Some(view) = CameraView::new(self.widget.bevy_app.world_mut(), rect) {
            self.overlay(ui, &view, frame, scene, selected, enabled);
        }
        action
    }

    fn input(
        &mut self,
        ui: &Ui,
        view: &CameraView,
        scene: &Scene,
        enabled: bool,
        action: &mut Action,
    ) {
        let hovered = ui.rect_contains_pointer(view.rect);
        let (position, pressed, down, released, scroll) = ui.input(|i| {
            (
                i.pointer.interact_pos(),
                i.pointer.primary_pressed(),
                i.pointer.primary_down(),
                i.pointer.primary_released(),
                i.smooth_scroll_delta.y,
            )
        });
        if hovered
            && enabled
            && !ui.ctx().text_edit_focused()
            && ui.input(|i| i.key_pressed(Key::Delete))
            && scene.referee.is_none()
            && let Some(ObjectId::Ball(id)) = self.selected
        {
            if self.cancel_drag() {
                action.commands.push(Command::Cancel);
            }
            action
                .commands
                .push(Command::Edit(SceneEdit::RemoveBall { id }));
            self.selected = None;
            return;
        }
        let Some(position) = position else {
            if !down && self.cancel_drag() {
                action.commands.push(Command::Cancel);
            }
            return;
        };
        let ray = view.ray(position);
        if hovered && scroll != 0. && self.drag.is_none() {
            let world = self.widget.bevy_app.world_mut();
            if let Ok(mut camera) = world
                .query_filtered::<&mut Transform, With<Camera3d>>()
                .single_mut(world)
            {
                let step = (scroll * 0.002).clamp(-0.3, 0.3) * camera.translation.y.abs().max(0.5);
                camera.translation += *ray.direction * step;
                camera.translation.y = camera.translation.y.max(0.04);
            }
        }
        if pressed && hovered && self.drag.is_none() {
            let label = self
                .labels
                .iter()
                .rev()
                .find(|(rect, _)| rect.contains(position))
                .map(|(_, id)| *id);
            if let Some(id) = label {
                action.selection = Some(id);
                self.selected = None;
                return;
            }
            let handle = self.selected.and_then(|object| {
                let ObjectId::Robot(_) = object else {
                    return None;
                };
                let original = object_pose(scene, object)?;
                let handle = pick_handle(view, transform(original), position)?;
                Some((object, original, handle))
            });
            let grab = if handle.is_some() && enabled {
                handle
            } else {
                self.selected = visual::pick(self.widget.bevy_app.world_mut(), ray).or_else(|| {
                    // A match ball can cover fewer than four pixels at field zoom.
                    scene
                        .balls
                        .iter()
                        .filter_map(|ball| {
                            let center = view.project(transform(ball.pose).translation)?;
                            let distance = center.distance(position);
                            (distance <= 6.).then_some((distance, ObjectId::Ball(ball.id)))
                        })
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .map(|(_, object)| object)
                });
                match self.selected {
                    Some(ObjectId::Robot(id)) => {
                        action.selection = Some(id);
                        None
                    }
                    Some(object @ ObjectId::Ball(_)) if enabled => {
                        object_pose(scene, object).map(|p| (object, p, HandleKind::Ball))
                    }
                    _ => None,
                }
            };
            if let Some((object, original, handle)) = grab
                && let Some(geometry) = DragGeometry::new(transform(original), handle, ray)
            {
                self.drag = Some(Drag {
                    object,
                    geometry,
                    view: *view,
                    press: position,
                    moving: false,
                    last: original,
                });
            }
        }
        if let Some(drag) = &mut self.drag {
            if !drag.moving && position.distance(drag.press) > 2. {
                drag.moving = true;
                action.commands.push(Command::Begin(drag.object));
            }
            if drag.moving {
                // Preserve the projection from pointer-down. The toolbar can
                // reflow as the server pauses, without moving a stationary grab.
                if let Some(transform) = drag.geometry.pose(drag.view.ray(position)) {
                    let next = pose(transform);
                    if next != drag.last && next.validate().is_ok() {
                        drag.last = next;
                        if down {
                            action.commands.push(Command::Update(next));
                        }
                    }
                }
                if released {
                    action.commands.push(Command::Commit(drag.last));
                } else if !down {
                    action.commands.push(Command::Cancel);
                }
            }
            if !down {
                self.drag = None;
            }
        }
    }

    fn overlay(
        &mut self,
        ui: &Ui,
        view: &CameraView,
        frame: &Snapshot,
        scene: &Scene,
        selected: Option<RobotId>,
        enabled: bool,
    ) {
        let painter = ui.painter().with_clip_rect(view.rect);
        self.labels.clear();
        goal_badges(&painter, view, frame, scene);
        for ball in &scene.balls {
            let position = transform(ball.pose).translation;
            if self.selected != Some(ObjectId::Ball(ball.id))
                && let Some(center) = view.project(position)
                && let Some(edge) =
                    view.project(position + view.pose.right() * scene.field.ball_radius)
                && center.distance(edge) < 5.
            {
                painter.circle_stroke(
                    center,
                    5.5,
                    Stroke::new(1.0, Color32::from_white_alpha(160)),
                );
            }
        }
        let head = LINKS.iter().position(|link| link.body == "Head_2").unwrap();
        for robot in &scene.robots {
            let top = transform(robot.links[head]).translation + Vec3::Y * 0.17;
            let Some(point) = view.project(top) else {
                continue;
            };
            let rect = label_rect(point, view.rect, &self.labels);
            if !view.rect.intersects(rect) {
                continue;
            }
            let background = player_color(frame, robot.id);
            if rect.center_bottom().distance(point) > 9. {
                painter.line_segment(
                    [rect.center_bottom(), point],
                    Stroke::new(1.5, Color32::WHITE),
                );
            }
            let player = frame.players.iter().find(|player| player.id == robot.id);
            let status = player.and_then(|p| p.status.as_ref());
            let led = status
                .and_then(|s| s.led)
                .map_or(Color32::GRAY, |[r, g, b]| Color32::from_rgb(r, g, b));
            if selected == Some(robot.id) {
                painter.rect_stroke(
                    rect.expand(3.),
                    6.,
                    Stroke::new(2., Color32::WHITE),
                    egui::StrokeKind::Outside,
                );
                if let Some(status) = status {
                    motion_vectors(
                        &painter,
                        view,
                        transform(robot.pose),
                        status,
                        scene.balls.first().map(|b| b.pose.position_m[2]),
                    );
                }
            }
            let brightness =
                u16::from(background.r()) + u16::from(background.g()) + u16::from(background.b());
            painter.rect_filled(rect, 4., background);
            painter.rect_stroke(
                rect,
                4.,
                Stroke::new(1., Color32::BLACK),
                egui::StrokeKind::Inside,
            );
            painter.text(
                rect.center() - egui::vec2(0., 2.),
                egui::Align2::CENTER_CENTER,
                short(robot.id),
                egui::FontId::proportional(15.),
                if brightness > 390 {
                    Color32::BLACK
                } else {
                    Color32::WHITE
                },
            );
            let lamp = Rect::from_min_size(
                rect.left_bottom() + egui::vec2(4., -5.),
                egui::vec2(31., 3.),
            );
            painter.rect_filled(lamp.expand(1.), 2., Color32::from_black_alpha(180));
            painter.rect_filled(lamp, 1., led);
            self.labels.push((rect, robot.id));
            if !self.fly.captured() {
                ui.interact(rect, ui.scope_id().with(robot.id), egui::Sense::hover())
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text(format!(
                        "Inspect /{}. Click its body to show the pose handles.",
                        robot.id
                    ));
            }
        }
        if let Some(object) = self.selected
            && let Some(original) = object_pose(scene, object)
            && !self.fly.captured()
        {
            let pose = transform(self.drag.as_ref().map_or(original, |d| d.last));
            match object {
                ObjectId::Robot(_) if enabled => {
                    for (_, path, color) in gizmo(view, pose) {
                        painter.add(egui::Shape::line(path, Stroke::new(2.5, color)));
                    }
                }
                ObjectId::Ball(_) => {
                    if let (Some(center), Some(edge)) = (
                        view.project(pose.translation),
                        view.project(
                            pose.translation + view.pose.right() * scene.field.ball_radius,
                        ),
                    ) {
                        painter.circle_stroke(
                            center,
                            center.distance(edge) + 3.,
                            Stroke::new(2., Color32::YELLOW),
                        );
                    }
                }
                _ => {}
            }
        }
        if let Some(replacement) = &frame.replacement {
            let target = transform(replacement.placement.pose);
            if let Some(point) = view.project(target.translation) {
                let color = if replacement.placement.blocked.is_some() {
                    Color32::LIGHT_RED
                } else {
                    Color32::LIGHT_GREEN
                };
                painter.circle_stroke(point, 20., Stroke::new(2., color));
                painter.text(
                    point + egui::vec2(25., 0.),
                    egui::Align2::LEFT_CENTER,
                    format!("{} · proposed", short(replacement.id)),
                    egui::FontId::proportional(13.),
                    color,
                );
            }
        }
        let label = if self.fly.captured() {
            "WASD move   ·   Q/E height   ·   Shift faster   ·   Esc release"
        } else if self.drag.is_some() {
            "Release to place   ·   Esc to cancel"
        } else if frame.phase == Phase::Paused {
            "Paused"
        } else {
            ""
        };
        if !label.is_empty() {
            let position = view.rect.left_bottom() + egui::vec2(12., -12.);
            let font = egui::FontId::proportional(13.);
            let galley = painter.layout_no_wrap(label.to_string(), font, Color32::WHITE);
            let top_left = position - egui::vec2(0., galley.size().y);
            painter.rect_filled(
                Rect::from_min_size(top_left, galley.size()).expand(5.),
                4.,
                Color32::from_black_alpha(180),
            );
            painter.galley(top_left, galley, Color32::WHITE);
        }
    }
}

/// Keep adjacent players selectable even when a whole team is lined up on the touchline.
fn label_rect(point: Pos2, viewport: Rect, occupied: &[(Rect, RobotId)]) -> Rect {
    let ideal = Rect::from_center_size(point - egui::vec2(0., 19.), egui::vec2(39., 24.));
    for row in 0..=occupied.len() {
        for dx in [0., 8., -8., 16., -16., 24., -24.] {
            let candidate = ideal.translate(egui::vec2(dx, -34. * row as f32));
            if viewport.contains_rect(candidate)
                && !occupied
                    .iter()
                    .any(|(rect, _)| rect.expand(7.).intersects(candidate))
            {
                return candidate;
            }
        }
    }
    ideal
}

fn goal_badges(painter: &egui::Painter, view: &CameraView, frame: &Snapshot, scene: &Scene) {
    let hulks_away = frame
        .players
        .iter()
        .find_map(|p| Some(p.status.as_ref()?.away == (p.id.team == TeamId::Hulks)))
        .unwrap_or(false);
    for goal in scene.goals {
        let origin = transform(goal).translation;
        let Some(top) = view.project(origin + Vec3::Y * scene.field.goal_height) else {
            continue;
        };
        let (team, label) = if (origin.x > 0.) == hulks_away {
            (TeamId::Hulks, "HULKs")
        } else {
            (TeamId::Opponents, "Opponents")
        };
        let id = frame
            .players
            .iter()
            .find(|p| p.id.team == team)
            .map_or(RobotId { team, number: 1 }, |p| p.id);
        let color = player_color(frame, id);
        let font = egui::FontId::proportional(13.);
        let text = painter.layout_no_wrap(label.to_string(), font, Color32::WHITE);
        let rect =
            Rect::from_center_size(top - egui::vec2(0., 27.), text.size() + egui::vec2(16., 8.));
        painter.rect_filled(rect, 5., Color32::from_black_alpha(185));
        painter.rect_filled(
            Rect::from_min_size(
                rect.left_bottom() - egui::vec2(0., 3.),
                egui::vec2(rect.width(), 3.),
            ),
            1.5,
            color,
        );
        painter.galley(rect.min + egui::vec2(8., 3.), text, Color32::WHITE);
    }
}

fn motion_vectors(
    painter: &egui::Painter,
    view: &CameraView,
    robot: Transform,
    status: &simulator_protocol::worker::Status,
    ball_height: Option<f32>,
) {
    let forward = (robot.rotation * Vec3::X).with_y(0.).normalize_or_zero();
    let left = Vec3::Y.cross(forward);
    let arrow = |origin: Vec3, vector: Vec3, color| {
        if let (Some(from), Some(to)) = (view.project(origin), view.project(origin + vector))
            && from.distance(to) > 2.
        {
            painter.arrow(from, to - from, Stroke::new(3., color));
        }
    };
    if let Some([dx, dy, yaw]) = status.velocity {
        let origin = robot.translation + Vec3::Y * 0.2;
        arrow(
            origin,
            forward * dx + left * dy,
            Color32::from_rgb(70, 155, 255),
        );
        arrow(origin, Vec3::Y * yaw, Color32::LIGHT_GREEN);
    }
    if let (Some([x, y, angle]), Some(height)) = (status.kick, ball_height) {
        let origin = robot.translation.with_y(height) + forward * x + left * y;
        arrow(
            origin,
            forward * angle.cos() + left * angle.sin(),
            Color32::from_rgb(255, 170, 35),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remote::tests::snapshot;
    use eframe::egui_wgpu::{RenderState, WgpuConfiguration, WgpuSetup};
    use std::sync::Arc;
    async fn headless_renderer() -> RenderState {
        let mut config = WgpuConfiguration::default();
        let WgpuSetup::CreateNew(setup) = &mut config.wgpu_setup else {
            panic!("expected default WGPU device creation");
        };
        // Match Twix's Bevy device limit.
        let previous = setup.device_descriptor.clone();
        setup.device_descriptor = Arc::new(move |adapter| {
            let mut descriptor = previous(adapter);
            descriptor
                .required_limits
                .max_storage_buffers_per_shader_stage = 9;
            descriptor
        });
        let instance = config.wgpu_setup.new_instance().await;
        let render_state = RenderState::create(&config, &instance, None, Default::default())
            .await
            .expect("headless WGPU adapter/device creation failed");
        eprintln!("GPU smoke adapter: {:?}", render_state.adapter.get_info());
        render_state
    }

    use eframe::{
        egui::{Event, PointerButton, RawInput, TextureId, epaint::Primitive},
        wgpu,
    };

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    #[ignore = "requires a working WGPU adapter"]
    async fn gpu_remote_match_draw_select_drag_commit_and_cancel() {
        let renderer = headless_renderer().await;
        let frame = snapshot();
        let scene = frame.scene.as_ref().unwrap();
        let mut viewport = Viewport::new(renderer.clone(), scene.field, 4. / 3.).unwrap();
        let context = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, egui::vec2(800., 600.));
        let draw = |viewport: &mut Viewport, events: Vec<Event>, enabled: bool| {
            let mut action = Action::default();
            let mut rect = screen;
            let output = context.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    ..default()
                },
                |ui| {
                    rect = ui.available_rect_before_wrap();
                    action = viewport.ui(ui, rect, &frame, scene, None, enabled);
                },
            );
            assert!(context.tessellate(output.shapes, output.pixels_per_point).into_iter().any(|primitive| {
                matches!(primitive.primitive, Primitive::Mesh(mesh) if matches!(mesh.texture_id, TextureId::User(_))
                    && renderer.renderer.read().texture(&mesh.texture_id).is_some())
            }));
            renderer
                .device
                .poll(wgpu::PollType::wait_indefinitely())
                .unwrap();
            (action, rect)
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: default(),
        };
        let _ = draw(&mut viewport, vec![], true);
        let (_, rect) = draw(&mut viewport, vec![], true);
        let camera = CameraView::new(viewport.widget.bevy_app.world_mut(), rect).unwrap();
        let center = camera
            .project(transform(scene.balls[0].pose).translation)
            .unwrap();
        let point = center + egui::vec2(50., 0.);
        let (label, robot) = viewport.labels[0];
        let (select, _) = draw(
            &mut viewport,
            vec![
                Event::PointerMoved(label.center()),
                button(label.center(), true),
            ],
            true,
        );
        assert_eq!(select.selection, Some(robot));
        assert!(select.commands.is_empty());
        draw(&mut viewport, vec![button(label.center(), false)], true);
        for commit in [true, false] {
            let (press, _) = draw(
                &mut viewport,
                vec![Event::PointerMoved(center), button(center, true)],
                true,
            );
            assert!(press.commands.is_empty());
            assert_eq!(viewport.selected, Some(ObjectId::Ball(7)));
            let (drag, _) = draw(&mut viewport, vec![Event::PointerMoved(point)], true);
            let [Command::Begin(ObjectId::Ball(7)), Command::Update(pose)] = &drag.commands[..]
            else {
                panic!("unexpected drag commands {:?}", drag.commands);
            };
            assert!(pose.position_m[0].abs() > 0.1);
            let (finish, _) = draw(&mut viewport, vec![button(point, false)], commit);
            if commit {
                assert!(matches!(&finish.commands[..], [Command::Commit(p)] if p == pose));
            } else {
                assert!(matches!(&finish.commands[..], [Command::Cancel]));
            }
            assert!(!viewport.interacting());
        }
        drop(viewport);
        renderer
            .device
            .poll(wgpu::PollType::wait_indefinitely())
            .unwrap();
    }

    #[test]
    fn adjacent_player_labels_do_not_cover_each_other() {
        let viewport = Rect::from_min_size(Pos2::ZERO, egui::vec2(850., 550.));
        let mut occupied = Vec::new();
        for index in 0..10 {
            let point = egui::pos2(185. + 25. * index as f32, 490.);
            let rect = label_rect(point, viewport, &occupied);
            assert!(viewport.contains_rect(rect));
            assert!(
                !occupied
                    .iter()
                    .any(|(other, _)| other.expand(6.).intersects(rect))
            );
            occupied.push((rect, RobotId::FIRST));
        }
    }
}
