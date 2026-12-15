use crate::{RobotId, TeamId};
use bevy::{
    camera::primitives::Aabb,
    camera_controller::pan_orbit_camera::prelude::PanOrbitCamera,
    ecs::system::SystemState,
    picking::mesh_picking::ray_cast::{MeshRayCast, MeshRayCastSettings},
    prelude::*,
};
use eframe::egui::{self, Color32, Key, Rect, Stroke, Ui};
use egui_bevy::viewport::{
    CameraView, DragGeometry, FlyCamera, Handle, fit_camera, gizmo, pick_handle,
};

use crate::{
    bevy_mujoco::{SharedPhysics, SimulationMode},
    scene::{ball::Ball, goal::Goal, object::ObjectPart, robot::RobotHead},
    simulation::ControlledRobot,
};

#[derive(Resource)]
pub(super) struct ViewportAspectRatio(f32);

pub(super) fn setup_scene(
    parameters: Res<crate::parameters::CurrentSimulatorParameters>,
    aspect_ratio: Option<Res<ViewportAspectRatio>>,
    mut cameras: Query<
        (
            &mut PanOrbitCamera,
            &mut Transform,
            &mut Camera,
            &Projection,
        ),
        Added<PanOrbitCamera>,
    >,
    mut lights: Query<&mut Transform, (With<DirectionalLight>, Without<Camera>)>,
) {
    for (mut orbit, mut transform, mut camera, projection) in &mut cameras {
        // egui_bevy uses this component to identify its render target camera.
        // Keep it attached while the simulator owns camera movement.
        orbit.enabled_motion.orbit = false;
        orbit.enabled_motion.pan = false;
        orbit.enabled_motion.zoom = false;
        if let Projection::Perspective(projection) = projection {
            *transform = starting_camera(
                &parameters.field_dimensions,
                parameters.goal_height,
                projection.fov,
                aspect_ratio
                    .as_ref()
                    .map_or(projection.aspect_ratio, |aspect| aspect.0),
            );
        }
        camera.clear_color = ClearColorConfig::Default;
        for mut light in &mut lights {
            *light = Transform::from_xyz(4.0, 8.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y);
        }
    }
}

/// Frame the pitch and goals at 45 degrees, with space around the edges for labels.
fn starting_camera(
    field: &types::field_dimensions::FieldDimensions,
    goal_height: f32,
    fov: f32,
    aspect_ratio: f32,
) -> Transform {
    let half_length = field.length / 2.0 + field.border_strip_width.max(field.goal_depth);
    let half_width = field.width / 2.0 + field.border_strip_width;
    fit_camera(
        half_length,
        half_width,
        goal_height + field.goal_post_diameter / 2.0,
        fov,
        aspect_ratio,
    )
}

#[derive(Default)]
pub struct Viewport {
    fly: FlyCamera,
    selected: Option<Entity>,
    drag: Option<Drag>,
    /// Player labels painted last frame; clicking one selects that robot in Twix.
    labels: Vec<(Rect, RobotId)>,
    clicked_label: Option<RobotId>,
}
struct Drag {
    entity: Entity,
    geometry: DragGeometry,
    resume: SimulationMode,
}
impl Viewport {
    pub fn toolbar(&mut self, ui: &mut Ui, compact: bool) {
        let icon = egui_material_icons::icons::ICON_3D_ROTATION.codepoint;
        let text = if compact {
            icon.to_owned()
        } else {
            format!("{icon} Fly camera")
        };
        let response = ui
            .add(egui::Button::selectable(self.fly.captured(), text).shortcut_text("M"))
            .on_hover_text(
                "Capture the mouse to fly the camera; M or Esc releases it.\n\
                 Click a ball to drag it, or point at it and press Delete.\n\
                 Click a robot for its translation arrows and rotation rings.",
            );
        response.widget_info(|| {
            egui::WidgetInfo::selected(
                egui::Role::Button,
                ui.is_enabled(),
                self.fly.captured(),
                "Fly camera (M)",
            )
        });
        if response.clicked() {
            self.fly.capture(ui.ctx(), !self.fly.captured());
        }
    }
    pub fn captured(&self) -> bool {
        self.fly.captured()
    }
    pub fn input(&mut self, ui: &mut Ui, rect: Rect, world: &mut World) {
        if rect.is_positive() && rect.is_finite() {
            world.insert_resource(ViewportAspectRatio(rect.width() / rect.height()));
        }
        if self.fly.input(ui, rect, world) {
            self.finish_drag(world);
            return;
        }
        let hovered = ui.rect_contains_pointer(rect);
        let focused = ui.input(|input| input.focused);
        if !ui.input(|i| i.pointer.primary_down()) || !focused {
            self.finish_drag(world);
        }
        let Some(view) = CameraView::new(world, rect) else {
            return;
        };
        let Some(pointer) = ui.input(|i| i.pointer.interact_pos()) else {
            return;
        };
        let ray = view.ray(pointer);
        let label = self
            .labels
            .iter()
            .rev()
            .find(|(label, _)| label.contains(pointer))
            .map(|(_, id)| *id);
        if hovered && ui.input(|i| i.pointer.primary_pressed()) && label.is_some() {
            self.clicked_label = label;
        } else if hovered && ui.input(|i| i.pointer.primary_pressed()) {
            let handle = self.selected.and_then(|entity| {
                world.get::<ControlledRobot>(entity)?;
                let pose = world
                    .resource::<SharedPhysics>()
                    .view()
                    .object_pose(entity)?;
                pick_handle(&view, pose, pointer)
            });
            if let Some(handle) = handle {
                self.start_drag(world, self.selected.unwrap(), handle, ray);
            } else {
                self.selected = pick(world, ray);
                if let Some(entity) = self.selected
                    && world.get::<Ball>(entity).is_some()
                {
                    self.start_drag(world, entity, Handle::Ball, ray);
                }
            }
        }
        if let Some(drag) = &self.drag
            && let Some(pose) = drag.geometry.pose(ray)
        {
            let entity = drag.entity;
            world.resource::<SharedPhysics>().edit(move |physics| {
                if physics.contains_object(entity) {
                    physics.set_object_pose(entity, pose)?;
                }
                Ok(())
            });
        }
        if hovered
            && !ui.ctx().text_edit_focused()
            && ui.input(|i| i.key_pressed(Key::Delete))
            && let Some(entity) = self.selected
            && world.get::<Ball>(entity).is_some()
            && world.resource::<crate::team::Team>().referee().is_none()
        {
            self.finish_drag(world);
            world.despawn(entity);
            self.selected = None;
        }
    }
    fn start_drag(&mut self, world: &World, entity: Entity, handle: Handle, ray: Ray3d) {
        let physics = world.resource::<SharedPhysics>().view();
        if let Some(pose) = physics.object_pose(entity)
            && let Some(geometry) = DragGeometry::new(pose, handle, ray)
        {
            self.drag = Some(Drag {
                entity,
                geometry,
                resume: physics.mode,
            });
            world
                .resource::<SharedPhysics>()
                .set_mode(SimulationMode::Paused);
        }
    }
    fn finish_drag(&mut self, world: &World) {
        if let Some(drag) = self.drag.take() {
            world.resource::<SharedPhysics>().set_mode(drag.resume);
        }
    }
    /// A robot whose scene label was clicked, for Twix to select its namespace.
    pub fn take_selection(&mut self) -> Option<RobotId> {
        self.clicked_label.take()
    }
    pub fn paint(&mut self, ui: &Ui, rect: Rect, world: &mut World, selected: Option<RobotId>) {
        self.paint_scene(ui, rect, world, selected);
        if self.fly.captured() {
            capture_legend(ui, rect);
        }
    }
    fn paint_scene(&mut self, ui: &Ui, rect: Rect, world: &mut World, selected: Option<RobotId>) {
        self.labels.clear();
        if let Some(view) = CameraView::new(world, rect) {
            let team = world.resource::<crate::team::Team>();
            let members = team.members();
            let hulks_away = team.away(TeamId::Hulks);
            let parameters = world.resource::<crate::parameters::CurrentSimulatorParameters>();
            let dimensions = parameters.field_dimensions;
            let post_radius = dimensions.goal_post_diameter / 2.0;
            let half_width = dimensions.goal_inner_width / 2.0 + dimensions.goal_post_diameter;
            let goal_bounds = Aabb::from_min_max(
                Vec3::new(-dimensions.goal_depth - post_radius, 0.0, -half_width),
                Vec3::new(
                    post_radius,
                    parameters.goal_height + post_radius,
                    half_width,
                ),
            );
            let painter = ui.painter().with_clip_rect(view.rect);
            let mut goals = world.query_filtered::<&GlobalTransform, With<Goal>>();
            for transform in goals.iter(world) {
                let Some(goal) = view.project_bounds(&goal_bounds, transform) else {
                    continue;
                };
                let defending = if (transform.translation().x > 0.0) == hulks_away {
                    TeamId::Hulks
                } else {
                    TeamId::Opponents
                };
                let color = members
                    .iter()
                    .find(|member| member.id.team == defending)
                    .map_or_else(
                        || crate::autoref::team_color(ui.visuals(), defending),
                        |member| crate::widgets::jersey_color(member, ui.visuals()),
                    );
                let name = crate::autoref::name(defending);
                let font = egui::FontId::proportional(20.0);
                let width = painter
                    .layout_no_wrap(name.to_owned(), font.clone(), Color32::WHITE)
                    .size()
                    .x
                    + 16.0;
                let position = egui::pos2(goal.center().x, goal.top() - 18.0);
                let rect = Rect::from_center_size(position, egui::vec2(width, 28.0));
                let text = paint_badge(&painter, rect, color);
                painter.text(position, egui::Align2::CENTER_CENTER, name, font, text);
            }
            let mut heads =
                world.query_filtered::<(&ObjectPart, &Aabb, &GlobalTransform), With<RobotHead>>();
            let label_size = egui::vec2(46.0, 28.0);
            for (part, bounds, transform) in heads.iter(world) {
                let Some(member) = members.iter().find(|member| member.entity == Some(part.0))
                else {
                    continue;
                };
                if let Some(head) = view.project_bounds(bounds, transform) {
                    // Keep a four-point gap below the selection rim, regardless of
                    // camera distance, viewing angle, or the robot's head pose.
                    let clearance = 4.0
                        + if Some(member.id) == selected {
                            5.0
                        } else {
                            0.0
                        };
                    let position =
                        egui::pos2(head.center().x, head.top() - clearance - label_size.y / 2.0);
                    let color = crate::widgets::jersey_color(member, ui.visuals());
                    let led = member
                        .local()
                        .led_color()
                        .map_or(Color32::GRAY, |led| Color32::from_rgb(led.r, led.g, led.b));
                    let rect = Rect::from_center_size(position, label_size);
                    let painter = ui
                        .painter()
                        .with_clip_rect(rect.intersect(view.rect).expand(5.0));
                    if Some(member.id) == selected {
                        painter.rect_stroke(
                            rect.expand(3.0),
                            7.0,
                            Stroke::new(2.0, ui.visuals().selection.stroke.color),
                            egui::StrokeKind::Outside,
                        );
                    }
                    let visible = rect.intersect(view.rect);
                    if visible.is_positive() && !self.fly.captured() {
                        self.labels.push((visible, member.id));
                        ui.interact(visible, ui.scope_id().with(member.id), egui::Sense::hover())
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text(format!(
                                "Select {} in Twix",
                                crate::robot_namespace(member.id)
                            ));
                    }
                    let text = paint_badge(&painter, rect, color);
                    let accent = Rect::from_min_max(
                        egui::pos2(rect.left() + 5.0, rect.bottom() - 5.0),
                        egui::pos2(rect.right() - 5.0, rect.bottom() - 2.0),
                    );
                    painter.rect_filled(accent.expand(1.0), 2.0, Color32::from_black_alpha(180));
                    painter.rect_filled(accent, 1.0, led);
                    painter.text(
                        position - egui::vec2(0.0, 2.0),
                        egui::Align2::CENTER_CENTER,
                        crate::autoref::short(member.id),
                        egui::FontId::proportional(20.0),
                        text,
                    );
                }
            }
        }
        let Some(entity) = self.selected else {
            return;
        };
        let Some(view) = CameraView::new(world, rect) else {
            return;
        };
        let Some(pose) = world.resource::<SharedPhysics>().view().object_pose(entity) else {
            return;
        };
        let painter = ui.painter().with_clip_rect(rect);
        if world.get::<ControlledRobot>(entity).is_some() {
            for (_, points, color) in gizmo(&view, pose) {
                painter.add(egui::Shape::line(points, Stroke::new(3.0, color)));
            }
        } else if let Some(center) = view.project(pose.translation) {
            let radius = world
                .resource::<crate::parameters::CurrentSimulatorParameters>()
                .field_dimensions
                .ball_radius;
            let edge = view.project(pose.translation + view.pose.right() * radius);
            if let Some(edge) = edge {
                painter.circle_stroke(
                    center,
                    center.distance(edge) + 3.0,
                    Stroke::new(2.0, Color32::YELLOW),
                );
            }
        }
    }
}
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

/// Shortcut legend while the mouse is captured and the cursor is hidden.
fn capture_legend(ui: &Ui, rect: Rect) {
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
                            crate::widgets::keycap(ui, key);
                        }
                        ui.add_space(2.0);
                        ui.label(action);
                    }
                });
            });
        });
}
fn pick(world: &mut World, ray: Ray3d) -> Option<Entity> {
    let owners: std::collections::HashMap<_, _> = world
        .query::<(Entity, Option<&ObjectPart>, Has<Ball>)>()
        .iter(world)
        .filter_map(|(entity, part, ball)| {
            part.filter(|part| world.get::<ControlledRobot>(part.0).is_some())
                .map(|part| (entity, part.0))
                .or_else(|| ball.then_some((entity, entity)))
        })
        .collect();
    let mut state = SystemState::<MeshRayCast>::new(world);
    let mut raycast = state.get_mut(world).ok()?;
    let filter = |entity| owners.contains_key(&entity);
    let settings = MeshRayCastSettings::default().with_filter(&filter);
    raycast
        .cast_ray(ray, &settings)
        .first()
        .and_then(|(entity, _)| owners.get(entity).copied())
}
#[cfg(test)]
mod tests {
    use super::*;
    fn ray(origin: Vec3, target: Vec3) -> Ray3d {
        Ray3d::new(origin, Dir3::new(target - origin).unwrap())
    }
    #[test]
    fn ball_drag_preserves_height_and_grab_offset() {
        let pose = Transform::from_xyz(1.0, 0.12, 2.0);
        let camera = Vec3::new(0.0, 4.0, 6.0);
        let grab = pose.translation + Vec3::X * 0.1;
        let drag = DragGeometry::new(pose, Handle::Ball, ray(camera, grab)).unwrap();
        let moved = drag
            .pose(ray(camera, grab + Vec3::new(2.0, 0.0, -1.0)))
            .unwrap();
        assert!(
            moved
                .translation
                .abs_diff_eq(Vec3::new(3.0, 0.12, 1.0), 1e-5)
        );
    }
    #[test]
    fn gizmo_translation_constrains_axis_and_rotation_preserves_position() {
        let pose = Transform::from_xyz(0.0, 1.0, 0.0);
        let camera = Vec3::new(0.0, 4.0, 6.0);
        let drag = DragGeometry::new(
            pose,
            Handle::Translate(Vec3::X),
            ray(camera, pose.translation),
        )
        .unwrap();
        let moved = drag
            .pose(ray(camera, pose.translation + Vec3::new(2.0, 0.0, 0.0)))
            .unwrap();
        assert!(
            moved
                .translation
                .abs_diff_eq(Vec3::new(2.0, 1.0, 0.0), 1e-5)
        );
        let drag = DragGeometry::new(
            pose,
            Handle::Rotate(Vec3::Y),
            ray(camera, pose.translation + Vec3::X),
        )
        .unwrap();
        let moved = drag.pose(ray(camera, pose.translation + Vec3::Z)).unwrap();
        assert_eq!(moved.translation, pose.translation);
        assert!((moved.rotation * Vec3::X).abs_diff_eq(Vec3::Z, 1e-5));
    }
    #[test]
    fn starting_camera_frames_every_field_at_45_degrees() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters");
        for location in ["hsl_small", "hsl_middle", "hsl_large"] {
            let field = crate::FieldConfiguration::load(&root, location).unwrap();
            let dimensions = field.dimensions;
            let half_length =
                dimensions.length / 2.0 + dimensions.border_strip_width.max(dimensions.goal_depth);
            let half_width = dimensions.width / 2.0 + dimensions.border_strip_width;
            for aspect in [0.5, 1.0, 16.0 / 9.0] {
                let fov = PerspectiveProjection::default().fov;
                let view = CameraView {
                    pose: starting_camera(&dimensions, field.goal_height, fov, aspect),
                    rect: Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(600.0 * aspect, 600.0)),
                    scale: (fov / 2.0).tan(),
                };
                assert!((view.pose.forward().y + std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-5);
                for x in [-half_length, half_length] {
                    for z in [-half_width, half_width] {
                        for y in [0.0, field.goal_height + dimensions.goal_post_diameter / 2.0] {
                            let point = view.project(Vec3::new(x, y, z)).unwrap();
                            assert!(
                                view.rect.shrink(8.0).contains(point),
                                "{location}, aspect {aspect}: corner {point:?} outside the viewport"
                            );
                        }
                    }
                }
            }
        }
    }
}
