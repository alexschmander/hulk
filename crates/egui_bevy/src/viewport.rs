//! Camera and editor geometry shared by the local simulator and remote Twix.
//! Screen coordinates are egui points in the bounds of one Bevy viewport.
use bevy::{camera::primitives::Aabb, prelude::*};
use eframe::egui::{self, Color32, Key, Pos2, Rect, Ui};
use std::sync::{
    Arc, Weak,
    atomic::{AtomicBool, AtomicU64, Ordering},
};

/// Goal frame in local coordinates, including the outer edges of the posts.
pub fn goal_bounds(inner_width: f32, depth: f32, height: f32, post_diameter: f32) -> Aabb {
    let radius = post_diameter / 2.0;
    let half_width = inner_width / 2.0 + post_diameter;
    Aabb::from_min_max(
        Vec3::new(-depth - radius, 0.0, -half_width),
        Vec3::new(radius, height + radius, half_width),
    )
}

/// Frame a horizontal rectangle, including its tallest object, at 45 degrees.
pub fn fit_camera(
    half_length: f32,
    half_width: f32,
    max_height: f32,
    fov: f32,
    aspect_ratio: f32,
) -> Transform {
    use std::f32::consts::FRAC_1_SQRT_2;

    let scale = (fov / 2.0).tan();
    let horizontal_depth = half_length / (scale * aspect_ratio);
    let mut height = 0.0_f32;
    for y in [0.0, max_height] {
        for z in [-half_width, half_width] {
            // At 45 degrees, camera-space up and depth are rotations of field y/z.
            let vertical_depth = (y - z).abs() * FRAC_1_SQRT_2 / scale;
            let depth_offset = (y + z) * FRAC_1_SQRT_2;
            height =
                height.max((horizontal_depth.max(vertical_depth) + depth_offset) * FRAC_1_SQRT_2);
        }
    }
    height *= 1.1;
    Transform::from_xyz(0.0, height, height).looking_at(Vec3::ZERO, Vec3::Y)
}

/// Camera control stays local even when scene updates and edits cross the network.
#[derive(Default)]
pub struct FlyCamera {
    captured: Option<(egui::Context, Arc<CaptureActivity>)>,
    warp_position: Option<Pos2>,
}

// The panel may disappear while the mouse is captured. Release it even when this
// viewport no longer receives ui() calls; the plugin keeps only a weak reference.
struct CaptureActivity {
    active: AtomicBool,
    frame: AtomicU64,
}
#[derive(Default)]
struct CaptureCleanup(Weak<CaptureActivity>);
impl egui::Plugin for CaptureCleanup {
    fn debug_name(&self) -> &'static str {
        "Simulator mouse capture"
    }
    fn on_end_pass(&mut self, ui: &mut Ui) {
        if let Some(activity) = self.0.upgrade()
            && (activity.frame.load(Ordering::Relaxed) != ui.ctx().cumulative_frame_nr()
                || !ui.input(|input| input.focused))
            && activity.active.swap(false, Ordering::Relaxed)
        {
            release_cursor(ui.ctx());
        }
    }
}
// Winit cannot lock the cursor on X11 or Windows. Confine and recenter there;
// use native relative-pointer locking on Wayland and macOS.
fn needs_cursor_warp() -> bool {
    cfg!(target_os = "windows")
        || (cfg!(target_os = "linux") && std::env::var_os("WAYLAND_DISPLAY").is_none())
}
fn release_cursor(context: &egui::Context) {
    context.send_viewport_cmd(egui::ViewportCommand::CursorGrab(egui::CursorGrab::None));
    context.send_viewport_cmd(egui::ViewportCommand::CursorVisible(true));
}
fn pointer_motion(events: &[egui::Event], warp: Option<Pos2>) -> egui::Vec2 {
    let Some(warp) = warp else {
        return egui::Vec2::ZERO;
    };
    let mut previous = warp;
    let mut delta = egui::Vec2::ZERO;
    for event in events {
        if let egui::Event::PointerMoved(position) = event {
            // Native windows round egui coordinates to pixels.
            if position.distance(warp) > 1.0 {
                delta += *position - previous;
            }
            previous = *position;
        }
    }
    delta
}

impl FlyCamera {
    pub fn captured(&self) -> bool {
        self.captured.is_some()
    }
    pub fn capture(&mut self, context: &egui::Context, capture: bool) {
        self.warp_position = None;
        context.send_viewport_cmd(egui::ViewportCommand::CursorGrab(if capture {
            if needs_cursor_warp() {
                egui::CursorGrab::Confined
            } else {
                egui::CursorGrab::Locked
            }
        } else {
            egui::CursorGrab::None
        }));
        context.send_viewport_cmd(egui::ViewportCommand::CursorVisible(!capture));
        self.captured = capture.then(|| {
            let activity = Arc::new(CaptureActivity {
                active: AtomicBool::new(true),
                frame: AtomicU64::new(context.cumulative_frame_nr()),
            });
            context.with_plugin(|plugin: &mut CaptureCleanup| plugin.0 = Arc::downgrade(&activity));
            (context.clone(), activity)
        });
    }

    /// Returns true while the viewport owns the cursor. The caller should
    /// suspend picking and finish or cancel outstanding scene gestures.
    pub fn input(&mut self, ui: &Ui, rect: Rect, world: &mut World) -> bool {
        if let Some((_, activity)) = &self.captured {
            activity
                .frame
                .store(ui.ctx().cumulative_frame_nr(), Ordering::Relaxed);
            if !activity.active.load(Ordering::Relaxed) {
                self.captured = None;
            }
        }
        let hovered = ui.rect_contains_pointer(rect);
        let (toggle, escape, focused) =
            ui.input(|i| (i.key_pressed(Key::M), i.key_pressed(Key::Escape), i.focused));
        if self.captured.is_some() && (escape || !focused || toggle) {
            self.capture(ui.ctx(), false);
        } else if hovered && toggle && !ui.ctx().text_edit_focused() {
            self.capture(ui.ctx(), true);
        }
        if self.captured.is_some() {
            if needs_cursor_warp() {
                ui.ctx()
                    .send_viewport_cmd(egui::ViewportCommand::CursorPosition(rect.center()));
            }
            let mut cameras = world.query_filtered::<&mut Transform, With<Camera3d>>();
            if let Ok(mut camera) = cameras.single_mut(world) {
                ui.input(|i| {
                    let delta = if needs_cursor_warp() {
                        // X11 also reports cursor warps as motion. Use screen positions
                        // and discard our own recenter event, otherwise the camera spins.
                        pointer_motion(&i.events, self.warp_position)
                    } else {
                        i.events
                            .iter()
                            .filter_map(|event| match event {
                                egui::Event::MouseMoved(delta) => Some(*delta),
                                _ => None,
                            })
                            .fold(egui::Vec2::ZERO, |sum, delta| sum + delta)
                    };
                    let (yaw, pitch, _) = camera.rotation.to_euler(EulerRot::YXZ);
                    camera.rotation = Quat::from_euler(
                        EulerRot::YXZ,
                        yaw - delta.x * 0.003,
                        (pitch - delta.y * 0.003).clamp(-1.54, 1.54),
                        0.0,
                    );
                    let key = |key| f32::from(i.key_down(key));
                    let local =
                        Vec3::new(key(Key::D) - key(Key::A), 0.0, key(Key::S) - key(Key::W));
                    let direction = camera.rotation * local + Vec3::Y * (key(Key::E) - key(Key::Q));
                    camera.translation += direction.normalize_or_zero()
                        * i.stable_dt.min(0.05)
                        * if i.modifiers.shift { 10.0 } else { 3.0 };
                });
            }
            self.warp_position = Some(rect.center());
        }
        self.captured()
    }
}
impl Drop for FlyCamera {
    fn drop(&mut self) {
        if let Some((context, _)) = self.captured.take() {
            release_cursor(&context);
        }
    }
}

#[derive(Clone, Copy)]
pub enum Handle {
    Translate(Vec3),
    Rotate(Vec3),
    Ball,
}
pub struct DragGeometry {
    pose: Transform,
    handle: Handle,
    normal: Vec3,
    grab: Vec3,
}
impl DragGeometry {
    pub fn new(pose: Transform, handle: Handle, ray: Ray3d) -> Option<Self> {
        let normal = match handle {
            Handle::Translate(axis) => {
                (*ray.direction - axis * ray.direction.dot(axis)).try_normalize()?
            }
            Handle::Rotate(axis) => axis,
            Handle::Ball => Vec3::Y,
        };
        let grab = plane_hit(ray, pose.translation, normal)?;
        Some(Self {
            pose,
            handle,
            normal,
            grab,
        })
    }
    pub fn pose(&self, ray: Ray3d) -> Option<Transform> {
        let hit = plane_hit(ray, self.pose.translation, self.normal)?;
        let mut pose = self.pose;
        match self.handle {
            Handle::Translate(axis) => pose.translation += axis * (hit - self.grab).dot(axis),
            Handle::Ball => pose.translation += hit - self.grab,
            Handle::Rotate(axis) => {
                let from = (self.grab - pose.translation).try_normalize()?;
                let to = (hit - pose.translation).try_normalize()?;
                let angle = axis.dot(from.cross(to)).atan2(from.dot(to));
                pose.rotation = Quat::from_axis_angle(axis, angle) * pose.rotation;
            }
        }
        Some(pose)
    }
}

fn plane_hit(ray: Ray3d, point: Vec3, normal: Vec3) -> Option<Vec3> {
    let denominator = ray.direction.dot(normal);
    if denominator.abs() < 1e-5 {
        return None;
    }
    let distance = (point - ray.origin).dot(normal) / denominator;
    (distance >= 0.0).then(|| ray.get_point(distance))
}

#[derive(Clone, Copy)]
pub struct CameraView {
    pub pose: Transform,
    pub rect: Rect,
    pub scale: f32,
}
impl CameraView {
    pub fn new(world: &mut World, rect: Rect) -> Option<Self> {
        let (pose, projection) = world
            .query_filtered::<(&Transform, &Projection), With<Camera3d>>()
            .single(world)
            .ok()?;
        let Projection::Perspective(projection) = projection else {
            return None;
        };
        Some(Self {
            pose: *pose,
            rect,
            scale: (projection.fov / 2.0).tan(),
        })
    }
    pub fn ray(&self, point: Pos2) -> Ray3d {
        let x = (point.x - self.rect.center().x) * 2.0 / self.rect.height() * self.scale;
        let y = (self.rect.center().y - point.y) * 2.0 / self.rect.height() * self.scale;
        Ray3d::new(
            self.pose.translation,
            Dir3::new(self.pose.rotation * Vec3::new(x, y, -1.0)).unwrap(),
        )
    }
    pub fn project_bounds(&self, bounds: &Aabb, transform: &GlobalTransform) -> Option<Rect> {
        let mut rect = Rect::NOTHING;
        let min = bounds.min();
        let max = bounds.max();
        for x in [min.x, max.x] {
            for y in [min.y, max.y] {
                for z in [min.z, max.z] {
                    let point = transform.transform_point(Vec3::new(x, y, z));
                    rect.extend_with(self.project(point)?);
                }
            }
        }
        Some(rect)
    }
    pub fn project(&self, point: Vec3) -> Option<Pos2> {
        let local = self.pose.rotation.inverse() * (point - self.pose.translation);
        if local.z >= -0.01 {
            return None;
        }
        let scale = self.rect.height() / (-2.0 * local.z * self.scale);
        Some(self.rect.center() + egui::vec2(local.x, -local.y) * scale)
    }
}

pub fn gizmo(view: &CameraView, pose: Transform) -> Vec<(Handle, Vec<Pos2>, Color32)> {
    let mut handles = Vec::new();
    for (axis, color) in [
        (Vec3::X, Color32::LIGHT_RED),
        (Vec3::Y, Color32::LIGHT_GREEN),
        (Vec3::Z, Color32::LIGHT_BLUE),
    ] {
        if let (Some(start), Some(end)) = (
            view.project(pose.translation),
            view.project(pose.translation + axis * 0.8),
        ) {
            let direction = (end - start).normalized();
            let side = egui::vec2(-direction.y, direction.x);
            handles.push((
                Handle::Translate(axis),
                vec![
                    start,
                    end,
                    end - direction * 10.0 + side * 5.0,
                    end,
                    end - direction * 10.0 - side * 5.0,
                ],
                color,
            ));
        }
        let tangent = if axis == Vec3::Y { Vec3::X } else { Vec3::Y };
        let bitangent = axis.cross(tangent);
        let points: Option<Vec<_>> = (0..=64)
            .map(|i| {
                let angle = i as f32 * std::f32::consts::TAU / 64.0;
                view.project(
                    pose.translation + (tangent * angle.cos() + bitangent * angle.sin()) * 0.58,
                )
            })
            .collect();
        if let Some(points) = points {
            handles.push((Handle::Rotate(axis), points, color));
        }
    }
    handles
}
fn segment_distance(point: Pos2, a: Pos2, b: Pos2) -> f32 {
    let line = b - a;
    let t = ((point - a).dot(line) / line.length_sq().max(1e-6)).clamp(0.0, 1.0);
    point.distance(a + t * line)
}

/// Return the closest axis or rotation ring within the selection tolerance.
pub fn pick_handle(view: &CameraView, pose: Transform, pointer: Pos2) -> Option<Handle> {
    gizmo(view, pose)
        .into_iter()
        .filter_map(|(handle, points, _)| {
            let distance = points
                .windows(2)
                .map(|line| segment_distance(pointer, line[0], line[1]))
                .fold(f32::INFINITY, f32::min);
            (distance < 8.0).then_some((distance, handle))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, handle)| handle)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cursor_recentering_does_not_rotate_the_camera() {
        let center = egui::pos2(400.03125, 300.03125);
        let rounded = egui::pos2(400.0, 300.0);
        assert_eq!(
            pointer_motion(
                &[
                    egui::Event::PointerMoved(rounded),
                    egui::Event::PointerMoved(egui::pos2(430.0, 301.0)),
                    egui::Event::PointerMoved(rounded),
                ],
                Some(center)
            ),
            egui::vec2(30.0, 1.0)
        );
        let center = rounded;
        let events = [
            egui::Event::PointerMoved(center),
            egui::Event::PointerMoved(center + egui::vec2(10.0, -5.0)),
            egui::Event::PointerMoved(center),
        ];
        assert_eq!(
            pointer_motion(&events, Some(center)),
            egui::vec2(10.0, -5.0)
        );
        assert_eq!(
            pointer_motion(&[egui::Event::PointerMoved(center)], Some(center)),
            egui::Vec2::ZERO
        );
    }
    #[test]
    fn projection_and_picking_use_the_same_viewport_coordinates() {
        let view = CameraView {
            pose: Transform::from_xyz(0.0, 4.0, 11.0).looking_at(Vec3::ZERO, Vec3::Y),
            rect: Rect::from_min_size(egui::pos2(17.0, 123.0), egui::vec2(800.0, 600.0)),
            scale: (std::f32::consts::FRAC_PI_4 / 2.0).tan(),
        };
        for point in [Vec3::ZERO, Vec3::new(1.0, 0.0, 2.0)] {
            let ray = view.ray(view.project(point).unwrap());
            assert!((*ray.direction).abs_diff_eq((point - ray.origin).normalize(), 1e-5));
        }
        assert!(plane_hit(Ray3d::new(Vec3::Y, Dir3::X), Vec3::ZERO, Vec3::Y).is_none());
    }
}
