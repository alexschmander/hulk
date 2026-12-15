//! Bevy owns a local camera and visual entities only. There are no simulation systems here.
use crate::panels::map_3d::{field_markings_mesh, pickable_robot_mesh};
use bevy::{
    asset::RenderAssetUsages,
    camera_controller::pan_orbit_camera::prelude::PanOrbitCamera,
    ecs::system::SystemState,
    image::{CompressedImageFormats, ImageSampler, ImageType},
    picking::mesh_picking::ray_cast::{MeshRayCast, MeshRayCastSettings},
    prelude::*,
};
use egui_bevy::viewport::fit_camera;
use simulator_protocol::{
    Phase, Snapshot,
    scene::{
        Field, LINKS, ObjectId, Pose, RobotMaterial, Scene,
        goal::{GoalDimensions, GoalShape, goal_primitives},
    },
};
use std::{
    borrow::Cow,
    collections::HashMap,
    f32::consts::FRAC_PI_2,
    sync::Arc,
    time::{Duration, Instant},
};
use types::field_dimensions::FieldDimensions;

pub fn transform(pose: Pose) -> Transform {
    let [x, y, z] = pose.position_m;
    let [i, j, k, w] = pose.orientation_xyzw;
    Transform::from_xyz(x, z, -y).with_rotation(Quat::from_xyzw(i, k, -j, w).normalize())
}

pub fn pose(transform: Transform) -> Pose {
    let [x, y, z] = transform.translation.to_array();
    let [i, j, k, w] = transform.rotation.normalize().to_array();
    Pose {
        position_m: [x, -z, y],
        orientation_xyzw: [i, -k, j, w],
    }
}

fn compatible(a: &Snapshot, b: &Snapshot) -> bool {
    if a.session != b.session
        || a.phase != Phase::Running
        || b.phase != Phase::Running
        || a.revision != b.revision
        || a.sequence.checked_add(1) != Some(b.sequence)
        || a.players.len() != b.players.len()
        || !a
            .players
            .iter()
            .zip(&b.players)
            .all(|(a, b)| a.id == b.id && a.instance == b.instance)
    {
        return false;
    }
    let (Some(a), Some(b)) = (&a.scene, &b.scene) else {
        return false;
    };
    a.sampled_tick < b.sampled_tick
        && a.field == b.field
        && a.goals == b.goals
        && a.robots.len() == b.robots.len()
        && a.balls.len() == b.balls.len()
        && a.robots
            .iter()
            .zip(&b.robots)
            .all(|(a, b)| a.id == b.id && a.epoch == b.epoch)
        && a.balls
            .iter()
            .zip(&b.balls)
            .all(|(a, b)| a.id == b.id && a.epoch == b.epoch)
}

fn interpolate(start: Pose, end: &mut Pose, t: f32) {
    let a = transform(start);
    let b = transform(*end);
    *end = pose(
        Transform::from_translation(a.translation.lerp(b.translation, t))
            .with_rotation(a.rotation.slerp(b.rotation, t)),
    );
}

/// Retain at most two complete frames. The view lags by at most one normal
/// publication interval. Gaps and edits snap directly to the new authority.
#[derive(Default)]
pub struct Frames {
    latest: Option<(Arc<Snapshot>, Instant)>,
    previous: Option<(Arc<Snapshot>, Duration)>,
}

impl Frames {
    pub fn push(&mut self, frame: Arc<Snapshot>, now: Instant) {
        if let Some((latest, _)) = &self.latest
            && latest.session == frame.session
            && (frame.sequence < latest.sequence
                || (latest.sequence == frame.sequence
                    && latest.phase == frame.phase
                    && latest.revision == frame.revision))
        {
            return;
        }
        self.previous = self.latest.take().and_then(|(old, time)| {
            let duration = now.saturating_duration_since(time);
            (duration <= Duration::from_millis(100) && compatible(&old, &frame))
                .then_some((old, duration))
        });
        self.latest = Some((frame, now));
    }

    pub fn display(&self, now: Instant) -> Option<Cow<'_, Scene>> {
        let (current, time) = self.latest.as_ref()?;
        let current = current.scene.as_ref()?;
        if let Some((old, duration)) = &self.previous
            && let Some(previous) = &old.scene
            && now.saturating_duration_since(*time) < *duration
        {
            let t = now.saturating_duration_since(*time).as_secs_f32() / duration.as_secs_f32();
            let mut display = current.clone();
            for (a, b) in previous.robots.iter().zip(&mut display.robots) {
                interpolate(a.pose, &mut b.pose, t);
                for (a, b) in a.links.iter().zip(&mut b.links) {
                    interpolate(*a, b, t);
                }
            }
            for (a, b) in previous.balls.iter().zip(&mut display.balls) {
                interpolate(a.pose, &mut b.pose, t);
            }
            return Some(Cow::Owned(display));
        }
        Some(Cow::Borrowed(current))
    }
}

#[derive(Resource)]
pub struct CameraHome {
    field: Field,
    aspect: f32,
    framing: Framing,
}

enum Framing {
    Fit,
    Fitted,
    Manual,
}

impl CameraHome {
    pub fn new(field: Field, aspect: f32) -> Self {
        Self {
            field,
            aspect,
            framing: Framing::Fit,
        }
    }

    pub fn fit(&mut self) {
        self.framing = Framing::Fit;
    }

    pub fn manual(&mut self) {
        self.framing = Framing::Manual;
    }

    pub fn resize(&mut self, aspect: f32) {
        if self.aspect != aspect && matches!(self.framing, Framing::Fitted) {
            self.fit();
        }
        self.aspect = aspect;
    }
}

pub fn camera(
    mut home: ResMut<CameraHome>,
    mut cameras: Query<(
        &mut PanOrbitCamera,
        &mut Transform,
        &Projection,
        &mut Camera,
    )>,
) {
    if !matches!(home.framing, Framing::Fit) {
        return;
    }
    for (mut orbit, mut pose, projection, mut camera) in &mut cameras {
        orbit.enabled_motion.orbit = false;
        orbit.enabled_motion.pan = false;
        orbit.enabled_motion.zoom = false;
        camera.clear_color = Color::srgb(0.10, 0.13, 0.16).into();
        if let Projection::Perspective(projection) = projection {
            let f = home.field;
            *pose = fit_camera(
                f.length * 0.5 + f.border_strip_width.max(f.goal_depth),
                f.width * 0.5 + f.border_strip_width,
                f.goal_height + f.goal_post_diameter * 0.5,
                projection.fov,
                home.aspect,
            );
            home.framing = Framing::Fitted;
        }
    }
}

fn dimensions(f: Field) -> FieldDimensions {
    FieldDimensions {
        length: f.length,
        width: f.width,
        ball_radius: f.ball_radius,
        line_width: f.line_width,
        border_strip_width: f.border_strip_width,
        penalty_marker_size: f.penalty_marker_size,
        penalty_marker_distance: f.penalty_marker_distance,
        goal_box_area_length: f.goal_box_area_length,
        goal_box_area_width: f.goal_box_area_width,
        penalty_area_length: f.penalty_area_length,
        penalty_area_width: f.penalty_area_width,
        center_circle_diameter: f.center_circle_diameter,
        goal_inner_width: f.goal_inner_width,
        goal_post_diameter: f.goal_post_diameter,
        goal_depth: f.goal_depth,
        corner_arc_radius: f.corner_arc_radius,
    }
}

#[derive(Component, Clone, Copy)]
struct Pickable(ObjectId);

type Part = (Mesh3d, MeshMaterial3d<StandardMaterial>);

fn mesh(world: &mut World, mesh: impl Into<Mesh>) -> Mesh3d {
    Mesh3d(world.resource_mut::<Assets<Mesh>>().add(mesh.into()))
}

fn material(world: &mut World, material: StandardMaterial) -> MeshMaterial3d<StandardMaterial> {
    MeshMaterial3d(
        world
            .resource_mut::<Assets<StandardMaterial>>()
            .add(material),
    )
}

fn football(world: &mut World, radius: f32) -> Result<Part, String> {
    let mut image = |bytes, srgb| {
        let texture = Image::from_buffer(
            bytes,
            ImageType::Extension("png"),
            CompressedImageFormats::NONE,
            srgb,
            ImageSampler::default(),
            RenderAssetUsages::default(),
        )
        .map_err(|error| format!("Could not decode the football texture. {error}"))?;
        Ok::<_, String>(world.resource_mut::<Assets<Image>>().add(texture))
    };
    let base_color_texture = image(
        include_bytes!("../../../../../simulate/assets/textures/football_base_color.png"),
        true,
    )?;
    let normal_map_texture = image(
        include_bytes!("../../../../../simulate/assets/textures/football_normal.png"),
        false,
    )?;
    let mut sphere = Sphere::new(radius)
        .mesh()
        .uv(64, 32)
        .transformed_by(Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)));
    sphere
        .generate_tangents()
        .map_err(|error| format!("Football mesh error. {error}"))?;
    Ok((
        mesh(world, sphere),
        material(
            world,
            StandardMaterial {
                base_color_texture: Some(base_color_texture),
                normal_map_texture: Some(normal_map_texture),
                perceptual_roughness: 0.8,
                ..default()
            },
        ),
    ))
}

/// Handles are shared across the ten players. Scene edits never reload meshes.
pub struct Models {
    pub field: Field,
    links: Vec<Part>,
    ball: Part,
    goals: [Entity; 2],
    bodies: HashMap<ObjectId, Vec<Entity>>,
}

impl Models {
    pub fn load(world: &mut World, field: Field) -> Result<Self, String> {
        let links = LINKS
            .iter()
            .map(|link| {
                let body = pickable_robot_mesh(link.mesh)?;
                let (base_color, metallic, perceptual_roughness) = match link.material {
                    RobotMaterial::Silver => (Color::srgb(0.8, 0.8, 0.8), 0.0, 0.5),
                    RobotMaterial::Black => (Color::srgb(0.1, 0.1, 0.1), 0.0, 0.5),
                    RobotMaterial::Metal => (Color::srgb(0.1, 0.1, 0.1), 0.1, 0.9),
                    RobotMaterial::Logo => (Color::srgb(0.792, 0.820, 0.933), 0.0, 0.5),
                };
                Ok::<_, String>((
                    mesh(world, body),
                    material(
                        world,
                        StandardMaterial {
                            base_color,
                            metallic,
                            perceptual_roughness,
                            ..default()
                        },
                    ),
                ))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let ball = football(world, field.ball_radius)?;
        let grass = mesh(
            world,
            Plane3d::default()
                .mesh()
                .size(
                    field.length + 2. * field.border_strip_width,
                    field.width + 2. * field.border_strip_width,
                )
                .build(),
        );
        let green = material(
            world,
            StandardMaterial {
                base_color: Color::srgb(0.04, 0.34, 0.13),
                perceptual_roughness: 0.95,
                ..default()
            },
        );
        world.spawn((grass, green));
        let marks = mesh(world, field_markings_mesh(&dimensions(field)));
        let white = material(
            world,
            StandardMaterial {
                base_color: Color::WHITE,
                unlit: true,
                cull_mode: None,
                ..default()
            },
        );
        // Map 3D raises markings for overlays. Keep them at the simulated surface.
        world.spawn((marks, white.clone(), Transform::from_xyz(0., -0.023, 0.)));

        let goals = std::array::from_fn(|_| {
            world
                .spawn((Transform::default(), Visibility::default()))
                .id()
        });
        for primitive in goal_primitives(GoalDimensions::from(&field)) {
            let radius = primitive.radius as f32;
            let length = primitive.half_length as f32 * 2.;
            let geometry = match primitive.kind {
                GoalShape::Capsule => mesh(world, Capsule3d::new(radius, length)),
                GoalShape::Cylinder => mesh(world, Cylinder::new(radius, length)),
            };
            let [w, x, y, z] = primitive.rotation.map(|v| v as f32);
            let local = transform(Pose {
                position_m: primitive.position.map(|v| v as f32),
                orientation_xyzw: [x, y, z, w],
            });
            for goal in goals {
                world.spawn((geometry.clone(), white.clone(), local, ChildOf(goal)));
            }
        }
        Ok(Self {
            field,
            links,
            ball,
            goals,
            bodies: HashMap::new(),
        })
    }

    pub fn head(&self, id: simulator_protocol::RobotId) -> Option<Entity> {
        let head = LINKS.iter().position(|link| link.body == "Head_2")?;
        self.bodies.get(&ObjectId::Robot(id))?.get(head).copied()
    }

    pub fn update(&mut self, world: &mut World, scene: &Scene) {
        self.bodies.retain(|object, entities| {
            if object_pose(scene, *object).is_some() {
                return true;
            }
            for entity in entities {
                world.despawn(*entity);
            }
            false
        });
        for (root, pose) in self.goals.into_iter().zip(scene.goals) {
            *world.get_mut::<Transform>(root).unwrap() = transform(pose);
        }
        for robot in &scene.robots {
            let object = ObjectId::Robot(robot.id);
            let entities = self.bodies.entry(object).or_insert_with(|| {
                self.links
                    .iter()
                    .map(|part| world.spawn((part.clone(), Pickable(object))).id())
                    .collect()
            });
            for (entity, pose) in entities.iter().zip(&robot.links) {
                *world.get_mut::<Transform>(*entity).unwrap() = transform(*pose);
            }
        }
        for ball in &scene.balls {
            let object = ObjectId::Ball(ball.id);
            let entities = self
                .bodies
                .entry(object)
                .or_insert_with(|| vec![world.spawn((self.ball.clone(), Pickable(object))).id()]);
            *world.get_mut::<Transform>(entities[0]).unwrap() = transform(ball.pose);
        }
    }
}

pub fn object_pose(scene: &Scene, object: ObjectId) -> Option<Pose> {
    match object {
        ObjectId::Robot(id) => scene.robots.iter().find(|r| r.id == id).map(|r| r.pose),
        ObjectId::Ball(id) => scene.balls.iter().find(|b| b.id == id).map(|b| b.pose),
        ObjectId::Goal(number) => scene.goals.get(usize::from(number)).copied(),
    }
}

pub fn pick(world: &mut World, ray: Ray3d) -> Option<ObjectId> {
    let owners = world
        .query::<(Entity, &Pickable)>()
        .iter(world)
        .map(|(entity, pickable)| (entity, pickable.0))
        .collect::<HashMap<_, _>>();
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
    use crate::remote::tests::snapshot;
    use simulator_protocol::{RobotId, TeamId};

    #[test]
    fn world_to_viewer_axes_round_trip_translation_and_yaw() {
        let original = Pose {
            position_m: [2., -4., 1.],
            orientation_xyzw: Quat::from_rotation_z(FRAC_PI_2).to_array(),
        };
        let viewer = transform(original);
        assert_eq!(viewer.translation, Vec3::new(2., 1., 4.));
        assert!((viewer.rotation * Vec3::X).abs_diff_eq(Vec3::NEG_Z, 1e-5));
        assert_eq!(pose(viewer).position_m, original.position_m);
        assert!(
            Quat::from_array(pose(viewer).orientation_xyzw)
                .abs_diff_eq(Quat::from_array(original.orientation_xyzw), 1e-5,)
        );
    }

    #[test]
    fn bounded_interpolation_snaps_across_edits_drops_and_replacement() {
        let original = snapshot();
        let mut next = original.clone();
        next.sequence += 1;
        let scene = next.scene.as_mut().unwrap();
        scene.sampled_tick += 10;
        scene.balls[0].pose.position_m[0] = 2.;
        scene.robots[0].links[2].position_m[0] = 2.;
        scene.validate().unwrap();
        let now = Instant::now();
        let show = |frame: Snapshot, gap: u64| {
            let mut frames = Frames::default();
            let received = now + Duration::from_millis(gap);
            frames.push(Arc::new(original.clone()), now);
            frames.push(Arc::new(frame), received);
            frames
                .display(received + Duration::from_millis(15))
                .unwrap()
                .into_owned()
        };
        let halfway = show(next.clone(), 30);
        assert_eq!(halfway.balls[0].pose.position_m[0], 1.);
        assert_eq!(halfway.robots[0].links[2].position_m[0], 0.);
        assert_eq!(show(next.clone(), 101), *next.scene.as_ref().unwrap());
        for change in [
            (|s: &mut Snapshot| s.phase = Phase::Paused) as fn(&mut Snapshot),
            |s| s.session = "restart".into(),
            |s| s.sequence += 1,
            |s| s.revision += 1,
            |s| s.players[0].instance = Some("new".into()),
            |s| s.scene.as_mut().unwrap().balls[0].epoch += 1,
            |s| s.scene.as_mut().unwrap().robots[0].epoch += 1,
            |s| s.scene.as_mut().unwrap().balls.clear(),
        ] {
            let mut changed = next.clone();
            change(&mut changed);
            assert_eq!(show(changed.clone(), 30), changed.scene.unwrap());
        }
    }

    #[test]
    fn ten_players_have_all_articulated_links_and_stable_object_ids() {
        let mut scene = snapshot().scene.unwrap();
        let robot = scene.robots.pop().unwrap();
        for team in TeamId::ALL {
            for number in 1..=5 {
                let mut robot = robot.clone();
                robot.id = RobotId { team, number };
                robot.pose.position_m[1] = number as f32;
                for (index, link) in robot.links.iter_mut().enumerate() {
                    link.position_m[1] = number as f32 + 0.01 * index.saturating_sub(1) as f32;
                }
                scene.robots.push(robot);
            }
        }
        scene.validate().unwrap();
        let mut world = World::new();
        world.init_resource::<Assets<Mesh>>();
        world.init_resource::<Assets<Image>>();
        world.init_resource::<Assets<StandardMaterial>>();
        let mut models = Models::load(&mut world, scene.field).unwrap();
        models.update(&mut world, &scene);
        assert_eq!(models.bodies.len(), 11);
        for robot in &scene.robots {
            let entities = &models.bodies[&ObjectId::Robot(robot.id)];
            assert_eq!(entities.len(), LINKS.len());
            for (&entity, &link) in entities.iter().zip(&robot.links) {
                assert_eq!(*world.get::<Transform>(entity).unwrap(), transform(link));
            }
        }
        let ball = models.bodies[&ObjectId::Ball(7)][0];
        let robot = models.bodies[&ObjectId::Robot(RobotId::FIRST)].clone();
        scene.balls[0].id = 12;
        scene.robots.reverse();
        models.update(&mut world, &scene);
        assert!(world.get_entity(ball).is_err());
        assert!(models.bodies.contains_key(&ObjectId::Ball(12)));
        assert_eq!(models.bodies[&ObjectId::Robot(RobotId::FIRST)], robot);
    }
}
