use std::f32::consts::FRAC_PI_2;

use super::Ball;
use bevy::{
    asset::RenderAssetUsages,
    image::{CompressedImageFormats, ImageSampler, ImageType},
    prelude::*,
};

use crate::scene::visual::ObjectVisualAssets;
use crate::{
    bevy_mujoco::{MjcfObject, MujocoBody},
    parameters::{BallParameters, CurrentSimulatorParameters},
};

const BALL_BASE_COLOR: &str = "textures/football_base_color.png";
const BALL_NORMAL_MAP: &str = "textures/football_normal.png";

/// Live balls in insertion order, independent of entity index reuse.
#[derive(Default, Resource)]
pub struct SpawnedBalls(pub Vec<Entity>);

pub fn record_spawn(event: On<Add<Ball>>, mut balls: ResMut<SpawnedBalls>) {
    balls.0.push(event.entity);
}

pub fn record_removal(event: On<Remove<Ball>>, mut balls: ResMut<SpawnedBalls>) {
    balls.0.retain(|entity| *entity != event.entity);
}

pub struct BallAssets {
    mesh: Handle<Mesh>,
    solid: Handle<StandardMaterial>,
    radius: f32,
    parameters: BallParameters,
}

impl BallAssets {
    pub fn load(world: &mut World) -> Self {
        let current = world.resource::<CurrentSimulatorParameters>();
        let radius = current.field_dimensions.ball_radius;
        let parameters = current.parameters.ball.clone();
        let mut load = |path: &str, srgb| {
            let bytes = std::fs::read(crate::assets::simulator_root().join("assets").join(path))
                .expect("read ball texture");
            let image = Image::from_buffer(
                &bytes,
                ImageType::Extension("png"),
                CompressedImageFormats::NONE,
                srgb,
                ImageSampler::default(),
                RenderAssetUsages::default(),
            )
            .expect("decode ball texture");
            world.resource_mut::<Assets<Image>>().add(image)
        };
        let base_color_texture = load(BALL_BASE_COLOR, true);
        let normal_map_texture = load(BALL_NORMAL_MAP, false);
        let mesh = world.resource_mut::<Assets<Mesh>>().add(ball_mesh(radius));
        let mut materials = world.resource_mut::<Assets<StandardMaterial>>();
        Self {
            mesh,
            solid: materials.add(StandardMaterial {
                base_color_texture: Some(base_color_texture.clone()),
                normal_map_texture: Some(normal_map_texture.clone()),
                perceptual_roughness: 0.8,
                ..default()
            }),
            radius,
            parameters,
        }
    }

    fn mjcf_object(&self) -> MjcfObject {
        super::object(self.radius, &self.parameters).grounded()
    }

    fn set_parameters(
        &mut self,
        radius: f32,
        parameters: BallParameters,
        meshes: &mut Assets<Mesh>,
    ) {
        if self.radius.to_bits() != radius.to_bits() {
            meshes
                .insert(self.mesh.id(), ball_mesh(radius))
                .expect("ball mesh should exist");
        }
        self.radius = radius;
        self.parameters = parameters;
    }
}

pub fn spawn(commands: &mut Commands, assets: &BallAssets, transform: Transform) -> Entity {
    let mut ball = commands.spawn_empty();
    let entity = ball.id();
    ball.insert((
        Ball,
        assets.mjcf_object(),
        MujocoBody::new(entity, "ball"),
        Mesh3d(assets.mesh.clone()),
        MeshMaterial3d(assets.solid.clone()),
        transform,
    ));
    entity
}

pub fn update_ball_dimensions(
    parameters: Res<CurrentSimulatorParameters>,
    mut assets: ResMut<ObjectVisualAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut balls: Query<&mut MjcfObject, With<Ball>>,
) {
    let radius = parameters.field_dimensions.ball_radius;
    let ball_parameters = &parameters.parameters.ball;
    if assets.ball.radius.to_bits() == radius.to_bits()
        && assets.ball.parameters == *ball_parameters
    {
        return;
    }

    assets
        .ball
        .set_parameters(radius, ball_parameters.clone(), &mut meshes);
    for mut object in &mut balls {
        *object = assets.ball.mjcf_object();
    }
}

fn ball_mesh(radius: f32) -> Mesh {
    let mut mesh = Sphere::new(radius)
        .mesh()
        .uv(64, 32)
        .transformed_by(Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)));
    mesh.generate_tangents()
        .expect("UV sphere should support tangent generation");
    mesh
}
