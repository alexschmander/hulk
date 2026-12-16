use std::collections::HashMap;

use bevy::prelude::*;

use super::object::ObjectPart;
use crate::bevy_mujoco::MujocoBody;
use simulator_protocol::scene::{LINKS, RobotMaterial};

#[derive(Component)]
pub(crate) struct RobotHead;

#[derive(Resource)]
pub struct RobotAssets {
    meshes: HashMap<&'static str, Handle<Mesh>>,
    silver: Handle<StandardMaterial>,
    black: Handle<StandardMaterial>,
    metal: Handle<StandardMaterial>,
    logo: Handle<StandardMaterial>,
}

impl FromWorld for RobotAssets {
    fn from_world(world: &mut World) -> Self {
        let meshes = LINKS
            .iter()
            .map(|link| {
                let path = crate::assets::simulator_root()
                    .join("assets/meshes")
                    .join(link.mesh);
                let mesh = std::fs::read(&path)
                    .map_err(|error| error.to_string())
                    .and_then(|bytes| simulator_ui::robot_mesh::load_binary_stl(&bytes))
                    .unwrap_or_else(|error| panic!("failed to load {}: {error}", path.display()));
                (link.mesh, world.resource_mut::<Assets<Mesh>>().add(mesh))
            })
            .collect();
        let mut materials = world.resource_mut::<Assets<StandardMaterial>>();
        let material = |color: Color,
                        metallic: f32,
                        roughness: f32,
                        alpha: f32,
                        materials: &mut Assets<StandardMaterial>| {
            materials.add(StandardMaterial {
                base_color: color.with_alpha(alpha),
                metallic,
                perceptual_roughness: roughness,
                alpha_mode: if alpha < 1.0 {
                    AlphaMode::Blend
                } else {
                    AlphaMode::Opaque
                },
                ..default()
            })
        };

        Self {
            meshes,
            silver: material(Color::srgb(0.8, 0.8, 0.8), 0.0, 0.5, 1.0, &mut materials),
            black: material(Color::srgb(0.1, 0.1, 0.1), 0.0, 0.5, 1.0, &mut materials),
            metal: material(Color::srgb(0.1, 0.1, 0.1), 0.1, 0.9, 1.0, &mut materials),
            logo: material(
                Color::srgb(0.792_156_9, 0.819_607_85, 0.933_333_34),
                0.0,
                0.5,
                1.0,
                &mut materials,
            ),
        }
    }
}

impl RobotAssets {
    fn material(&self, material: RobotMaterial) -> Handle<StandardMaterial> {
        match material {
            RobotMaterial::Silver => self.silver.clone(),
            RobotMaterial::Black => self.black.clone(),
            RobotMaterial::Metal => self.metal.clone(),
            RobotMaterial::Logo => self.logo.clone(),
        }
    }
}

pub fn spawn(commands: &mut Commands, assets: &RobotAssets, transform: Transform) -> Entity {
    let owner = commands.spawn((super::robot_body(), transform)).id();

    for link in LINKS {
        let mut part = commands.spawn((
            Name::new(link.mesh),
            ObjectPart(owner),
            MujocoBody::new(owner, link.body),
            Mesh3d(assets.meshes[link.mesh].clone()),
            MeshMaterial3d(assets.material(link.material)),
            Transform::default(),
            Visibility::Hidden,
        ));
        if link.body == "Head_2" {
            part.insert(RobotHead);
        }
    }

    owner
}
