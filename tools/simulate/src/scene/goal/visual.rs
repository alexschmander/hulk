use bevy::prelude::*;
use simulator_protocol::scene::goal::{GoalDimensions, GoalPrimitive, GoalShape, goal_primitives};

use super::{Goal, dimensions};
use crate::{
    bevy_mujoco::{MjcfObject, MujocoBody, from_mujoco},
    parameters::CurrentSimulatorParameters,
    scene::visual::ObjectVisualAssets,
};

#[derive(Component)]
pub(crate) struct GoalPartIndex(usize);

struct GoalPart {
    mesh: Handle<Mesh>,
    solid: Handle<StandardMaterial>,
    transform: Transform,
}

pub struct GoalAssets {
    parts: Vec<GoalPart>,
    dimensions: GoalDimensions,
}

impl GoalAssets {
    pub fn load(world: &mut World) -> Self {
        let parameters = world.resource::<CurrentSimulatorParameters>();
        let dimensions = dimensions(&parameters.field_dimensions, parameters.goal_height);
        let solid = world
            .resource_mut::<Assets<StandardMaterial>>()
            .add(StandardMaterial {
                base_color: Color::WHITE,
                perceptual_roughness: 0.8,
                ..default()
            });
        let mut parts = Vec::with_capacity(70);
        for primitive in goal_primitives(dimensions) {
            let mesh = world
                .resource_mut::<Assets<Mesh>>()
                .add(mesh_from_primitive(primitive));
            parts.push(GoalPart {
                mesh,
                solid: solid.clone(),
                transform: from_mujoco(primitive.position, primitive.rotation),
            });
        }

        Self { parts, dimensions }
    }

    fn mjcf_object(&self) -> MjcfObject {
        super::object_from_dimensions(self.dimensions)
            .grounded()
            .reapply_pose_on_change()
    }

    fn update_dimensions(&mut self, dimensions: GoalDimensions, meshes: &mut Assets<Mesh>) {
        let primitives = goal_primitives(dimensions);
        assert_eq!(self.parts.len(), primitives.len());
        for (part, primitive) in self.parts.iter_mut().zip(primitives) {
            meshes
                .insert(part.mesh.id(), mesh_from_primitive(primitive))
                .expect("goal mesh should exist");
            part.transform = from_mujoco(primitive.position, primitive.rotation);
        }
        self.dimensions = dimensions;
    }

    fn insert_visual(&self, commands: &mut Commands, root: Entity) {
        commands.entity(root).with_children(|parent| {
            for (index, part) in self.parts.iter().enumerate() {
                parent.spawn((
                    GoalPartIndex(index),
                    Mesh3d(part.mesh.clone()),
                    MeshMaterial3d(part.solid.clone()),
                    part.transform,
                ));
            }
        });
    }
}

pub fn spawn(commands: &mut Commands, assets: &GoalAssets, transform: Transform) -> Entity {
    let mut goal = commands.spawn_empty();
    let entity = goal.id();
    goal.insert((
        Goal,
        assets.mjcf_object(),
        MujocoBody::new(entity, "goal"),
        transform,
        Visibility::default(),
    ));
    assets.insert_visual(commands, entity);
    entity
}

pub(crate) fn update_goal_dimensions(
    parameters: Res<CurrentSimulatorParameters>,
    mut assets: ResMut<ObjectVisualAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut goals: Query<&mut MjcfObject, (With<Goal>, Without<GoalPartIndex>)>,
    mut visual_parts: Query<(&GoalPartIndex, &mut Transform), Without<Goal>>,
) {
    let dimensions = dimensions(&parameters.field_dimensions, parameters.goal_height);
    if assets.goal.dimensions == dimensions {
        return;
    }

    assets.goal.update_dimensions(dimensions, &mut meshes);
    for (index, mut transform) in &mut visual_parts {
        *transform = assets.goal.parts[index.0].transform;
    }
    for mut object in &mut goals {
        *object = assets.goal.mjcf_object();
    }
}

fn mesh_from_primitive(primitive: GoalPrimitive) -> Mesh {
    let radius = primitive.radius as f32;
    let length = 2.0 * primitive.half_length as f32;
    match primitive.kind {
        GoalShape::Capsule => Capsule3d::new(radius, length).mesh().build(),
        GoalShape::Cylinder => Cylinder::new(radius, length).mesh().build(),
    }
}
