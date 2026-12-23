pub mod ball;
pub mod command_vectors;
mod crowd;
pub mod environment;
pub mod field;
pub mod goal;
mod led;
pub mod lighting;
mod mesh;
mod net;
pub mod object;
pub mod robot;
pub mod stadium;
pub mod turf;
pub mod visual;

use bevy::{
    light::{DirectionalLightShadowMap, ShadowFilteringMethod},
    prelude::*,
};

use crate::bevy_mujoco::{MujocoModelUpdateSet, MujocoPoseUpdateSet};

/// Whether to draw less for weak GPUs. Can change at any time.
#[derive(Resource, Default)]
pub struct ReducedGraphics(pub bool);

/// Only drawn with full graphics.
#[derive(Component)]
struct Extra;

fn reduce_graphics(
    reduced: Res<ReducedGraphics>,
    mut shadow_map: ResMut<DirectionalLightShadowMap>,
    mut shadow_filters: Query<&mut ShadowFilteringMethod>,
    mut extras: Query<&mut Visibility, With<Extra>>,
) {
    let (size, filter, visibility) = if reduced.0 {
        (2048, ShadowFilteringMethod::Hardware2x2, Visibility::Hidden)
    } else {
        (4096, ShadowFilteringMethod::Gaussian, Visibility::Inherited)
    };
    if shadow_map.size != size {
        shadow_map.size = size;
    }
    for mut current in &mut shadow_filters {
        current.set_if_neq(filter);
    }
    for mut current in &mut extras {
        current.set_if_neq(visibility);
    }
}

pub struct ObjectsPlugin;

impl Plugin for ObjectsPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(command_vectors::CommandVectorsPlugin)
            .init_resource::<ReducedGraphics>()
            .init_resource::<ball::SpawnedBalls>()
            .add_observer(ball::record_spawn)
            .add_observer(ball::record_removal)
            .add_systems(PreUpdate, ball::update_physics.before(MujocoModelUpdateSet))
            .add_systems(
                Update,
                (
                    reduce_graphics,
                    object::cleanup_parts,
                    robot::drive_ankles.after(MujocoPoseUpdateSet),
                ),
            );
    }
}
