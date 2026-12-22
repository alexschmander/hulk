pub mod ball;
pub mod command_vectors;
pub mod field;
pub mod goal;
mod mesh;
mod net;
pub mod object;
pub mod robot;
pub mod visual;

use bevy::prelude::*;

use crate::bevy_mujoco::{MujocoModelUpdateSet, MujocoPoseUpdateSet};

pub struct ObjectsPlugin;

impl Plugin for ObjectsPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(command_vectors::CommandVectorsPlugin)
            .init_resource::<ball::SpawnedBalls>()
            .add_observer(ball::record_spawn)
            .add_observer(ball::record_removal)
            .add_systems(PreUpdate, ball::update_physics.before(MujocoModelUpdateSet))
            .add_systems(
                Update,
                (
                    object::cleanup_parts,
                    robot::drive_ankles.after(MujocoPoseUpdateSet),
                ),
            );
    }
}
