pub mod ball;
#[cfg(feature = "local")]
pub mod command_vectors;
#[cfg(feature = "local")]
pub mod field;
pub mod goal;
#[cfg(feature = "local")]
pub mod object;
#[cfg(feature = "local")]
pub mod robot;
#[cfg(feature = "local")]
pub mod visual;

#[cfg(feature = "local")]
use bevy::prelude::*;

use crate::bevy_mujoco::MjcfObject;
#[cfg(feature = "local")]
use crate::{bevy_mujoco::MujocoModelUpdateSet, parameters::SimulatorParameterSyncSet};

/// Shared collision model for the local simulator, headless matches and bootstrap.
pub(crate) fn robot_body() -> MjcfObject {
    MjcfObject::from_shared_file(
        crate::assets::simulator_root().join("assets/k1_robot.xml"),
        "Trunk",
    )
    .with_free_joint("world_joint")
    .grounded()
}

#[cfg(feature = "local")]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, SystemSet)]
pub struct SceneParameterUpdateSet;

#[cfg(feature = "local")]
pub struct ObjectsPlugin;

#[cfg(feature = "local")]
impl Plugin for ObjectsPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<visual::ObjectVisualAssets>()
            .add_plugins(command_vectors::CommandVectorsPlugin)
            .init_resource::<ball::SpawnedBalls>()
            .add_observer(ball::record_spawn)
            .add_observer(ball::record_removal)
            .configure_sets(
                PreUpdate,
                SceneParameterUpdateSet
                    .after(SimulatorParameterSyncSet)
                    .before(MujocoModelUpdateSet),
            )
            .add_systems(
                PreUpdate,
                (ball::update_ball_dimensions, goal::update_goal_dimensions)
                    .in_set(SceneParameterUpdateSet),
            )
            .add_systems(Update, object::cleanup_parts);
    }
}

#[cfg(feature = "local")]
pub(crate) mod markings;
