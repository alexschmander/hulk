use bevy::prelude::*;
use mujoco_rs::prelude::{MjSpec, MjtGeomBase, SpecItem};
use simulator_protocol::scene::goal::{GoalDimensions, GoalShape, goal_primitives};
use types::field_dimensions::FieldDimensions;

use crate::bevy_mujoco::MjcfObject;
#[cfg(test)]
use crate::bevy_mujoco::from_mujoco;

#[cfg(feature = "local")]
mod visual;
#[cfg(feature = "local")]
pub(crate) use visual::{GoalAssets, spawn, update_goal_dimensions};

#[cfg(test)]
pub(crate) const GOAL_HEIGHT: f64 = 1.6;

#[derive(Component)]
pub struct Goal;

pub(crate) fn dimensions(field: &FieldDimensions, height: f32) -> GoalDimensions {
    GoalDimensions {
        inner_width: f64::from(field.goal_inner_width),
        post_diameter: f64::from(field.goal_post_diameter),
        depth: f64::from(field.goal_depth),
        height: f64::from(height),
    }
}

pub(crate) fn transforms(dimensions: &FieldDimensions) -> [Transform; 2] {
    let half_length = dimensions.length / 2.0;
    [
        Transform::from_xyz(-half_length, 0.0, 0.0),
        Transform::from_xyz(half_length, 0.0, 0.0)
            .with_rotation(Quat::from_rotation_y(std::f32::consts::PI)),
    ]
}

pub(crate) fn object(field: &FieldDimensions, height: f32) -> MjcfObject {
    object_from_dimensions(dimensions(field, height))
}

fn object_from_dimensions(dimensions: GoalDimensions) -> MjcfObject {
    MjcfObject::from_factory(move || goal_spec(dimensions), "goal").with_mocap_body("goal")
}

pub(crate) fn goal_spec(dimensions: GoalDimensions) -> Result<MjSpec, String> {
    let mut spec = MjSpec::new();
    let body = spec
        .world_body_mut()
        .add_body()
        .with_name("goal")
        .with_mocap(true);
    for (index, primitive) in goal_primitives(dimensions).into_iter().enumerate() {
        let geom = body.add_geom();
        geom.set_name(&format!("part_{index}"))
            .map_err(|error| error.to_string())?;
        geom.with_type(match primitive.kind {
            GoalShape::Cylinder => MjtGeomBase::mjGEOM_CYLINDER,
            GoalShape::Capsule => MjtGeomBase::mjGEOM_CAPSULE,
        })
        .with_size([primitive.radius, primitive.half_length, 0.0])
        .with_pos(primitive.position)
        .with_quat(primitive.rotation)
        .with_rgba([1.0, 1.0, 1.0, 1.0]);
        if !primitive.collides {
            geom.with_contype(0).with_conaffinity(0).with_density(0.0);
        }
    }
    Ok(spec)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_primitives_use_radian_rotations() {
        let mut spec =
            goal_spec(dimensions(&FieldDimensions::SPL_2025, GOAL_HEIGHT as f32)).unwrap();
        let model = spec.compile().unwrap();
        assert_eq!(model.geom_type().len(), 70);

        let axis = |geom| {
            let transform = from_mujoco(model.geom_pos()[geom], model.geom_quat()[geom]);
            (transform.rotation * Vec3::Y).abs()
        };
        assert!(axis(0).abs_diff_eq(Vec3::Y, 1e-5));
        assert!(axis(2).abs_diff_eq(Vec3::Z, 1e-5));
        assert!(axis(4).abs_diff_eq(Vec3::X, 1e-5));
    }
}
