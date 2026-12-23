use std::f32::consts::PI;

use bevy::prelude::*;
use types::field_dimensions::FieldDimensions;

use super::{goal, visual::ObjectVisualAssets};
use crate::team::Team;

/// The simulation always owns the collisions, even when the PLY supplies the visuals.
#[derive(Resource, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum Venue {
    #[default]
    Stadium,
    Capture,
    CaptureWithTurf,
}

#[derive(Component)]
pub(super) struct StadiumPart;

#[derive(Component)]
pub(super) struct Ground;

pub struct FieldPlugin;

impl Plugin for FieldPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Venue>()
            .add_plugins((
                super::stadium::StadiumPlugin,
                super::turf::TurfPlugin,
                super::net::NetPlugin,
            ))
            .add_systems(Startup, spawn_goals);
    }
}

type VenueGeometry = Or<(With<StadiumPart>, With<Ground>, With<goal::Goal>)>;

// MuJoCo marks the goals visible when synchronizing their poses each update.
pub(super) fn select_venue(
    venue: Res<Venue>,
    mut meshes: Query<(&mut Visibility, Has<StadiumPart>), VenueGeometry>,
) {
    for (mut visibility, stadium) in &mut meshes {
        let visible = if stadium {
            *venue == Venue::Stadium
        } else {
            *venue != Venue::Capture
        };
        visibility.set_if_neq(if visible {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        });
    }
}

fn spawn_goals(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    assets: Res<ObjectVisualAssets>,
    team: Res<Team>,
) {
    for transform in goal_transforms(&team.configuration().field.dimensions) {
        goal::spawn(&mut commands, &mut meshes, &assets.goal, transform);
    }
}

pub(crate) fn goal_transforms(dimensions: &FieldDimensions) -> [Transform; 2] {
    let half_length = dimensions.length / 2.0;
    [
        Transform::from_xyz(-half_length, 0.0, 0.0),
        Transform::from_xyz(half_length, 0.0, 0.0).with_rotation(Quat::from_rotation_y(PI)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn venue_switches_preserve_goal_entities_and_restore_the_stadium() {
        let mut app = App::new();
        app.add_systems(Update, select_venue);
        let world = app.world_mut();
        let stadium = world.spawn((StadiumPart, Visibility::default())).id();
        let turf = world.spawn((Ground, Visibility::default())).id();
        let goal = world.spawn((goal::Goal, Visibility::default())).id();
        for (venue, expected) in [
            (Venue::Capture, [false, false, false]),
            (Venue::CaptureWithTurf, [false, true, true]),
            (Venue::Stadium, [true, true, true]),
            (Venue::Capture, [false, false, false]),
        ] {
            app.insert_resource(venue);
            for _ in 0..2 {
                app.world_mut().entity_mut(goal).insert(Visibility::Visible);
                app.update();
                assert_eq!(
                    [stadium, turf, goal].map(|id| *app.world().get::<Visibility>(id).unwrap() != Visibility::Hidden),
                    expected
                );
            }
        }
    }

    #[test]
    fn goals_are_placed_on_goal_lines_and_face_outward() {
        let [negative, positive] = goal_transforms(&FieldDimensions::SPL_2025);

        assert_eq!(negative.translation, Vec3::new(-4.5, 0.0, 0.0));
        assert_eq!(positive.translation, Vec3::new(4.5, 0.0, 0.0));
        assert!(
            (negative.rotation * Vec3::NEG_X).abs_diff_eq(Vec3::NEG_X, 1e-6),
            "negative-X goal net should extend toward negative X"
        );
        assert!(
            (positive.rotation * Vec3::NEG_X).abs_diff_eq(Vec3::X, 1e-6),
            "positive-X goal net should extend toward positive X"
        );
    }
}
