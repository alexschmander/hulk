//! Use the same robot bindings, physics worker and clock as the interactive scene.
use bevy::prelude::*;

use crate::{
    bevy_mujoco::{MujocoWorldPlugin, SharedPhysics},
    scene::{ball, field, goal, robot},
    team::Team,
};

pub(crate) fn bind_scene(app: &mut App, team: &Team) {
    for member in team.members() {
        if member.entity.is_none() {
            let entity = app
                .world_mut()
                .spawn((robot::mjcf_object(), member.pose))
                .id();
            team.bind(member.id, entity);
        }
    }
    app.update();
}

pub(crate) fn scene(team: &Team, with_ball: bool) -> (App, SharedPhysics) {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
    let field = &team.configuration().field;
    let mut dimensions = goal::GoalDimensions::from(&field.dimensions);
    dimensions.height = field.goal_height.into();
    for pose in field::goal_transforms(&field.dimensions) {
        app.world_mut().spawn((goal::mjcf_object(dimensions), pose));
    }
    if with_ball {
        let member = team.selected().expect("a new team has a starting player");
        let parameters = member.io.parameters.snapshot().typed().ball.clone();
        let radius = member.io.field_dimensions.ball_radius.into();
        app.world_mut().spawn((
            ball::mjcf_object(radius, parameters),
            Transform::default(),
            ball::Ball,
        ));
    }
    bind_scene(&mut app, team);
    let physics = app.world().resource::<SharedPhysics>().clone();
    (app, physics)
}
