//! Headless owner of the match's physics objects. The physics worker is the
//! only integrator. This adapter makes structural changes at command boundaries
//! and samples the same evaluated state used for robot sensors.
use crate::{
    FieldConfiguration, RobotId,
    bevy_mujoco::{MujocoWorld, MujocoWorldPlugin, SharedPhysics, SimulationMode},
    parameters::BallParameters,
    robot_io::{Data, RobotBinding},
    scene::{ball, goal, robot_body},
    team::{self, Team},
};
use bevy::prelude::*;
use color_eyre::{
    Result,
    eyre::{ensure, eyre},
};
use mujoco_rs::prelude::MjtObjBase;
use simulator_protocol::{
    STEP_NS,
    scene::{
        BallPose, Field, LINKS, MAX_BALLS, ObjectId, Placement, Pose, RefereeCall, RobotPose,
        Scene, SceneEdit, VISUAL_VERSION,
    },
};
use std::collections::BTreeMap;

pub(crate) struct MatchWorld {
    app: App,
    team: Team,
    field: FieldConfiguration,
    ball: BallParameters,
    goals: [Entity; 2],
    players: BTreeMap<RobotId, Entity>,
    // MuJoCo body indices belong to a compiled model. Rebind once per
    // rebuild instead of formatting names for every link in every frame.
    bodies: BodyTable,
}

#[derive(Default)]
struct BodyTable {
    generation: u64,
    robots: Vec<(RobotId, Entity, Vec<usize>)>,
    balls: Vec<(Entity, usize)>,
    goals: [usize; 2],
}

impl MatchWorld {
    pub(crate) fn new(team: Team) -> Result<Self> {
        let field = team
            .configuration()
            .field_configuration
            .clone()
            .ok_or_else(|| eyre!("Missing field configuration"))?;
        field.validate().map_err(|error| eyre!(error))?;
        let ball = team.ball_parameters();
        ball.validate().map_err(|error| eyre!(error))?;
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        let mut players = BTreeMap::new();
        for member in team.members() {
            let entity = app.world_mut().spawn((robot_body(), member.pose)).id();
            team.bind(member.id, entity);
            players.insert(member.id, entity);
        }
        let dimensions = &field.dimensions;
        if team.referee().is_some() {
            let radius = dimensions.ball_radius;
            app.world_mut().spawn((
                ball::object(radius, &ball),
                Transform::from_xyz(0.0, radius, 0.0),
                ball::Ball,
            ));
        }
        let goals = goal::transforms(dimensions).map(|pose| {
            app.world_mut()
                .spawn((
                    goal::object(dimensions, field.goal_height),
                    pose,
                    goal::Goal,
                ))
                .id()
        });
        // The physics ground plane is part of MujocoWorld. Field markings are
        // non-colliding decorations generated locally by each viewer.
        let mut scene = Self {
            app,
            team,
            field,
            ball,
            goals,
            players,
            bodies: BodyTable::default(),
        };
        scene.rebuild()?;
        let timestep = scene.shared().lock().data().model_opt().timestep;
        ensure!(
            (timestep - STEP_NS as f64 * 1e-9).abs() < 1e-12,
            "Unexpected physics timestep {timestep}"
        );
        Ok(scene)
    }

    pub(crate) fn shared(&self) -> SharedPhysics {
        self.app.world().resource::<SharedPhysics>().clone()
    }

    fn rebuild(&mut self) -> Result<()> {
        self.app.update();
        let shared = self.shared();
        shared
            .finish_edits()
            .map_err(|error| eyre!("Scene: {error}"))?;
        let world = shared.lock();
        self.bodies = BodyTable::bind(&world, &self.players, self.goals)?;
        Ok(())
    }

    /// One authoritative set of ball dynamics applies to existing and future balls.
    pub(crate) fn sync_ball_parameters(&mut self) -> Result<bool> {
        let next = self.team.ball_parameters();
        if self.ball == next {
            return Ok(false);
        }
        next.validate().map_err(|error| eyre!(error))?;
        for &(entity, _) in &self.bodies.balls {
            self.app
                .world_mut()
                .entity_mut(entity)
                .insert(ball::object(self.field.dimensions.ball_radius, &next));
        }
        if !self.bodies.balls.is_empty() {
            self.rebuild()?;
        }
        self.ball = next;
        Ok(true)
    }

    /// The caller holds the lock while reading the corresponding team tick.
    pub(crate) fn scene(&self, world: &MujocoWorld) -> Result<Scene> {
        let referee = self.team.referee().map(|referee| {
            referee.desk_snapshot(&self.players.keys().copied().collect::<Vec<_>>())
        });
        self.bodies.capture(world, &self.field, referee)
    }

    pub(crate) fn referee(&self, command: &RefereeCall) -> Result<()> {
        let referee = self
            .team
            .referee()
            .ok_or_else(|| eyre!("External GameController owns this match"))?;
        if let RefereeCall::Penalize(id, _) | RefereeCall::Release(id) = command {
            self.player(*id)?;
        }
        referee.apply(*command).map_err(|error| eyre!(error))
    }

    fn player(&self, id: RobotId) -> Result<Entity> {
        self.players
            .get(&id)
            .copied()
            .ok_or_else(|| eyre!("Unknown player {id}"))
    }

    fn away(&self, id: RobotId) -> bool {
        // The automatic referee's half can change during a pause, before
        // delayed controller packets reach the workers.
        self.team
            .referee()
            .map_or_else(|| self.team.away(id.team), |referee| referee.away(id.team))
    }

    fn entity(&self, world: &MujocoWorld, object: ObjectId) -> Result<Entity> {
        match object {
            ObjectId::Robot(id) => self.player(id),
            ObjectId::Goal(index) => self
                .goals
                .get(usize::from(index))
                .copied()
                .ok_or_else(|| eyre!("Unknown goal {index}")),
            ObjectId::Ball(id) => world
                .ball_entity(id)
                .ok_or_else(|| eyre!("Unknown ball {id}")),
        }
    }

    pub(crate) fn pose(&self, object: ObjectId) -> Result<Pose> {
        let shared = self.shared();
        let world = shared.lock();
        let entity = self.entity(&world, object)?;
        Ok(to_pose(
            world
                .object_pose(entity)
                .ok_or_else(|| eyre!("Unbound object"))?,
        ))
    }

    pub(crate) fn edit(&mut self, edit: &SceneEdit) -> Result<()> {
        edit.validate().map_err(|error| eyre!(error))?;
        let shared = self.shared();
        let mut world = shared.lock();
        ensure!(
            world.mode == SimulationMode::Paused,
            "Pause before editing the scene"
        );
        match *edit {
            SceneEdit::AddBall { pose, velocity_m_s } => {
                ensure!(
                    self.team.referee().is_none(),
                    "Automatic referee owns the match ball"
                );
                ensure!(world.balls.len() < MAX_BALLS, "Too many balls");
                drop(world);
                let entity = self
                    .app
                    .world_mut()
                    .spawn((
                        ball::object(self.field.dimensions.ball_radius, &self.ball),
                        to_transform(pose),
                        ball::Ball,
                    ))
                    .id();
                self.rebuild()?;
                let mut world = shared.lock();
                world
                    .set_object_velocity(entity, velocity_m_s.map(f64::from))
                    .map_err(|error| eyre!(error))?;
                world.forward();
            }
            SceneEdit::RemoveBall { id } => {
                ensure!(
                    self.team.referee().is_none(),
                    "Automatic referee owns the match ball"
                );
                let entity = self.entity(&world, ObjectId::Ball(id))?;
                drop(world);
                self.app.world_mut().despawn(entity);
                self.rebuild()?;
            }
            SceneEdit::Move {
                object,
                pose,
                clear_velocity,
            } => {
                let entity = self.entity(&world, object)?;
                world
                    .set_object_pose_with_velocity(entity, to_transform(pose), clear_velocity)
                    .map_err(|error| eyre!(error))?;
            }
            SceneEdit::ResetRobot { id } => {
                let entity = self.player(id)?;
                let spawn = team::on_field_side(
                    team::spawn_pose(&self.field.dimensions, id.number - 1),
                    self.away(id),
                );
                let binding = RobotBinding::new(world.data(), &prefix(entity))?;
                binding.reset_joints(world.data_mut());
                world
                    .ground_object(entity, spawn)
                    .map_err(|error| eyre!(error))?;
            }
        }
        Ok(())
    }

    pub(crate) fn preview(&self, id: RobotId, reposition: bool) -> Result<Placement> {
        let shared = self.shared();
        let world = shared.lock();
        Ok(self.stage(&world, id, reposition)?.0)
    }

    /// Recompute the proposal from the frozen world instead of trusting a pose
    /// supplied by a client. No edits to the live model occur before commit.
    fn stage(
        &self,
        world: &MujocoWorld,
        id: RobotId,
        reposition: bool,
    ) -> Result<(Placement, Data)> {
        ensure!(
            world.mode == SimulationMode::Paused,
            "Replacement requires a completed pause"
        );
        let entity = self.player(id)?;
        let current = world
            .object_pose(entity)
            .ok_or_else(|| eyre!("Unbound player {id}"))?;
        let mut data = world.data().clone();
        RobotBinding::new(&data, &prefix(entity))?.reset_joints(&mut data);
        let mut inspect = |transform| -> Result<Placement> {
            let pose = world
                .ground_preview(&mut data, entity, transform)
                .map_err(|error| eyre!(error))?;
            Ok(Placement {
                id,
                pose: to_pose(pose),
                reposition,
                blocked: placement_conflict(&data, entity, &self.players, &world.balls)?,
            })
        };
        if !reposition {
            return Ok((inspect(upright(current))?, data));
        }
        let penalized = self.team.referee().map_or_else(
            || {
                self.team
                    .members()
                    .iter()
                    .any(|member| member.id == id && member.penalized())
            },
            |referee| referee.penalized(id),
        );
        if !penalized {
            let mut occupied: Vec<_> = world
                .robots
                .iter()
                .chain(&world.balls)
                .filter_map(|&object| world.object_pose(object))
                .collect();
            let away = self.away(id);
            while let Some(pose) = team::vacant_spawn(&self.field.dimensions, &occupied, away) {
                let placement = inspect(pose)?;
                if placement.blocked.is_none() {
                    return Ok((placement, data));
                }
                // Root distances alone can miss a fallen limb or a moved goal.
                // Exclude the rejected slot and test the next on the same copy.
                occupied.push(pose);
            }
        }
        let mut placement = inspect(upright(current))?;
        placement.blocked = Some(
            if penalized {
                "Keep the current penalty placement"
            } else {
                "No vacant spawn on this team's side"
            }
            .into(),
        );
        Ok((placement, data))
    }

    /// The session holds the world lock through the matching authorization
    /// switch. Staging and committing therefore use the same model and tick.
    pub(crate) fn commit_locked(
        &self,
        world: &mut MujocoWorld,
        placement: &Placement,
    ) -> Result<()> {
        let id = placement.id;
        let entity = self.player(id)?;
        let (checked, data) = self.stage(world, id, placement.reposition)?;
        if let Some(reason) = &checked.blocked {
            return Err(eyre!("{reason}"));
        }
        ensure!(placement == &checked, "Placement changed, preview it again");
        world.commit_preview(data, [entity]);
        if let Some(referee) = self.team.referee() {
            referee.placed(id, checked.pose);
        }
        Ok(())
    }

    /// Validate the joint result on one copy. Two players standing up together
    /// may collide even when both individual previews were clear.
    fn stage_group(&self, world: &MujocoWorld, ids: &[RobotId]) -> Result<(Vec<Placement>, Data)> {
        ensure!(
            world.mode == SimulationMode::Paused,
            "Pause before deployment"
        );
        let mut data = world.data().clone();
        let mut placements = Vec::new();
        for &id in ids {
            let entity = self.player(id)?;
            let current = world
                .object_pose(entity)
                .ok_or_else(|| eyre!("Unbound player {id}"))?;
            RobotBinding::new(&data, &prefix(entity))?.reset_joints(&mut data);
            let pose = world
                .ground_preview(&mut data, entity, upright(current))
                .map_err(|error| eyre!(error))?;
            placements.push(Placement {
                id,
                pose: to_pose(pose),
                reposition: false,
                blocked: None,
            });
        }
        for &id in ids {
            if let Some(reason) =
                placement_conflict(&data, self.player(id)?, &self.players, &world.balls)?
            {
                return Err(eyre!(
                    "{id}: {reason}. Move the object or player before deploying"
                ));
            }
        }
        Ok((placements, data))
    }

    pub(crate) fn preview_group(&self, ids: &[RobotId]) -> Result<Vec<Placement>> {
        Ok(self.stage_group(&self.shared().lock(), ids)?.0)
    }

    pub(crate) fn commit_group_locked(
        &self,
        world: &mut MujocoWorld,
        ids: &[RobotId],
    ) -> Result<Vec<Placement>> {
        let (placements, data) = self.stage_group(world, ids)?;
        world.commit_preview(data, ids.iter().map(|id| self.players[id]));
        if let Some(referee) = self.team.referee() {
            for placement in &placements {
                referee.placed(placement.id, placement.pose);
            }
        }
        Ok(placements)
    }
}

fn prefix(entity: Entity) -> String {
    format!("object_{}_", entity.to_bits())
}

fn body_index(data: &Data, entity: Entity, name: &str) -> Result<usize> {
    data.model()
        .name_to_id(MjtObjBase::mjOBJ_BODY, &format!("{}{name}", prefix(entity)))
        .ok_or_else(|| eyre!("Missing body {name}"))
}

impl BodyTable {
    fn bind(
        world: &MujocoWorld,
        players: &BTreeMap<RobotId, Entity>,
        goals: [Entity; 2],
    ) -> Result<Self> {
        let data = world.data();
        let mut robots = Vec::with_capacity(players.len());
        for (&id, &entity) in players {
            let indices = LINKS
                .iter()
                .map(|link| body_index(data, entity, link.body))
                .collect::<Result<Vec<_>>>()?;
            robots.push((id, entity, indices));
        }
        let balls = world
            .balls
            .iter()
            .map(|&entity| Ok((entity, body_index(data, entity, "ball")?)))
            .collect::<Result<_>>()?;
        Ok(Self {
            generation: world.generation,
            robots,
            balls,
            goals: [
                body_index(data, goals[0], "goal")?,
                body_index(data, goals[1], "goal")?,
            ],
        })
    }

    fn capture(
        &self,
        world: &MujocoWorld,
        field: &FieldConfiguration,
        referee: Option<simulator_protocol::scene::Referee>,
    ) -> Result<Scene> {
        ensure!(
            self.generation == world.generation,
            "Scene changed before body rebinding"
        );
        let data = world.data();
        let pose = |index: usize| {
            let [w, x, y, z] = data.xquat()[index];
            Pose {
                position_m: data.xpos()[index].map(|value| value as f32),
                orientation_xyzw: [x, y, z, w].map(|value| value as f32),
            }
        };
        let robots = self
            .robots
            .iter()
            .map(|(id, entity, indices)| RobotPose {
                id: *id,
                pose: pose(indices[0]),
                links: indices.iter().copied().map(pose).collect(),
                epoch: world.object_epoch(*entity),
            })
            .collect();
        let balls = self
            .balls
            .iter()
            .map(|&(entity, index)| {
                // World-oriented velocity of a single free sphere, evaluated at
                // the same time as xpos. qvel may already be one step ahead.
                let [_, _, _, vx, vy, vz] = data.cvel()[index];
                BallPose {
                    id: world.ball_id(entity),
                    pose: pose(index),
                    epoch: world.object_epoch(entity),
                    velocity_m_s: [vx, vy, vz].map(|value| value as f32),
                }
            })
            .collect();
        let scene = Scene {
            visual_version: VISUAL_VERSION,
            sampled_tick: world.sampled_tick(),
            field: field_wire(field),
            robots,
            balls,
            goals: self.goals.map(pose),
            referee,
        };
        scene.validate().map_err(|error| eyre!(error))?;
        Ok(scene)
    }
}

fn field_wire(field: &FieldConfiguration) -> Field {
    let f = field.dimensions;
    Field {
        length: f.length,
        width: f.width,
        ball_radius: f.ball_radius,
        line_width: f.line_width,
        penalty_marker_size: f.penalty_marker_size,
        goal_box_area_length: f.goal_box_area_length,
        goal_box_area_width: f.goal_box_area_width,
        penalty_area_length: f.penalty_area_length,
        penalty_area_width: f.penalty_area_width,
        penalty_marker_distance: f.penalty_marker_distance,
        center_circle_diameter: f.center_circle_diameter,
        border_strip_width: f.border_strip_width,
        goal_inner_width: f.goal_inner_width,
        goal_post_diameter: f.goal_post_diameter,
        goal_depth: f.goal_depth,
        corner_arc_radius: f.corner_arc_radius,
        goal_height: field.goal_height,
    }
}

fn to_pose(transform: Transform) -> Pose {
    let p = transform.translation;
    let q = transform.rotation.normalize();
    Pose {
        position_m: [p.x, -p.z, p.y],
        orientation_xyzw: [q.x, -q.z, q.y, q.w],
    }
}

fn to_transform(pose: Pose) -> Transform {
    let [x, y, z] = pose.position_m;
    let [qx, qy, qz, qw] = pose.orientation_xyzw;
    Transform::from_xyz(x, z, -y).with_rotation(Quat::from_xyzw(qx, qz, -qy, qw).normalize())
}

fn upright(pose: Transform) -> Transform {
    let forward = pose.rotation * Vec3::X;
    let yaw = if forward.x.hypot(forward.z) < 1e-5 {
        // For a face-down robot use its lateral axis. The projection of
        // forward onto the field is ill-conditioned around vertical.
        let lateral = pose.rotation * Vec3::NEG_Z;
        (-lateral.x).atan2(-lateral.z)
    } else {
        (-forward.z).atan2(forward.x)
    };
    Transform::from_xyz(pose.translation.x, 0.0, pose.translation.z)
        .with_rotation(Quat::from_rotation_y(yaw))
}

fn placement_conflict(
    data: &Data,
    entity: Entity,
    players: &BTreeMap<RobotId, Entity>,
    balls: &[Entity],
) -> Result<Option<String>> {
    let root = body_index(data, entity, "Trunk")? as i32;
    let model = data.model();
    for contact in data.contact() {
        if contact.geom.iter().any(|&geom| geom < 0) {
            continue;
        }
        let [a, b] = contact.geom.map(|geom| model.geom_bodyid()[geom as usize]);
        let [ra, rb] = [a, b].map(|body| model.body_rootid()[body as usize]);
        if a == 0 || b == 0 || ra == rb || (ra != root && rb != root) {
            continue;
        }
        let other = if ra == root { rb } else { ra };
        for (&id, &player) in players {
            if body_index(data, player, "Trunk")? as i32 == other {
                return Ok(Some(format!("Standing posture overlaps {id}")));
            }
        }
        for &ball in balls {
            if body_index(data, ball, "ball")? as i32 == other {
                return Ok(Some("Standing posture overlaps a ball".into()));
            }
        }
        return Ok(Some("Standing posture overlaps a goal".into()));
    }
    Ok(None)
}

#[cfg(test)]
mod tests;
