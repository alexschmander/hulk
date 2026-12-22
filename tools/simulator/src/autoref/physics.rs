use super::{Ball, Engine, Robot, Snapshot, engine::Effect};
use crate::{RobotId, bevy_mujoco::MujocoWorld, simulation::RobotStates, team::Member};
use bevy::prelude::*;
use mujoco_rs::prelude::MjtObj;
use std::{
    collections::{BTreeMap, BTreeSet},
    time::Duration,
};

#[derive(Default)]
pub(super) struct Observer {
    generation: Option<u64>,
    owners: Vec<Option<RobotId>>,
}
impl Observer {
    fn snapshot(
        &mut self,
        engine: &Engine,
        world: &MujocoWorld,
        members: &[Member],
        states: &RobotStates,
    ) -> Snapshot {
        let data = world.data();
        let model = data.model();
        if self.generation != Some(world.generation) {
            let roots: BTreeMap<_, _> = members
                .iter()
                .filter_map(|m| {
                    let entity = m.entity?;
                    Some((
                        model.name_to_id(
                            MjtObj::mjOBJ_BODY,
                            &format!("object_{}_Trunk", entity.to_bits()),
                        )? as i32,
                        m.id,
                    ))
                })
                .collect();
            self.owners = model
                .geom_bodyid()
                .iter()
                .map(|body| roots.get(&model.body_rootid()[*body as usize]).copied())
                .collect();
            self.generation = Some(world.generation);
        }
        let ball = crate::observations::balls(world)
            .into_iter()
            .next()
            .map(|b| Ball {
                entity: b.id,
                position: b.position,
                epoch: world.object_epoch(Entity::from_bits(b.id)),
            });
        let ball_body = ball
            .as_ref()
            .and_then(|b| {
                model.name_to_id(MjtObj::mjOBJ_BODY, &format!("object_{}_ball", b.entity))
            })
            .map(|id| id as i32);
        let mut contacts = BTreeSet::new();
        for (index, contact) in data.contact().iter().enumerate() {
            if contact.geom[0] < 0 || contact.geom[1] < 0 || data.contact_force(index)[0] < 0.01 {
                continue;
            }
            for (first, other) in [
                (contact.geom[0] as usize, contact.geom[1] as usize),
                (contact.geom[1] as usize, contact.geom[0] as usize),
            ] {
                let Some(id) = self.owners[first] else {
                    continue;
                };
                let other_body = model.geom_bodyid()[other];
                if Some(other_body) == ball_body {
                    contacts.insert(id);
                }
            }
        }
        let robots = members
            .iter()
            .filter_map(|member| {
                let entity = member.entity?;
                let body = data
                    .body(&format!("object_{}_Trunk", entity.to_bits()))?
                    .view(data);
                let position = [body.xpos[0], body.xpos[1], body.xpos[2]];
                Some(Robot {
                    id: member.id,
                    position,
                    yaw: body.xmat[3].atan2(body.xmat[0]),
                    penalized: member.io.primary.get_latest().is_some_and(|state| {
                        *state == types::primary_state::PrimaryState::Penalized
                    }),
                })
            })
            .collect();
        Snapshot {
            ball,
            robots,
            contacts,
            second_half_initialized: engine.second_half_initial()
                && members.iter().all(|m| {
                    states.get(&m.id).is_some_and(|state| !state.starting())
                        && m.io.received_second_half_initial()
                }),
        }
    }
    pub fn update(
        &mut self,
        engine: &mut Engine,
        world: &mut MujocoWorld,
        members: &[Member],
        states: &mut RobotStates,
        dt: Duration,
    ) -> Result<(), String> {
        let snapshot = self.snapshot(engine, world, members, states);
        for effect in engine.update(&snapshot, dt) {
            match effect {
                Effect::Ball(p) => {
                    if let Some(ball) = snapshot.ball.as_ref() {
                        let ball = Entity::from_bits(ball.entity);
                        world.ground_object(
                            ball,
                            Transform::from_xyz(p[0] as f32, 0.0, -p[1] as f32),
                        )?;
                        engine.ball_placed(world.object_epoch(ball));
                    }
                }
                Effect::SwitchEnds => {
                    // Start a fresh localization epoch on the new side through the same
                    // Damping → Prepare → Initial sequence as a manual robot reset.
                    for member in members {
                        if let Some(state) = states.get_mut(&member.id) {
                            let pose = crate::team::spawn_pose(
                                &member.io.field_dimensions,
                                member.id.number - 1,
                            );
                            state.reset_at(
                                world,
                                member,
                                crate::team::on_field_side(pose, engine.away(member.id.team)),
                            )?;
                        }
                    }
                }
                Effect::Robot(id, p, yaw) => {
                    if let Some(state) = states.get(&id)
                        && let Some(entity) =
                            members.iter().find(|m| m.id == id).and_then(|m| m.entity)
                    {
                        state.place(
                            world,
                            entity,
                            Transform::from_xyz(p[0] as f32, 0.0, -p[1] as f32)
                                .with_rotation(Quat::from_rotation_y(yaw as f32)),
                        )?;
                    }
                }
                Effect::Whistle => {
                    for member in members {
                        member.io.whistle();
                    }
                }
            }
        }
        Ok(())
    }
}
