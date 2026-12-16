use super::{Ball, Engine, Robot, Snapshot, engine::Effect};
use crate::{RobotId, bevy_mujoco::MujocoWorld, team::Member};
use bevy::prelude::*;
use mujoco_rs::prelude::MjtObjBase;
use std::{
    collections::{BTreeMap, BTreeSet},
    time::Duration,
};

#[derive(Default)]
pub(super) struct Observer {
    generation: Option<u64>,
    owners: Vec<Option<RobotId>>,
    players: BTreeMap<Entity, PlayerBinding>,
    ball: Option<(Entity, usize)>,
}

struct PlayerBinding {
    trunk: usize,
    velocity: usize,
}

impl Observer {
    // All indices have the lifetime of the compiled MuJoCo model. Paused
    // replacements keep their physical entity and update the endpoint alone.
    fn bind(&mut self, world: &MujocoWorld, members: &[Member]) {
        let model = world.data().model();
        let mut roots = BTreeMap::new();
        self.players.clear();
        for member in members {
            let Some(entity) = member.entity else {
                continue;
            };
            let prefix = format!("object_{}_", entity.to_bits());
            let Some(trunk) = model.name_to_id(MjtObjBase::mjOBJ_BODY, &format!("{prefix}Trunk"))
            else {
                continue;
            };
            let Some(joint) =
                model.name_to_id(MjtObjBase::mjOBJ_JOINT, &format!("{prefix}world_joint"))
            else {
                continue;
            };
            let velocity = model.jnt_dofadr()[joint] as usize;
            self.players
                .insert(entity, PlayerBinding { trunk, velocity });
            roots.insert(trunk as i32, member.id);
        }
        self.owners = model
            .geom_bodyid()
            .iter()
            .map(|&body| roots.get(&model.body_rootid()[body as usize]).copied())
            .collect();
        self.ball = world.balls.first().and_then(|&entity| {
            let body = model.name_to_id(
                MjtObjBase::mjOBJ_BODY,
                &format!("object_{}_ball", entity.to_bits()),
            )?;
            Some((entity, body))
        });
        self.generation = Some(world.generation);
    }

    fn snapshot(&mut self, world: &MujocoWorld, members: &[Member]) -> Snapshot {
        if self.generation != Some(world.generation) {
            self.bind(world, members);
        }
        let data = world.data();
        let mut contacts = BTreeSet::new();
        let ball = self.ball.map(|(entity, body)| {
            let bodies = data.model().geom_bodyid();
            for (index, contact) in data.contact().iter().enumerate() {
                if contact.geom.iter().any(|&geom| geom < 0) {
                    continue;
                }
                let [a, b] = contact.geom.map(|geom| geom as usize);
                let player = if bodies[a] as usize == body {
                    self.owners[b]
                } else if bodies[b] as usize == body {
                    self.owners[a]
                } else {
                    None
                };
                if let Some(id) = player
                    && data.contact_force(index)[0] >= 0.01
                {
                    contacts.insert(id);
                }
            }
            Ball {
                entity: world.ball_id(entity),
                position: data.xpos()[body],
                epoch: world.object_epoch(entity),
            }
        });
        let robots = members
            .iter()
            .filter_map(|member| {
                let binding = self.players.get(&member.entity?)?;
                let position = data.xpos()[binding.trunk];
                let rotation = data.xmat()[binding.trunk];
                let velocity = &data.qvel()[binding.velocity..binding.velocity + 2];
                Some(Robot {
                    id: member.id,
                    position,
                    yaw: rotation[3].atan2(rotation[0]),
                    speed: velocity[0].hypot(velocity[1]),
                    fallen: position[2] < 0.4 || rotation[8] < 0.5,
                    penalized: member.penalized(),
                })
            })
            .collect();
        Snapshot {
            ball,
            robots,
            contacts,
        }
    }
    pub fn update(
        &mut self,
        engine: &mut Engine,
        world: &mut MujocoWorld,
        members: &[Member],
        dt: Duration,
    ) -> Result<(), String> {
        let snapshot = self.snapshot(world, members);
        for effect in engine.update(&snapshot, dt) {
            match effect {
                Effect::Ball(p) => {
                    if let Some(ball) = world.balls.first().copied() {
                        world.ground_object(
                            ball,
                            Transform::from_xyz(p[0] as f32, 0.0, -p[1] as f32),
                        )?;
                    }
                }
                Effect::Robot(id, p, yaw) => {
                    if let Some(member) = members.iter().find(|m| m.id == id)
                        && let Some(entity) = member.entity
                    {
                        let binding = crate::robot_io::RobotBinding::new(
                            world.data(),
                            &format!("object_{}_", entity.to_bits()),
                        )
                        .map_err(|e| e.to_string())?;
                        binding.reset_joints(world.data_mut());
                        world.ground_object(
                            entity,
                            Transform::from_xyz(p[0] as f32, 0.0, -p[1] as f32)
                                .with_rotation(Quat::from_rotation_y(yaw as f32)),
                        )?;
                    }
                }
                Effect::Whistle => {
                    for member in members {
                        member.whistle().map_err(|error| error.to_string())?;
                    }
                }
            }
        }
        Ok(())
    }
}
