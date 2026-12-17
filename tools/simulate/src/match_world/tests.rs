use super::*;
use crate::{
    Competition, Configuration, Profile, RefereeMode, TeamId, parameters::SimulatorParameters,
};
use ros_z::time::{Clock, Time};

const H3: RobotId = RobotId {
    team: TeamId::Hulks,
    number: 3,
};
const O3: RobotId = RobotId {
    team: TeamId::Opponents,
    number: 3,
};

fn configuration(referee: RefereeMode) -> Configuration {
    let root = crate::assets::simulator_root();
    let parameter_root = root.join("../../etc/parameters");
    let field = FieldConfiguration::load(&parameter_root, "hsl_middle").unwrap();
    Configuration {
        referee,
        competition: Competition::Middle,
        parameter_root,
        field_configuration: Some(field),
        model_directory: Default::default(),
        location: Some("hsl_middle".into()),
        router: None,
        namespace: "/".into(),
        robot_count: 1,
        opponent_count: 1,
        profile: Profile::MotionBehavior,
        mcap_enabled: Some(false),
    }
}

fn fixture() -> MatchWorld {
    build(configuration(RefereeMode::External), None, &[H3, O3])
}

/// Isolated physical bodies with no robot endpoints or inference assets.
fn build(
    configuration: Configuration,
    referee: Option<crate::autoref::AutoRef>,
    roster: &[RobotId],
) -> MatchWorld {
    let parameters: SimulatorParameters =
        json5::from_str(include_str!("../../parameters/simulator.json5")).unwrap();
    let team = Team::distributed(
        configuration,
        Clock::logical(Time::zero()),
        referee,
        parameters.ball,
        BTreeMap::new(),
    );
    let mut scene = MatchWorld::new(team).unwrap();
    for &id in roster {
        let entity = scene
            .app
            .world_mut()
            .spawn((robot_body(), Transform::default()))
            .id();
        scene.players.insert(id, entity);
    }
    scene.rebuild().unwrap();
    for &id in roster {
        scene.edit(&SceneEdit::ResetRobot { id }).unwrap();
    }
    scene
}

fn capture(scene: &MatchWorld) -> Scene {
    scene.scene(&scene.shared().lock()).unwrap()
}

fn add_ball(scene: &mut MatchWorld, position_m: [f32; 3], velocity_m_s: [f32; 3]) -> u64 {
    scene
        .edit(&SceneEdit::AddBall {
            pose: Pose {
                position_m,
                ..Default::default()
            },
            velocity_m_s,
        })
        .unwrap();
    capture(scene).balls.last().unwrap().id
}

#[test]
fn articulated_snapshot_labels_last_evaluated_tick_and_round_trips() {
    let mut scene = fixture();
    let first = capture(&scene);
    let robot = &first.robots[0];
    assert_eq!(robot.id, H3);
    assert_eq!(robot.links.len(), LINKS.len());
    assert_eq!(robot.pose, robot.links[0]);
    assert_eq!(robot.links[0], robot.links[1]);
    let head = LINKS.iter().position(|l| l.body == "Head_2").unwrap();
    assert!(robot.links[head].position_m[2] > robot.pose.position_m[2]);
    assert_eq!(first.goals[0].position_m[0], -first.field.length / 2.0);
    assert_eq!(first.goals[1].position_m[0], first.field.length / 2.0);
    let velocity = [1.5, 0.1, -0.5];
    add_ball(&mut scene, [0.0, 0.0, 0.4], velocity);
    let shared = scene.shared();
    let mut world = shared.lock();
    let entity = scene.players[&H3];
    let data = world.data_mut();
    let joint = data
        .joint(&format!("{}Head_pitch", prefix(entity)))
        .unwrap();
    joint.view_mut(data).qpos[0] = 0.3;
    world.prepare_step(|_| Ok(())).unwrap();
    world.integrate();
    assert!((world.data().time() - 0.002).abs() < 1e-10);
    let evaluated = scene.scene(&world).unwrap();
    assert_eq!(evaluated.sampled_tick, 0);
    assert_eq!(evaluated.balls[0].velocity_m_s, velocity);
    assert_ne!(evaluated.robots[0].links[head], robot.links[head]);
    assert_eq!(evaluated.robots[1], first.robots[1]);
    let decoded: Scene = serde_json::from_slice(&serde_json::to_vec(&evaluated).unwrap()).unwrap();
    assert_eq!(evaluated, decoded);
    for invalidate in [
        (|s: &mut Scene| s.robots[1].id = H3) as fn(&mut Scene),
        |s| s.robots[0].links.clear(),
        |s| s.robots[0].links[1].position_m[1] += 1.0,
        |s| s.robots[0].links[9].orientation_xyzw = [0.0; 4],
        |s| s.visual_version += 1,
        |s| s.balls.push(s.balls[0]),
        |s| s.balls[0].velocity_m_s[0] = f32::NAN,
        |s| s.field.goal_inner_width = s.field.width,
    ] {
        let mut malformed = decoded.clone();
        invalidate(&mut malformed);
        assert!(malformed.validate().is_err());
    }
    world.forward();
    let next = scene.scene(&world).unwrap();
    assert_eq!(next.sampled_tick, 1);
    assert!(next.balls[0].pose.position_m[0] > 0.0);
}

#[test]
fn rejected_advance_keeps_the_last_articulated_scene_and_velocity() {
    let mut scene = fixture();
    add_ball(&mut scene, [0.0, 0.0, 1.0], [1.25, 0.8, 0.0]);
    let shared = scene.shared();
    let mut world = shared.lock();
    world.prepare_step(|_| Ok(())).unwrap();
    let before = scene.scene(&world).unwrap();
    let mut saved = crate::bevy_mujoco::LastBoundary::default();
    saved.capture(&world);
    world.integrate();
    world.prepare_kinematics();
    let pending = scene.scene(&world).unwrap();
    assert_eq!(pending.sampled_tick, before.sampled_tick + 1);
    assert_ne!(pending.balls[0].pose, before.balls[0].pose);
    saved.restore_view(&mut world);
    assert_eq!(scene.scene(&world).unwrap(), before);
}

#[test]
fn edits_keep_stable_ids_and_dynamics_while_rebinding_after_recompilation() {
    let mut scene = fixture();
    let a = add_ball(&mut scene, [0.0, 0.0, 2.0], [1.0, 2.0, 3.0]);
    let b = add_ball(&mut scene, [1.0, 0.0, 0.5], [0.0; 3]);
    assert_ne!(a, b);
    {
        let shared = scene.shared();
        let mut world = shared.lock();
        let first = world.ball_entity(a).unwrap();
        let data = world.data_mut();
        let joint = data
            .joint(&format!("{}ball_free_joint", prefix(first)))
            .unwrap();
        joint.view_mut(data).qvel[3..].copy_from_slice(&[0.4, -0.5, 0.1]);
        for _ in 0..3 {
            world.prepare_step(|_| Ok(())).unwrap();
            world.integrate();
        }
        world.forward();
    }
    let before = capture(&scene);
    assert_eq!(before.balls[0].id, a);
    assert_eq!(before.sampled_tick, 3);
    let mut params = scene.team.ball_parameters();
    params.mass *= 1.25;
    scene.team.set_ball_parameters(params);
    assert!(scene.sync_ball_parameters().unwrap());
    assert!(!scene.sync_ball_parameters().unwrap());
    assert_eq!(capture(&scene), before);
    let pose = Pose {
        position_m: [0.3, -0.4, 1.8],
        ..Default::default()
    };
    scene
        .edit(&SceneEdit::Move {
            object: ObjectId::Ball(a),
            pose,
            clear_velocity: false,
        })
        .unwrap();
    let moved = capture(&scene);
    assert_eq!(moved.balls[0].pose, pose);
    assert_eq!(moved.balls[0].velocity_m_s, before.balls[0].velocity_m_s);
    assert_eq!(moved.balls[1], before.balls[1]);
    scene.edit(&SceneEdit::RemoveBall { id: a }).unwrap();
    assert!(scene.pose(ObjectId::Ball(a)).is_err());
    let c = add_ball(&mut scene, [-1.0, 0.5, 1.0], [0.0; 3]);
    assert_ne!(a, c);
    assert!(scene.edit(&SceneEdit::RemoveBall { id: a }).is_err());
    let after = capture(&scene);
    assert_eq!(after.balls[0], before.balls[1]);
    assert_eq!(after.robots, before.robots);
    assert_eq!(after.sampled_tick, 3);
    let world = scene.shared();
    let world = world.lock();
    let sensor_ids: Vec<_> = crate::observations::balls(&world)
        .into_iter()
        .map(|ball| ball.id)
        .collect();
    assert_eq!(sensor_ids, [b, c]);
}

#[test]
fn invalid_edits_do_not_mutate_the_match() {
    let mut scene = fixture();
    let before = capture(&scene);
    for edit in [
        SceneEdit::Move {
            object: ObjectId::Robot(H3),
            pose: Pose {
                orientation_xyzw: [0.0; 4],
                ..Default::default()
            },
            clear_velocity: true,
        },
        SceneEdit::AddBall {
            pose: Pose::default(),
            velocity_m_s: [f32::INFINITY; 3],
        },
        SceneEdit::RemoveBall { id: 223 },
        SceneEdit::ResetRobot { id: RobotId::FIRST },
        SceneEdit::Move {
            object: ObjectId::Goal(2),
            pose: Pose::default(),
            clear_velocity: true,
        },
    ] {
        assert!(scene.edit(&edit).is_err());
    }
    scene.shared().lock().mode = SimulationMode::Running;
    assert!(scene.preview(H3, false).is_err());
    assert!(scene.edit(&SceneEdit::ResetRobot { id: H3 }).is_err());
    assert!(scene.referee(&RefereeCall::Kickoff).is_err());
    assert_eq!(capture(&scene), before);
}

#[test]
fn preview_does_not_change_physics_and_handover_changes_only_the_target() {
    let mut scene = fixture();
    add_ball(&mut scene, [2.4, 1.2, 0.35], [0.5, -0.4, 1.2]);
    let rotation = Quat::from_rotation_y(0.7) * Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let fallen = Transform::from_xyz(0.9, 0.5, 0.2).with_rotation(rotation);
    scene
        .edit(&SceneEdit::Move {
            object: ObjectId::Robot(H3),
            pose: to_pose(fallen),
            clear_velocity: true,
        })
        .unwrap();
    let shared = scene.shared();
    let entity = scene.players[&H3];
    let peer = scene.players[&O3];
    {
        let mut world = shared.lock();
        world.set_object_velocity(entity, [0.3, -0.2, 0.1]).unwrap();
        let data = world.data_mut();
        let joint = data
            .joint(&format!("{}Head_pitch", prefix(entity)))
            .unwrap();
        joint.view_mut(data).qpos[0] = 0.3;
        let other_joint = data.joint(&format!("{}Head_pitch", prefix(peer))).unwrap();
        let mut other = other_joint.view_mut(data);
        other.qpos[0] = -0.22;
        other.qvel[0] = 0.35;
        other.qacc_warmstart[0] = 0.125;
        let root = data.joint(&format!("{}world_joint", prefix(peer))).unwrap();
        root.view_mut(data).qacc_warmstart.fill(0.75);
        world.forward();
    }
    let before = capture(&scene);
    let placement = scene.preview(H3, false).unwrap();
    assert_eq!(placement.blocked, None);
    assert_eq!(capture(&scene), before);
    assert_eq!(
        &placement.pose.position_m[..2],
        &before.robots[0].pose.position_m[..2]
    );
    assert!(
        to_transform(placement.pose)
            .rotation
            .abs_diff_eq(Quat::from_rotation_y(0.7), 1e-5)
    );
    let mut forged = placement.clone();
    forged.pose.position_m[0] += 1.0;
    assert!(scene.commit_locked(&mut shared.lock(), &forged).is_err());
    assert_eq!(capture(&scene), before);
    let mut world = shared.lock();
    scene.commit_locked(&mut world, &placement).unwrap();
    let after = scene.scene(&world).unwrap();
    assert_eq!(world.mode, SimulationMode::Paused);
    assert_eq!(after.sampled_tick, before.sampled_tick);
    assert_eq!(after.balls, before.balls);
    assert_eq!(after.robots[1], before.robots[1]);
    assert_eq!(after.robots[0].epoch, before.robots[0].epoch + 1);
    assert_eq!(after.robots[0].pose.position_m, placement.pose.position_m);
    let binding = RobotBinding::new(world.data(), &prefix(entity)).unwrap();
    assert_eq!(
        binding.joint_positions(world.data()),
        crate::simulated_sdk::PREPARE_POSE
    );
    let joint = world
        .data()
        .joint(&format!("{}world_joint", prefix(entity)))
        .unwrap();
    assert!(joint.view(world.data()).qvel.iter().all(|v| *v == 0.0));
    let data = world.data();
    let head = data.joint(&format!("{}Head_pitch", prefix(peer))).unwrap();
    let other = head.view(data);
    assert_eq!(other.qpos[0], -0.22);
    assert_eq!(other.qvel[0], 0.35);
    assert_eq!(other.qacc_warmstart[0], 0.125);
    let root = data.joint(&format!("{}world_joint", prefix(peer))).unwrap();
    assert_eq!(&root.view(data).qacc_warmstart[..], &[0.75; 6]);
}

#[tokio::test]
async fn paused_handover_keeps_the_match_ball_and_penalty_and_uses_the_current_half() {
    use simulator_protocol::scene::Penalty;
    let config = configuration(RefereeMode::Automatic);
    let referee = crate::autoref::AutoRef::new(&config).await.unwrap();
    let mut scene = build(config, Some(referee), &[H3, O3]);
    let initial = capture(&scene);
    assert_eq!(initial.balls.len(), 1);
    assert_eq!(
        initial.balls[0].pose.position_m,
        [0.0, 0.0, initial.field.ball_radius]
    );
    assert!(
        scene
            .edit(&SceneEdit::RemoveBall {
                id: initial.balls[0].id
            })
            .is_err()
    );
    assert!(
        scene
            .edit(&SceneEdit::AddBall {
                pose: Pose::default(),
                velocity_m_s: [0.0; 3]
            })
            .is_err()
    );
    assert!(
        scene
            .referee(&RefereeCall::Penalize(RobotId::FIRST, Penalty::Pushing))
            .is_err()
    );
    assert_eq!(capture(&scene), initial);
    for action in [
        RefereeCall::Enable(false),
        RefereeCall::Kickoff,
        RefereeCall::Set,
        RefereeCall::Whistle,
        RefereeCall::BallFree,
        RefereeCall::Penalize(H3, Penalty::RequestForPickUp),
    ] {
        scene.referee(&action).unwrap();
    }
    let before = capture(&scene);
    assert_eq!(before.referee.as_ref().unwrap().penalties[0].id, H3);
    let blocked = scene.preview(H3, true).unwrap();
    assert!(blocked.blocked.is_some());
    let shared = scene.shared();
    assert!(scene.commit_locked(&mut shared.lock(), &blocked).is_err());
    let placement = scene.preview(H3, false).unwrap();
    scene.commit_locked(&mut shared.lock(), &placement).unwrap();
    let after = capture(&scene);
    assert_eq!(before.referee, after.referee);
    assert_eq!(before.balls, after.balls);
    assert_eq!(before.robots[1], after.robots[1]);
    assert_eq!(before.sampled_tick, after.sampled_tick);
    scene.referee(&RefereeCall::Release(H3)).unwrap();
    assert!(scene.preview(H3, true).unwrap().pose.position_m[0] < 0.0);
    scene.referee(&RefereeCall::FinishHalf).unwrap();
    scene.referee(&RefereeCall::SecondHalf).unwrap();
    assert!(scene.preview(H3, true).unwrap().pose.position_m[0] > 0.0);
    assert!(scene.preview(O3, true).unwrap().pose.position_m[0] < 0.0);
}

#[test]
fn group_placement_rejects_an_overlap_without_changing_any_slot() {
    let mut scene = fixture();
    let slots: Vec<_> = scene.players.keys().copied().collect();
    assert!(slots.len() >= 2);
    let pose = scene.preview(slots[1], false).unwrap().pose;
    let [x, y, _] = pose.position_m;
    add_ball(&mut scene, [x, y, 0.53], [0.; 3]);
    let before = capture(&scene);
    let shared = scene.shared();
    assert!(
        scene
            .commit_group_locked(&mut shared.lock(), &slots)
            .is_err()
    );
    let after = capture(&scene);
    assert_eq!(before.robots, after.robots);
    assert_eq!(before.balls, after.balls);
}

#[test]
fn any_of_ten_bodies_can_be_replaced_without_changing_the_other_nine() {
    let mut config = configuration(RefereeMode::External);
    config.robot_count = 5;
    config.opponent_count = 5;
    let roster = TeamId::ALL
        .into_iter()
        .flat_map(|team| (1..=5).map(move |number| RobotId { team, number }))
        .collect::<Vec<_>>();
    let mut scene = build(config, None, &roster);
    add_ball(&mut scene, [0.1, 0.1, 1.0], [1.0, -0.5, 0.4]);
    let shared = scene.shared();
    {
        let mut world = shared.lock();
        world.prepare_step(|_| Ok(())).unwrap();
        world.integrate();
        world.forward();
    }
    let generation = shared.lock().generation;
    for id in roster {
        let before = capture(&scene);
        let proposal = scene.preview(id, false).unwrap();
        assert_eq!(proposal.blocked, None);
        scene.commit_locked(&mut shared.lock(), &proposal).unwrap();
        let after = capture(&scene);
        assert_eq!(shared.lock().generation, generation);
        assert_eq!(after.sampled_tick, 1);
        assert_eq!(after.balls, before.balls);
        assert_eq!(after.robots.len(), 10);
        for (old, new) in before.robots.iter().zip(&after.robots) {
            if old.id == id {
                assert_eq!(new.epoch, old.epoch + 1);
                assert_eq!(new.pose.position_m, proposal.pose.position_m);
            } else {
                assert_eq!(new, old);
            }
        }
    }
}

#[test]
fn conflicting_placement_must_be_resolved_before_commit() {
    let mut scene = fixture();
    let current = scene.pose(ObjectId::Robot(H3)).unwrap();
    let ball = add_ball(&mut scene, current.position_m, [0.0; 3]);
    let shared = scene.shared();
    let before = capture(&scene);
    let blocked = scene.preview(H3, false).unwrap();
    assert!(
        blocked
            .blocked
            .as_deref()
            .is_some_and(|s| s.contains("ball"))
    );
    assert!(scene.commit_locked(&mut shared.lock(), &blocked).is_err());
    assert_eq!(capture(&scene), before);
    let alternative = scene.preview(H3, true).unwrap();
    assert_eq!(alternative.blocked, None);
    assert_ne!(alternative.pose.position_m, blocked.pose.position_m);
    // Distances to other robot roots and balls cannot predict a moved goal.
    // Put the first post through the proposed trunk, then revalidate.
    let field = &scene.field.dimensions;
    let [x, y, _] = alternative.pose.position_m;
    let goal = Pose {
        position_m: [
            x,
            y + (field.goal_inner_width + field.goal_post_diameter) / 2.0,
            0.0,
        ],
        ..Default::default()
    };
    scene
        .edit(&SceneEdit::Move {
            object: ObjectId::Goal(0),
            pose: goal,
            clear_velocity: true,
        })
        .unwrap();
    assert_eq!(capture(&scene).goals[0], goal);
    assert!(
        scene
            .commit_locked(&mut shared.lock(), &alternative)
            .is_err()
    );
    let vacant = scene.preview(H3, true).unwrap();
    assert_eq!(vacant.blocked, None);
    assert_ne!(vacant.pose.position_m, alternative.pose.position_m);
    scene.commit_locked(&mut shared.lock(), &vacant).unwrap();
    assert_eq!(
        scene.pose(ObjectId::Ball(ball)).unwrap().position_m,
        current.position_m
    );
    let other = scene.pose(ObjectId::Robot(O3)).unwrap();
    scene
        .edit(&SceneEdit::Move {
            object: ObjectId::Robot(H3),
            pose: other,
            clear_velocity: true,
        })
        .unwrap();
    let blocked = scene.preview(H3, false).unwrap();
    assert!(
        blocked
            .blocked
            .as_deref()
            .is_some_and(|s| s.contains("opponents/3"))
    );
}
