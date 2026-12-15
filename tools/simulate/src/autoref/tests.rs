use super::*;
use calls::Call;
use engine::Effect;
use game_controller_core::types::*;
use std::time::Duration;

fn fixture() -> (Engine, Snapshot) {
    let field = crate::FieldConfiguration::load(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters"),
        "hsl_small",
    )
    .unwrap();
    let engine = Engine::new(Competition::Middle, field).unwrap();
    let mut snapshot = Snapshot {
        ball: Some(Ball {
            entity: 1,
            position: [0.0, 0.0, 0.11],
            epoch: 0,
        }),
        ..Default::default()
    };
    for team in crate::TeamId::ALL {
        for number in 1..=3 {
            let p = [
                if team == crate::TeamId::Hulks {
                    -3.0
                } else {
                    3.0
                },
                number as f64 * 0.5,
                0.65,
            ];
            snapshot.robots.push(Robot {
                id: crate::RobotId { team, number },
                position: p,
                yaw: 0.0,
                speed: 0.0,
                fallen: false,
                penalized: false,
            });
        }
    }
    (engine, snapshot)
}
fn step(e: &mut Engine, s: &Snapshot, seconds: f64) -> Vec<Effect> {
    e.update(s, Duration::from_secs_f64(seconds))
}
fn playing(e: &mut Engine, s: &Snapshot) {
    step(e, s, 0.01);
    assert_eq!(e.core.get_game(false).state, State::Ready);
    step(e, s, 45.0);
    assert_eq!(e.core.get_game(false).state, State::Set);
    assert!(step(e, s, 2.1).contains(&Effect::Whistle));
    assert_eq!(e.core.get_game(false).state, State::Playing);
}
fn id(team: crate::TeamId, number: u8) -> crate::RobotId {
    crate::RobotId { team, number }
}
fn move_ball(s: &mut Snapshot, p: [f64; 3]) {
    let ball = s.ball.as_mut().unwrap();
    ball.position = p;
}
fn touch(e: &mut Engine, s: &mut Snapshot, robot: crate::RobotId) {
    s.contacts.clear();
    // Upstream ignores contacts during the first 500 ms of a restart and debounces retouches.
    step(e, s, 0.6);
    s.contacts.insert(robot);
    step(e, s, 0.01);
    s.contacts.clear();
}
#[test]
fn kickoff_uses_true_state_and_delayed_packets_and_only_simulation_time() {
    let (mut e, s) = fixture();
    playing(&mut e, &s);
    assert_eq!(e.core.get_game(true).state, State::Set);
    step(&mut e, &s, 9.0);
    assert_eq!(e.core.get_game(true).state, State::Set);
    step(&mut e, &s, 1.0);
    assert_eq!(e.core.get_game(true).state, State::Playing);
}
#[test]
fn full_ball_crossing_and_last_deflection_determine_kick_in() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
    touch(&mut e, &mut s, id(crate::TeamId::Opponents, 2));
    move_ball(&mut s, [0.7, 3.05, 0.11]);
    step(&mut e, &s, 0.01);
    assert_ne!(e.core.get_game(false).set_play, SetPlay::ThrowIn);
    move_ball(&mut s, [0.7, 3.5, 0.11]);
    step(&mut e, &s, 0.01);
    let game = e.core.get_game(false);
    assert_eq!(game.set_play, SetPlay::ThrowIn);
    assert_eq!(game.kicking_side, Some(Side::Home));
    assert!(game.stopped);
    let effects = step(&mut e, &s, 0.6);
    assert!(
        effects
            .iter()
            .any(|effect| matches!(effect,Effect::Ball([_,y]) if (*y-3.0).abs()<1e-5))
    );
    assert!(!effects.contains(&Effect::Whistle));
    move_ball(&mut s, [0.7, 3.0, 0.11]);
    s.ball.as_mut().unwrap().epoch += 1;
    step(&mut e, &s, 0.4);
    assert!(!e.core.get_game(false).stopped);
}
#[test]
fn both_goal_lines_award_corners_and_goal_kicks() {
    for positive in [false, true] {
        for defender_touched in [false, true] {
            let (mut e, mut s) = fixture();
            playing(&mut e, &s);
            touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
            let defender = if positive {
                crate::TeamId::Opponents
            } else {
                crate::TeamId::Hulks
            };
            let toucher = if defender_touched {
                defender
            } else {
                if positive {
                    crate::TeamId::Hulks
                } else {
                    crate::TeamId::Opponents
                }
            };
            touch(&mut e, &mut s, id(toucher, 1));
            move_ball(&mut s, [if positive { 5.0 } else { -5.0 }, 2.0, 0.11]);
            step(&mut e, &s, 0.01);
            assert_eq!(
                e.core.get_game(false).set_play,
                if defender_touched {
                    SetPlay::CornerKick
                } else {
                    SetPlay::GoalKick
                }
            );
            let effects = step(&mut e, &s, 0.6);
            assert!(effects.iter().any(|effect| matches!(effect,Effect::Ball([x,_]) if (x.abs()-if defender_touched {4.5}else{3.5}).abs()<0.001)));
        }
    }
}
#[test]
fn kickoff_goal_requires_two_own_players_and_goals_are_counted_once() {
    for valid in [false, true] {
        let (mut e, mut s) = fixture();
        playing(&mut e, &s);
        touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
        move_ball(&mut s, [0.5, 0.0, 0.11]);
        step(&mut e, &s, 0.01);
        if valid {
            touch(&mut e, &mut s, id(crate::TeamId::Hulks, 2));
        }
        move_ball(&mut s, [5.0, 0.0, 0.11]);
        step(&mut e, &s, 0.01);
        assert_eq!(
            e.core.get_game(false).teams[Side::Home].score,
            u8::from(valid)
        );
        step(&mut e, &s, 0.01);
        assert_eq!(
            e.core.get_game(false).teams[Side::Home].score,
            u8::from(valid)
        );
        if valid {
            assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Away));
        } else {
            assert_eq!(e.core.get_game(false).set_play, SetPlay::GoalKick);
        }
    }
}
#[test]
fn penalty_placement_starts_timer_then_releases_without_teleporting_back() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    for team in crate::TeamId::ALL {
        for number in [1, 2] {
            e.call(Call::Penalize(
                id(team, number),
                PenaltyCall::RequestForPickUp,
            ))
            .unwrap();
        }
    }
    step(&mut e, &s, 0.01);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)]
            .penalty_timer
            .get_remaining()
            .whole_seconds(),
        0
    );
    for robot in &mut s.robots {
        robot.penalized = true;
    }
    let effects = step(&mut e, &s, 0.1);
    let placed: Vec<_> = effects
        .iter()
        .filter_map(|effect| {
            if let Effect::Robot(id, p, _) = effect {
                Some((*id, *p))
            } else {
                None
            }
        })
        .collect();
    assert_eq!(placed.len(), 4);
    for (id, p) in &placed {
        assert_eq!(p[0] > 0.0, id.team == crate::TeamId::Opponents);
        assert!(p[1].abs() > 3.2);
    }
    for i in 0..placed.len() {
        for j in i + 1..placed.len() {
            assert_ne!(placed[i].1, placed[j].1);
        }
    }
    step(&mut e, &s, 0.4);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)]
            .penalty_timer
            .get_remaining()
            .whole_seconds(),
        45
    );
    e.enabled = false;
    let effects = step(&mut e, &s, 45.0);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    assert!(
        !effects
            .iter()
            .any(|effect| matches!(effect, Effect::Robot(..)))
    );
}
#[test]
fn motion_in_set_stays_in_place_and_clock_freezes_on_brief_stop() {
    let (mut e, s) = fixture();
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 45.0);
    e.enabled = false;
    e.call(Call::Penalize(
        id(crate::TeamId::Hulks, 1),
        PenaltyCall::MotionInSet,
    ))
    .unwrap();
    let effects = step(&mut e, &s, 0.1);
    assert!(
        !effects
            .iter()
            .any(|effect| matches!(effect, Effect::Robot(..)))
    );
    e.call(Call::Whistle).unwrap();
    step(&mut e, &s, 0.1);
    e.call(Call::StopPlay).unwrap();
    step(&mut e, &s, 0.1);
    let remaining = e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)]
        .penalty_timer
        .get_remaining();
    let primary = e.core.get_game(false).primary_timer.get_remaining();
    step(&mut e, &s, 20.0);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)]
            .penalty_timer
            .get_remaining(),
        remaining
    );
    assert!(e.core.get_game(false).primary_timer.get_remaining() < primary);
}
#[test]
fn manual_ball_move_cannot_score_and_unknown_last_touch_uses_upstream_restart() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    move_ball(&mut s, [5.0, 0.0, 0.11]);
    s.ball.as_mut().unwrap().epoch += 1;
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).teams[Side::Home].score, 0);
    move_ball(&mut s, [0.0, 0.0, 0.11]);
    step(&mut e, &s, 0.01);
    move_ball(&mut s, [-1.0, 4.0, 0.11]);
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).set_play, SetPlay::ThrowIn);
    assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Home));
}

#[test]
fn indirect_goal_and_second_touch_restrictions_survive_ball_free() {
    for second in [false, true] {
        let (mut e, mut s) = fixture();
        playing(&mut e, &s);
        e.call(Call::Restart(crate::TeamId::Hulks, SetPlay::ThrowIn))
            .unwrap();
        step(&mut e, &s, 0.01);
        let placement = step(&mut e, &s, 0.6)
            .into_iter()
            .find_map(|v| {
                if let Effect::Ball(p) = v {
                    Some(p)
                } else {
                    None
                }
            })
            .unwrap();
        move_ball(&mut s, [placement[0], placement[1], 0.11]);
        s.ball.as_mut().unwrap().epoch += 1;
        step(&mut e, &s, 0.4);
        touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
        move_ball(&mut s, [1.0, 1.0, 0.11]);
        step(&mut e, &s, 0.01);
        assert_eq!(e.core.get_game(false).set_play, SetPlay::NoSetPlay);
        if second {
            touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
            assert_eq!(e.core.get_game(false).set_play, SetPlay::IndirectFreeKick);
            assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Away));
        } else {
            move_ball(&mut s, [5.0, 0.0, 0.11]);
            step(&mut e, &s, 0.01);
            assert_eq!(e.core.get_game(false).teams[Side::Home].score, 0);
            assert_eq!(e.core.get_game(false).set_play, SetPlay::GoalKick);
        }
    }
}
#[test]
fn local_game_stuck_starts_when_a_player_reaches_the_ball() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0);
    s.robots[0].position = [0.75, 0.0, 0.65];
    step(&mut e, &s, 12.0); // Near enough for global stuck, outside local proximity.
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    s.robots[0].position[0] = 0.65;
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 9.9);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty,
        "time spent approaching the ball must not count as local game stuck"
    );
    step(&mut e, &s, 0.2);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
fn local_game_stuck_gives_each_approaching_robot_time_to_play() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0); // The kickoff ends while everyone is far from the ball.
    s.robots[0].position = [0.3, 0.0, 0.65];
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 10.1);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );

    // Removal leaves the ball stationary while the next player approaches.
    s.robots[0].position = [-3.0, 3.3, 0.65];
    s.robots[0].penalized = true;
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 12.0);
    s.robots[1].position = [0.65, 0.0, 0.65];
    s.robots[1].speed = 0.2;
    step(&mut e, &s, 0.01);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::NoPenalty,
        "a newly approaching player inherited the stationary ball's old timer"
    );
    s.robots[1].speed = 0.0;
    step(&mut e, &s, 9.9);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::NoPenalty
    );
    step(&mut e, &s, 0.2);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
fn local_game_stuck_does_not_penalize_a_new_closer_player() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0);
    s.robots[0].position = [0.65, 0.0, 0.65];
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 9.9);
    s.robots[1].position = [0.3, 0.0, 0.65];
    step(&mut e, &s, 0.2);
    let game = e.core.get_game(false);
    assert_eq!(
        game.teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
    assert_eq!(
        game.teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::NoPenalty
    );
}

#[test]
fn local_game_stuck_resets_on_departure_and_ball_movement() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0);
    s.robots[0].position = [0.65, 0.0, 0.65];
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 6.0);
    s.robots[0].position[0] = 0.75;
    step(&mut e, &s, 0.1);
    s.robots[0].position[0] = 0.65;
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 6.0);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    move_ball(&mut s, [0.11, 0.0, 0.11]);
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 9.9);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    step(&mut e, &s, 0.2);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
fn local_game_stuck_ignores_stopped_and_paused_time() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0);
    s.robots[0].position = [0.3, 0.0, 0.65];
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 6.0);
    for _ in 0..10 {
        step(&mut e, &s, 0.0);
    }
    e.call(Call::StopPlay).unwrap();
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 60.0);
    e.call(Call::ResumePlay).unwrap();
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 3.9);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    step(&mut e, &s, 0.2);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
fn local_game_stuck_starts_fresh_when_automatic_calls_are_enabled() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0);
    s.robots[0].position = [0.3, 0.0, 0.65];
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 6.0);
    e.enabled = false;
    step(&mut e, &s, 60.0);
    e.enabled = true;
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 9.9);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    step(&mut e, &s, 0.2);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
fn timeout_and_global_stuck_use_the_core_restart_lifecycle() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    step(&mut e, &s, 10.0); // Kickoff expires; no robot within a meter.
    step(&mut e, &s, 30.0);
    assert_eq!(e.core.get_game(false).state, State::Ready);
    assert_eq!(e.core.get_game(false).kicking_side, None);
    step(&mut e, &s, 45.0);
    step(&mut e, &s, 2.1);
    s.robots[0].position = [0.3, 0.0, 0.65];
    step(&mut e, &s, 0.1);
    step(&mut e, &s, 10.1);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::LocalGameStuck
    );
}

#[test]
#[cfg(feature = "local")]
#[ignore = "requires MuJoCo, motion models and ONNX Runtime"]
fn automatic_referee_robot_roundtrip_and_physical_penalty_handling() {
    use crate::{
        bevy_mujoco::{MjcfObject, MujocoWorldPlugin, SharedPhysics, SimulationMode},
        simulation::PhysicsWorker,
        team::Team,
    };
    use bevy::prelude::*;
    use coordinate_systems::{Field, Ground};
    use linear_algebra::Isometry2;
    use std::{thread, time::Instant};
    let runtime = tokio::runtime::Runtime::new().unwrap();
    let router = runtime
        .block_on(crate::robotics::test_router().build())
        .unwrap();
    let endpoint =
        runtime.block_on(async { router.session().info().locators().await[0].to_string() });
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let parameters = root.join("../../etc/parameters");
    let config = crate::Configuration {
        referee: RefereeMode::Automatic,
        competition: Competition::Middle,
        field_configuration: Some(
            crate::FieldConfiguration::load(&parameters, "hsl_small").unwrap(),
        ),
        parameter_root: parameters,
        model_directory: root.join("../../etc/neural_networks"),
        router: Some(endpoint),
        namespace: crate::robot_namespace(crate::RobotId::FIRST),
        location: Some("hsl_small".into()),
        robot_count: 2,
        opponent_count: 2,
        mcap_enabled: None,
        profile: std::env::var("SIMULATOR_TEST_PROFILE")
            .ok()
            .map(|s| serde_json::from_value(serde_json::Value::String(s)).unwrap())
            .unwrap_or(crate::Profile::MotionBehavior),
    };
    let localization = config.profile.localization();
    let team = runtime
        .block_on(Team::new(runtime.handle().clone(), config))
        .unwrap();
    {
        let mut e = team.referee().unwrap().engine.lock().unwrap();
        // Keep protocol delay real; shorten only fixture setup and penalty duration.
        e.core.params.competition.set_plays[SetPlay::KickOff].ready_duration =
            Duration::from_secs(2);
        e.core.params.competition.penalties[Penalty::PickedUp].duration = Duration::from_secs(2);
        e.core.params.game.teams[Side::Home].goalkeeper_color =
            game_controller_core::types::Color::Yellow;
        e.core.params.game.teams[Side::Away].goalkeeper_color =
            game_controller_core::types::Color::Green;
        for side in [Side::Home, Side::Away] {
            e.core.apply(
                game_controller_core::action::VAction::SelectGoalkeeper(
                    game_controller_core::actions::SelectGoalkeeper {
                        side,
                        player: PlayerNumber::new(2),
                    },
                ),
                game_controller_core::types::ActionSource::Network,
            );
        }
    }
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
    for member in team.members() {
        let entity = app
            .world_mut()
            .spawn((
                MjcfObject::new(root.join("assets/k1_robot.xml"), "Trunk")
                    .with_free_joint("world_joint")
                    .grounded(),
                member.pose,
            ))
            .id();
        team.bind(member.id, entity);
    }
    let radius = 0.11;
    let ball_parameters = team.members()[0]
        .local()
        .parameters
        .snapshot()
        .typed()
        .ball
        .clone();
    app.world_mut().spawn((
        MjcfObject::from_factory(
            move || crate::scene::ball::ball_spec(radius, &ball_parameters),
            "ball",
        )
        .with_free_joint("ball_free_joint")
        .grounded(),
        Transform::default(),
        crate::scene::ball::Ball,
    ));
    app.update();
    let physics = app.world().resource::<SharedPhysics>().clone();
    let mut worker = PhysicsWorker::start_team(physics.clone(), team.clone());
    let members = team.members();
    let raw = runtime.block_on(async {
        let mut caches = Vec::new();
        for member in &members {
            caches.push(
                member
                    .local()
                    .node()
                    .subscriber::<Option<types::game_controller_state::GameControllerState>>(
                        "game_controller_state",
                    )
                    .cache(1)
                    .build()
                    .await
                    .unwrap(),
            );
        }
        caches
    });
    let poses = runtime.block_on(async {
        let mut caches = Vec::new();
        for m in &members {
            let pose = m
                .local()
                .node()
                .subscriber::<Isometry2<Ground, Field>>("ground_to_field")
                .cache(1)
                .build()
                .await
                .unwrap();
            let truth = m
                .local()
                .node()
                .subscriber::<Isometry2<Ground, Field>>("ground_truth/ground_to_field")
                .cache(1)
                .build()
                .await
                .unwrap();
            let localized = m
                .local()
                .node()
                .subscriber::<Option<linear_algebra::Isometry3<Field, coordinate_systems::Robot>>>(
                    "localization",
                )
                .cache(1)
                .build()
                .await
                .unwrap();
            caches.push((pose, truth, localized));
        }
        caches
    });
    let wait = |label: &str, worker: &mut PhysicsWorker, predicate: &mut dyn FnMut() -> bool| {
        let start = Instant::now();
        while !predicate() {
            assert!(worker.poll().is_none(), "worker failed");
            assert!(
                start.elapsed() < Duration::from_secs(30),
                "{label}: condition timeout; primary states: {:?}",
                members
                    .iter()
                    .map(|m| (m.id, m.local().primary.get_latest()))
                    .collect::<Vec<_>>()
            );
            thread::sleep(Duration::from_millis(10));
        }
    };
    // Exercise real UDP delays, penalty expiry and halftime under accelerated playback.
    worker.set_speed(crate::simulation::Speed::Double);
    physics.lock().mode = SimulationMode::Running;
    eprintln!("started physics at 2x");
    wait("start", &mut worker, &mut || {
        team.referee()
            .unwrap()
            .engine
            .lock()
            .unwrap()
            .core
            .get_game(false)
            .state
            == State::Playing
    });
    {
        let e = team.referee().unwrap().engine.lock().unwrap();
        assert_eq!(e.core.get_game(true).state, State::Set);
    }
    eprintln!("reached Playing");
    wait("returns", &mut worker, &mut || {
        team.referee().unwrap().engine.lock().unwrap().returns.len() == 4
    });
    eprintln!("received all returns");
    wait("raw Playing", &mut worker, &mut || {
        raw.iter().all(|cache| {
            cache.get_latest().is_some_and(|v| {
                v.as_ref()
                    .as_ref()
                    .is_some_and(|g| g.game_state == hsl_network_messages::GameState::Playing)
            })
        })
    });
    eprintln!("raw Playing received");
    wait("received jersey assignments", &mut worker, &mut || {
        members.iter().all(|member| {
            use hsl_network_messages::TeamColor;
            let expected = match (member.id.team, member.id.number) {
                (crate::TeamId::Hulks, 2) => TeamColor::Yellow,
                (crate::TeamId::Hulks, _) => TeamColor::Blue,
                (crate::TeamId::Opponents, 2) => TeamColor::Green,
                (crate::TeamId::Opponents, _) => TeamColor::Red,
            };
            member
                .local()
                .jersey_color(member.id.number)
                .is_some_and(|actual| {
                    std::mem::discriminant(&actual) == std::mem::discriminant(&expected)
                })
        })
    });
    let referee = team.referee().unwrap();
    {
        let mut e = referee.engine.lock().unwrap();
        e.enabled = false;
        // Clear any positioning penalties before the targeted handler check.
        for member in &members {
            let _ = e.call(Call::Release(member.id));
        }
    }
    thread::sleep(Duration::from_millis(100));
    let selected = members[0].entity.unwrap();
    let other_epochs: Vec<_> = members[1..]
        .iter()
        .map(|m| physics.lock().object_epoch(m.entity.unwrap()))
        .collect();
    referee
        .engine
        .lock()
        .unwrap()
        .call(Call::Penalize(
            id(crate::TeamId::Hulks, 1),
            PenaltyCall::RequestForPickUp,
        ))
        .unwrap();
    wait("sideline", &mut worker, &mut || {
        physics
            .lock()
            .object_pose(selected)
            .unwrap()
            .translation
            .z
            .abs()
            > 3.3
    });
    assert!(physics.lock().object_pose(selected).unwrap().translation.x < 0.0);
    for (member, epoch) in members[1..].iter().zip(other_epochs) {
        assert_eq!(physics.lock().object_epoch(member.entity.unwrap()), epoch);
    }
    physics.lock().mode = SimulationMode::Paused;
    thread::sleep(Duration::from_millis(50));
    let frozen = referee.engine.lock().unwrap().core.get_time();
    let robot_time = team.now();
    thread::sleep(Duration::from_millis(250));
    assert_eq!(referee.engine.lock().unwrap().core.get_time(), frozen);
    assert_eq!(team.now(), robot_time);
    physics.lock().mode = SimulationMode::Running;
    wait("release", &mut worker, &mut || {
        referee.engine.lock().unwrap().core.get_game(false).teams[Side::Home][PlayerNumber::new(1)]
            .penalty
            == Penalty::NoPenalty
    });
    assert!(
        physics
            .lock()
            .object_pose(selected)
            .unwrap()
            .translation
            .z
            .abs()
            > 2.8,
        "robot must re-enter under its own control"
    );
    {
        let mut e = referee.engine.lock().unwrap();
        e.core.params.competition.set_plays[SetPlay::KickOff].ready_duration =
            Duration::from_secs(45);
        e.call(Call::FinishHalf).unwrap();
    }
    wait("Finished before changing halves", &mut worker, &mut || {
        members.iter().all(|m| {
            m.local()
                .primary
                .get_latest()
                .is_some_and(|p| *p == types::primary_state::PrimaryState::Finished)
        })
    });
    {
        let mut e = referee.engine.lock().unwrap();
        e.call(Call::SecondHalf).unwrap();
        e.enabled = true;
    }
    // Primary state and filtered game state arrive on independent subscriptions.
    // Wait for both before comparing field-relative poses from the new half.
    wait(
        "second-half Ready and swapped sides without Stop/Resume",
        &mut worker,
        &mut || {
            members.iter().all(|m| {
                m.local()
                    .primary
                    .get_latest()
                    .is_some_and(|p| *p == types::primary_state::PrimaryState::Ready)
                    && m.local().away() == (m.id.team == crate::TeamId::Hulks)
            })
        },
    );
    let second_half = team.now();
    wait(
        "second-half pose agrees with the new field frame",
        &mut worker,
        &mut || {
            poses.iter().all(|(pose, truth, localized)| {
                if pose.latest_stamp().is_none_or(|stamp| stamp <= second_half)
                    || (localization
                        && (localized
                            .latest_stamp()
                            .is_none_or(|stamp| stamp <= second_half)
                            || !localized.get_latest().is_some_and(|pose| pose.is_some())))
                {
                    return false;
                }
                let (Some(pose), Some(truth)) = (pose.get_latest(), truth.get_latest()) else {
                    return false;
                };
                let error = truth.inner.inverse() * pose.inner;
                error.translation.vector.norm() < 0.25 && error.rotation.angle().abs() < 0.15
            })
        },
    );
    // Change speed on the live four-robot stack, including while paused.
    // Every clock must measure the same simulated interval, regardless of wall pacing.
    let mut rates = Vec::new();
    for speed in crate::simulation::Speed::ALL {
        physics.lock().mode = SimulationMode::Paused;
        thread::sleep(Duration::from_millis(50));
        let before = (
            physics.lock().data().time(),
            team.now(),
            referee.engine.lock().unwrap().core.get_time(),
        );
        worker.set_speed(speed);
        thread::sleep(Duration::from_millis(60));
        assert_eq!(physics.lock().data().time(), before.0);
        assert_eq!(team.now(), before.1);
        assert_eq!(referee.engine.lock().unwrap().core.get_time(), before.2);
        let wall = Instant::now();
        physics.lock().mode = SimulationMode::Running;
        thread::sleep(Duration::from_millis(750));
        physics.lock().mode = SimulationMode::Paused;
        let elapsed = wall.elapsed().as_secs_f64();
        thread::sleep(Duration::from_millis(50));
        let physical = physics.lock().data().time() - before.0;
        let robotics = team.now().duration_since(before.1).as_secs_f64();
        let controller = (referee.engine.lock().unwrap().core.get_time() - before.2).as_secs_f64();
        assert!((physical - robotics).abs() < 0.003);
        assert!((controller - robotics).abs() < 0.003);
        for member in &members {
            assert_eq!(member.local().now(), team.now());
        }
        let rate = physical / elapsed;
        assert!(
            rate > 0.05 && rate < speed.factor() * 1.1,
            "{}×: achieved {rate}",
            speed.factor()
        );
        assert!(worker.poll().is_none());
        eprintln!(
            "speed {}×: {rate:.2}x actual; physics, robotics and controller agree",
            speed.factor()
        );
        rates.push(rate);
    }
    assert!(
        rates[4] > rates[0] * 2.0,
        "fast playback must outperform slow playback: {rates:?}"
    );
    let recordings: Vec<_> = members
        .iter()
        .map(|member| member.local().recording_status().unwrap().0.to_owned())
        .collect();
    drop(poses);
    drop(worker);
    drop(raw);
    drop(members);
    drop(team);
    drop(app);
    let recording_errors = crate::finish_recordings();
    assert!(
        recording_errors.is_empty(),
        "Recording finalization failed: {recording_errors:?}"
    );
    for path in recordings {
        let status: serde_json::Value =
            serde_json::from_slice(&std::fs::read(path.join("finished.json")).unwrap()).unwrap();
        assert_eq!(status["dropped_samples"], 0, "{path:?}: {status}");
        assert_eq!(status["dropped_logs"], 0, "{path:?}: {status}");
        let bytes = std::fs::read(path.join("recording.mcap")).unwrap();
        let summary = mcap::Summary::read(&bytes).unwrap().unwrap();
        let topics: std::collections::BTreeSet<_> = summary
            .channels
            .values()
            .map(|channel| channel.topic.as_str())
            .collect();
        for required in [
            "logs",
            "inputs/low_state",
            "behavior/motion_command",
            "filtered_game_controller_state",
        ] {
            assert!(
                topics.contains(required),
                "{path:?} missing {required}: {topics:?}"
            );
        }
        assert!(
            topics
                .iter()
                .any(|topic| topic.starts_with("ground_truth/"))
        );
        eprintln!(
            "{}: {} topics, {} samples, {:.1} MiB",
            path.display(),
            topics.len(),
            summary.stats.as_ref().unwrap().message_count,
            bytes.len() as f64 / 1048576.0
        );
    }
    router.shutdown().unwrap();
}

#[test]
fn goal_area_excess_uses_entry_order_and_set_border_distance() {
    for in_set in [false, true] {
        let (mut e, mut s) = fixture();
        if in_set {
            step(&mut e, &s, 0.01);
            step(&mut e, &s, 45.0);
        } else {
            playing(&mut e, &s);
            step(&mut e, &s, 10.0);
        }
        for r in &mut s.robots {
            if r.id.team == crate::TeamId::Hulks {
                r.position = [-4.0, 0.0, 0.65];
            }
        }
        step(&mut e, &s, 0.01);
        let mut extra = s.robots[0].clone();
        extra.id.number = 4;
        extra.position[0] = -3.55;
        s.robots.push(extra);
        step(&mut e, &s, 0.1);
        step(&mut e, &s, 0.6);
        assert_eq!(
            e.core.get_game(false).teams[Side::Home][PlayerNumber::new(4)].penalty,
            Penalty::IllegalPositioning
        );
        for n in 1..=3 {
            assert_eq!(
                e.core.get_game(false).teams[Side::Home][PlayerNumber::new(n)].penalty,
                Penalty::NoPenalty
            );
        }
    }
}
#[test]
fn kickoff_allows_only_one_player_across_halfway() {
    let (mut e, mut s) = fixture();
    step(&mut e, &s, 0.01);
    for r in &mut s.robots[..2] {
        r.position = [0.35, 0.1, 0.65];
    }
    step(&mut e, &s, 45.0);
    step(&mut e, &s, 1.1);
    step(&mut e, &s, 0.6);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::IllegalPositioning
    );
}
#[test]
fn halftime_waits_for_ball_then_switches_ends_and_observes_full_break() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    e.call(Call::BallFree).unwrap();
    s.robots[0].position = [0.2, 0.5, 0.65];
    move_ball(&mut s, [0.2, 0.0, 0.11]);
    step(&mut e, &s, 600.1);
    assert_eq!(e.core.get_game(false).state, State::Playing);
    assert!(step(&mut e, &s, 1.1).contains(&Effect::Whistle));
    assert_eq!(e.core.get_game(false).state, State::Finished);
    let effects = step(&mut e, &s, 301.0);
    assert!(
        effects.iter().any(
            |v| matches!(v,Effect::Robot(id,[x,_],_) if id.team==crate::TeamId::Hulks && *x>0.0)
        )
    );
    assert_eq!(e.core.get_game(false).state, State::Initial);
    step(&mut e, &s, 298.0);
    assert_eq!(e.core.get_game(false).state, State::Initial);
    step(&mut e, &s, 1.1);
    assert_eq!(e.core.get_game(false).state, State::Ready);
    assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Away));
    assert_eq!(e.core.get_game(false).phase, Phase::SecondHalf);
    step(&mut e, &s, 45.0);
    assert!(step(&mut e, &s, 2.1).contains(&Effect::Whistle));
    assert_eq!(e.core.get_game(false).state, State::Playing);
    step(&mut e, &s, 610.0);
    assert_eq!(e.core.get_game(false).state, State::Finished);
    step(&mut e, &s, 610.0);
    assert_eq!(e.core.get_game(false).phase, Phase::SecondHalf);
    assert_eq!(e.core.get_game(false).state, State::Finished);
}

#[cfg(feature = "local")]
#[tokio::test]
async fn private_controller_rejects_foreign_packets_and_accounts_both_teams() {
    use tokio::{
        net::UdpSocket,
        time::{sleep, timeout},
    };
    let (mut e, s) = fixture();
    playing(&mut e, &s);
    let e = std::sync::Arc::new(std::sync::Mutex::new(e));
    let mut transport = transport::Transport::new(e.clone()).await.unwrap();
    let mut network = crate::network::Network::automatic(transport.endpoints())
        .await
        .unwrap();
    let connection = network.add_robot(crate::TeamId::Hulks).await.unwrap();
    let robot = UdpSocket::bind(("127.0.0.1", connection.ports.state))
        .await
        .unwrap();
    let foreign = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    foreign
        .send_to(b"foreign controller", network.address().unwrap())
        .await
        .unwrap();
    let mut buffer = [0; 2048];
    assert!(
        timeout(Duration::from_millis(100), robot.recv_from(&mut buffer))
            .await
            .is_err()
    );
    transport.connect(
        network.address().unwrap(),
        e.clone(),
        ros_z::time::Clock::wallclock(),
    );
    let (n, _) = timeout(Duration::from_secs(2), robot.recv_from(&mut buffer))
        .await
        .unwrap()
        .unwrap();
    let parsed = hsl_network_messages::GameControllerStateMessage::try_from(&buffer[..n]).unwrap();
    assert_eq!(parsed.game_state, hsl_network_messages::GameState::Set);
    let before = e.lock().unwrap().core.get_game(false).teams[Side::Home].message_budget;
    for team in crate::TeamId::ALL {
        foreign
            .send_to(
                &[0; 512],
                ("127.0.0.1", transport.endpoints().budgets[&team]),
            )
            .await
            .unwrap();
    }
    timeout(Duration::from_secs(2), async {
        loop {
            if crate::TeamId::ALL.iter().all(|team| {
                e.lock().unwrap().core.get_game(false).teams[side(*team)].message_budget
                    == before - 1
            }) {
                break;
            }
            sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    assert!(!e.lock().unwrap().core.get_game(false).teams[Side::Home].illegal_communication);
    foreign
        .send_to(
            &[0; 513],
            (
                "127.0.0.1",
                transport.endpoints().budgets[&crate::TeamId::Opponents],
            ),
        )
        .await
        .unwrap();
    timeout(Duration::from_secs(2), async {
        while !e.lock().unwrap().core.get_game(false).teams[Side::Away].illegal_communication {
            sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    assert!(!e.lock().unwrap().core.get_game(false).teams[Side::Home].illegal_communication);
    drop(connection);
    drop(network);
    drop(transport);
}
#[test]
fn all_upstream_competition_presets_parse() {
    let (_, s) = fixture();
    for division in super::Division::ALL {
        for advanced in [false, true] {
            let preset = Competition::new(division, advanced);
            assert_eq!((preset.division(), preset.advanced()), (division, advanced));
            let field = crate::FieldConfiguration::load(
                &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters"),
                "hsl_small",
            )
            .unwrap();
            let mut e = Engine::new(preset, field).unwrap();
            assert_eq!(e.core.params.competition.players_per_team, preset.players());
            step(&mut e, &s, 0.01);
            assert_eq!(e.core.get_game(false).state, State::Ready);
            let team = &e.core.get_game(false).teams[Side::Home];
            assert_eq!(
                team[PlayerNumber::new(preset.players())].penalty,
                Penalty::NoPenalty
            );
            assert_eq!(
                team[PlayerNumber::new(preset.players() + 1)].penalty,
                Penalty::Substitute
            );
        }
    }
    // Layouts saved before Foundation existed keep their Advanced preset.
    let saved: Competition = serde_json::from_str("\"middle\"").unwrap();
    assert_eq!(saved, Competition::Middle);
}

#[test]
fn two_player_kickoff_allows_a_retouch_outside_circle() {
    let (mut e, mut s) = fixture();
    s.robots.retain(|r| r.id.number <= 2);
    playing(&mut e, &s);
    s.contacts.insert(id(crate::TeamId::Hulks, 1));
    step(&mut e, &s, 0.01);
    move_ball(&mut s, [0.6, 0.0, 0.11]);
    step(&mut e, &s, 0.01);
    move_ball(&mut s, [1.0, 0.0, 0.11]);
    touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
    s.contacts.clear();
    move_ball(&mut s, [5.0, 0.0, 0.11]);
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).teams[Side::Home].score, 1);
}
#[test]
fn manual_restart_still_places_ball_and_sent_off_player_stays_removed() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    e.enabled = false;
    e.call(Call::Restart(crate::TeamId::Hulks, SetPlay::CornerKick))
        .unwrap();
    step(&mut e, &s, 0.01);
    assert!(
        step(&mut e, &s, 0.6)
            .iter()
            .any(|e| matches!(e, Effect::Ball([4.5, 3.0])))
    );
    step(&mut e, &s, 0.4);
    assert!(!e.core.get_game(false).stopped);
    e.call(Call::Penalize(
        id(crate::TeamId::Hulks, 1),
        PenaltyCall::RequestForPickUp,
    ))
    .unwrap();
    s.robots[0].penalized = true;
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 0.4);
    e.call(Call::Penalize(
        id(crate::TeamId::Hulks, 1),
        PenaltyCall::SendOff,
    ))
    .unwrap();
    assert!(
        step(&mut e, &s, 0.01)
            .iter()
            .any(|e| matches!(e,Effect::Robot(_,[_,y],_) if y.abs()>4.5))
    );
    step(&mut e, &s, 60.0);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::SentOff
    );
}
#[test]
fn operator_calls_apply_immediately_and_follow_core_legality() {
    let (mut e, s) = fixture();
    step(&mut e, &s, 0.01);
    e.enabled = false;
    assert_eq!(e.core.get_game(false).state, State::Ready);
    assert!(!e.allowed(Call::Goal(crate::TeamId::Hulks)));
    assert!(e.call(Call::Goal(crate::TeamId::Hulks)).is_err());
    let refused = e.events.back().unwrap();
    assert!(!refused.accepted);
    assert_eq!(refused.origin, engine::Origin::Operator);
    assert_eq!(Call::next(e.core.get_game(false)), Some(Call::Set));
    // No simulation step between call and state: calls also work while paused.
    e.call(Call::Set).unwrap();
    assert_eq!(e.core.get_game(false).state, State::Set);
    assert!(
        step(&mut e, &s, 0.01)
            .iter()
            .any(|v| matches!(v, Effect::Ball([0.0, 0.0])))
    );
    e.call(Call::Whistle).unwrap();
    assert_eq!(e.core.get_game(false).state, State::Playing);
    assert!(step(&mut e, &s, 0.01).contains(&Effect::Whistle));
    assert_eq!(Call::next(e.core.get_game(false)), Some(Call::BallFree));
    e.call(Call::BallFree).unwrap();
    assert_eq!(e.core.get_game(false).set_play, SetPlay::NoSetPlay);
    assert_eq!(Call::next(e.core.get_game(false)), None);
    e.call(Call::StopPlay).unwrap();
    assert!(e.call(Call::StopPlay).is_err());
    e.call(Call::ResumePlay).unwrap();
    assert!(
        e.events
            .iter()
            .filter(|event| event.origin == engine::Origin::Operator && event.accepted)
            .all(|event| !event.text.contains(['{', '(']))
    );
}
#[test]
fn penalty_kick_is_placed_on_the_mark_without_kickoff_positioning() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    s.robots[0].position = [2.5, 0.5, 0.65];
    e.call(Call::Restart(crate::TeamId::Hulks, SetPlay::PenaltyKick))
        .unwrap();
    assert_eq!(e.core.get_game(false).state, State::Ready);
    let effects = step(&mut e, &s, 45.0);
    assert_eq!(e.core.get_game(false).state, State::Set);
    let ball = effects
        .iter()
        .find_map(|v| {
            if let Effect::Ball(p) = v {
                Some(*p)
            } else {
                None
            }
        })
        .unwrap();
    assert!(ball[0] > 2.0 && ball[1] == 0.0);
    step(&mut e, &s, 1.5);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::NoPenalty
    );
}
#[test]
fn manual_half_end_and_timeout_resume_through_kickoff() {
    let (mut e, s) = fixture();
    playing(&mut e, &s);
    e.call(Call::FinishHalf).unwrap();
    assert!(step(&mut e, &s, 0.01).contains(&Effect::Whistle));
    assert_eq!(Call::next(e.core.get_game(false)), Some(Call::SecondHalf));
    e.call(Call::SecondHalf).unwrap();
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).phase, Phase::SecondHalf);
    assert_eq!(e.core.get_game(false).state, State::Ready);
    assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Away));
    e.call(Call::RefereeTimeout).unwrap();
    assert_eq!(e.core.get_game(false).state, State::Timeout);
    step(&mut e, &s, 599.0);
    assert_eq!(e.core.get_game(false).state, State::Timeout);
    step(&mut e, &s, 1.1);
    assert_eq!(e.core.get_game(false).state, State::Ready);
}

#[tokio::test]
async fn controller_packets_follow_simulation_time_and_heartbeat_while_paused() {
    use ros_z::time::{Clock, Time};
    use std::sync::{Arc, Mutex};
    use tokio::{net::UdpSocket, time::timeout};
    let (mut engine, snapshot) = fixture();
    playing(&mut engine, &snapshot);
    engine.enabled = false;
    let engine = Arc::new(Mutex::new(engine));
    let clock = Clock::logical(Time::zero());
    let mut transport = transport::Transport::new(engine.clone()).await.unwrap();
    let receiver = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    transport.connect(
        receiver.local_addr().unwrap(),
        engine.clone(),
        clock.clone(),
    );
    let receive = || async {
        let mut buffer = [0; 2048];
        let (size, _) = timeout(Duration::from_secs(2), receiver.recv_from(&mut buffer))
            .await
            .unwrap()
            .unwrap();
        hsl_network_messages::GameControllerStateMessage::try_from(&buffer[..size]).unwrap()
    };
    assert_eq!(
        receive().await.game_state,
        hsl_network_messages::GameState::Set
    );
    let wall = std::time::Instant::now();
    for _ in 0..10 {
        engine.lock().unwrap().core.seek(Duration::from_millis(100));
        clock.advance(Duration::from_millis(100)).unwrap();
        assert_eq!(
            receive().await.game_state,
            hsl_network_messages::GameState::Set
        );
    }
    assert!(
        wall.elapsed() < Duration::from_millis(500),
        "packet delivery remained tied to the wall-time heartbeat"
    );
    engine.lock().unwrap().core.seek(Duration::from_secs(10));
    clock.advance(Duration::from_secs(10)).unwrap();
    let playing = receive().await;
    assert_eq!(playing.game_state, hsl_network_messages::GameState::Playing);
    let frozen = engine.lock().unwrap().core.get_time();
    for _ in 0..2 {
        let heartbeat = receive().await;
        assert_eq!(
            heartbeat.remaining_time_in_half,
            playing.remaining_time_in_half
        );
        assert_eq!(engine.lock().unwrap().core.get_time(), frozen);
        assert_eq!(heartbeat.game_state, playing.game_state);
    }
}

#[test]
fn manual_restart_placement_uses_the_awarded_team_in_both_halves() {
    for second_half in [false, true] {
        for team in crate::TeamId::ALL {
            for kind in [SetPlay::CornerKick, SetPlay::GoalKick] {
                let (mut e, mut s) = fixture();
                playing(&mut e, &s);
                if second_half {
                    e.call(Call::FinishHalf).unwrap();
                    e.call(Call::SecondHalf).unwrap();
                    for robot in &mut s.robots {
                        robot.position[0] = -robot.position[0];
                    }
                    playing(&mut e, &s);
                }
                e.enabled = false;
                // The ball is at midfield, so its old position cannot select the goal line.
                e.call(Call::Restart(team, kind)).unwrap();
                let effects = step(&mut e, &s, 0.6);
                let position = effects
                    .iter()
                    .find_map(|effect| match effect {
                        Effect::Ball(p) => Some(*p),
                        _ => None,
                    })
                    .unwrap();
                let own = if (team == crate::TeamId::Opponents) != second_half {
                    1.0
                } else {
                    -1.0
                };
                let expected = if kind == SetPlay::GoalKick {
                    own * 3.5
                } else {
                    -own * 4.5
                };
                assert!(
                    (position[0] - expected).abs() < 1e-5,
                    "{team:?}, {kind:?}, second half {second_half}: {position:?}"
                );
            }
        }
    }
}

#[test]
fn manual_ball_removal_and_placement_do_not_create_goals_or_stuck_calls() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
    let mut ball = s.ball.take().unwrap();
    step(&mut e, &s, 40.0);
    assert_eq!(e.core.get_game(false).state, State::Playing);
    ball.entity += 1;
    ball.position = [5.0, 0.0, 0.11];
    s.ball = Some(ball);
    for _ in 0..3 {
        step(&mut e, &s, 1.0);
    }
    assert_eq!(e.core.get_game(false).teams[Side::Home].score, 0);
    move_ball(&mut s, [0.0, 0.0, 0.11]);
    step(&mut e, &s, 0.01);
    move_ball(&mut s, [5.0, 0.0, 0.11]);
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).teams[Side::Home].score, 1);
}

#[test]
fn upstream_motion_checks_use_pose_changes_in_set_and_stop() {
    let (mut e, mut s) = fixture();
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 45.0);
    step(&mut e, &s, 1.1); // Capture the settled Set poses.
    s.robots[0].position[0] += 0.15;
    let effects = step(&mut e, &s, 0.1);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(1)].penalty,
        Penalty::MotionInSet
    );
    assert!(!effects.iter().any(|e| matches!(e, Effect::Robot(..))));
    e.call(Call::Whistle).unwrap();
    e.call(Call::StopPlay).unwrap();
    step(&mut e, &s, 1.1);
    s.robots[1].yaw += 0.4;
    step(&mut e, &s, 0.1);
    assert_eq!(
        e.core.get_game(false).teams[Side::Home][PlayerNumber::new(2)].penalty,
        Penalty::MotionInStop
    );
}

#[cfg(feature = "distributed")]
#[test]
fn handover_ignores_only_the_placement_in_set_and_preserves_peer_motion() {
    let (mut e, mut s) = fixture();
    step(&mut e, &s, 0.01);
    step(&mut e, &s, 45.0);
    step(&mut e, &s, 1.1);
    let replaced = s.robots[0].id;
    let peer = s.robots[1].id;
    let old_time = e.core.get_time();
    let game = e.core.get_game(false).clone();
    e.returns.insert((24, 1), old_time);
    e.returns.insert((24, 2), old_time);
    s.robots[0].position = [-1.0, 0.5, 0.65];
    s.robots[0].yaw = std::f64::consts::FRAC_PI_2;
    e.placed(
        replaced,
        simulator_protocol::scene::Pose {
            position_m: s.robots[0].position.map(|v| v as f32),
            orientation_xyzw: [
                0.,
                0.,
                std::f32::consts::FRAC_1_SQRT_2,
                std::f32::consts::FRAC_1_SQRT_2,
            ],
        },
    );
    assert_eq!(&game, e.core.get_game(false));
    assert_eq!(e.core.get_time(), old_time);
    assert!(!e.returns.contains_key(&(24, 1)));
    assert_eq!(e.returns[&(24, 2)], old_time);
    s.robots[1].position[0] += 0.15;
    step(&mut e, &s, 0.1);
    assert_eq!(
        calls::player_penalty(e.core.get_game(false), replaced),
        Penalty::NoPenalty
    );
    assert_eq!(
        calls::player_penalty(e.core.get_game(false), peer),
        Penalty::MotionInSet
    );
    s.robots[0].position[0] += 0.15;
    step(&mut e, &s, 0.1);
    assert_eq!(
        calls::player_penalty(e.core.get_game(false), replaced),
        Penalty::MotionInSet
    );
}

#[test]
fn ball_exit_uses_contacts_from_the_current_physics_step() {
    let (mut e, mut s) = fixture();
    playing(&mut e, &s);
    touch(&mut e, &mut s, id(crate::TeamId::Hulks, 1));
    s.contacts.insert(id(crate::TeamId::Opponents, 2));
    move_ball(&mut s, [0.7, 3.11, 0.11]);
    step(&mut e, &s, 0.01);
    assert_eq!(e.core.get_game(false).set_play, SetPlay::ThrowIn);
    assert_eq!(e.core.get_game(false).kicking_side, Some(Side::Home));
}
