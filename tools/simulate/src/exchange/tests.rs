use super::*;
use bincode::Options;
use booster::{LedColor, LowCommand, LowState, MotorCommand, MotorState};
use linear_algebra::{Isometry3, vector};
use projection::camera_matrix::CameraMatrix;
use simulator_protocol::framing::MAX_TICK;
use types::support_foot::SupportFootState;

fn codec() -> impl Options {
    bincode::DefaultOptions::new()
        .with_fixint_encoding()
        .with_limit(MAX_TICK as u64)
        .reject_trailing_bytes()
}

fn step() -> Step {
    let ground_to_robot = Isometry3::from_translation(vector![0.0, 0.0, -0.5]);
    let camera_matrix = CameraMatrix::from_normalized_focal_and_center(
        nalgebra::vector![0.5, 0.5],
        nalgebra::point![0.5, 0.5],
        vector![640., 544.],
        ground_to_robot,
        Isometry3::identity(),
        Isometry3::identity(),
    );
    let pose = nalgebra::Isometry3::translation(1.0, -2.0, 0.5);
    let sample = Observation {
        robot_to_world: pose,
        #[cfg(feature = "physics")]
        camera_housing: 0x7fff_ffff,
        camera: Some(crate::robot_io::CameraSample {
            camera_to_world: pose,
            camera_matrix,
        }),
        ground_to_world: nalgebra::Isometry3::translation(1.0, -2.0, 0.0),
        kinematics: Some(Default::default()),
        support: Some(SupportFootState::Both),
        low_state: LowState {
            motor_state_serial: (0..22)
                .map(|i| MotorState {
                    position: i as f32 * 0.01,
                    velocity: -0.5,
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        },
        ground_to_robot,
    };
    Step {
        tick: 11,
        capture_ns: STEP_NS * 10,
        next_ns: STEP_NS * 11,
        epoch: 5,
        sample,
        camera: Some(Camera {
            sequence: 4,
            balls: vec![Ball {
                id: 82,
                position: [1., 2., 0.11],
                velocity: [-0.5, 0., 0.],
            }],
            robots: vec![[1., 2., 0.]],
            detections: Some(vec![Object {
                label: RobocupObjectLabel::Ball,
                bounding_box: types::bounding_box::BoundingBox {
                    area: geometry::rectangle::Rectangle {
                        min: linear_algebra::point![20., 12.],
                        max: linear_algebra::point![40., 32.],
                    },
                    confidence: 0.7,
                },
            }]),
        }),
        events: vec![
            Input::Press(2),
            Input::Release(2),
            Input::Whistle,
            Input::Cancel,
        ],
    }
}

fn result() -> StepResult {
    StepResult {
        tick: 11,
        clock_ns: 11 * STEP_NS,
        control: Control {
            mode: RobotMode::Custom,
            generation: 3,
            command_sequence: 123,
            received_ns: 11 * STEP_NS,
            command: Some(LowCommand {
                motor_commands: vec![
                    MotorCommand {
                        kp: 40.0,
                        ..Default::default()
                    };
                    22
                ],
                ..Default::default()
            }),
            led: Some(LedColor {
                r: 12,
                g: 34,
                b: 56,
            }),
        },
        penalized: false,
        away: true,
        needs_detections: true,
        sensors: SensorDemand::ALL,
        publication_ns: 2345,
        estimate_wait_ns: 1678,
        wait_ns: 3456,
    }
}

#[test]
fn k1_step_fixture_uses_xyz_xyzw_and_the_same_wire_layout_on_both_hosts() {
    let sample = step();
    let bytes = codec().serialize(&sample).unwrap();
    let decoded: Step = codec().deserialize(&bytes).unwrap();
    assert_eq!(
        decoded.validate(10, 10 * STEP_NS, 3, 5, SensorDemand::ALL),
        Ok(true)
    );
    assert_eq!(codec().serialize(&decoded).unwrap(), bytes);
    assert_eq!(
        decoded.sample.low_state.motor_state_serial[21].position,
        21. * 0.01
    );
    assert_eq!(decoded.sample.camera, sample.sample.camera);
    assert_eq!(decoded.events, sample.events);
    assert_eq!(decoded.camera.unwrap().balls[0].id, 82);
    assert_eq!(&bytes[..8], &11u64.to_le_bytes());
    assert_eq!(&bytes[8..16], &(10 * STEP_NS).to_le_bytes());
    let rotation = nalgebra::UnitQuaternion::new_unchecked(nalgebra::Quaternion::<f32>::new(
        0.5, -0.5, 0.5, -0.5,
    ));
    assert_eq!(
        codec().serialize(&rotation).unwrap(),
        [-0.5f32, 0.5, -0.5, 0.5].map(f32::to_le_bytes).concat()
    );
    assert_eq!(
        JOINTS.concat(),
        concat!(
            "AAHead_yawHead_pitch",
            "ALeft_Shoulder_PitchLeft_Shoulder_RollLeft_Elbow_PitchLeft_Elbow_Yaw",
            "ARight_Shoulder_PitchRight_Shoulder_RollRight_Elbow_PitchRight_Elbow_Yaw",
            "Left_Hip_PitchLeft_Hip_RollLeft_Hip_YawLeft_Knee_PitchLeft_Ankle_PitchLeft_Ankle_Roll",
            "Right_Hip_PitchRight_Hip_RollRight_Hip_YawRight_Knee_PitchRight_Ankle_PitchRight_Ankle_Roll",
        )
    );
    #[cfg(feature = "physics")]
    assert_eq!(
        decoded.sample.camera_housing, 0,
        "private MuJoCo index crossed the wire"
    );
    let reply = result();
    let response = codec().serialize(&reply).unwrap();
    let decoded: StepResult = codec().deserialize(&response).unwrap();
    decoded
        .validate(reply.tick, reply.clock_ns, None, false)
        .unwrap();
    assert_eq!(codec().serialize(&decoded).unwrap(), response);
    assert_eq!(decoded.control.led, reply.control.led);
    assert_eq!(decoded.control.command_sequence(), 123);
    let mut broken = bytes.clone();
    broken.push(0);
    assert!(codec().deserialize::<Step>(&broken).is_err());
    assert!(
        codec()
            .deserialize::<Step>(&bytes[..bytes.len() - 1])
            .is_err()
    );
    assert!(
        codec()
            .deserialize::<StepResult>(&response[..response.len() - 1])
            .is_err()
    );
    assert_eq!((bytes.len(), response.len()), (2026, 706));
}

#[test]
fn clock_and_stationary_camera_are_independently_sequenced() {
    let mut s = step();
    let validate = |s: &Step| s.validate(10, 10 * STEP_NS, 3, 5, SensorDemand::ALL);
    assert_eq!(validate(&s), Ok(true));
    assert!(
        s.validate(11, 11 * STEP_NS, 4, 5, SensorDemand::ALL)
            .is_err()
    );
    assert!(
        s.validate(10, 10 * STEP_NS, 4, 5, SensorDemand::ALL)
            .is_err()
    );
    assert!(
        s.validate(10, 10 * STEP_NS, 3, 6, SensorDemand::ALL)
            .is_err()
    );
    s.next_ns = s.capture_ns + 1;
    assert!(validate(&s).is_err());
    s.next_ns = s.capture_ns;
    assert!(validate(&s).is_err());
    s.tick = 10;
    assert_eq!(validate(&s), Ok(false));
    s.camera = None;
    assert!(validate(&s).is_err());
    s.next_ns += STEP_NS;
    s.tick += 1;
    assert_eq!(validate(&s), Ok(true));
    s.tick += 1;
    assert!(validate(&s).is_err());
}

#[test]
fn compact_steps_obey_the_previous_request_and_always_include_frame_geometry() {
    let mut tick = step();
    tick.camera = None;
    let full = codec().serialize(&tick).unwrap();
    let validate = |s: &Step, demand| s.validate(10, 10 * STEP_NS, 3, 5, demand);
    tick.sample.kinematics = None;
    assert!(validate(&tick, SensorDemand::ALL).is_err());
    let camera_only = SensorDemand {
        camera: true,
        kinematics: false,
    };
    assert_eq!(validate(&tick, camera_only), Ok(true));
    tick.sample.camera = None;
    let compact = codec().serialize(&tick).unwrap();
    assert!(compact.len() + 900 < full.len());
    let mut decoded: Step = codec().deserialize(&compact).unwrap();
    assert_eq!(validate(&decoded, SensorDemand::default()), Ok(true));
    assert!(validate(&decoded, camera_only).is_err());
    decoded.camera = step().camera;
    assert!(validate(&decoded, SensorDemand::default()).is_err());
    decoded.sample.camera = step().sample.camera;
    assert_eq!(validate(&decoded, SensorDemand::default()), Ok(true));
}

#[test]
fn malformed_observations_are_rejected_before_publication() {
    let reject = |edit: fn(&mut Step)| {
        let mut sample = step();
        edit(&mut sample);
        assert!(
            sample
                .validate(10, 10 * STEP_NS, 3, 5, SensorDemand::ALL)
                .is_err()
        );
    };
    reject(|s| {
        s.sample.low_state.motor_state_serial.pop();
    });
    reject(|s| {
        s.sample
            .low_state
            .motor_state_parallel
            .push(MotorState::default())
    });
    reject(|s| s.sample.low_state.motor_state_serial[3].position = f32::NAN);
    reject(|s| s.sample.low_state.motor_state_serial[0].command_type = CommandType::Parallel);
    reject(|s| s.sample.low_state.imu_state.linear_acceleration.inner.z = f32::INFINITY);
    reject(|s| {
        s.sample.ground_to_world.rotation =
            nalgebra::UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(0., 0., 0., 0.))
    });
    reject(|s| {
        s.sample
            .kinematics
            .as_mut()
            .unwrap()
            .left_leg
            .foot_to_robot
            .inner
            .translation
            .x = f32::NAN
    });
    reject(|s| {
        s.sample
            .camera
            .as_mut()
            .unwrap()
            .camera_matrix
            .intrinsics
            .focals
            .x = -1.
    });
    reject(|s| s.camera.as_mut().unwrap().balls[0].velocity[1] = f64::INFINITY);
    reject(|s| s.camera.as_mut().unwrap().robots.resize(10, [0.; 3]));
    reject(|s| {
        s.camera.as_mut().unwrap().detections.as_mut().unwrap()[0]
            .bounding_box
            .confidence = f32::NAN
    });
    reject(|s| s.events.push(Input::Press(3)));
    reject(|s| s.events.resize(33, Input::Whistle));
}

#[test]
fn sdk_modes_reject_replayed_motor_packets_and_allow_first_custom_transition() {
    let mut reply = result();
    let old = reply.control.clone();
    let validate = |r: &StepResult| r.validate(11, 11 * STEP_NS, Some(&old), true);
    assert!(validate(&reply).is_err());
    reply.control.led = None;
    assert!(
        validate(&reply).is_err(),
        "LED-only updates never replenish the servo target"
    );
    reply.validate(11, 11 * STEP_NS, Some(&old), false).unwrap();
    let mut rewritten = reply.clone();
    rewritten.control.command.as_mut().unwrap().motor_commands[3].position = 0.1;
    assert!(
        rewritten
            .validate(11, 11 * STEP_NS, Some(&old), false)
            .is_err()
    );
    let mut stale = reply.clone();
    stale.control.received_ns -= STEP_NS;
    assert!(stale.validate(11, 11 * STEP_NS, None, false).is_err());
    reply.control.command_sequence += 1;
    validate(&reply).unwrap();
    assert!(
        reply
            .validate(10, reply.clock_ns, Some(&old), true)
            .is_err()
    );
    assert!(reply.validate(11, 10 * STEP_NS, Some(&old), true).is_err());
    reply.control.command = None;
    assert!(validate(&reply).is_err());
    reply.control.mode = RobotMode::Damping;
    assert!(
        validate(&reply).is_err(),
        "mode change requires a new generation"
    );
    reply.control.generation += 1;
    validate(&reply).unwrap();
    let damping = reply.control.clone();
    reply.control.mode = RobotMode::Prepare;
    reply.control.generation += 1;
    reply
        .validate(11, reply.clock_ns, Some(&damping), true)
        .unwrap();
    let prepare = reply.control.clone();
    reply.control.mode = RobotMode::Custom;
    reply.control.generation += 1;
    reply
        .validate(11, reply.clock_ns, Some(&prepare), true)
        .unwrap();
    reply.control.command = old.command.clone();
    assert!(
        reply
            .validate(11, reply.clock_ns, Some(&prepare), true)
            .is_err()
    );
    reply.control.command_sequence += 1;
    reply
        .validate(11, reply.clock_ns, Some(&prepare), true)
        .unwrap();
}

#[test]
fn invalid_sdk_targets_cannot_be_applied() {
    let mut reply = result();
    let old = reply.control.clone();
    reply.control.command_sequence += 1;
    let reject = |edit: fn(&mut Control)| {
        let mut candidate = reply.clone();
        edit(&mut candidate.control);
        assert!(
            candidate
                .validate(11, 11 * STEP_NS, Some(&old), true)
                .is_err()
        );
    };
    reject(|c| c.generation -= 1);
    reject(|c| c.command_sequence -= 2);
    reject(|c| c.received_ns += 1);
    reject(|c| c.received_ns -= STEP_NS + 1);
    reject(|c| c.mode = RobotMode::Soccer);
    reject(|c| c.mode = RobotMode::Prepare);
    reject(|c| {
        c.command.as_mut().unwrap().motor_commands.pop();
    });
    reject(|c| c.command.as_mut().unwrap().motor_commands[3].position = f32::INFINITY);
    reject(|c| c.command.as_mut().unwrap().motor_commands[7].kp = -1.0);
    reject(|c| c.command.as_mut().unwrap().command_type = CommandType::Parallel);
}

#[cfg(feature = "physics")]
#[test]
fn measured_geometry_and_serial_state_survive_the_robot_boundary() {
    use crate::robot_io::{RobotBinding, tests::model};
    let mut data = model();
    let binding = RobotBinding::new(&data, "").unwrap();
    binding.reset_joints(&mut data);
    let mut payload = step();
    payload.sample = binding.observe(&data);
    payload
        .validate(10, 10 * STEP_NS, 3, 5, SensorDemand::ALL)
        .unwrap();
    let encoded = codec().serialize(&payload).unwrap();
    let decoded: Step = codec().deserialize(&encoded).unwrap();
    decoded
        .validate(10, 10 * STEP_NS, 3, 5, SensorDemand::ALL)
        .unwrap();
    assert_eq!(
        payload.sample.ground_to_robot,
        decoded.sample.ground_to_robot
    );
    assert_eq!(payload.sample.camera, decoded.sample.camera);
    assert_eq!(
        payload.sample.low_state.motor_state_serial,
        decoded.sample.low_state.motor_state_serial
    );
}

/// A worker-only test of real nodes, ONNX, ROS-Z and recording against a
/// repeated held sample. Dynamic standing and walking require the match tests.
#[cfg(feature = "robot")]
#[test]
#[ignore = "requires ONNX Runtime and K1 motion assets"]
fn worker_held_pose_boots_and_steps_with_a_frozen_join_clock() {
    use crate::{
        Configuration, FieldConfiguration, Profile,
        network::Ports,
        robotics::RobotSettings,
        worker::{STARTUP_WARMUP, Worker},
    };
    use ros_z::time::Clock;
    use std::{net::UdpSocket, sync::atomic::AtomicBool};
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let router = runtime
        .block_on(crate::robotics::test_router().build())
        .unwrap();
    let endpoint =
        runtime.block_on(async { router.session().info().locators().await[0].to_string() });
    let directory = tempfile::tempdir().unwrap();
    let cancelled = AtomicBool::new(false);
    let mut observation = step().sample;
    for (motor, position) in observation
        .low_state
        .motor_state_serial
        .iter_mut()
        .zip(crate::simulated_sdk::PREPARE_POSE)
    {
        motor.position = position;
    }
    observation.stationary();
    let location = "hsl_middle";
    let parameter_root = crate::assets::data_root().join("parameters");
    let id = crate::robot_id("/hulks/3").unwrap();
    let origin = Clock::wallclock().now();
    let configuration = Configuration {
        referee: crate::RefereeMode::Automatic,
        competition: crate::Competition::default(),
        field_configuration: Some(FieldConfiguration::load(&parameter_root, location).unwrap()),
        parameter_root,
        model_directory: crate::assets::data_root().join("neural_networks"),
        router: Some(endpoint),
        namespace: crate::robot_namespace(id),
        location: Some(location.into()),
        robot_count: 3,
        opponent_count: 0,
        profile: Profile::MotionBehavior,
        mcap_enabled: Some(true),
    };
    let launch = |name: &str, target: ros_z::time::Time, mcap: bool, stop: &AtomicBool| {
        let state = UdpSocket::bind("127.0.0.1:0").unwrap();
        let returns = UdpSocket::bind("127.0.0.1:0").unwrap();
        let team = runtime
            .block_on(async { crate::network::bind_team_channel() })
            .unwrap();
        let settings = RobotSettings {
            step_timeout: Some(crate::distributed::STEP_TIMEOUT),
            shared_ball: None,
            lease: None,
            recording_directory: directory.path().join(name),
            default_away: false,
            player: hsl_network_messages::PlayerNumber::Three,
            scope: simulator_protocol::scope(id, &uuid::Uuid::new_v4().to_string()),
            clock: Clock::logical(target - STARTUP_WARMUP),
            ports: Ports {
                state: state.local_addr().unwrap().port(),
                returns: returns.local_addr().unwrap().port(),
                team: team.local_addr().unwrap().port(),
            },
        };
        drop(state);
        let mut configuration = configuration.clone();
        configuration.mcap_enabled = Some(mcap);
        Worker::start(
            runtime.handle(),
            configuration,
            settings,
            target.as_nanos(),
            &observation,
            stop,
        )
        .map(|worker| (worker, returns, team))
    };
    let (mut worker, _returns, _team) = launch("worker", origin, true, &cancelled).unwrap();
    let mut result = worker.initial(10).unwrap();
    assert_eq!(worker.status().unwrap().primary, "Initial");
    assert_eq!(result.clock_ns, origin.as_nanos());
    assert!(worker.initial(10).is_err());
    let mut packet = step();
    packet.sample = observation.clone();
    packet.events.clear();
    packet.tick = 10;
    packet.capture_ns = result.clock_ns;
    packet.next_ns = result.clock_ns;
    let stationary = worker.step(packet.clone(), &cancelled).unwrap();
    stationary
        .validate(10, result.clock_ns, Some(&result.control), false)
        .unwrap();
    assert!(
        worker.step(packet.clone(), &cancelled).is_err(),
        "duplicate static revision"
    );
    result = stationary;
    for tick in 11..=110 {
        packet.tick = tick;
        packet.capture_ns = result.clock_ns;
        packet.next_ns = result.clock_ns + STEP_NS;
        packet.camera = (tick % 17 == 0).then(|| Camera {
            sequence: 4 + tick / 17,
            balls: Vec::new(),
            robots: Vec::new(),
            detections: Some(Vec::new()),
        });
        let reply = worker.step(packet.clone(), &cancelled).unwrap();
        reply
            .validate(tick, result.clock_ns + STEP_NS, Some(&result.control), true)
            .unwrap();
        assert_eq!(reply.control.mode, RobotMode::Custom);
        assert!(reply.control.command_sequence() > result.control.command_sequence());
        result = reply;
    }
    assert!(
        worker.step(packet, &cancelled).is_err(),
        "duplicate clock grant"
    );
    worker.input(Input::Press(2)).unwrap();
    worker.input(Input::Cancel).unwrap();
    let status = worker.status().unwrap();
    status.validate().unwrap();
    assert_eq!(status.clock_ns, origin.as_nanos() + 100 * STEP_NS);
    assert_eq!(status.samples, 101);
    assert_eq!(status.camera_frames, 7);
    assert_eq!(status.skipped_frames, 0);
    assert_eq!(status.primary, "Initial");
    // Cancel a live startup after resources have been allocated. Its private
    // recorder must finalize even though no Finish request was delivered.
    let target = ros_z::time::Time::from_nanos(status.clock_ns);
    let cancel = AtomicBool::new(false);
    let logs = directory.path().join("cancelled/logs.jsonl");
    std::thread::scope(|scope| {
        scope.spawn(|| {
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
            while !logs.exists() && std::time::Instant::now() < deadline {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            cancel.store(true, std::sync::atomic::Ordering::Release);
        });
        let error = launch("cancelled", target, false, &cancel).err().unwrap();
        assert!(error.to_string().contains("cancelled"), "{error:#}");
    });
    assert!(logs.with_file_name("finished.json").is_file());

    // A replacement may warm up in its own scope before the old player
    // exits. Both have the same ROS names and the same frozen logical time.
    let (mut next, _next_returns, _next_team) = launch("next", target, false, &cancelled).unwrap();
    let joined = next.initial(110).unwrap();
    assert_eq!(joined.clock_ns, status.clock_ns);
    let next_status = next.status().unwrap();
    next_status.validate().unwrap();
    assert_eq!(next_status.primary, "Initial");
    assert_eq!(next_status.samples, 0);
    assert!(!next_status.recording.mcap_enabled);
    assert_eq!(worker.status().unwrap().clock_ns, status.clock_ns);
    assert_eq!(worker.status().unwrap().samples, status.samples);

    let recording = worker.finish();
    recording.validate().unwrap();
    assert!(recording.complete, "{recording:?}");
    assert_eq!(recording.warmup_segments, 1);
    assert_eq!(
        recording.segments,
        ["recording.mcap", "recording-000001.mcap"]
    );
    for name in &recording.segments {
        let bytes = std::fs::read(directory.path().join("worker").join(name)).unwrap();
        assert!(mcap::Summary::read(&bytes).unwrap().is_some());
    }
    let mut frozen = step();
    frozen.sample = observation;
    frozen.events.clear();
    frozen.capture_ns = status.clock_ns;
    frozen.next_ns = status.clock_ns;
    frozen.tick = 110;
    frozen.camera.as_mut().unwrap().sequence = 123456;
    let reply = next.step(frozen, &cancelled).unwrap();
    reply
        .validate(110, status.clock_ns, Some(&joined.control), false)
        .unwrap();
    assert_eq!(next.status().unwrap().skipped_frames, 0);
    // Drop just the private ROS-Z router while the execution instance is
    // still alive. The same check runs on idle heartbeats and active steps.
    router.shutdown().unwrap();
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
    loop {
        if let Err(error) = next.status() {
            assert!(
                error.to_string().contains("router disconnected"),
                "{error:#}"
            );
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "Router loss went undetected"
        );
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let summary = next.finish();
    summary.validate().unwrap();
    assert!(summary.complete, "{summary:?}");
    assert!(summary.segments.is_empty());
    assert_eq!(summary.join_ns, recording.end_ns);
    assert_eq!(summary.end_ns, recording.end_ns);
    let path = directory.path().join("next");
    assert!(path.join("logs.jsonl").is_file());
    assert!(path.join("parameters").is_dir());
    assert!(path.join("finished.json").is_file());
    assert!(!path.join("recording.mcap").exists());
}
