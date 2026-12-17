use super::*;
use crate::{backend::scoped_test_context, layout::TwixLayout};
use ros_z::context::ContextBuilder;
use ros2::std_msgs::header::Header;
use simulator_protocol::{
    Hello, Outcome, Reply, Request, Role, VERSION,
    framing::{MAX_COMMAND, MAX_HELLO, MAX_VIEW, receive, send},
    scene::{BallPose, LINKS, Pose, RobotPose, Scene, VISUAL_VERSION},
    scope,
};
use std::net::TcpListener;
use tokio::time::{sleep, timeout};
use types::field_dimensions::FieldDimensions;

const NAMESPACE: &str = "/hulks/3";
const TIMEOUT: Duration = Duration::from_secs(8);

fn player(instance: &str) -> Player {
    let id = robot_id(NAMESPACE).unwrap();
    Player {
        id,
        instance: Some(instance.into()),
        scope: Some(scope(id, instance)),
        status: None,
        build: None,
        host: "127.0.0.1".into(),
        last_tick: 10,
        state: "ready".into(),
        workspace: false,
        metrics: Default::default(),
    }
}

pub(crate) fn snapshot() -> Snapshot {
    let mut field = serde_json::to_value(FieldDimensions::SPL_2025).unwrap();
    field["goal_height"] = 1.5.into();
    let pose = Pose {
        position_m: [-2., 1., 0.6],
        ..Default::default()
    };
    let scene = Scene {
        visual_version: VISUAL_VERSION,
        sampled_tick: 10,
        field: serde_json::from_value(field).unwrap(),
        robots: vec![RobotPose {
            id: robot_id(NAMESPACE).unwrap(),
            pose,
            links: vec![pose; LINKS.len()],
            epoch: 0,
        }],
        balls: vec![BallPose {
            id: 7,
            pose: Pose {
                position_m: [0., 0., 0.1],
                ..Default::default()
            },
            epoch: 0,
            velocity_m_s: [0.; 3],
        }],
        goals: [-4.5, 4.5].map(|x| Pose {
            position_m: [x, 0., 0.],
            ..Default::default()
        }),
        referee: None,
    };
    scene.validate().unwrap();
    Snapshot {
        server_binary: "test".into(),
        settings: serde_json::Value::Null,
        session: "test".into(),
        router: String::new(),
        sequence: 3,
        tick: 10,
        sample_tick: 10,
        origin_ns: 0,
        revision: 1,
        phase: Phase::Running,
        remaining_steps: None,
        speed: 1.,
        actual_speed: 1.,
        limiting: None,
        players: vec![player("old")],
        scene: Some(scene),
        replacement: None,
        deployment: None,
        pinned_teams: Some(vec![]),
        error: None,
        metrics: Default::default(),
        operator: None,
    }
}

/// A viewer protocol peer. The router and both scoped worker contexts below
/// are real Zenoh sessions. Only the producer of the roster is simulated.
pub(crate) fn serve(state: Arc<Mutex<Snapshot>>) -> (String, mpsc::Receiver<Command>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap().to_string();
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream.set_read_timeout(Some(TIMEOUT)).unwrap();
        stream.set_write_timeout(Some(TIMEOUT)).unwrap();
        stream.set_nodelay(true).unwrap();
        let hello: Hello = receive(&mut stream, MAX_HELLO).unwrap();
        assert_eq!(hello.version, VERSION);
        let Role::Viewer { client } = hello.role else {
            panic!("expected viewer")
        };
        let mut outcome = None;
        loop {
            let snapshot = state.lock().unwrap().clone();
            if send(
                &mut stream,
                &Reply {
                    snapshot,
                    outcome: outcome.take(),
                },
                MAX_VIEW,
            )
            .is_err()
            {
                break;
            }
            match receive(&mut stream, MAX_COMMAND) {
                Ok(Request::Poll) => {}
                Ok(Request::Apply {
                    request, command, ..
                }) => {
                    let mut frame = state.lock().unwrap();
                    match command {
                        Command::Acquire => frame.operator = Some(client.clone()),
                        Command::Release => frame.operator = None,
                        _ => {}
                    }
                    outcome = Some(Outcome {
                        request,
                        tick: frame.tick,
                        revision: frame.revision,
                        error: None,
                    });
                    let _ = tx.send(command);
                }
                Err(_) => break,
            }
        }
    });
    (address, rx)
}

#[test]
fn roster_must_bind_the_selected_player_to_its_own_scope() {
    let mut frame = snapshot();
    let target = Target::resolve(&frame, NAMESPACE).unwrap();
    assert_eq!(target.namespace, NAMESPACE);
    assert!(Target::resolve(&frame, "/opponents/3").is_none());
    frame.session.push('2');
    assert_ne!(Target::resolve(&frame, NAMESPACE).unwrap(), target);
    frame.players[0].scope = player("staged").scope;
    assert!(Target::resolve(&frame, NAMESPACE).is_none());
    frame.players[0] = player("root/other");
    assert!(Target::resolve(&frame, NAMESPACE).is_none());
    frame.players[0].instance = None;
    assert!(Target::resolve(&frame, NAMESPACE).is_none());
}

#[test]
fn viewer_panels_share_a_lease_and_last_close_only_detaches() {
    let (address, commands) = serve(Arc::new(Mutex::new(snapshot())));
    let context = Context::default();
    let connection = Remote::connect(address, &context, false);
    let session = &connection.session;
    session.open_panel().unwrap();
    session.open_panel().unwrap();
    assert!(matches!(
        commands.recv_timeout(TIMEOUT),
        Ok(Command::Acquire)
    ));
    session.close_panel();
    assert!(commands.recv_timeout(Duration::from_millis(100)).is_err());
    session.close_panel();
    assert!(matches!(
        commands.recv_timeout(TIMEOUT),
        Ok(Command::Release)
    ));
    drop(connection);
    assert!(Session::get(&context).is_none());
    assert!(commands.recv_timeout(Duration::from_millis(100)).is_err());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn paused_replacement_rebinds_dynamic_and_typed_panels_without_changing_namespace() {
    let router = ContextBuilder::default()
        .with_zenoh_config(ros_z::config::loopback_router_config())
        .build()
        .await
        .unwrap();
    let mut frame = snapshot();
    frame.phase = Phase::Paused;
    frame.router = router.session().info().locators().await[0].to_string();
    let mut publishers = Vec::new();
    for instance in ["old", "fresh"] {
        let context = scoped_test_context(
            Some(&frame.router),
            player(instance).scope.as_deref().unwrap(),
        )
        .build()
        .await
        .unwrap();
        let node = context
            .create_node("worker")
            .with_namespace(NAMESPACE)
            .build()
            .await
            .unwrap();
        let publisher = node
            .publisher::<Header>("diagnostic")
            .build()
            .await
            .unwrap();
        // An incompatible optional behavior topic must not disable Text.
        let incompatible = node
            .publisher::<Header>("behavior/trace")
            .build()
            .await
            .unwrap();
        publishers.push((context, node, publisher, incompatible, instance));
    }
    let state = Arc::new(Mutex::new(frame));
    let (address, _commands) = serve(state.clone());
    let context = Context::default();
    let mut remote = Remote::connect(address.clone(), &context, true);
    let mut backend = Arc::new(
        open_target(Handle::current(), None, "/hulks/1".into())
            .await
            .unwrap(),
    );
    let mut layout = TwixLayout::load(None, &context, &backend, true);
    layout.show_match(&backend, &context);
    layout.show_match(&backend, &context);
    let saved = layout.snapshot().unwrap().to_string();
    assert_eq!(saved.matches("motion_simulator").count(), 1);
    assert!(!saved.contains(&address));
    let restored_context = Context::default();
    let _restored = TwixLayout::from_serialized(&saved, &backend, &restored_context).unwrap();
    assert!(Session::get(&restored_context).is_none());
    for name in ["old", "fresh", "old"] {
        let active = player(name);
        state.lock().unwrap().players[0] = active.clone();
        let next = timeout(TIMEOUT, async {
            loop {
                if let Some(next) = remote.poll(&backend, &context) {
                    break next;
                }
                sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("viewer failed to rebind");
        backend = Arc::new(next);
        layout.reconnect(&backend, &context);
        assert_eq!(backend.namespace(), NAMESPACE);
        assert_eq!(backend.transport_scope(), active.scope.as_deref());
        assert_eq!(remote.namespaces(), [NAMESPACE]);
        let typed = backend
            .observer()
            .observe_typed::<Header>("diagnostic")
            .unwrap()
            .spawn();
        let dynamic = backend
            .observer()
            .observe_dynamic("diagnostic")
            .unwrap()
            .spawn();
        assert!(typed.latest().is_none());
        assert!(dynamic.latest_json().is_none());
        timeout(TIMEOUT, async {
            loop {
                for (_, node, publisher, _, instance) in &publishers {
                    publisher
                        .publish(
                            node.clock().now(),
                            &Header {
                                frame_id: instance.to_string(),
                                ..Default::default()
                            },
                        )
                        .await
                        .unwrap();
                }
                sleep(Duration::from_millis(20)).await;
                if let Some(record) = typed.latest() {
                    assert_eq!(record.value.frame_id, name);
                    if let Some(value) = dynamic.latest_json() {
                        assert_eq!(value["frame_id"], name);
                        if let Some(message) = remote
                            .session
                            .inspection_error(&backend, PanelKind::BehaviorTreePanel)
                        {
                            assert!(message.contains("incompatible schema"), "{message}");
                            break;
                        }
                    }
                }
            }
        })
        .await
        .expect("no live robot sample or schema diagnostic");
        assert!(
            remote
                .session
                .inspection_error(&backend, PanelKind::TextPanel)
                .is_none()
        );
    }
    drop((layout, backend, publishers, remote));
    router.shutdown().unwrap();
}
