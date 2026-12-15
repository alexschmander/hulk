use super::*;
use hsl_network_messages::{HulkMessage, PlayerNumber, StateMessage};
use std::{net::UdpSocket as StdSocket, time::Duration};
use tokio::net::UdpSocket;
use types::{filtered_game_state::FilteredGameState, players::Players, world_state::PlayerState};

fn drive_clock(context: &Context) -> tokio::task::JoinHandle<()> {
    let clock = context.clock().clone();
    tokio::spawn(async move {
        loop {
            tokio::time::sleep(Duration::from_millis(10)).await;
            clock.advance(Duration::from_millis(10)).unwrap();
        }
    })
}

fn reserve_port() -> StdSocket {
    StdSocket::bind("127.0.0.1:0").unwrap()
}

// Protocol v20 from crates/hsl_network_messages/headers/RoboCupGameControlData.hpp.
fn game_packet(state: u8, penalized: bool) -> Vec<u8> {
    let mut bytes = vec![0; 158];
    bytes[..4].copy_from_slice(b"RGme");
    bytes[4] = 20;
    bytes[6] = 5;
    bytes[10] = state;
    bytes[12] = 1;
    bytes[13] = 24;
    bytes[14..16].copy_from_slice(&600i16.to_le_bytes());
    for (offset, team) in [(18, 24), (88, 25)] {
        bytes[offset] = team;
        bytes[offset + 3] = 1;
        bytes[offset + 8..offset + 10].copy_from_slice(&1000u16.to_le_bytes());
    }
    if penalized {
        bytes[18 + 10 + 2 * 3] = 6;
    } // HULKs player three, PickUp.
    bytes
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn next_half_packets_reach_the_real_primary_state_filter() {
    use types::{
        buttons::{ButtonPressType, Buttons},
        primary_state::PrimaryState,
    };

    fn game_state(game_state: FilteredGameState) -> FilteredGameControllerState {
        FilteredGameControllerState {
            game_state,
            opponent_game_state: game_state,
            half: hsl_network_messages::Half::First,
            remaining_time_in_half: Duration::ZERO,
            game_phase: hsl_network_messages::GamePhase::Normal,
            kicking_team: None,
            penalties: Players::default(),
            remaining_number_of_messages: 0,
            sub_state: None,
            global_field_side: types::field_dimensions::GlobalFieldSide::Home,
            new_own_penalties_last_cycle: Default::default(),
            new_opponent_penalties_last_cycle: Default::default(),
        }
    }

    let context = Arc::new(
        ContextBuilder::isolated_for_test()
            .with_namespace("/next_half_test")
            .with_parameter_layers([
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters/base")
            ])
            .build()
            .await
            .unwrap(),
    );
    let node = context.create_node("observer").build().await.unwrap();
    let primary = node
        .subscriber::<PrimaryState>("primary_state")
        .build()
        .await
        .unwrap();
    let game = node
        .publisher::<FilteredGameControllerState>("filtered_game_controller_state")
        .build()
        .await
        .unwrap();
    let buttons = node
        .publisher::<Buttons<Option<ButtonPressType>>>("buttons")
        .build()
        .await
        .unwrap();
    let safe = node
        .publisher::<bool>("is_safe_pose")
        .build()
        .await
        .unwrap();
    let player = node
        .publisher::<PlayerNumber>("player_number")
        .qos(QosProfile {
            durability: ros_z::qos::QosDurability::TransientLocal,
            ..Default::default()
        })
        .build()
        .await
        .unwrap();
    let mut tasks = JoinSet::new();
    let (_control, sdk) = crate::simulated_sdk::start(&tokio::runtime::Handle::current(), &context)
        .await
        .unwrap();
    let _sdk = tokio_util::task::AbortOnDropHandle::new(sdk);
    tasks.spawn(primary_state_filter::run_boxed(
        context.clone(),
        context.session().clone(),
    ));
    tokio::time::timeout(Duration::from_secs(5), async {
        assert_eq!(primary.recv().await.unwrap(), PrimaryState::Damping);
        assert!(safe.wait_for_subscribers(1, Duration::from_secs(1)).await);
        assert!(player.wait_for_subscribers(1, Duration::from_secs(1)).await);
        assert!(game.wait_for_subscribers(1, Duration::from_secs(1)).await);
        assert!(
            buttons
                .wait_for_subscribers(1, Duration::from_secs(1))
                .await
        );
        safe.publish(context.clock().now(), &true).await.unwrap();
        player
            .publish(context.clock().now(), &PlayerNumber::One)
            .await
            .unwrap();
        // A response acknowledges that the real node has received player_number.
        loop {
            game.publish(
                context.clock().now(),
                &game_state(FilteredGameState::Initial),
            )
            .await
            .unwrap();
            if let Ok(state) = tokio::time::timeout(Duration::from_millis(20), primary.recv()).await
            {
                assert_eq!(state.unwrap(), PrimaryState::Damping);
                break;
            }
        }
        for expected in [PrimaryState::Damping, PrimaryState::Prepare] {
            if expected == PrimaryState::Prepare {
                buttons
                    .publish(
                        context.clock().now(),
                        &Buttons {
                            f1: None,
                            stand: Some(ButtonPressType::Short),
                            walking: None,
                        },
                    )
                    .await
                    .unwrap();
                assert_eq!(primary.recv().await.unwrap(), expected);
            }
            for state in [FilteredGameState::Initial, FilteredGameState::Ready] {
                game.publish(context.clock().now(), &game_state(state))
                    .await
                    .unwrap();
                assert_eq!(primary.recv().await.unwrap(), expected);
            }
        }
        buttons
            .publish(
                context.clock().now(),
                &Buttons {
                    f1: None,
                    stand: Some(ButtonPressType::Long),
                    walking: None,
                },
            )
            .await
            .unwrap();
        assert_eq!(primary.recv().await.unwrap(), PrimaryState::Initial);
        for penalized in [false, true] {
            for (state, expected) in [
                (FilteredGameState::Initial, PrimaryState::Initial),
                (FilteredGameState::Ready, PrimaryState::Ready),
            ] {
                game.publish(
                    context.clock().now(),
                    &game_state(FilteredGameState::Finished),
                )
                .await
                .unwrap();
                assert_eq!(primary.recv().await.unwrap(), PrimaryState::Finished);
                let mut next_half = game_state(state);
                next_half.half = hsl_network_messages::Half::Second;
                next_half.penalties[PlayerNumber::One] = penalized.then(Default::default);
                game.publish(context.clock().now(), &next_half)
                    .await
                    .unwrap();
                assert_eq!(
                    primary.recv().await.unwrap(),
                    if penalized {
                        PrimaryState::Penalized
                    } else {
                        expected
                    }
                );
            }
        }
    })
    .await
    .expect("next-half packets did not reach the real primary state filter");
    tasks.abort_all();
    while tasks.join_next().await.is_some() {}
    context.shutdown().unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn real_udp_game_controller_returns_penalties_and_team_messages() {
    let gc_port = reserve_port();
    let hsl_port = reserve_port();
    let gc_address = gc_port.local_addr().unwrap();
    let hsl_address = hsl_port.local_addr().unwrap();
    let returns = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let parameters = tempfile::tempdir().unwrap();
    std::fs::write(parameters.path().join("message_receiver.json5"), serde_json::json!({"ports": {
        "game_controller_state": gc_address.port(), "game_controller_return": returns.local_addr().unwrap().port(),
        "hsl": hsl_address.port(), "hsl_broadcast_address": {"octets": [127,0,0,1]}
    }}).to_string()).unwrap();
    // A private peer prevents this test from discovering another running robot.
    let context = Arc::new(
        ContextBuilder::isolated_for_test()
            .with_clock(ros_z::time::Clock::logical(
                ros_z::time::Clock::wallclock().now(),
            ))
            .with_namespace("/network_test")
            .with_parameter_layers([
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters/base"),
                parameters.path().to_owned(),
            ])
            .build()
            .await
            .unwrap(),
    );
    let clock_driver = drive_clock(&context);
    let node = context.create_node("observer").build().await.unwrap();
    let raw_game = node
        .subscriber::<Option<types::game_controller_state::GameControllerState>>(
            "game_controller_state",
        )
        .cache(1)
        .build()
        .await
        .unwrap();
    let game = node
        .subscriber::<FilteredGameControllerState>("filtered_game_controller_state")
        .build()
        .await
        .unwrap();
    let players = node
        .subscriber::<Players<Option<TimeWrapper<PlayerState>>>>("player_states")
        .build()
        .await
        .unwrap();
    let mut tasks = JoinSet::new();
    tasks.spawn(global_parameter_provider::run_boxed(context.clone()));
    drop(gc_port);
    drop(hsl_port);
    let (_control, sdk) = crate::simulated_sdk::start(&tokio::runtime::Handle::current(), &context)
        .await
        .unwrap();
    let _sdk = tokio_util::task::AbortOnDropHandle::new(sdk);
    spawn_network(&context, &mut tasks);
    let sender = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    tokio::time::timeout(Duration::from_secs(8), async {
        // Repetition models the real GC and allows subscriptions to finish discovery.
        loop {
            sender
                .send_to(&game_packet(1, false), gc_address)
                .await
                .unwrap();
            if let Ok(Ok(state)) =
                tokio::time::timeout(Duration::from_millis(50), game.recv()).await
            {
                assert_eq!(state.game_state, FilteredGameState::Ready);
                break;
            }
            assert!(tasks.try_join_next().is_none(), "a network node exited");
        }
        // The game-state filter can become ready before the behavior node
        // subscribes to the controller address. Exercise that startup order.
        tasks.spawn(behavior_node::run_boxed(context.clone()));
        let mut buffer = [0; 1024];
        let length = loop {
            // Like the real controller, keep announcing our address until
            // the new subscriber receives a contact and answers via UDP.
            sender
                .send_to(&game_packet(1, false), gc_address)
                .await
                .unwrap();
            if let Ok(reply) =
                tokio::time::timeout(Duration::from_millis(50), returns.recv(&mut buffer)).await
            {
                break reply.unwrap();
            }
            assert!(tasks.try_join_next().is_none(), "a network node exited");
        };
        assert_eq!(&buffer[..4], b"RGrt");
        assert_eq!(length, 32);
        assert_eq!(buffer[5], 3);
        assert_eq!(buffer[6], 24);
        loop {
            sender
                .send_to(&game_packet(1, true), gc_address)
                .await
                .unwrap();
            let state = game.recv().await.unwrap();
            if state.penalties[PlayerNumber::Three].is_some() {
                break;
            }
        }
        let teammate = bincode::serialize(&HulkMessage::State(StateMessage {
            player_number: PlayerNumber::Two,
            pose: linear_algebra::Pose2::zero(),
            ball_position: None,
            head_yaw: 0.0,
        }))
        .unwrap();
        loop {
            sender.send_to(&teammate, hsl_address).await.unwrap();
            if let Ok(Ok(state)) =
                tokio::time::timeout(Duration::from_millis(50), players.recv()).await
                && state[PlayerNumber::Two].is_some()
            {
                break;
            }
        }
    })
    .await
    .expect("real network pipeline should receive UDP and send a GC return packet");
    clock_driver.abort();
    let _ = clock_driver.await;
    let frozen = context.clock().now();
    // Real UDP reception continues while the robotics clock is stopped.
    // Match time belongs to the external controller, not the local clock.
    for remaining in [599i16, 598] {
        let mut packet = game_packet(3, false);
        packet[14..16].copy_from_slice(&remaining.to_le_bytes());
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                sender.send_to(&packet, gc_address).await.unwrap();
                tokio::time::sleep(Duration::from_millis(20)).await;
                if raw_game.get_latest().is_some_and(|value| {
                    value.as_ref().as_ref().is_some_and(|game| {
                        game.remaining_time_in_half == Duration::from_secs(remaining as u64)
                    })
                }) {
                    break;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(context.clock().now(), frozen);
        assert_eq!(raw_game.latest_stamp(), Some(frozen));
    }
    tasks.abort_all();
    while tasks.join_next().await.is_some() {}
    context.shutdown().unwrap();
    // The message handler must release both UDP ports when the simulator closes.
    StdSocket::bind(gc_address).unwrap();
    StdSocket::bind(hsl_address).unwrap();
}

// Run through tests/hsl/roundtrip.sh: requires the real upstream runtime in another
// network namespace shared by both applications.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[ignore = "requires upstream HSL GameController; run tools/simulate/tests/hsl/roundtrip.sh"]
async fn upstream_hsl_game_controller_roundtrip() {
    let exchange = PathBuf::from(std::env::var("HSL_EXCHANGE").expect("roundtrip runner"));
    let parameters = tempfile::tempdir().unwrap();
    std::fs::write(
        parameters.path().join("message_receiver.json5"),
        r#"{ports: {hsl_broadcast_address: {octets: [10,0,255,255]}}}"#,
    )
    .unwrap();
    let context = Arc::new(
        ContextBuilder::isolated_for_test()
            .with_clock(ros_z::time::Clock::logical(
                ros_z::time::Clock::wallclock().now(),
            ))
            .with_namespace("/hsl_roundtrip")
            .with_parameter_layers([
                PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters/base"),
                parameters.path().to_owned(),
            ])
            .build()
            .await
            .unwrap(),
    );
    let clock_driver = drive_clock(&context);
    let node = context.create_node("observer").build().await.unwrap();
    let game = node
        .subscriber::<FilteredGameControllerState>("filtered_game_controller_state")
        .build()
        .await
        .unwrap();
    // This small network fixture has no pose or primary-state producer. Send
    // a marker through the real message handler so the upstream runtime can
    // independently verify the team channel and account for the original.
    let team_output = node
        .publisher::<types::messages::OutgoingMessage>("outputs/message")
        .build()
        .await
        .unwrap();
    let mut tasks = JoinSet::new();
    tasks.spawn(global_parameter_provider::run_boxed(context.clone()));
    tasks.spawn(behavior_node::run_boxed(context.clone()));
    let (_control, sdk) = crate::simulated_sdk::start(&tokio::runtime::Handle::current(), &context)
        .await
        .unwrap();
    let _sdk = tokio_util::task::AbortOnDropHandle::new(sdk);
    spawn_network(&context, &mut tasks);
    tasks.spawn(whistle_filter::run_boxed(context.clone()));
    let (pulse, receiver) = tokio::sync::watch::channel(None);
    let whistle_context = context.clone();
    tasks.spawn(async move { crate::whistle::run(&whistle_context, receiver).await });
    let raw_game = node
        .subscriber::<Option<types::game_controller_state::GameControllerState>>(
            "game_controller_state",
        )
        .cache(1)
        .build()
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(60), async {
        for (stage, penalized) in [("ready", false), ("penalized", true), ("unpenalized", false)] {
            loop {
                tokio::select! {
                    state = game.recv() => {
                        let state = state.unwrap();
                        if state.game_state == FilteredGameState::Ready && state.penalties[PlayerNumber::Three].is_some() == penalized {
                            std::fs::write(exchange.join(stage), b"observed").unwrap();
                            eprintln!("Observed upstream {stage}");
                            break;
                        }
                    }
                    failure = tasks.join_next() => panic!("network node exited: {failure:?}"),
                }
            }
        }
        loop {
            let state = game.recv().await.unwrap();
            if state.game_state == FilteredGameState::Set { eprintln!("Received upstream Set; injecting whistle"); break; }
        }
        pulse.send_replace(Some(context.clock().now()+crate::whistle::PULSE_DURATION));
        loop {
            let state = game.recv().await.unwrap();
            if matches!(state.game_state, FilteredGameState::Playing {..}) { break; }
        }
        assert!(raw_game.get_latest().is_some_and(|game| game.as_ref().as_ref().is_some_and(|game| game.game_state == hsl_network_messages::GameState::Set)));
        std::fs::write(exchange.join("whistle_in_set"), b"observed").unwrap();
        // The upstream driver now calls Playing and keeps its match clock running.
        while !raw_game.get_latest().is_some_and(|value| value.as_ref().as_ref().is_some_and(|game| game.game_state == hsl_network_messages::GameState::Playing)) {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let budget = || raw_game.get_latest().and_then(|value| value.as_ref().as_ref()
            .map(|game| game.hulks_team.remaining_amount_of_messages));
        let initial = budget().unwrap();
        let marker = types::messages::OutgoingMessage::Hsl(HulkMessage::State(StateMessage {
            player_number: PlayerNumber::Three,
            pose: Default::default(),
            ball_position: None,
            head_yaw: 0.25,
        }));
        team_output.publish(context.clock().now(), &marker).await.unwrap();
        while budget() == Some(initial) {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert_eq!(budget(), Some(initial - 1));
        clock_driver.abort();
        let _ = clock_driver.await;
        let frozen = context.clock().now();
        let remaining = raw_game.get_latest().unwrap().as_ref().as_ref().unwrap().remaining_time_in_half;
        while !raw_game.get_latest().is_some_and(|value| value.as_ref().as_ref().is_some_and(|game| remaining.saturating_sub(game.remaining_time_in_half) >= Duration::from_secs(2))) {
            assert_eq!(context.clock().now(), frozen);
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert_eq!(context.clock().now(), frozen);
        assert_eq!(raw_game.latest_stamp(), Some(frozen));
        eprintln!("Upstream match clock advanced two seconds with robotics time frozen");
        std::fs::write(exchange.join("paused_clock"), b"observed").unwrap();
        while !exchange.join("returns_paused").exists() {
            assert_eq!(context.clock().now(), frozen);
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let resumed_driver = drive_clock(&context);
        // Wait for the upstream runtime to acknowledge new return messages after resume.
        while !exchange.join("returns_resumed").exists() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        resumed_driver.abort();
        let _ = resumed_driver.await;
    }).await.expect("upstream GameController roundtrip");
    tasks.abort_all();
    while tasks.join_next().await.is_some() {}
    context.shutdown().unwrap();
}
