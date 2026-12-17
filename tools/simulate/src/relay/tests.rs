use super::*;
use crate::autoref::transport::Endpoints;
use hsl_network::endpoint::Endpoint;
use hsl_network_messages::{
    GameControllerReturnMessage, HulkMessage, PlayerNumber, StateMessage, Team,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    net::SocketAddr,
};
use tokio::{net::UdpSocket, time::timeout};
use types::messages::{IncomingMessage, OutgoingMessage};

const DEADLINE: Duration = Duration::from_secs(3);
const QUIET: Duration = Duration::from_millis(50);

struct Match {
    gateway: Gateway,
    session: String,
    controller: UdpSocket,
    returns: UdpSocket,
    budgets: BTreeMap<TeamId, UdpSocket>,
}

impl Match {
    async fn new() -> Self {
        let session = Uuid::new_v4().simple().to_string();
        let controller = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let returns = UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let mut budgets = BTreeMap::new();
        for team in TeamId::ALL {
            budgets.insert(team, UdpSocket::bind("127.0.0.1:0").await.unwrap());
        }
        let endpoints = Endpoints {
            source: controller.local_addr().unwrap(),
            returns: returns.local_addr().unwrap().port(),
            budgets: budgets
                .iter()
                .map(|(team, socket)| (*team, socket.local_addr().unwrap().port()))
                .collect(),
        };
        let gateway = Gateway::bind(
            "127.0.0.1:0".parse().unwrap(),
            &session,
            Some(endpoints),
            false,
        )
        .await
        .unwrap();
        Self {
            session,
            controller,
            returns,
            budgets,
            gateway,
        }
    }

    async fn state(&self) {
        let mut packet = [0; 158];
        packet[..5].copy_from_slice(b"RGme\x14");
        packet[6] = 5;
        packet[7] = 1;
        packet[10] = 1;
        packet[12] = 1;
        packet[13] = 24;
        packet[18] = 24;
        packet[88] = 5;
        packet[104] = 6; // Away team's third player is picked up.
        self.controller
            .send_to(&packet, self.gateway.controller_address())
            .await
            .unwrap();
    }

    async fn robot(&self, id: RobotId, active: bool) -> Robot {
        let instance = Uuid::new_v4().to_string();
        let adapter = Adapter::connect(self.gateway.address(), &self.session, id, &instance)
            .await
            .unwrap();
        // Exercise the real production socket setup, broadcast and decoder.
        let endpoint = Endpoint::new(
            serde_json::from_value(serde_json::json!({
                "game_controller_state": adapter.ports.state,
                "game_controller_return": adapter.ports.returns,
                "hsl": adapter.ports.team,
                "hsl_broadcast_address": {"octets": [127, 255, 255, 255]}
            }))
            .unwrap(),
        )
        .await
        .unwrap();
        if active {
            self.gateway
                .activate(id, &instance, adapter.address())
                .unwrap();
        }
        Robot {
            id,
            instance,
            adapter,
            endpoint,
        }
    }
}

struct Robot {
    id: RobotId,
    instance: String,
    adapter: Adapter,
    endpoint: Endpoint,
}

impl Robot {
    async fn message(&self) -> IncomingMessage {
        timeout(DEADLINE, self.endpoint.read())
            .await
            .unwrap_or_else(|_| panic!("No message at {}", self.id))
            .unwrap()
    }

    async fn state(&self) -> SocketAddr {
        let IncomingMessage::GameController(address, state) = self.message().await else {
            panic!("Expected controller state at {}", self.id);
        };
        assert_eq!(address.port(), self.adapter.ports.returns);
        assert!(address.ip().is_loopback());
        let home = self.id.team == TeamId::Hulks;
        assert_eq!(state.hulks_team_is_home_after_coin_toss, home);
        assert_eq!(
            state.kicking_team,
            Some(if home { Team::Hulks } else { Team::Opponent })
        );
        assert_eq!(state.hulks_team.players[2].penalty.is_some(), !home);
        assert_eq!(state.opponent_team.players[2].penalty.is_some(), home);
        address
    }

    async fn reply(&self, address: SocketAddr) {
        self.endpoint
            .write(OutgoingMessage::GameController(
                address,
                GameControllerReturnMessage {
                    player_number: [
                        PlayerNumber::One,
                        PlayerNumber::Two,
                        PlayerNumber::Three,
                        PlayerNumber::Four,
                        PlayerNumber::Five,
                    ][usize::from(self.id.number - 1)],
                    fallen: false,
                    pose: Default::default(),
                    ball: None,
                },
            ))
            .await;
    }

    async fn broadcast(&self, marker: f32) {
        assert_eq!(self.id.number, 1);
        self.endpoint
            .write(OutgoingMessage::Hsl(team_message(marker)))
            .await;
    }

    async fn expect_marker(&self, marker: f32) {
        let IncomingMessage::Hsl(HulkMessage::State(message)) = self.message().await else {
            panic!("Expected teammate message at {}", self.id);
        };
        assert_eq!(message.player_number, PlayerNumber::One);
        assert_eq!(
            message.head_yaw, marker,
            "Unexpected team or instance at {}",
            self.id
        );
    }
}

fn team_message(marker: f32) -> HulkMessage {
    HulkMessage::State(StateMessage {
        player_number: PlayerNumber::One,
        pose: Default::default(),
        head_yaw: marker,
        ball_position: None,
    })
}

async fn datagram(socket: &UdpSocket) -> Vec<u8> {
    let mut buffer = [0; MAX_PACKET];
    let length = timeout(DEADLINE, socket.recv(&mut buffer))
        .await
        .unwrap()
        .unwrap();
    buffer[..length].to_vec()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ten_returns_and_one_charge_per_original_even_for_identical_payloads() {
    let game = Match::new().await;
    let mut robots = Vec::new();
    for team in TeamId::ALL {
        for number in 1..=5 {
            robots.push(game.robot(RobotId { team, number }, true).await);
        }
    }
    game.state().await;
    let mut expected = BTreeSet::new();
    for robot in &robots {
        robot.reply(robot.state().await).await;
        expected.insert((robot.id.team.wire_number(), robot.id.number));
    }
    for _ in &robots {
        let packet = datagram(&game.returns).await;
        assert_eq!(packet.len(), 32);
        assert!(expected.remove(&(packet[6], packet[5])));
    }
    assert!(expected.is_empty());

    let marker = |team| if team == TeamId::Hulks { 1.0 } else { -1.0 };
    for robot in robots.iter().filter(|robot| robot.id.number == 1) {
        for _ in 0..2 {
            robot.broadcast(marker(robot.id.team)).await;
        }
    }
    for robot in &robots {
        // Includes the production socket's native self-delivery.
        for _ in 0..2 {
            robot.expect_marker(marker(robot.id.team)).await;
        }
        assert!(robot.adapter.poll().is_none());
    }
    for (team, socket) in &game.budgets {
        for _ in 0..2 {
            assert_eq!(
                datagram(socket).await,
                bincode::serialize(&team_message(marker(*team))).unwrap()
            );
        }
        assert!(
            timeout(QUIET, datagram(socket)).await.is_err(),
            "Double charge"
        );
    }
    for robot in &robots {
        assert!(
            timeout(QUIET, robot.endpoint.read()).await.is_err(),
            "Duplicate or opposing-team delivery"
        );
        let traffic = robot.adapter.traffic();
        assert_eq!(traffic.states, 1);
        assert_eq!(traffic.returns, 1);
        if robot.id.number == 1 {
            assert_eq!(traffic.broadcasts, 2);
            assert_eq!(traffic.received_by_player, [0; 5]);
        } else {
            assert_eq!(traffic.broadcasts, 0);
            assert_eq!(traffic.received_by_player, [2, 0, 0, 0, 0]);
        }
    }
    let previous = game.gateway.address();
    drop(robots);
    drop(game);
    UdpSocket::bind(previous)
        .await
        .expect("UDP port reusable immediately");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pending_and_retired_instances_cannot_send_into_the_match() {
    let game = Match::new().await;
    let id = RobotId::FIRST;
    let old = game.robot(id, true).await;
    let peer = game.robot(RobotId { number: 2, ..id }, true).await;
    let new = game.robot(id, false).await;
    assert!(
        game.gateway
            .check(id, &new.instance, old.adapter.address())
            .is_err()
    );
    let check = || {
        game.gateway
            .check(id, &new.instance, new.adapter.address())
            .unwrap()
    };
    drop(check()); // Cancellable before commitment.
    game.state().await;
    let source = old.state().await;
    peer.state().await;
    new.broadcast(1.0).await;
    new.expect_marker(1.0).await;
    new.reply(source).await;
    old.broadcast(2.0).await;
    peer.expect_marker(2.0).await;
    old.expect_marker(2.0).await;
    assert_eq!(new.adapter.traffic(), Default::default());
    let budget = &game.budgets[&id.team];
    assert_eq!(
        datagram(budget).await,
        bincode::serialize(&team_message(2.0)).unwrap()
    );

    game.gateway.commit_routes(vec![check()]);
    assert!(!game.gateway.remove(id, &old.instance));
    let current = new.state().await; // No new controller datagram or clock tick.
    old.broadcast(3.0).await;
    old.reply(source).await;
    new.broadcast(4.0).await;
    new.reply(current).await;
    peer.expect_marker(4.0).await;
    assert_eq!(
        datagram(budget).await,
        bincode::serialize(&team_message(4.0)).unwrap()
    );
    assert_eq!(datagram(&game.returns).await.len(), 32);
    assert!(timeout(QUIET, datagram(&game.returns)).await.is_err());
    assert!(timeout(QUIET, datagram(budget)).await.is_err());
    assert!(game.gateway.remove(id, &new.instance));
}

#[test]
fn envelope_checks_protocol_bounds_session_and_payload_identity() {
    let session = Uuid::new_v4();
    let peer = Peer::new(RobotId::FIRST, &Uuid::new_v4().to_string()).unwrap();
    let message = bincode::serialize(&team_message(1.0)).unwrap();
    let mut bytes = encode(session, peer, 7, Kind::Team, &message).unwrap();
    let decoded = decode(&bytes, session).unwrap();
    assert_eq!(decoded.sequence, 7);
    assert_eq!(decoded.peer, peer);
    assert_eq!(decoded.payload, message);
    assert!(valid_team(&message, 1));
    assert!(!valid_team(&message, 2));
    assert!(!valid_team(
        &bincode::serialize(&team_message(f32::NAN)).unwrap(),
        1
    ));
    assert!(decode(&bytes, Uuid::new_v4()).is_none());
    assert!(decode(&bytes[..bytes.len() - 1], session).is_none());
    bytes[3] += 1;
    assert!(decode(&bytes, session).is_none());
    assert!(decode(&[0; MAX_PACKET + 1], session).is_none());
}

#[tokio::test]
async fn lan_binding_requires_an_explicit_opt_in() {
    let session = Uuid::new_v4().simple().to_string();
    let attempt = Gateway::bind("0.0.0.0:0".parse().unwrap(), &session, None, false).await;
    assert!(attempt.err().unwrap().to_string().contains("--lan"));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gateway_checks_registered_sender_and_session_before_accounting() {
    // Drive the worker socket directly so the test can delay a packet across
    // handover, independently of the old adapter's normal deactivation.
    let game = Match::new().await;
    let session = Uuid::parse_str(&game.session).unwrap();
    let id = RobotId::FIRST;
    let observer = game.robot(RobotId { number: 2, ..id }, true).await;
    let instance = Uuid::new_v4().to_string();
    let sender = Peer::new(id, &instance).unwrap();
    let socket = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let address = socket.local_addr().unwrap();
    socket.connect(game.gateway.address()).await.unwrap();
    let probe = encode(session, sender, 0, Kind::Probe, &[]).unwrap();
    socket.send(&probe).await.unwrap();
    let pending = datagram(&socket).await;
    assert_eq!(decode(&pending, session).unwrap().kind, Kind::Pending);
    game.gateway.activate(id, &instance, address).unwrap();
    game.state().await;
    observer.state().await;

    let budget = &game.budgets[&id.team];
    let message = bincode::serialize(&team_message(1.0)).unwrap();
    let outgoing = |session, peer, sequence, marker| {
        let body = bincode::serialize(&team_message(marker)).unwrap();
        encode(session, peer, sequence, Kind::Team, &body).unwrap()
    };
    let other_instance = Peer::new(id, &Uuid::new_v4().to_string()).unwrap();
    for packet in [
        outgoing(Uuid::new_v4(), sender, 1, 0.1),
        outgoing(session, other_instance, 1, 0.2),
        outgoing(session, sender, 1, f32::NAN),
        outgoing(session, sender, 1, 1.0),
        outgoing(session, sender, 1, 1.0),
    ] {
        socket.send(&packet).await.unwrap();
    }
    observer.expect_marker(1.0).await;
    assert_eq!(datagram(budget).await, message);
    let replacement = game.robot(id, true).await;
    replacement.state().await;
    socket
        .send(&outgoing(session, sender, 2, 1.5))
        .await
        .unwrap();
    let mut reply = [0; 32];
    reply[..7].copy_from_slice(b"RGrt\x04\x01\x18");
    socket
        .send(&encode(session, sender, 3, Kind::Return, &reply).unwrap())
        .await
        .unwrap();

    replacement.broadcast(2.0).await;
    observer.expect_marker(2.0).await;
    assert_eq!(
        datagram(budget).await,
        bincode::serialize(&team_message(2.0)).unwrap()
    );
    assert!(timeout(QUIET, datagram(budget)).await.is_err());
    assert!(timeout(QUIET, datagram(&game.returns)).await.is_err());
}
