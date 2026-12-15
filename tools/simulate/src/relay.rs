//! Match UDP is independent of robot clocks and the motion barrier.
//!
//! The gateway alone talks to GameController. Each robot has a private
//! loopback HSL channel shared only with its adapter. One relay packet carries
//! exactly one unmodified production datagram. The versioned envelope names
//! the session, team, player and execution instance on both directions.
//! The envelope assumes a trusted LAN and does not authenticate peers.
use crate::{RobotId, TeamId};
use bincode::Options;
use color_eyre::eyre::{Result, ensure};
use serde::{Deserialize, Serialize};
use std::{future::Future, io, time::Duration};
use tokio::{runtime::Handle, task::JoinHandle};
use uuid::Uuid;

#[cfg(feature = "robot")]
mod adapter;
#[cfg(feature = "robot")]
pub(crate) use adapter::Adapter;
#[cfg(feature = "physics")]
mod gateway;
#[cfg(feature = "physics")]
pub(crate) use gateway::Gateway;
#[cfg(all(test, feature = "robot", feature = "physics"))]
mod tests;

// HSL's endpoint reads at most 1024 bytes. Leave room for the relay header
// below the IPv6 minimum MTU and read one extra byte to detect truncation.
const PROTOCOL: [u8; 4] = *b"HSL\x01";
const MAX_PAYLOAD: usize = 1024;
const MAX_PACKET: usize = 1200;
const PROBE_PERIOD: Duration = Duration::from_secs(1);

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
struct Peer {
    team: u8,
    player: u8,
    instance: [u8; 16],
}

impl Peer {
    fn new(id: RobotId, instance: &str) -> Result<Self> {
        ensure!((1..=5).contains(&id.number), "Invalid relay player {id}");
        Ok(Self {
            team: id.team.wire_number(),
            player: id.number,
            instance: *Uuid::parse_str(instance)?.as_bytes(),
        })
    }

    fn id(self) -> Option<RobotId> {
        Some(RobotId {
            team: TeamId::ALL
                .into_iter()
                .find(|t| t.wire_number() == self.team)?,
            number: (1..=5).contains(&self.player).then_some(self.player)?,
        })
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
enum Kind {
    // Preflight probes reserve no active route. Only a backend commit can
    // change a worker from Pending to Active.
    Probe,
    Pending,
    Active,
    Retired,
    Return,
    Team,
    State,
    Teammate { sender: Peer, sequence: u64 },
}

#[derive(Serialize, Deserialize)]
struct Packet<'a> {
    protocol: [u8; 4],
    session: [u8; 16],
    peer: Peer, // Sender on uplink, recipient on downlink.
    sequence: u64,
    kind: Kind,
    payload: &'a [u8],
}

fn codec() -> impl Options {
    bincode::DefaultOptions::new()
        .with_fixint_encoding()
        .with_limit(MAX_PACKET as u64)
        .reject_trailing_bytes()
}

fn encode(
    session: Uuid,
    peer: Peer,
    sequence: u64,
    kind: Kind,
    payload: &[u8],
) -> io::Result<Vec<u8>> {
    codec()
        .serialize(&Packet {
            protocol: PROTOCOL,
            session: *session.as_bytes(),
            peer,
            sequence,
            kind,
            payload,
        })
        .map_err(io::Error::other)
}

fn decode(bytes: &[u8], session: Uuid) -> Option<Packet<'_>> {
    if bytes.len() > MAX_PACKET {
        return None;
    }
    let packet: Packet = codec().deserialize(bytes).ok()?;
    (packet.protocol == PROTOCOL
        && packet.session == *session.as_bytes()
        && packet.peer.id().is_some()
        && packet.payload.len() <= MAX_PAYLOAD)
        .then_some(packet)
}

fn valid_state(payload: &[u8]) -> bool {
    payload.len() == 158 && &payload[..5] == b"RGme\x14" && [payload[18], payload[88]].contains(&24)
}

fn valid_team(payload: &[u8], player: u8) -> bool {
    use hsl_network_messages::HulkMessage;
    let Ok(HulkMessage::State(message)) = codec().deserialize(payload) else {
        return false;
    };
    message.player_number as u8 + 1 == player
        && message.head_yaw.is_finite()
        && message.pose.position().x().is_finite()
        && message.pose.position().y().is_finite()
        && message.pose.angle().is_finite()
        && message
            .ball_position
            .is_none_or(|ball| ball.position.x().is_finite() && ball.position.y().is_finite())
}

struct Task {
    runtime: Handle,
    task: JoinHandle<()>,
}

impl Task {
    fn spawn(run: impl Future<Output = io::Result<()>> + Send + 'static) -> Self {
        Self {
            runtime: Handle::current(),
            task: tokio::spawn(async move {
                if let Err(error) = run.await {
                    log::error!("Simulator UDP relay stopped: {error}");
                }
            }),
        }
    }

    fn poll(&self) -> Option<String> {
        self.task
            .is_finished()
            .then(|| "Simulator UDP relay stopped".to_owned())
    }
}

impl Drop for Task {
    fn drop(&mut self) {
        self.task.abort();
        crate::network::drain(&self.runtime, std::iter::once(&mut self.task));
    }
}
