use super::*;
use crate::{
    autoref::transport::Endpoints,
    network::{translate_return, translate_state},
};
use socket2::SockRef;
use std::{
    collections::{BTreeMap, VecDeque},
    net::SocketAddr,
    sync::{Arc, Mutex},
    time::Instant,
};
use tokio::net::UdpSocket;

#[derive(Clone, Copy, PartialEq, Eq)]
struct Endpoint {
    peer: Peer,
    address: SocketAddr,
}

// Repeated identical HSL messages are legitimate. Reject duplicates by
// sequence instead of payload, allowing a bounded amount of UDP reordering.
#[derive(Default)]
struct Seen {
    latest: u64,
    bits: u64,
}

impl Seen {
    fn accept(&mut self, sequence: u64) -> bool {
        if sequence == 0 {
            return false;
        }
        if sequence > self.latest {
            let advance = sequence - self.latest;
            self.bits = if advance >= 64 {
                0
            } else {
                self.bits << advance
            };
            self.latest = sequence;
        }
        let age = self.latest - sequence;
        if age >= 64 || self.bits & (1 << age) != 0 {
            return false;
        }
        self.bits |= 1 << age;
        true
    }
}

struct Route {
    endpoint: Endpoint,
    seen: Seen,
}

struct LatestState {
    controller: SocketAddr,
    received: Instant,
    packet: Vec<u8>,
}

struct Routes {
    session: Uuid,
    relay: Arc<UdpSocket>,
    controller: Arc<UdpSocket>,
    automatic: Option<Endpoints>,
    latest: Option<LatestState>,
    downlink: u64,
    pending: VecDeque<(Endpoint, Instant)>,
    active: BTreeMap<RobotId, Route>,
}

// Use the nonblocking socket directly while holding the route lock. No send
// is queued behind a handover and the physics/control thread never waits for
// write readiness. As for normal HSL traffic, congestion can lose datagrams.
fn send(socket: &UdpSocket, destination: SocketAddr, packet: &[u8]) {
    if let Err(error) = SockRef::from(socket).send_to(packet, &destination.into()) {
        log::warn!("Simulator UDP delivery to {destination}: {error}");
    }
}

impl Routes {
    fn deliver(&mut self, endpoint: Endpoint, kind: Kind, payload: &[u8]) {
        self.downlink += 1;
        match encode(self.session, endpoint.peer, self.downlink, kind, payload) {
            Ok(packet) => send(&self.relay, endpoint.address, &packet),
            Err(error) => log::error!("Simulator UDP encoding: {error}"),
        }
    }

    fn send_state(&mut self, endpoint: Endpoint) {
        let Some(latest) = &self.latest else { return };
        // Do not turn a disconnected external controller into a fresh state
        // source when a player joins or is replaced.
        if latest.received.elapsed() > Duration::from_secs(1) {
            return;
        }
        let mut packet = latest.packet.clone();
        if endpoint.peer.team == TeamId::Opponents.wire_number() && !translate_state(&mut packet) {
            return;
        }
        self.deliver(endpoint, Kind::State, &packet);
    }

    fn state(&mut self, source: SocketAddr, packet: &[u8]) {
        if self
            .automatic
            .as_ref()
            .is_some_and(|auto| auto.source != source)
            || !valid_state(packet)
        {
            return;
        }
        self.latest = Some(LatestState {
            controller: source,
            received: Instant::now(),
            packet: packet.to_vec(),
        });
        let peers: Vec<_> = self.active.values().map(|route| route.endpoint).collect();
        for endpoint in peers {
            self.send_state(endpoint);
        }
    }

    fn incoming(&mut self, source: SocketAddr, bytes: &[u8]) {
        let Some(packet) = decode(bytes, self.session) else {
            return;
        };
        let id = packet.peer.id().expect("validated relay identity");
        let sender = Endpoint {
            peer: packet.peer,
            address: source,
        };
        let active = self
            .active
            .get_mut(&id)
            .filter(|route| route.endpoint == sender);
        if packet.kind == Kind::Probe && packet.sequence == 0 && packet.payload.is_empty() {
            if active.is_some() {
                self.deliver(sender, Kind::Active, &[]);
            } else {
                // A probe never adds, replaces or removes an active binding.
                self.pending.retain(|(endpoint, _)| *endpoint != sender);
                if self.pending.len() >= 32 {
                    self.pending.pop_front();
                }
                self.pending.push_back((sender, Instant::now()));
                self.deliver(sender, Kind::Pending, &[]);
            }
            return;
        }
        let Some(route) = active else { return };
        let bytes = packet.payload;
        match packet.kind {
            Kind::Return
                if valid_return(bytes, id.number) && route.seen.accept(packet.sequence) =>
            {
                if let Some(latest) = &self.latest {
                    let mut data = bytes.to_vec();
                    if id.team == TeamId::Opponents && !translate_return(&mut data) {
                        return;
                    }
                    let port = self.automatic.as_ref().map_or(3939, |auto| auto.returns);
                    send(
                        &self.controller,
                        SocketAddr::new(latest.controller.ip(), port),
                        &data,
                    );
                }
            }
            Kind::Team if valid_team(bytes, id.number) && route.seen.accept(packet.sequence) => {
                // The original loopback broadcast already reached its sender.
                let peers: Vec<_> = self
                    .active
                    .iter()
                    .filter(|(peer, _)| peer.team == id.team && **peer != id)
                    .map(|(_, route)| route.endpoint)
                    .collect();
                for peer in peers {
                    self.deliver(
                        peer,
                        Kind::Teammate {
                            sender: sender.peer,
                            sequence: packet.sequence,
                        },
                        bytes,
                    );
                }
                // The accounting copy is per original packet, independent
                // of both the number and placement of the other players.
                if let Some(latest) = &self.latest {
                    let port = self
                        .automatic
                        .as_ref()
                        .map_or(10000 + u16::from(id.team.wire_number()), |auto| {
                            auto.budgets[&id.team]
                        });
                    send(
                        &self.controller,
                        SocketAddr::new(latest.controller.ip(), port),
                        bytes,
                    );
                }
            }
            _ => {}
        }
    }
}

fn valid_return(bytes: &[u8], player: u8) -> bool {
    bytes.len() == 32
        && &bytes[..5] == b"RGrt\x04"
        && bytes[5] == player
        && bytes[6] == TeamId::Hulks.wire_number()
        && bytes[7] <= 1
        && bytes[8..]
            .as_chunks::<4>()
            .0
            .iter()
            .all(|word| f32::from_le_bytes(*word).is_finite())
}

pub(crate) struct Gateway {
    task: Task,
    address: SocketAddr,
    controller: SocketAddr,
    routes: Arc<Mutex<Routes>>,
}

impl Gateway {
    pub fn address(&self) -> SocketAddr {
        self.address
    }

    pub fn controller_address(&self) -> SocketAddr {
        self.controller
    }

    pub async fn bind(
        bind: SocketAddr,
        session: &str,
        automatic: Option<Endpoints>,
        lan: bool,
    ) -> Result<Self> {
        ensure!(
            lan || bind.ip().is_loopback(),
            "A non-local UDP relay requires --lan"
        );
        let session = Uuid::parse_str(session)?;
        let controller = Arc::new(
            UdpSocket::bind(if automatic.is_some() {
                "127.0.0.1:0"
            } else if lan {
                // A wildcard receiver also gets the directed broadcasts sent
                // to the selected GameController interface on a trusted LAN.
                "0.0.0.0:3838"
            } else {
                "127.0.0.1:3838"
            })
            .await?,
        );
        let relay = Arc::new(UdpSocket::bind(bind).await?);
        let address = relay.local_addr()?;
        let controller_address = controller.local_addr()?;
        let routes = Arc::new(Mutex::new(Routes {
            session,
            relay: relay.clone(),
            controller: controller.clone(),
            automatic,
            latest: None,
            downlink: 0,
            pending: VecDeque::new(),
            active: BTreeMap::new(),
        }));
        let table = routes.clone();
        let task = Task::spawn(async move {
            let mut gc = [0; MAX_PAYLOAD + 1];
            let mut lan = [0; MAX_PACKET + 1];
            loop {
                tokio::select! {
                    packet = controller.recv_from(&mut gc) => {
                        let (length, source) = packet?;
                        table.lock().unwrap().state(source, &gc[..length]);
                    }
                    packet = relay.recv_from(&mut lan) => {
                        let (length, source) = packet?;
                        table.lock().unwrap().incoming(source, &lan[..length]);
                    }
                }
            }
        });
        Ok(Self {
            address,
            controller: controller_address,
            task,
            routes,
        })
    }

    pub fn poll(&self) -> Option<String> {
        self.task.poll()
    }

    /// The caller serializes roster changes. Check the TCP peer's IP and
    /// reported UDP port against the probe received on this session's socket.
    pub fn check(&self, id: RobotId, instance: &str, worker: SocketAddr) -> Result<PreparedRoute> {
        let endpoint = Endpoint {
            peer: Peer::new(id, instance)?,
            address: worker,
        };
        let routes = self.routes.lock().unwrap();
        ensure!(self.poll().is_none(), "UDP relay unavailable");
        ensure!(
            !routes.active.values().any(|route| {
                route.endpoint.address == worker
                    || route.endpoint.peer.instance == endpoint.peer.instance
            }),
            "UDP instance or address is already active"
        );
        ensure!(
            routes
                .pending
                .iter()
                .any(|(peer, seen)| { *peer == endpoint && seen.elapsed() < PROBE_PERIOD * 5 }),
            "Missing UDP preflight for {id} at {worker}"
        );
        Ok(PreparedRoute { id, endpoint })
    }

    pub fn activate(&self, id: RobotId, instance: &str, worker: SocketAddr) -> Result<()> {
        self.commit_routes(vec![self.check(id, instance, worker)?]);
        Ok(())
    }

    /// No datagram can observe a half-replaced roster.
    pub fn commit_routes(&self, prepared: Vec<PreparedRoute>) {
        let mut routes = self.routes.lock().unwrap();
        for route in prepared {
            route.commit(&mut routes);
        }
    }

    pub fn remove(&self, id: RobotId, instance: &str) -> bool {
        let Ok(peer) = Peer::new(id, instance) else {
            return false;
        };
        let mut routes = self.routes.lock().unwrap();
        if routes
            .active
            .get(&id)
            .is_some_and(|route| route.endpoint.peer == peer)
        {
            let route = routes.active.remove(&id).unwrap();
            routes.deliver(route.endpoint, Kind::Retired, &[]);
            true
        } else {
            false
        }
    }
}

#[must_use]
pub(crate) struct PreparedRoute {
    id: RobotId,
    endpoint: Endpoint,
}

impl PreparedRoute {
    /// No new I/O, port allocation or validation can fail the handover.
    /// Dropping an uncommitted route leaves the previous player untouched.
    fn commit(self, routes: &mut Routes) {
        routes.pending.retain(|(peer, _)| *peer != self.endpoint);
        let route = Route {
            endpoint: self.endpoint,
            seen: Seen::default(),
        };
        if let Some(old) = routes.active.insert(self.id, route) {
            routes.deliver(old.endpoint, Kind::Retired, &[]);
        }
        routes.deliver(self.endpoint, Kind::Active, &[]);
        routes.send_state(self.endpoint);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reordered_originals_count_once() {
        let mut seen = Seen::default();
        for index in [1, 3, 5, 2, 4] {
            assert!(seen.accept(index));
            assert!(!seen.accept(index));
        }
        assert!(!seen.accept(0));
        assert!(seen.accept(1_000));
        assert!(!seen.accept(930));
        assert!(seen.accept(937));
        assert!(!seen.accept(937));
    }
}
