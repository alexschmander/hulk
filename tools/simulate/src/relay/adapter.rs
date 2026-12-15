use super::*;
use crate::network::{Ports, bind_team_channel};
use color_eyre::eyre::WrapErr;
use simulator_protocol::worker::UdpTraffic;
use std::{
    net::SocketAddr,
    sync::{Arc, Mutex},
};
use tokio::{
    net::UdpSocket,
    time::{Instant, MissedTickBehavior, interval_at, timeout},
};

pub(crate) struct Adapter {
    pub ports: Ports,
    address: SocketAddr,
    traffic: Arc<Mutex<UdpTraffic>>,
    task: Task,
}

impl Adapter {
    pub async fn connect(
        gateway: SocketAddr,
        session: &str,
        id: RobotId,
        instance: &str,
    ) -> Result<Self> {
        ensure!(
            !gateway.ip().is_unspecified() && gateway.port() != 0,
            "UDP gateway must have a reachable address"
        );
        let session = Uuid::parse_str(session)?;
        let peer = Peer::new(id, instance)?;
        let relay = UdpSocket::bind(if gateway.is_ipv4() {
            "0.0.0.0:0"
        } else {
            "[::]:0"
        })
        .await?;
        relay.connect(gateway).await?;
        let address = relay.local_addr()?;

        // Reserve the state port until the remaining sockets are allocated.
        // The production endpoint takes ownership when it is constructed.
        let state = UdpSocket::bind("0.0.0.0:0").await?;
        let inject = UdpSocket::bind("127.0.0.1:0").await?;
        inject.set_broadcast(true)?;
        let broadcast = bind_team_channel()?;
        let ports = Ports {
            state: state.local_addr()?.port(),
            returns: inject.local_addr()?.port(),
            team: broadcast.local_addr()?.port(),
        };
        let probe = encode(session, peer, 0, Kind::Probe, &[])?;
        // Fail before launching nodes if the advertised endpoint or the
        // reverse UDP path is unusable, even when the TCP handshake worked.
        timeout(Duration::from_secs(3), async {
            let mut buffer = [0; MAX_PACKET + 1];
            let mut retry = tokio::time::interval(Duration::from_millis(100));
            loop {
                tokio::select! {
                    _ = retry.tick() => { relay.send(&probe).await?; }
                    received = relay.recv(&mut buffer) => {
                        let bytes = &buffer[..received?];
                        if decode(bytes, session).is_some_and(|packet| {
                            packet.peer == peer && packet.kind == Kind::Pending
                                && packet.payload.is_empty()
                        }) {
                            return Ok::<(), io::Error>(());
                        }
                    }
                }
            }
        })
        .await
        .wrap_err_with(|| format!("No UDP relay acknowledgement for {id} from {gateway}"))??;
        let traffic = Arc::new(Mutex::new(UdpTraffic::default()));
        let endpoint = Worker {
            relay,
            inject,
            broadcast,
            ports,
            session,
            peer,
            active: false,
            uplink: 0,
            downlink: Downlink::default(),
            traffic: traffic.clone(),
        };
        Ok(Self {
            ports,
            address,
            traffic,
            task: Task::spawn(endpoint.run(probe)),
        })
    }

    pub fn address(&self) -> SocketAddr {
        self.address
    }

    pub fn poll(&self) -> Option<String> {
        self.task.poll()
    }

    pub fn traffic(&self) -> UdpTraffic {
        *self.traffic.lock().unwrap()
    }
}

struct Worker {
    relay: UdpSocket,
    inject: UdpSocket,
    broadcast: UdpSocket,
    ports: Ports,
    session: Uuid,
    peer: Peer,
    active: bool,
    uplink: u64,
    downlink: Downlink,
    traffic: Arc<Mutex<UdpTraffic>>,
}

// Keep state and each teammate ordered independently. A later probe reply
// or a different player's datagram must not suppress a delayed state update.
#[derive(Default)]
struct Downlink {
    latest: u64,
    retired: u64,
    state: u64,
    teammates: [u64; 5],
}

impl Downlink {
    fn accept(&mut self, kind: Kind, sequence: u64) -> bool {
        if sequence <= self.retired {
            return false;
        }
        let last = match kind {
            Kind::Active => &mut self.latest,
            Kind::Pending | Kind::Retired if sequence > self.latest => &mut self.retired,
            Kind::State => &mut self.state,
            Kind::Teammate { sender, .. } => &mut self.teammates[usize::from(sender.player - 1)],
            _ => return false,
        };
        if sequence <= *last {
            return false;
        }
        *last = sequence;
        self.latest = self.latest.max(sequence);
        true
    }
}

impl Worker {
    async fn run(mut self, probe: Vec<u8>) -> io::Result<()> {
        let mut probes = interval_at(Instant::now() + PROBE_PERIOD, PROBE_PERIOD);
        probes.set_missed_tick_behavior(MissedTickBehavior::Skip);
        let mut lan = [0; MAX_PACKET + 1];
        let mut team = [0; MAX_PAYLOAD + 1];
        let mut reply = [0; MAX_PAYLOAD + 1];
        loop {
            tokio::select! {
                // Capture only sends from the production sockets. A teammate
                // injection also reaches this receiver, but has the adapter's
                // distinct source port. Forwarding it would create a loop.
                packet = self.broadcast.recv_from(&mut team) => {
                    let (length, source) = packet?;
                    if source.port() == self.ports.team && source.ip().is_loopback() {
                        self.forward(Kind::Team, &team[..length]).await?;
                    }
                }
                packet = self.inject.recv_from(&mut reply) => {
                    let (length, source) = packet?;
                    if source.port() == self.ports.state && source.ip().is_loopback() {
                        self.forward(Kind::Return, &reply[..length]).await?;
                    }
                }
                packet = self.relay.recv(&mut lan) => {
                    self.receive(&lan[..packet?]).await?;
                }
                _ = probes.tick() => { self.relay.send(&probe).await?; }
            }
        }
    }

    async fn forward(&mut self, kind: Kind, payload: &[u8]) -> io::Result<()> {
        if self.active && payload.len() <= MAX_PAYLOAD {
            self.uplink += 1;
            let bytes = encode(self.session, self.peer, self.uplink, kind, payload)?;
            self.relay.send(&bytes).await?;
            let mut traffic = self.traffic.lock().unwrap();
            match kind {
                Kind::Team => traffic.broadcasts += 1,
                Kind::Return => traffic.returns += 1,
                _ => unreachable!("only production output is forwarded"),
            }
        }
        Ok(())
    }

    async fn receive(&mut self, bytes: &[u8]) -> io::Result<()> {
        let Some(packet) = decode(bytes, self.session) else {
            return Ok(());
        };
        if packet.peer != self.peer {
            return Ok(());
        }
        // A connected UDP socket accepts packets only from the configured
        // gateway. State or team traffic can prove activation if the initial
        // Active packet was lost or reordered.
        let destination = match packet.kind {
            Kind::Active | Kind::Pending | Kind::Retired if packet.payload.is_empty() => None,
            Kind::State if valid_state(packet.payload) => Some(("127.0.0.1", self.ports.state)),
            Kind::Teammate { sender, sequence }
                if sender.id().is_some()
                    && sender.team == self.peer.team
                    && sender.player != self.peer.player
                    && sequence != 0
                    && valid_team(packet.payload, sender.player) =>
            {
                Some(("127.255.255.255", self.ports.team))
            }
            _ => return Ok(()),
        };
        if !self.downlink.accept(packet.kind, packet.sequence) {
            return Ok(());
        }
        if matches!(packet.kind, Kind::Pending | Kind::Retired) {
            self.active = false;
            return Ok(());
        }
        if !self.active {
            // Discard any loopback traffic still queued from private warm-up.
            let mut discard = [0; MAX_PAYLOAD];
            while self.broadcast.try_recv(&mut discard).is_ok() {}
            while self.inject.try_recv(&mut discard).is_ok() {}
            self.active = true;
        }
        if let Some(destination) = destination {
            self.inject.send_to(packet.payload, destination).await?;
            let mut traffic = self.traffic.lock().unwrap();
            match packet.kind {
                Kind::State => traffic.states += 1,
                Kind::Teammate { sender, .. } => {
                    traffic.received_by_player[usize::from(sender.player - 1)] += 1;
                }
                _ => unreachable!("only match datagrams are injected"),
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reordering_does_not_mix_state_teammates_or_retired_instances() {
        let message = |player| Kind::Teammate {
            sender: Peer {
                team: 24,
                player,
                instance: [player; 16],
            },
            sequence: 1,
        };
        let mut order = Downlink::default();
        assert!(order.accept(Kind::Pending, 1));
        assert!(order.accept(Kind::Active, 7));
        assert!(!order.accept(Kind::Pending, 2));
        assert!(order.accept(message(1), 6));
        assert!(order.accept(message(2), 5));
        assert!(order.accept(Kind::State, 4));
        assert!(!order.accept(Kind::State, 3));
        assert!(!order.accept(message(2), 5));
        assert!(order.accept(Kind::Retired, 10));
        assert!(!order.accept(message(3), 9));
        assert!(!order.accept(Kind::Active, 8));
    }
}
