//! Dedicated, strictly sequenced worker connection. There is one outstanding
//! request per stream. A reconnect always means a new execution instance.
use super::manifest::Manifest;
use crate::{
    RobotId,
    exchange::{Step, StepResult},
    parameters::BallParameters,
};
use bincode::Options;
use color_eyre::eyre::{Result, ensure};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use simulator_protocol::{
    Input, Process, STEP_NS, VERSION,
    framing::{self, MAX_TICK},
    worker::{Recording, Status},
};
use std::{io::Write, net::TcpStream, time::Instant};
use uuid::Uuid;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct Invitation {
    pub version: u32,
    pub session: String,
    pub manifest: Manifest,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physics_core: Option<crate::cpu_affinity::PhysicsCore>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct Ticket {
    pub session: String,
    pub instance: String,
    pub id: RobotId,
    pub tick: u64,
    pub origin_ns: i64,
    pub router: String,
    pub relay: String,
    pub ball: BallParameters,
}

impl Ticket {
    pub fn clock(&self) -> Result<i64> {
        let clock = i128::from(self.origin_ns) + i128::from(self.tick) * i128::from(STEP_NS);
        ensure!(
            self.origin_ns > 20_000_000_000 && clock < i128::from(i64::MAX),
            "Invalid join time"
        );
        Ok(clock as i64)
    }
}

#[derive(Debug, Serialize, Deserialize)]
pub(super) enum Request {
    Step(Box<Step>),
    Input(Input),
    Heartbeat,
    Stop,
    Ball {
        revision: u64,
        value: BallParameters,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct Health {
    pub status: Status,
    pub process: Process,
    pub ball: (u64, BallParameters),
}

#[derive(Debug, Serialize, Deserialize)]
pub(super) struct Ready {
    pub initial: StepResult,
    pub health: Health,
    pub port: u16,
}

#[derive(Debug, Serialize, Deserialize)]
pub(super) enum Reply {
    Ready(Box<Ready>),
    Result(StepResult, Option<Box<Health>>),
    Status(Box<Health>),
    Stopped(Recording),
    Error(String),
    /// The stack could not complete its request, but the recorder drained.
    Failed(String, Recording),
}

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
struct Header {
    version: u32,
    session: [u8; 16],
    instance: [u8; 16],
    id: RobotId,
    number: u64,
}

pub(super) struct Wire {
    stream: TcpStream,
    header: Header,
    buffer: Vec<u8>,
    pub sent: u64,
    pub received: u64,
    pub codec_ns: u64,
}

fn codec() -> impl Options {
    bincode::DefaultOptions::new()
        .with_fixint_encoding()
        .with_limit(MAX_TICK as u64)
        .reject_trailing_bytes()
}

impl Wire {
    pub fn new(stream: TcpStream, ticket: &Ticket) -> Result<Self> {
        stream.set_nodelay(true)?;
        Ok(Self {
            stream,
            header: Header {
                version: VERSION,
                session: *Uuid::parse_str(&ticket.session)?.as_bytes(),
                instance: *Uuid::parse_str(&ticket.instance)?.as_bytes(),
                id: ticket.id,
                number: 0,
            },
            buffer: Vec::with_capacity(4096),
            sent: 0,
            received: 0,
            codec_ns: 0,
        })
    }

    pub fn stream(&self) -> &TcpStream {
        &self.stream
    }
    pub fn next(&mut self) {
        self.header.number += 1;
        self.sent = 0;
        self.received = 0;
        self.codec_ns = 0;
    }
    pub fn send(&mut self, value: &impl Serialize) -> Result<()> {
        let start = Instant::now();
        self.buffer.clear();
        // Submit prefix and payload together. Two small writes with TCP_NODELAY
        // can cost an extra packet on every 2 ms exchange.
        self.buffer.extend_from_slice(&[0; 4]);
        codec().serialize_into(&mut self.buffer, &(self.header, value))?;
        let len = self.buffer.len() - 4;
        ensure!(len <= MAX_TICK, "Worker frame exceeds maximum size");
        self.buffer[..4].copy_from_slice(&(len as u32).to_be_bytes());
        self.codec_ns += start.elapsed().as_nanos() as u64;
        self.stream.write_all(&self.buffer)?;
        self.sent += self.buffer.len() as u64;
        Ok(())
    }
    pub fn receive<T: DeserializeOwned>(&mut self) -> Result<T> {
        framing::read(&mut self.stream, &mut self.buffer, MAX_TICK)?;
        self.received += (self.buffer.len() + 4) as u64;
        let start = Instant::now();
        let (header, value): (Header, T) = codec().deserialize(&self.buffer)?;
        ensure!(
            header == self.header,
            "Wrong protocol, session, instance, player or packet sequence"
        );
        self.codec_ns += start.elapsed().as_nanos() as u64;
        Ok(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{net::TcpListener, time::Duration};

    #[test]
    fn streams_are_instance_and_sequence_bound() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let (server, _) = listener.accept().unwrap();
        server
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let ticket = Ticket {
            session: Uuid::new_v4().to_string(),
            instance: Uuid::new_v4().to_string(),
            id: RobotId::FIRST,
            tick: 0,
            origin_ns: 30_000_000_000,
            router: String::new(),
            relay: String::new(),
            ball: json5::from_str::<crate::parameters::SimulatorParameters>(include_str!(
                "../../parameters/simulator.json5"
            ))
            .unwrap()
            .ball,
        };
        let mut a = Wire::new(client, &ticket).unwrap();
        let mut b = Wire::new(server, &ticket).unwrap();
        a.send(&Request::Heartbeat).unwrap();
        assert!(matches!(b.receive().unwrap(), Request::Heartbeat));
        b.next();
        a.send(&Request::Stop).unwrap();
        assert!(b.receive::<Request>().is_err());
        a.next();
        for change in 0..4 {
            a.header = b.header;
            match change {
                0 => a.header.id.number = 2,
                1 => a.header.session[0] ^= 1,
                2 => a.header.instance[2] ^= 4,
                _ => a.header.version += 1,
            }
            a.send(&Request::Stop).unwrap();
            assert!(b.receive::<Request>().is_err());
        }
    }
}
