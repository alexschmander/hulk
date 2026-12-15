//! Registration and viewers share a listener, never a worker's tick stream.
//! Connections cannot hold the physics mutex or queue unbounded work.
use super::{
    peer::Peer,
    wire::{Invitation, Reply, Ticket, Wire},
};
use crate::{RobotId, robot_io::Observation};
use color_eyre::eyre::{Result, bail, ensure, eyre};
use crossbeam_channel::{Receiver, Sender, bounded};
use serde::Serialize;
use simulator_protocol::{
    Build, Hello, Outcome, Request, Role, Snapshot, VERSION,
    framing::{self, MAX_COMMAND, MAX_HELLO, MAX_VIEW},
};
use std::{
    net::{TcpListener, TcpStream},
    sync::Arc,
    thread,
    time::Duration,
};
use tokio::{runtime::Runtime, sync::Semaphore, task::JoinHandle};
use uuid::Uuid;

#[derive(Clone, Debug)]
pub(super) struct Claim {
    pub id: RobotId,
    pub session: String,
    pub host: String,
    pub replace: Option<String>,
    pub build: Build,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Viewer {
    pub client: String,
    pub link: Uuid,
}

pub(super) enum Event {
    Register {
        claim: Box<Claim>,
        stream: TcpStream,
        grant: Sender<Result<Ticket, String>>,
    },
    Prepared {
        instance: String,
        result: Result<Peer, String>,
    },
    View {
        viewer: Viewer,
        request: Request,
        response: Sender<(Arc<Snapshot>, Option<Outcome>)>,
    },
    Detached(Viewer),
}

const CONNECTIONS: usize = 64;
const CONTROL_TIMEOUT: Duration = Duration::from_secs(5);

pub(super) fn listen(
    runtime: &Runtime,
    socket: TcpListener,
    invitation: Invitation,
    held: [Observation; 2],
) -> Result<(Receiver<Event>, JoinHandle<()>)> {
    let (events, rx) = bounded(128);
    socket.set_nonblocking(true)?;
    let socket = {
        let _enter = runtime.enter();
        tokio::net::TcpListener::from_std(socket)?
    };
    let admission = Arc::new(Semaphore::new(CONNECTIONS));
    let invitation = Arc::new(invitation);
    let held = Arc::new(held);
    let task = runtime.spawn(async move {
        loop {
            let Ok((socket, _)) = socket.accept().await else {
                break;
            };
            let Ok(permit) = admission.clone().try_acquire_owned() else {
                continue;
            };
            let Ok(socket) = socket.into_std() else {
                continue;
            };
            let events = events.clone();
            let invitation = invitation.clone();
            let held = held.clone();
            let _ = thread::Builder::new()
                .name("simulator-connection".into())
                .spawn(move || {
                    let _permit = permit;
                    if let Err(error) = handle(socket, events, invitation, held) {
                        eprintln!("Simulator connection: {error:#}");
                    }
                });
        }
    });
    Ok((rx, task))
}

fn handle(
    mut stream: TcpStream,
    events: Sender<Event>,
    invitation: Arc<Invitation>,
    held: Arc<[Observation; 2]>,
) -> Result<()> {
    stream.set_nonblocking(false)?;
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(CONTROL_TIMEOUT))?;
    stream.set_write_timeout(Some(Duration::from_secs(2)))?;
    let hello: Hello = framing::receive(&mut stream, MAX_HELLO)?;
    ensure!(
        hello.version == VERSION,
        "Expected protocol version {VERSION}"
    );
    match hello.role {
        Role::Manifest => framing::send(&mut stream, &*invitation, 64 * 1024)?,
        Role::Viewer { client } => {
            ensure!(Uuid::parse_str(&client).is_ok(), "Invalid viewer identity");
            let viewer = Viewer {
                client,
                link: Uuid::new_v4(),
            };
            let result = observe(&mut stream, &events, &viewer);
            let _ = events.send_timeout(Event::Detached(viewer), CONTROL_TIMEOUT);
            result?;
        }
        Role::Worker {
            session,
            id,
            host,
            replace,
            build,
        } => {
            let claim = Claim {
                id,
                session,
                host,
                replace,
                build: *build,
            };
            let (grant, answer) = bounded(1);
            events
                .send_timeout(
                    Event::Register {
                        claim: Box::new(claim.clone()),
                        stream: stream.try_clone()?,
                        grant,
                    },
                    CONTROL_TIMEOUT,
                )
                .map_err(|_| eyre!("Match busy or stopped"))?;
            let ticket = answer.recv_timeout(CONTROL_TIMEOUT)?;
            if let Ok(ticket) = &ticket {
                let instance = ticket.instance.clone();
                let result = (|| -> Result<Peer> {
                    // A reset while sending the grant is a failed attempt too.
                    // Always notify the owner once a slot has been reserved.
                    framing::send(&mut stream, &Ok::<_, String>(ticket), MAX_HELLO)?;
                    stream.set_read_timeout(Some(Duration::from_secs(40)))?;
                    let mut wire = Wire::new(stream, ticket)?;
                    wire.send(&held[usize::from(id.team.default_away())])?;
                    match wire.receive()? {
                        Reply::Ready(ready) => {
                            Peer::start(wire, ticket, *ready, claim.host, claim.build)
                        }
                        Reply::Error(message) | Reply::Failed(message, _) => bail!("{message}"),
                        _ => bail!("Worker must warm up before joining"),
                    }
                })()
                .map_err(|error| format!("{error:#}"));
                events
                    .send_timeout(Event::Prepared { instance, result }, CONTROL_TIMEOUT)
                    .map_err(|_| eyre!("Match stopped during startup"))?;
            } else {
                framing::send(&mut stream, &ticket, MAX_HELLO)?;
            }
        }
    }
    Ok(())
}

#[derive(Serialize)]
struct ViewReply<'a> {
    snapshot: &'a Snapshot,
    outcome: Option<Outcome>,
}

fn observe(stream: &mut TcpStream, events: &Sender<Event>, viewer: &Viewer) -> Result<()> {
    let mut request = Request::Poll;
    loop {
        let (response, answer) = bounded(1);
        events
            .send_timeout(
                Event::View {
                    viewer: viewer.clone(),
                    request,
                    response,
                },
                CONTROL_TIMEOUT,
            )
            .map_err(|_| eyre!("Match busy or stopped"))?;
        let (frame, outcome) = answer.recv_timeout(CONTROL_TIMEOUT)?;
        framing::send(
            stream,
            &ViewReply {
                snapshot: &frame,
                outcome,
            },
            MAX_VIEW,
        )?;
        if frame.phase == simulator_protocol::Phase::Stopped {
            return Ok(());
        }
        request = match framing::receive(stream, MAX_COMMAND) {
            Ok(request) => request,
            Err(error)
                if matches!(
                    error.kind(),
                    std::io::ErrorKind::UnexpectedEof | std::io::ErrorKind::ConnectionReset
                ) =>
            {
                return Ok(());
            }
            Err(error) => return Err(error.into()),
        };
    }
}
