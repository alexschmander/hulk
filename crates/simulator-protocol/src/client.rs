//! A viewer never owns the session. Losing the last handle only closes its connection.
use super::{Command, Hello, Outcome, Reply, Request, Role, Snapshot, VERSION, framing::*};
use std::{
    collections::VecDeque,
    io,
    net::{TcpStream, ToSocketAddrs},
    sync::{Arc, Condvar, Mutex, Weak, mpsc},
    thread,
    time::{Duration, Instant},
};
use uuid::Uuid;

const PERIOD: Duration = Duration::from_millis(33);
const RETRY: Duration = Duration::from_millis(500);
const TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Clone)]
pub struct Client(Arc<Inner>);

struct Inner {
    id: String,
    state: Mutex<State>,
    wake: Condvar,
}

#[derive(Default)]
struct State {
    latest: Option<(Instant, Arc<Snapshot>)>,
    connection_error: Option<String>,
    command_error: Option<String>,
    last_outcome: Option<Outcome>,
    queued: VecDeque<Pending>,
    wants_lease: bool,
    lease_confirmed: bool,
    connected: bool,
}

struct Pending {
    message: Request,
    receipt: Option<mpsc::Sender<Outcome>>,
}

impl Client {
    /// Start in observer mode. Request the lease when the control panel opens.
    pub fn connect(address: String) -> Self {
        let inner = Arc::new(Inner {
            id: Uuid::new_v4().simple().to_string(),
            state: Mutex::default(),
            wake: Condvar::new(),
        });
        let owner = Arc::downgrade(&inner);
        if let Err(error) = thread::Builder::new()
            .name("simulator-view".into())
            .spawn(move || drive(address, owner))
        {
            inner.state.lock().unwrap().connection_error = Some(error.to_string());
        }
        Self(inner)
    }

    pub fn snapshot(&self) -> Option<Arc<Snapshot>> {
        self.0
            .state
            .lock()
            .unwrap()
            .latest
            .as_ref()
            .map(|(_, v)| v.clone())
    }
    pub fn age(&self) -> Option<Duration> {
        self.0
            .state
            .lock()
            .unwrap()
            .latest
            .as_ref()
            .map(|(when, _)| when.elapsed())
    }
    pub fn error(&self) -> Option<String> {
        let state = self.0.state.lock().unwrap();
        state
            .connection_error
            .clone()
            .or_else(|| state.command_error.clone())
    }
    /// The server's last acknowledged command in this session. Polls do not overwrite it.
    pub fn last_outcome(&self) -> Option<Outcome> {
        self.0.state.lock().unwrap().last_outcome.clone()
    }
    pub fn has_lease(&self) -> bool {
        self.0.state.lock().unwrap().has_lease(&self.0.id)
    }

    /// Enqueue a request without performing I/O on the UI thread. Only intermediate
    /// poses can supersede each other. A final commit is always its own command.
    pub fn send(&self, command: Command) -> Result<(), String> {
        self.queue(None, command, None)
    }

    /// Use the revision the operator actually saw, even when the network thread
    /// has already received another frame.
    pub fn send_at(&self, displayed: &Snapshot, command: Command) -> Result<(), String> {
        self.queue(Some(displayed), command, None)
    }

    /// Management jobs can share a viewer with interactive controls. Return
    /// just this request's acknowledgement, even if other commands follow.
    pub fn send_with_receipt(
        &self,
        displayed: &Snapshot,
        command: Command,
    ) -> Result<mpsc::Receiver<Outcome>, String> {
        let (sender, receiver) = mpsc::channel();
        self.queue(Some(displayed), command, Some(sender))?;
        Ok(receiver)
    }

    fn queue(
        &self,
        displayed: Option<&Snapshot>,
        command: Command,
        receipt: Option<mpsc::Sender<Outcome>>,
    ) -> Result<(), String> {
        let mut state = self.0.state.lock().unwrap();
        if receipt.is_some() && !state.connected {
            return Err("Viewer disconnected".into());
        }
        match command {
            Command::Acquire => state.wants_lease = true,
            Command::Release => state.wants_lease = false,
            _ if !state.connected => return Err("Viewer disconnected".into()),
            _ => {}
        }
        if state.connected {
            let frame = state.latest.as_ref().unwrap().1.clone();
            if !matches!(command, Command::Acquire | Command::Release)
                && !state.has_lease(&self.0.id)
            {
                return Err("Acquire the operator lease first".into());
            }
            if displayed.is_some_and(|view| view.session != frame.session) {
                return Err("The simulator session changed".into());
            }
            state.enqueue(displayed.unwrap_or(&frame), command)?.receipt = receipt;
        }
        self.0.wake.notify_one();
        Ok(())
    }
}

impl State {
    fn has_lease(&self, id: &str) -> bool {
        self.connected
            && self.lease_confirmed
            && self
                .latest
                .as_ref()
                .is_some_and(|(_, frame)| frame.operator.as_deref() == Some(id))
    }

    fn enqueue(&mut self, frame: &Snapshot, command: Command) -> Result<&mut Pending, String> {
        if matches!(
            command,
            Command::Update(_) | Command::Commit(_) | Command::Cancel
        ) && matches!(
            self.queued.back().map(|p| &p.message),
            Some(Request::Apply {
                command: Command::Update(_),
                ..
            })
        ) {
            self.queued.pop_back();
        }
        if matches!(command, Command::Release) {
            // A disappearing panel cannot leave a press or a queued edit behind.
            self.queued.clear();
        }
        if self.queued.len() >= 32 {
            return Err("Simulator command queue is full".into());
        }
        let message = Request::Apply {
            session: frame.session.clone(),
            request: Uuid::new_v4().simple().to_string(),
            revision: command.needs_revision().then_some(frame.revision),
            command,
        };
        self.queued.push_back(Pending {
            message,
            receipt: None,
        });
        Ok(self.queued.back_mut().unwrap())
    }
}

fn open(address: &str, id: &str) -> io::Result<TcpStream> {
    let mut error = io::Error::other("No simulator address");
    for addr in address.to_socket_addrs()? {
        match TcpStream::connect_timeout(&addr, TIMEOUT) {
            Ok(mut stream) => {
                stream.set_nodelay(true)?;
                stream.set_read_timeout(Some(TIMEOUT))?;
                stream.set_write_timeout(Some(TIMEOUT))?;
                send(
                    &mut stream,
                    &Hello {
                        version: VERSION,
                        role: Role::Viewer {
                            client: id.to_owned(),
                        },
                    },
                    MAX_HELLO,
                )?;
                return Ok(stream);
            }
            Err(e) => error = e,
        }
    }
    Err(error)
}

fn drive(address: String, owner: Weak<Inner>) {
    let mut pending = None;
    while let Some(inner) = owner.upgrade() {
        let id = inner.id.clone();
        drop(inner);
        let result = open(&address, &id).and_then(|stream| observe(stream, &owner, &mut pending));
        let Err(error) = result else { return };
        let Some(inner) = owner.upgrade() else { return };
        let mut state = inner.state.lock().unwrap();
        state.connected = false;
        state.connection_error = Some(format!(
            "Simulator connection lost ({error}). Reconnecting…"
        ));
        state.queued.clear();
        drop(state);
        drop(inner);
        thread::sleep(RETRY);
    }
}

fn observe(
    mut stream: TcpStream,
    owner: &Weak<Inner>,
    pending: &mut Option<Pending>,
) -> io::Result<()> {
    let mut first = true;
    let mut reacquire = false;
    loop {
        let reply: Reply = receive(&mut stream, MAX_VIEW)?;
        if let Some(scene) = &reply.snapshot.scene {
            scene.validate().map_err(io::Error::other)?;
        }
        let Some(inner) = owner.upgrade() else {
            return Ok(());
        };
        let frame = Arc::new(reply.snapshot);
        let mut state = inner.state.lock().unwrap();
        if first {
            // A reconnect never carries a request across a session boundary.
            if state
                .latest
                .as_ref()
                .is_some_and(|(_, old)| old.session != frame.session)
            {
                state.last_outcome = None;
                state.wants_lease = false;
                state.command_error =
                    Some("The simulator session changed. Acquire control again.".into());
            }
            if let Some(Request::Apply { session, .. }) = pending.as_ref().map(|p| &p.message)
                && session != &frame.session
            {
                *pending = None;
                state.command_error = Some("The simulator session changed".into());
            }
            // A lease belongs to the TCP link. An old cached Acquire outcome
            // would only confirm ownership on the disconnected socket.
            if matches!(
                pending.as_ref().map(|p| &p.message),
                Some(Request::Apply {
                    command: Command::Acquire | Command::Release,
                    ..
                })
            ) {
                *pending = None;
            }
            state.lease_confirmed = false;
            reacquire = state.wants_lease;
        } else if let Some(Request::Apply {
            request, command, ..
        }) = pending.as_ref().map(|p| &p.message)
        {
            let outcome = reply
                .outcome
                .filter(|outcome| &outcome.request == request)
                .ok_or_else(|| io::Error::other("Mismatched command acknowledgement"))?;
            if outcome.error.is_none() {
                match command {
                    Command::Acquire => {
                        state.lease_confirmed = true;
                        reacquire = false;
                    }
                    Command::Release => state.lease_confirmed = false,
                    _ => {}
                }
            }
            state.command_error = outcome.error.clone();
            if let Some(sender) = pending.take().and_then(|p| p.receipt) {
                let _ = sender.send(outcome.clone());
            }
            state.last_outcome = Some(outcome);
        }
        // A half-open old link may still be visible for one lease period.
        // Wait for it to clear before requesting control on this link.
        if reacquire && frame.operator.as_deref() != Some(&inner.id) {
            if state.wants_lease {
                state
                    .enqueue(&frame, Command::Acquire)
                    .map_err(io::Error::other)?;
            }
            reacquire = false;
        }
        state.connected = true;
        state.connection_error = None;
        state.latest = Some((Instant::now(), frame));
        if state.queued.is_empty() && pending.is_none() {
            state = inner.wake.wait_timeout(state, PERIOD).unwrap().0;
        }
        if pending.is_none() {
            *pending = state.queued.pop_front();
        }
        drop(state);
        drop(inner);
        if owner.strong_count() == 0 {
            return Ok(());
        }
        send(
            &mut stream,
            pending.as_ref().map_or(&Request::Poll, |p| &p.message),
            MAX_COMMAND,
        )?;
        first = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Phase, scene::Pose};
    use std::net::TcpListener;
    pub(crate) fn snapshot() -> Snapshot {
        Snapshot {
            server_binary: String::new(),
            session: "test".into(),
            settings: serde_json::Value::Null,
            router: String::new(),
            sequence: 0,
            tick: 0,
            sample_tick: 0,
            origin_ns: 0,
            revision: 3,
            phase: Phase::Paused,
            remaining_steps: None,
            speed: 1.,
            actual_speed: 0.,
            limiting: None,
            players: Vec::new(),
            scene: None,
            replacement: None,
            deployment: None,
            pinned_teams: Some(vec![]),
            error: None,
            metrics: Default::default(),
            operator: None,
        }
    }
    #[test]
    fn drag_is_bounded_and_the_last_pose_is_reliable() {
        let mut state = State::default();
        let frame = snapshot();
        state
            .enqueue(&frame, Command::Begin(crate::scene::ObjectId::Ball(1)))
            .unwrap();
        for index in 0..1000 {
            let mut pose = Pose::default();
            pose.position_m[0] = index as f32;
            state.enqueue(&frame, Command::Update(pose)).unwrap();
        }
        assert_eq!(state.queued.len(), 2);
        state
            .enqueue(&frame, Command::Commit(Pose::default()))
            .unwrap();
        assert_eq!(state.queued.len(), 2);
        assert!(matches!(
            state.queued.front().map(|p| &p.message),
            Some(Request::Apply {
                revision: Some(3),
                ..
            })
        ));
        assert!(matches!(
            state.queued.back().map(|p| &p.message),
            Some(Request::Apply {
                command: Command::Commit(_),
                ..
            })
        ));
    }

    #[test]
    fn reconnect_waits_for_the_previous_links_lease() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let client = Client::connect(listener.local_addr().unwrap().to_string());
        client.send(Command::Acquire).unwrap();
        let (mut socket, _) = listener.accept().unwrap();
        socket.set_read_timeout(Some(TIMEOUT)).unwrap();
        let hello: Hello = receive(&mut socket, MAX_HELLO).unwrap();
        let Role::Viewer { client: id } = hello.role else {
            panic!("expected viewer");
        };
        let mut frame = snapshot();
        // The dashboard still lists our UUID. The previous TCP link, not
        // this socket, owns the lease until its disconnect reaches the server.
        frame.operator = Some(id.clone());
        let exchange = |socket: &mut TcpStream, frame: &Snapshot, outcome| {
            send(
                socket,
                &Reply {
                    snapshot: frame.clone(),
                    outcome,
                },
                MAX_VIEW,
            )
            .unwrap();
            receive::<Request>(socket, MAX_COMMAND).unwrap()
        };
        assert!(matches!(exchange(&mut socket, &frame, None), Request::Poll));
        assert!(!client.has_lease());
        assert!(client.send(Command::Resume).is_err());
        frame.operator = None;
        let Request::Apply {
            request,
            command: Command::Acquire,
            ..
        } = exchange(&mut socket, &frame, None)
        else {
            panic!("did not reacquire after the old connection expired");
        };
        assert!(!client.has_lease());
        frame.operator = Some(id);
        let outcome = Outcome {
            request,
            tick: 0,
            revision: frame.revision,
            error: None,
        };
        assert!(matches!(
            exchange(&mut socket, &frame, Some(outcome)),
            Request::Poll
        ));
        assert!(client.has_lease());

        // A toolbar action on this viewer must not complete the management job.
        client.send(Command::Pause).unwrap();
        let receipt = client.send_with_receipt(&frame, Command::Resume).unwrap();
        let mut message = exchange(&mut socket, &frame, None);
        for tick in 1..=2 {
            let Request::Apply { request, .. } = message else {
                panic!("expected a queued command");
            };
            let outcome = Outcome {
                request: request.clone(),
                tick,
                revision: frame.revision,
                error: None,
            };
            message = exchange(&mut socket, &frame, Some(outcome));
            if tick == 1 {
                assert!(matches!(receipt.try_recv(), Err(mpsc::TryRecvError::Empty)));
            } else {
                assert_eq!(receipt.recv_timeout(TIMEOUT).unwrap().request, request);
            }
        }
    }
}
