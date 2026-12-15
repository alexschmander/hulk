//! The backend end of one worker socket, with a bounded mailbox and one
//! outstanding physics request. No physics or GUI code does network I/O.
use super::{
    metrics::Histogram,
    wire::{Health, Ready, Reply, Request, Ticket, Wire},
};
use crate::{
    RobotId,
    exchange::{Step, StepResult},
    parameters::BallParameters,
};
use color_eyre::eyre::{Result, bail, ensure, eyre};
use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, bounded};
use simulator_protocol::{Build, Input, PayloadSizes, PlayerMetrics, worker::Recording};
use std::{
    net::SocketAddr,
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use uuid::Uuid;

pub(super) struct Response {
    pub received: Instant,
    sample: StepResult,
    socket: Duration,
    codec_ns: u64,
    sent_bytes: u64,
    received_bytes: u64,
}

#[derive(Default)]
struct Timing {
    round_trip: Histogram,
    socket: Histogram,
    publication: Histogram,
    estimate_wait: Histogram,
    sdk_wait: Histogram,
    command_age: Histogram,
    codec: Histogram,
    sent: Histogram,
    received: Histogram,
    limiting_ticks: u64,
}

fn sizes(histogram: &Histogram) -> (u64, PayloadSizes) {
    let d = histogram.snapshot();
    (
        d.total_ns,
        PayloadSizes {
            p50_bytes: d.p50_ns,
            p95_bytes: d.p95_ns,
            p99_bytes: d.p99_ns,
            p999_bytes: d.p999_ns,
            max_bytes: d.max_ns,
        },
    )
}

struct HealthState {
    health: Mutex<Health>,
    failure: Mutex<Option<String>>,
    finalized: Mutex<Option<Recording>>,
    stopping: AtomicBool,
    ended: AtomicBool,
}

enum Work {
    Sample(Box<Step>),
    Input(Input, Option<Sender<Result<(), String>>>),
    Ball(u64, BallParameters, Sender<Result<(), String>>),
    Stop,
}

#[derive(Clone)]
pub(crate) struct Peer(Arc<Inner>);

struct Inner {
    id: RobotId,
    instance: Uuid,
    host: String,
    build: Build,
    address: SocketAddr,
    latest: Arc<HealthState>,
    accepted: Arc<Mutex<StepResult>>,
    timing: Mutex<Timing>,
    tx: Sender<Work>,
    rx: Receiver<Result<Response, String>>,
    pending: AtomicBool,
}

impl Peer {
    pub(super) fn start(
        wire: Wire,
        ticket: &Ticket,
        ready: Ready,
        host: String,
        build: Build,
    ) -> Result<Self> {
        let id = ticket.id;
        let instance = Uuid::parse_str(&ticket.instance)?;
        ready
            .initial
            .validate(ticket.tick, ticket.clock()?, None, false)
            .map_err(|error| eyre!(error))?;
        ensure!(
            ready.port != 0 && ready.health.status.clock_ns == ticket.clock()?,
            "Invalid startup port or clock for {id}"
        );
        ensure!(
            ready.health.status.primary == "Initial",
            "{id} not in Initial"
        );
        ready.health.status.validate().map_err(|e| eyre!(e))?;
        ensure!(
            ready.health.ball.1 == ticket.ball,
            "Worker {id} did not bind the shared ball settings"
        );
        let address = SocketAddr::new(wire.stream().peer_addr()?.ip(), ready.port);
        let latest = Arc::new(HealthState {
            health: Mutex::new(ready.health),
            failure: Mutex::new(None),
            finalized: Mutex::new(None),
            stopping: AtomicBool::new(false),
            ended: AtomicBool::new(false),
        });
        let accepted = Arc::new(Mutex::new(ready.initial));
        let (tx, work) = bounded(16);
        let (answers, rx) = bounded(1);
        let inner = Inner {
            id,
            instance,
            host,
            build,
            address,
            latest: latest.clone(),
            accepted: accepted.clone(),
            timing: Mutex::default(),
            tx,
            rx,
            pending: AtomicBool::new(false),
        };
        thread::Builder::new()
            .name(format!("tick-{id}"))
            .spawn(move || {
                crate::cpu_affinity::worker();
                if let Err(error) = serve(wire, &latest, &accepted, work, &answers) {
                    let message = format!("{error:#}");
                    *latest.failure.lock().unwrap() = Some(message.clone());
                    let _ = answers.try_send(Err(message));
                }
                latest.ended.store(true, Ordering::Release);
            })?;
        Ok(Self(Arc::new(inner)))
    }

    pub fn id(&self) -> RobotId {
        self.0.id
    }
    pub fn instance(&self) -> Uuid {
        self.0.instance
    }
    pub fn name(&self) -> String {
        self.0.instance.simple().to_string()
    }
    pub fn host(&self) -> &str {
        &self.0.host
    }
    pub fn build(&self) -> &Build {
        &self.0.build
    }
    pub fn address(&self) -> SocketAddr {
        self.0.address
    }
    pub fn accepted(&self) -> MutexGuard<'_, StepResult> {
        self.0.accepted.lock().unwrap()
    }
    pub(super) fn health(&self) -> MutexGuard<'_, Health> {
        self.0.latest.health.lock().unwrap()
    }
    pub fn failure(&self) -> Option<String> {
        self.0.latest.failure.lock().unwrap().clone()
    }
    pub fn finalized(&self) -> Option<Recording> {
        self.0.latest.finalized.lock().unwrap().clone()
    }
    pub fn ended(&self) -> bool {
        self.0.latest.ended.load(Ordering::Acquire)
    }
    pub(super) fn vacate(&self, message: String) {
        self.0.latest.failure.lock().unwrap().get_or_insert(message);
        self.stop();
    }
    pub fn stop(&self) {
        self.0.latest.stopping.store(true, Ordering::Release);
        let _ = self.0.tx.try_send(Work::Stop);
    }

    /// Referee events are queued immediately before the corresponding sample.
    pub fn input(&self, input: Input) -> Result<()> {
        self.0
            .tx
            .try_send(Work::Input(input, None))
            .map_err(|e| eyre!("{} input: {e}", self.id()))
    }
    pub fn input_confirmed(&self, input: Input) -> Result<()> {
        let (tx, rx) = bounded(1);
        self.0
            .tx
            .try_send(Work::Input(input, Some(tx)))
            .map_err(|e| eyre!("{} input: {e}", self.id()))?;
        rx.recv_timeout(Duration::from_millis(250))?
            .map_err(|message| eyre!(message))
    }
    pub(super) fn mirror_ball(&self, revision: u64, value: BallParameters) -> Result<()> {
        let (tx, rx) = bounded(1);
        self.0
            .tx
            .try_send(Work::Ball(revision, value, tx))
            .map_err(|e| eyre!("{} ball edit: {e}", self.id()))?;
        rx.recv_timeout(Duration::from_millis(250))?
            .map_err(|message| eyre!(message))
    }
    pub(super) fn submit(&self, step: Step) -> Result<(), String> {
        if self.0.pending.swap(true, Ordering::AcqRel) {
            return Err("Previous step still in flight".into());
        }
        self.0
            .tx
            .try_send(Work::Sample(Box::new(step)))
            .map_err(|e| format!("Worker unavailable: {e}"))
    }
    pub(super) fn wait(
        &self,
        sent: Instant,
        timeout: Duration,
        stopped: &AtomicBool,
    ) -> Result<Response, String> {
        let deadline = sent + timeout;
        let expired = || format!("{} ms shared step deadline exceeded", timeout.as_millis());
        loop {
            if stopped.load(Ordering::Acquire) {
                return Err("Match stopped".into());
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            match self
                .0
                .rx
                .recv_timeout(remaining.min(Duration::from_millis(2)))
            {
                Ok(Ok(response)) if response.received > deadline => return Err(expired()),
                Ok(result) => return result,
                Err(RecvTimeoutError::Disconnected) => {
                    return Err(self
                        .failure()
                        .unwrap_or_else(|| "Worker disconnected".into()));
                }
                Err(RecvTimeoutError::Timeout) if Instant::now() >= deadline => {
                    return Err(expired());
                }
                Err(RecvTimeoutError::Timeout) => {}
            }
        }
    }

    pub(super) fn accept(&self, response: Response, sent: Instant, advanced: bool, limiting: bool) {
        let step = response.sample;
        if advanced {
            let mut t = self.0.timing.lock().unwrap();
            t.round_trip
                .record(response.received.saturating_duration_since(sent));
            t.socket.record(response.socket);
            t.publication.add(step.publication_ns);
            t.estimate_wait.add(step.estimate_wait_ns);
            t.sdk_wait.add(step.wait_ns);
            t.codec.add(response.codec_ns);
            if step.control.command.is_some() {
                t.command_age
                    .add((step.clock_ns - step.control.received_ns) as u64);
            }
            t.sent.add(response.sent_bytes);
            t.received.add(response.received_bytes);
            t.limiting_ticks += u64::from(limiting);
        }
        *self.0.accepted.lock().unwrap() = step;
        self.0.pending.store(false, Ordering::Release);
    }

    /// Capture the last acknowledged command under the same world lock as
    /// the scene. The low-rate histograms can be computed after unlocking.
    pub(super) fn control_metrics(&self) -> (u64, PlayerMetrics) {
        let accepted = self.accepted();
        (
            accepted.tick,
            PlayerMetrics {
                last_sequence: accepted.control.command_sequence(),
                last_generation: accepted.control.generation,
                last_motor_tick: accepted.control.command.as_ref().map(|_| accepted.tick),
                ..Default::default()
            },
        )
    }

    pub(super) fn metrics(&self, control: PlayerMetrics) -> PlayerMetrics {
        let t = self.0.timing.lock().unwrap();
        let (sent_bytes, observation_sizes) = sizes(&t.sent);
        let (received_bytes, result_sizes) = sizes(&t.received);
        PlayerMetrics {
            round_trip: t.round_trip.snapshot(),
            socket: t.socket.snapshot(),
            publication: t.publication.snapshot(),
            estimate_wait: t.estimate_wait.snapshot(),
            sdk_wait: t.sdk_wait.snapshot(),
            command_age: t.command_age.snapshot(),
            codec: t.codec.snapshot(),
            sent_bytes,
            received_bytes,
            observation_sizes,
            result_sizes,
            limiting_ticks: t.limiting_ticks,
            process: self.health().process.clone(),
            ..control
        }
    }
    pub fn reset_metrics(&self) {
        *self.0.timing.lock().unwrap() = Timing::default();
    }
}

fn update(latest: &HealthState, health: Health) -> Result<()> {
    health.status.validate().map_err(|error| eyre!(error))?;
    health.ball.1.validate().map_err(|error| eyre!(error))?;
    *latest.health.lock().unwrap() = health;
    Ok(())
}

fn serve(
    mut wire: Wire,
    latest: &HealthState,
    accepted: &Mutex<StepResult>,
    work: Receiver<Work>,
    answers: &Sender<Result<Response, String>>,
) -> Result<()> {
    wire.stream()
        .set_read_timeout(Some(super::STEP_TIMEOUT + Duration::from_secs(1)))?;
    loop {
        let next = if latest.stopping.load(Ordering::Acquire) {
            Ok(Work::Stop)
        } else {
            work.recv_timeout(Duration::from_millis(50))
        };
        let (request, confirmation) = match next {
            Ok(Work::Sample(step)) => (Request::Step(step), None),
            Ok(Work::Input(input, confirm)) => (Request::Input(input), confirm),
            Ok(Work::Ball(revision, value, confirm)) => {
                (Request::Ball { revision, value }, Some(confirm))
            }
            Ok(Work::Stop) | Err(RecvTimeoutError::Disconnected) => {
                wire.stream()
                    .set_read_timeout(Some(Duration::from_secs(10)))?;
                (Request::Stop, None)
            }
            Err(RecvTimeoutError::Timeout) => (Request::Heartbeat, None),
        };
        wire.next();
        let sending = Instant::now();
        wire.send(&request)?;
        let reply: Reply = wire.receive()?;
        let received = Instant::now();
        match (request, reply) {
            (Request::Step(step), Reply::Result(result, health)) => {
                result
                    .validate(
                        step.tick,
                        step.next_ns,
                        Some(&accepted.lock().unwrap().control),
                        step.capture_ns != step.next_ns,
                    )
                    .map_err(|error| eyre!(error))?;
                if let Some(health) = health {
                    update(latest, *health)?;
                }
                answers
                    .try_send(Ok(Response {
                        received,
                        socket: received
                            .duration_since(sending)
                            .saturating_sub(Duration::from_nanos(wire.codec_ns)),
                        sample: result,
                        codec_ns: wire.codec_ns,
                        sent_bytes: wire.sent,
                        received_bytes: wire.received,
                    }))
                    .map_err(|_| eyre!("Unexpected outstanding reply"))?;
            }
            (
                Request::Input(_) | Request::Heartbeat | Request::Ball { .. },
                Reply::Status(health),
            ) => {
                update(latest, *health)?;
                if let Some(done) = confirmation {
                    let _ = done.try_send(Ok(()));
                }
            }
            (Request::Stop, Reply::Stopped(recording)) => {
                recording.validate().map_err(|error| eyre!(error))?;
                *latest.finalized.lock().unwrap() = Some(recording);
                return Ok(());
            }
            (_, Reply::Failed(message, recording)) => {
                recording.validate().map_err(|error| eyre!(error))?;
                *latest.finalized.lock().unwrap() = Some(recording);
                bail!("{message}");
            }
            (Request::Input(_) | Request::Ball { .. }, Reply::Error(message))
                if confirmation.is_some() =>
            {
                let _ = confirmation.unwrap().try_send(Err(message));
            }
            (_, Reply::Error(message)) => bail!("{message}"),
            _ => bail!("Unexpected reply for worker request"),
        }
    }
}
