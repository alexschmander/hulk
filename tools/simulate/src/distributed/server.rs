//! One independent match owner. All control mutations and roster changes run
//! here, never in a network callback. The physics worker owns the tick loop.
mod controls;
mod display;
mod roster;

use self::roster::{Attempt, Replacement};
use super::{
    compatibility,
    connections::{self, Event},
    index::Index,
    launch,
    manifest::{Manifest, Pins},
    operator::Operator,
    peer::Peer,
    wire::Invitation,
};
use crate::{
    Configuration, RefereeMode, RobotId,
    autoref::AutoRef,
    match_world::MatchWorld,
    parameters::BallParameters,
    relay::Gateway,
    simulation::{PhysicsWorker, held_pose},
    team::Team,
};
use clap::Parser;
use color_eyre::eyre::{Result, WrapErr, ensure, eyre};
use crossbeam_channel::{Receiver, RecvTimeoutError};
use ros_z::time::Clock;
use serde_json::json;
use simulator_protocol::{
    STEP_NS, Snapshot, VERSION,
    scene::{ObjectId, Pose},
};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    net::{SocketAddr, TcpListener},
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use tokio::runtime::Runtime;
use uuid::Uuid;

#[derive(Debug, Parser)]
#[command(about = "Run a headless match. Use --lan only on a trusted network.")]
struct Options {
    #[arg(long)]
    manifest: PathBuf,
    /// TCP address for registration, workers and viewers. Port 0 selects a free port.
    #[arg(long, default_value = "127.0.0.1:7600")]
    listen: SocketAddr,
    /// Host:port reachable by all participants. Required with --lan.
    #[arg(long, required_if_eq("lan", "true"))]
    advertise: Option<String>,
    /// Allow non-loopback listeners and advertised addresses.
    #[arg(long)]
    lan: bool,
    /// Port of the private TCP ROS-Z router.
    #[arg(long, default_value_t)]
    router_port: u16,
    /// Port of the private UDP worker relay.
    #[arg(long, default_value_t)]
    relay_port: u16,
    #[arg(long, default_value = "logs/distributed")]
    output: PathBuf,
    #[arg(long)]
    parameter_root: Option<PathBuf>,
}

fn identity() -> String {
    Uuid::new_v4().simple().to_string()
}

fn router(runtime: &Runtime, listen: SocketAddr) -> Result<(zenoh::Session, u16)> {
    let mut config = ros_z::config::loopback_router_config();
    config
        .insert_json5(
            "listen/endpoints",
            &json!([format!("tcp/{listen}")]).to_string(),
        )
        .map_err(|error| eyre!("{error}"))?;
    let session = runtime
        .block_on(async { zenoh::open(config).await })
        .map_err(|error| eyre!("{error}"))?;
    let locators = runtime.block_on(async { session.info().locators().await });
    let port = locators
        .iter()
        .find_map(|locator| {
            let locator = locator.to_string();
            locator
                .strip_prefix("tcp/")?
                .rsplit_once(':')?
                .1
                .parse()
                .ok()
        })
        .ok_or_else(|| eyre!("The private router has no TCP listener"))?;
    Ok((session, port))
}

pub fn run() -> Result<()> {
    let options = Options::parse();
    launch::environment()?;
    ensure!(options.listen.is_ipv4(), "The HSL gateway requires IPv4");
    ensure!(
        options.lan || options.listen.ip().is_loopback(),
        "Non-loopback listeners require --lan"
    );
    let started = Instant::now();
    let manifest = Manifest::load(&options.manifest)?;
    let configuration = manifest.configuration(options.parameter_root, None)?;
    let parameters = compatibility::world_parameters(&configuration)?;
    let field_digest = compatibility::field(&configuration)?;
    let binary = compatibility::file_digest(&std::env::current_exe()?)?;
    let clock = Clock::logical(Clock::wallclock().now());
    let origin_ns = clock.now().as_nanos();
    let session = identity();
    let directory = options.output.join(&session);
    let index = Index::new(directory.clone(), &session, &binary, origin_ns)?;
    fs::write(
        directory.join("manifest.json"),
        serde_json::to_vec_pretty(&manifest)?,
    )?;
    let socket = TcpListener::bind(options.listen).wrap_err("Binding the match service")?;
    let local = socket.local_addr()?;
    let endpoint = options.advertise.unwrap_or_else(|| local.to_string());
    let (host, port) = endpoint
        .rsplit_once(':')
        .ok_or_else(|| eyre!("Expected --advertise HOST:PORT"))?;
    let port: u16 = port.parse()?;
    let address = format!("{host}:{}", if port == 0 { local.port() } else { port });
    let advertised = launch::address(&address, options.lan)?;
    ensure!(
        advertised.is_ipv4(),
        "The advertised address must resolve to IPv4"
    );
    ensure!(
        local.ip().is_unspecified() || local.ip() == advertised.ip(),
        "The advertised address must match the listener"
    );
    let (runtime, cancelled) = launch::runtime(2)?;
    let _guard = runtime.enter();
    let (router, port) = router(&runtime, SocketAddr::new(local.ip(), options.router_port))?;
    let router_endpoint = format!("tcp/{host}:{port}");
    let mut referee = if configuration.referee == RefereeMode::Automatic {
        Some(runtime.block_on(AutoRef::new(&configuration))?)
    } else {
        None
    };
    let gateway = runtime.block_on(Gateway::bind(
        SocketAddr::new(local.ip(), options.relay_port),
        &session,
        referee.as_ref().map(AutoRef::network),
        options.lan,
    ))?;
    if let Some(referee) = &mut referee {
        referee.connect(gateway.controller_address(), clock.clone());
    }
    let relay = format!("{host}:{}", gateway.address().port());
    let dimensions = &configuration
        .field_configuration
        .as_ref()
        .unwrap()
        .dimensions;
    let held = [held_pose(dimensions, false)?, held_pose(dimensions, true)?];
    let invitation = Invitation {
        version: VERSION,
        session: session.clone(),
        manifest: manifest.clone(),
        physics_core: crate::cpu_affinity::physics_core(),
    };
    let (events, listener) = connections::listen(&runtime, socket, invitation, held)?;
    let endpoints = json!({"server":address, "session":session, "router":router_endpoint, "relay":relay, "version":VERSION});
    fs::write(
        directory.join("endpoints.json"),
        serde_json::to_vec_pretty(&endpoints)?,
    )?;
    let mut owner = Match {
        session,
        binary,
        configuration,
        field_digest,
        started,
        clock,
        origin_ns,
        referee,
        assigned: manifest.roster()?,
        pins: manifest.reference.clone(),
        manifest,
        gateway,
        router: router_endpoint,
        relay,
        ball: parameters.ball,
        ball_versions: BTreeMap::new(),
        active: BTreeMap::new(),
        pending: BTreeMap::new(),
        retiring: Vec::new(),
        replacement: None,
        deployment: None,
        pinned_teams: BTreeSet::new(),
        index,
        index_error: None,
        last_index: started,
        model: None,
        operator: Operator::default(),
        held: BTreeSet::new(),
        gesture: None,
        sequence: 0,
        revision: 0,
        startup: None,
        last_replacement: None,
        failure: None,
        stopped: false,
        last: None,
    };
    println!("{endpoints}");
    let result = owner.serve(&events, &cancelled, &router);
    listener.abort();
    let shutdown = owner.shutdown();
    runtime
        .block_on(async { router.close().await })
        .map_err(|error| eyre!("{error}"))?;
    result.and(shutdown)
}

struct Running {
    physics: PhysicsWorker,
    world: MatchWorld,
    team: Team,
}

enum Playback {
    Paused,
    Running(Option<u64>),
}

struct Gesture {
    object: ObjectId,
    original: Pose,
    resume: Playback,
}

struct Match {
    session: String,
    binary: String,
    configuration: Configuration,
    field_digest: String,
    started: Instant,
    clock: Clock,
    origin_ns: i64,
    referee: Option<AutoRef>,
    gateway: Gateway,
    router: String,
    relay: String,
    manifest: Manifest,
    assigned: BTreeMap<RobotId, String>,
    pins: Option<Pins>,
    ball: BallParameters,
    ball_versions: BTreeMap<RobotId, (u64, BallParameters)>,
    active: BTreeMap<RobotId, Peer>,
    pending: BTreeMap<RobotId, Attempt>,
    retiring: Vec<Peer>,
    replacement: Option<Replacement>,
    deployment: Option<simulator_protocol::Deployment>,
    pinned_teams: BTreeSet<simulator_protocol::TeamId>,
    index: Index,
    index_error: Option<String>,
    last_index: Instant,
    model: Option<Running>,
    operator: Operator,
    held: BTreeSet<RobotId>,
    gesture: Option<Gesture>,
    sequence: u64,
    revision: u64,
    startup: Option<Duration>,
    last_replacement: Option<Duration>,
    failure: Option<String>,
    stopped: bool,
    last: Option<Arc<Snapshot>>,
}

impl Match {
    fn tick(&self) -> u64 {
        ((self.clock.now().as_nanos() - self.origin_ns) / STEP_NS) as u64
    }

    fn serve(
        &mut self,
        events: &Receiver<Event>,
        cancelled: &AtomicBool,
        router: &zenoh::Session,
    ) -> Result<()> {
        let mut next = Instant::now();
        while !self.stopped && !cancelled.load(Ordering::Acquire) {
            if Instant::now() >= next {
                if self.operator.expired() {
                    self.detach();
                }
                if self.failure.is_none() {
                    if router.is_closed() {
                        self.fail("Private router closed".into());
                    } else if let Err(error) = self.maintain() {
                        self.fail(format!("{error:#}"));
                    }
                }
                if self.last_index.elapsed() >= Duration::from_secs(1) {
                    self.checkpoint();
                }
                self.refresh();
                next = Instant::now() + Duration::from_millis(32);
            }
            match events.recv_deadline(next) {
                Ok(Event::Register {
                    claim,
                    stream,
                    grant,
                }) => {
                    let result = self
                        .register(&claim, stream)
                        .map_err(|error| format!("{error:#}"));
                    if let Err(reason) = &result {
                        self.reject_claim(&claim, reason);
                    }
                    if let Err(crossbeam_channel::SendError(Ok(ticket))) = grant.send(result) {
                        self.prepared(
                            &ticket.instance,
                            Err("Worker left before receiving its registration".into()),
                        );
                    }
                }
                Ok(Event::Prepared { instance, result }) => self.prepared(&instance, result),
                Ok(Event::View {
                    viewer,
                    request,
                    response,
                }) => {
                    self.operator.renew(&viewer);
                    let outcome = self.command(&viewer, request);
                    if outcome.is_some() {
                        self.refresh();
                    }
                    let _ = response.send((self.last.as_ref().unwrap().clone(), outcome));
                }
                Ok(Event::Detached(viewer)) => {
                    if self.operator.owns(&viewer) {
                        self.detach();
                    }
                }
                Err(RecvTimeoutError::Disconnected) => return Err(eyre!("Match listener closed")),
                Err(RecvTimeoutError::Timeout) => (),
            }
        }
        Ok(())
    }

    fn fail(&mut self, message: String) {
        if self.failure.is_some() {
            return;
        }
        eprintln!("Match {} failed: {message}", self.session);
        self.failure = Some(message);
        // Keep the last evaluated pose, never the private integrated data
        // for an unacknowledged step. Preserve the final watchdog counters.
        if let Some(model) = &self.model {
            model.physics.interrupt();
            if let Ok(Some(frame)) = self.snapshot()
                && frame.sample_tick <= frame.tick
                && frame
                    .players
                    .iter()
                    .all(|player| player.last_tick == frame.tick)
            {
                self.last = Some(Arc::new(frame));
            }
        }
        self.retire_all();
    }

    fn retire_all(&mut self) {
        self.release_inputs();
        self.cancel_replacement();
        for (id, attempt) in std::mem::take(&mut self.pending) {
            attempt.cancel();
            self.index
                .failed(&attempt.instance, format!("Cancelled startup for {id}"));
        }
        // Dropping the physics worker interrupts its shared wait. Keep the
        // gateway and router alive until each reachable recording is drained.
        drop(self.model.take());
        for peer in self.active.values() {
            self.gateway.remove(peer.id(), &peer.name());
            peer.stop();
            self.retiring.push(peer.clone());
        }
    }

    fn checkpoint(&mut self) {
        self.index.last_acknowledged_tick = self.tick();
        for peer in self.active.values() {
            self.index.observe(peer);
        }
        self.retiring.retain(|peer| {
            // Read the terminal state before copying metadata. A peer can
            // finish concurrently with this checkpoint.
            let ended = peer.ended();
            self.index.observe(peer);
            !ended
        });
        let error = self
            .index
            .checkpoint()
            .err()
            .map(|error| format!("Recording index: {error:#}"));
        if self.index_error != error
            && let Some(message) = &error
        {
            eprintln!("{message}");
        }
        self.index_error = error;
        self.last_index = Instant::now();
    }

    fn shutdown(&mut self) -> Result<()> {
        if self.failure.is_none() {
            self.retire_all();
        }
        let deadline = Instant::now() + Duration::from_secs(12);
        while self.retiring.iter().any(|peer| !peer.ended()) && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
        self.checkpoint();
        for peer in &self.retiring {
            let error = format!(
                "No final acknowledgement for {} / {}",
                peer.id(),
                peer.name()
            );
            eprintln!("{error}");
            self.index.failed(&peer.name(), error);
        }
        self.index
            .finish()
            .wrap_err("Writing final recording index")
    }
}
