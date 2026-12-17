//! Robot-side registration, bounded bootstrap, and one process per player.
use super::{
    compatibility, launch,
    manifest::Manifest,
    metrics,
    wire::{Health, Invitation, Ready, Reply, Request, Ticket, Wire},
};
use crate::{
    RobotId,
    exchange::Status,
    relay::Adapter,
    robot_io::Observation,
    robotics::RobotSettings,
    worker::{STARTUP_WARMUP, Worker},
};
use clap::Parser;
use color_eyre::eyre::{Result, WrapErr, bail, ensure, eyre};
use ros_z::time::{Clock, Time};
use simulator_protocol::{
    Hello, Role, VERSION,
    framing::{self, MAX_HELLO},
    robot_id, robot_namespace,
};
use std::{
    fs, io,
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    process::{Child, Command},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use uuid::Uuid;

#[derive(Debug, Parser)]
#[command(about = "Run a K1 worker, or all assigned children on one trusted host")]
struct Options {
    /// Match service address, not the Zenoh endpoint.
    #[arg(long, required_unless_present = "fingerprint")]
    server: Option<String>,
    /// Print the [reference] pins for a manifest and exit without joining.
    #[arg(long, value_name = "MANIFEST", conflicts_with_all = ["server", "host", "robot"])]
    fingerprint: Option<PathBuf>,
    /// Host assignment in the match manifest. Starts one process per player.
    #[arg(long, required_unless_present_any = ["robot", "fingerprint"])]
    host: Option<String>,
    /// Direct single-player launch, e.g. /hulks/3 or /opponents/2.
    #[arg(long)]
    robot: Option<String>,
    /// Single-use replacement ID issued at a paused match boundary.
    #[arg(long, requires = "robot")]
    replace: Option<String>,
    /// Disable automatic L3 cache grouping. Keep the physics core reservation.
    #[arg(long)]
    no_cpu_grouping: bool,
    /// Allow non-loopback connections on a trusted LAN only.
    #[arg(long)]
    lan: bool,
    #[arg(long)]
    parameter_root: Option<PathBuf>,
    #[arg(long)]
    model_directory: Option<PathBuf>,
    /// Worker-local recording root. Each attempt gets a separate directory.
    #[arg(long, default_value = "logs/distributed")]
    output: PathBuf,
}

pub fn run() -> Result<()> {
    let options = Options::parse();
    if let Some(path) = &options.fingerprint {
        let configuration =
            Manifest::load(path)?.configuration(options.parameter_root, options.model_directory)?;
        let build = compatibility::build(&configuration)?;
        println!(
            "[reference]\nbinary = \"{}\"\nmodels = \"{}\"",
            build.binary, build.models
        );
        return Ok(());
    }
    launch::environment()?;
    let address = launch::address(options.server.as_deref().unwrap(), options.lan)?;
    let mut discovery = connect(address, Role::Manifest)?;
    let invite: Invitation = framing::receive(&mut discovery, 64 * 1024)?;
    drop(discovery);
    ensure!(invite.version == VERSION, "Unsupported server version");
    Uuid::parse_str(&invite.session)?;
    let roster = invite.manifest.roster()?;
    let Some(name) = options.robot.as_ref() else {
        let host = options.host.as_ref().unwrap();
        let assignments = invite
            .manifest
            .placement
            .get(host)
            .ok_or_else(|| eyre!("No assignments for host {host}"))?;
        let (_runtime, cancelled) = launch::runtime(1)?;
        return supervise(&options, assignments, &cancelled);
    };
    let id = robot_id(name).ok_or_else(|| eyre!("Invalid robot namespace {name}"))?;
    let assigned = roster
        .get(&id)
        .ok_or_else(|| eyre!("Player {id} is not in this roster"))?;
    let host = options.host.as_ref().unwrap_or(assigned).clone();
    ensure!(
        options.replace.is_some() || &host == assigned,
        "Player {id} is reserved for {assigned}"
    );
    // Each child applies placement before creating any runtime threads.
    // Keep cache placement on a redeploy to the same group. A manual takeover
    // without an explicit host, or a move, has no known local roster.
    let moved = options.replace.is_some() && options.host.as_ref() != Some(assigned);
    let slot = if options.no_cpu_grouping || moved {
        None
    } else {
        let names = &invite.manifest.placement[assigned];
        names
            .iter()
            .position(|name| robot_id(name) == Some(id))
            .map(|index| (index, names.len()))
    };
    crate::cpu_affinity::standalone_worker(invite.physics_core.as_ref(), slot);
    let (runtime, cancelled) = launch::runtime(1)?;
    let mut configuration = invite
        .manifest
        .configuration(options.parameter_root, options.model_directory)?;
    configuration.namespace = robot_namespace(id);
    let build = compatibility::build(&configuration)?;
    let mut socket = connect(
        address,
        Role::Worker {
            session: invite.session.clone(),
            id,
            host,
            replace: options.replace,
            build: Box::new(build.clone()),
        },
    )?;
    let answer: Result<Ticket, String> = framing::receive(&mut socket, MAX_HELLO)?;
    let ticket = answer.map_err(|reason| eyre!("Registration rejected: {reason}"))?;
    ensure!(
        ticket.session == invite.session && ticket.id == id,
        "Wrong session or player assignment"
    );
    let instance = Uuid::parse_str(&ticket.instance)?.simple().to_string();
    ensure!(instance == ticket.instance, "Noncanonical instance ID");
    let target_ns = ticket.clock()?;
    let relay = launch::address(&ticket.relay, options.lan)?;
    let router = ticket
        .router
        .strip_prefix("tcp/")
        .ok_or_else(|| eyre!("Expected TCP Zenoh router"))?;
    launch::address(router, options.lan)?;
    configuration.router = Some(ticket.router.clone());
    let mut wire = Wire::new(socket, &ticket)?;
    let held: Observation = wire.receive()?;
    let directory = options
        .output
        .join(&ticket.session)
        .join(id.to_string())
        .join(&instance);
    let bootstrap = || -> Result<(Worker, Adapter)> {
        fs::create_dir_all(&directory).wrap_err_with(|| {
            format!("Cannot create recording directory {}", directory.display())
        })?;
        fs::File::options()
            .create_new(true)
            .write(true)
            .open(directory.join("build.json"))
            .and_then(|file| {
                serde_json::to_writer_pretty(file, &build).map_err(io::Error::other)
            })?;
        fs::write(
            directory.join("assignment.json"),
            serde_json::to_vec_pretty(&ticket)?,
        )?;
        let adapter = runtime.block_on(Adapter::connect(relay, &ticket.session, id, &instance))?;
        let settings = RobotSettings {
            step_timeout: Some(super::STEP_TIMEOUT),
            shared_ball: Some(ticket.ball.clone()),
            clock: Clock::logical(Time::from_nanos(target_ns) - STARTUP_WARMUP),
            scope: simulator_protocol::scope(id, &instance),
            player: player_number(id),
            default_away: id.team.default_away(),
            ports: adapter.ports,
            lease: None,
            recording_directory: directory.clone(),
        };
        let worker = Worker::start(
            runtime.handle(),
            configuration,
            settings,
            target_ns,
            &held,
            &cancelled,
        )?;
        Ok((worker, adapter))
    };
    let result = watch_bootstrap(wire.stream(), cancelled.clone(), bootstrap);
    let (mut worker, adapter) = match result {
        Ok(value) => value,
        Err(error) => {
            let _ = wire.send(&Reply::Error(format!("Worker {id} startup: {error:#}")));
            return Err(error);
        }
    };
    let result = session(&ticket, &mut wire, &mut worker, &adapter, &cancelled);
    let mut final_recording = worker.finish();
    // Even a full worker disk must not turn the final acknowledgement into
    // a generic socket disconnect. The server still has its own index.
    let segment = directory.join("segment.json");
    if let Err(error) = serde_json::to_vec_pretty(&final_recording)
        .map_err(io::Error::other)
        .and_then(|bytes| fs::write(&segment, bytes))
    {
        let detail = format!("Writing {}: {error}", segment.display());
        eprintln!("{detail}");
        final_recording.complete = false;
        final_recording.error = Some(match final_recording.error {
            Some(previous) => format!("{previous}. {detail}"),
            None => detail,
        });
    }
    drop(adapter);
    if let Err(error) = result {
        let _ = wire.send(&Reply::Failed(
            format!("Worker {id}: {error:#}"),
            final_recording,
        ));
        if cancelled.load(Ordering::Acquire) {
            return Ok(());
        }
        return Err(error);
    }
    wire.send(&Reply::Stopped(final_recording))?;
    Ok(())
}

fn player_number(id: RobotId) -> hsl_network_messages::PlayerNumber {
    use hsl_network_messages::PlayerNumber::*;
    [One, Two, Three, Four, Five][usize::from(id.number - 1)]
}

fn connect(address: SocketAddr, role: Role) -> Result<TcpStream> {
    let mut socket = TcpStream::connect_timeout(&address, Duration::from_secs(5))
        .wrap_err_with(|| format!("Connecting to simulator {address}"))?;
    socket.set_nodelay(true)?;
    socket.set_read_timeout(Some(Duration::from_secs(5)))?;
    socket.set_write_timeout(Some(Duration::from_secs(2)))?;
    framing::send(
        &mut socket,
        &Hello {
            version: VERSION,
            role,
        },
        MAX_HELLO,
    )?;
    Ok(socket)
}

/// No requests can arrive between delivery of the held pose and Ready. Detect
/// cancellation even while the production stack is catching up on its private clock.
fn watch_bootstrap<T>(
    socket: &TcpStream,
    cancelled: Arc<AtomicBool>,
    run: impl FnOnce() -> Result<T>,
) -> Result<T> {
    let done = AtomicBool::new(false);
    socket.set_read_timeout(Some(Duration::from_millis(50)))?;
    let value = thread::scope(|scope| {
        scope.spawn(|| {
            while !done.load(Ordering::Acquire) {
                match socket.peek(&mut [0]) {
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock
                                | io::ErrorKind::TimedOut
                                | io::ErrorKind::Interrupted
                        ) => {}
                    _ => {
                        cancelled.store(true, Ordering::Release);
                        break;
                    }
                }
            }
        });
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(run));
        done.store(true, Ordering::Release);
        result.map_err(|_| eyre!("Robot startup panicked"))?
    });
    socket.set_read_timeout(Some(Duration::from_secs(4)))?;
    value
}

fn session(
    ticket: &Ticket,
    wire: &mut Wire,
    worker: &mut Worker,
    adapter: &Adapter,
    stopped: &AtomicBool,
) -> Result<()> {
    let mut process = metrics::process();
    let mut measured = Instant::now();
    let mut health = |worker: &mut Worker| -> Result<Health> {
        if let Some(error) = adapter.poll() {
            bail!("{error}")
        }
        if measured.elapsed() >= Duration::from_millis(250) {
            process = metrics::process();
            measured = Instant::now();
        }
        let mut status: Status = worker.status()?;
        status.udp = adapter.traffic();
        Ok(Health {
            status,
            process: process.clone(),
            ball: worker.ball_parameters(),
        })
    };
    let initial = worker.initial(ticket.tick)?;
    let status = health(worker)?;
    wire.send(&Reply::Ready(Box::new(Ready {
        initial,
        health: status,
        port: adapter.address().port(),
    })))?;
    let mut published = Instant::now();
    loop {
        ensure!(!stopped.load(Ordering::Acquire), "Interrupted");
        wire.next();
        let reply = match wire.receive::<Request>()? {
            Request::Step(step) => {
                let result = worker.step(*step, stopped)?;
                let status = if published.elapsed() >= Duration::from_millis(50) {
                    published = Instant::now();
                    Some(Box::new(health(worker)?))
                } else {
                    None
                };
                Reply::Result(result, status)
            }
            Request::Heartbeat => Reply::Status(Box::new(health(worker)?)),
            Request::Input(input) => match worker.input(input) {
                Ok(()) => Reply::Status(Box::new(health(worker)?)),
                Err(error) => Reply::Error(error.to_string()),
            },
            Request::Ball { revision, value } => match worker.update_ball(revision, value) {
                Ok(()) => Reply::Status(Box::new(health(worker)?)),
                Err(error) => Reply::Error(error.to_string()),
            },
            Request::Stop => return Ok(()),
        };
        wire.send(&reply)?;
    }
}

fn supervise(options: &Options, assignments: &[String], cancelled: &AtomicBool) -> Result<()> {
    let executable = std::env::current_exe()?;
    let mut children = Vec::new();
    let result = (|| -> Result<()> {
        for name in assignments {
            let mut command = Command::new(&executable);
            command.args([
                "--server",
                options.server.as_deref().unwrap(),
                "--robot",
                name,
                "--host",
                options.host.as_ref().unwrap(),
            ]);
            command.arg("--output").arg(&options.output);
            if options.no_cpu_grouping {
                command.arg("--no-cpu-grouping");
            }
            if options.lan {
                command.arg("--lan");
            }
            if let Some(path) = &options.parameter_root {
                command.arg("--parameter-root").arg(path);
            }
            if let Some(path) = &options.model_directory {
                command.arg("--model-directory").arg(path);
            }
            children.push((name, command.spawn()?));
        }
        let mut failed = Vec::new();
        // A retired child may exit while its peers remain active for hours.
        while !children.is_empty() && !cancelled.load(Ordering::Acquire) {
            let mut i = 0;
            while i < children.len() {
                if let Some(status) = children[i].1.try_wait()? {
                    let (name, _) = children.swap_remove(i);
                    if !status.success() {
                        eprintln!("Worker {name} exited with {status}");
                        failed.push(name.as_str());
                    }
                } else {
                    i += 1;
                }
            }
            thread::sleep(Duration::from_millis(50));
        }
        ensure!(
            failed.is_empty(),
            "These workers exited abnormally: {}",
            failed.join(", ")
        );
        Ok(())
    })();
    shutdown(children.into_iter().map(|(_, child)| child).collect());
    result
}

fn shutdown(mut children: Vec<Child>) {
    #[cfg(target_os = "linux")]
    for child in &mut children {
        // SAFETY: this PID belongs to an unreaped direct child.
        unsafe {
            nix::libc::kill(child.id() as i32, nix::libc::SIGTERM);
        }
    }
    let deadline = Instant::now() + Duration::from_secs(12);
    for mut child in children {
        while child.try_wait().is_ok_and(|status| status.is_none()) && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(50));
        }
        if child.try_wait().is_ok_and(|status| status.is_none()) {
            let _ = child.kill();
        }
        let _ = child.wait();
    }
}
