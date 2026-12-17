//! Operations in one dedicated workspace. Never signal a process solely by PID.
use crate::{
    BASE, Manager, Report, Scenario, Workspaces, live,
    scenario::{Pins, label},
};
use eyre::{Result, WrapErr, bail, ensure, eyre};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    env,
    fs::{self, File},
    io::{self, BufRead, BufReader, Write},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    thread,
    time::{Duration, Instant},
};
use uuid::Uuid;

#[derive(Serialize, Deserialize)]
struct State {
    pid: u32,
    birth: String,
    boot: String,
    run: String,
    worker_pid: Option<u32>,
    worker_birth: Option<String>,
    #[serde(flatten)]
    report: Report,
}

fn birth(pid: u32) -> Option<String> {
    let stat = fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let (_, fields) = stat.rsplit_once(") ")?;
    let mut fields = fields.split_whitespace();
    if matches!(fields.next()?, "Z" | "X") {
        return None;
    }
    fields.nth(18).map(str::to_owned)
}

fn boot() -> Result<String> {
    Ok(fs::read_to_string("/proc/sys/kernel/random/boot_id")?
        .trim()
        .to_owned())
}

impl State {
    fn alive(&self) -> bool {
        birth(self.pid).as_ref() == Some(&self.birth) && boot().ok().as_ref() == Some(&self.boot)
    }

    #[cfg(target_os = "linux")]
    fn stop(&self) -> Result<()> {
        use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
        if !self.alive() {
            return Ok(());
        }
        let Some(pid) = Pid::from_raw(self.pid as i32) else {
            bail!("Invalid server PID")
        };
        let fd = match pidfd_open(pid, PidfdFlags::empty()) {
            Err(rustix::io::Errno::SRCH) => return Ok(()),
            fd => fd?,
        };
        if !self.alive() {
            return Ok(());
        }
        eprintln!("Stopping the previous match and finalizing recordings");
        match pidfd_send_signal(fd, Signal::TERM) {
            Err(rustix::io::Errno::SRCH) => return Ok(()),
            result => result?,
        };
        let deadline = Instant::now() + Duration::from_secs(35);
        while self.alive() {
            ensure!(
                Instant::now() < deadline,
                "Server still shutting down. Inspect the session log"
            );
            thread::sleep(Duration::from_millis(50));
        }
        Ok(())
    }

    #[cfg(not(target_os = "linux"))]
    fn stop(&self) -> Result<()> {
        bail!("Managed servers require Linux")
    }

    fn finish(mut self) -> Result<Report> {
        eprintln!("Waiting for all robot clocks to agree at tick zero");
        let frame = live::arrange(
            self.report
                .server
                .as_deref()
                .ok_or_else(|| eyre!("Missing server"))?,
            self.report
                .session
                .as_deref()
                .ok_or_else(|| eyre!("Missing session"))?,
            &self
                .report
                .scenario
                .as_ref()
                .ok_or_else(|| eyre!("Missing scenario"))?
                .scene,
            || {
                if let Some(pid) = self.worker_pid {
                    ensure!(
                        self.worker_birth.is_some() && birth(pid) == self.worker_birth,
                        "Robot supervisor exited"
                    );
                }
                Ok(())
            },
        )?;
        self.report.snapshot(&frame);
        Ok(self.report)
    }
}

fn spawn(folder: &Path, name: &str, command: &mut Command) -> Result<Child> {
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        command.process_group(0);
    }
    let log = File::create_new(folder.join(format!("{name}.log")))?;
    command
        .current_dir(folder)
        .stdin(Stdio::null())
        .stdout(log.try_clone()?)
        .stderr(log)
        .spawn()
        .wrap_err_with(|| format!("Starting {name} in {}", folder.display()))
}

fn network(cmd: &mut Command, server: &str) {
    if !server.starts_with("127.") {
        cmd.arg("--lan");
    }
}

fn workers(folder: &Path, roles: &Path, group: &str, server: &str) -> Result<Child> {
    ensure!(label(group), "Invalid worker group");
    eprintln!("Starting robots assigned to {group}");
    let mut cmd = Command::new(roles.join("robot/bin/simulator-robot"));
    cmd.args(["--server", server, "--host", group, "--output"])
        .arg(folder.join("players"));
    network(&mut cmd, server);
    spawn(folder, &format!("robots-{group}"), &mut cmd)
}

fn fingerprint(roles: &Path, manifest: &Path) -> Result<Pins> {
    #[derive(Deserialize)]
    struct Fingerprint {
        reference: Pins,
    }
    let out = Command::new(roles.join("robot/bin/simulator-robot"))
        .arg("--fingerprint")
        .arg(manifest)
        .stdin(Stdio::null())
        .stderr(Stdio::inherit())
        .output()
        .wrap_err("Checking the robot package")?;
    ensure!(out.status.success(), "Robot fingerprint failed");
    Ok(toml::from_str::<Fingerprint>(std::str::from_utf8(&out.stdout)?)?.reference)
}

fn diagnostics(folder: &Path) {
    use std::io::{Read, Seek, SeekFrom};
    for entry in fs::read_dir(folder).into_iter().flatten().flatten() {
        if entry.path().extension().is_some_and(|s| s == "log")
            && let Ok(mut file) = File::open(entry.path())
        {
            let len = file.metadata().map_or(0, |m| m.len());
            let _ = file.seek(SeekFrom::Start(len.saturating_sub(1600)));
            let mut buf = Vec::new();
            let _ = file.take(1600).read_to_end(&mut buf);
            eprintln!(
                "{}\n{}",
                entry.path().display(),
                String::from_utf8_lossy(&buf)
            );
        }
    }
}

fn archive(root: &Path, folder: &Path, roles: &Path) -> Result<()> {
    let status = Command::new("tar")
        .arg("-cf")
        .arg(folder.join("robot.tar"))
        .arg("-C")
        .arg(roles)
        .arg("robot")
        .arg("-C")
        .arg(root.join(BASE))
        .arg("simulator-host")
        .status()?;
    ensure!(status.success(), "Could not package robot files");
    Ok(())
}

pub(super) fn unpack_local(folder: &Path, archive: &Path) -> Result<()> {
    let status = Command::new("tar")
        .arg("-C")
        .arg(folder)
        .arg("-xf")
        .arg(archive)
        .arg("robot")
        .status()?;
    ensure!(status.success(), "Could not unpack local worker");
    Ok(())
}

impl Manager {
    fn build(&self, folder: &Path, robot_only: bool) -> Result<PathBuf> {
        if let Some(path) = &self.workspaces.package {
            return self
                .root
                .join(path)
                .canonicalize()
                .wrap_err_with(|| format!("Opening role package {}", path.display()));
        }
        let cache = env::var_os("XDG_CACHE_HOME")
            .map(PathBuf::from)
            .or_else(|| env::home_dir().map(|p| p.join(".cache")))
            .unwrap_or_default();
        let mujoco = env::var_os("MUJOCO_DOWNLOAD_DIR")
            .map_or_else(|| cache.join("mujoco-rs"), PathBuf::from);
        let mut libs = vec![mujoco.join("mujoco-3.17.0/lib")];
        for key in ["ORT_LIB_PATH", "LD_LIBRARY_PATH"] {
            if let Some(paths) = env::var_os(key) {
                libs.extend(env::split_paths(&paths));
            }
        }
        let target = self
            .root
            .join(env::var_os("CARGO_TARGET_DIR").unwrap_or_else(|| "target".into()));
        let run = |cmd: &mut Command| -> Result<()> {
            let mut child = cmd
                .current_dir(&self.root)
                .env("MUJOCO_DOWNLOAD_DIR", &mujoco)
                .env("LD_LIBRARY_PATH", env::join_paths(&libs)?)
                .stdin(Stdio::null())
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .spawn()?;
            let stdout = child.stdout.take().unwrap();
            let stderr = child.stderr.take().unwrap();
            thread::scope(|scope| {
                scope.spawn(|| {
                    for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                        self.log(line);
                    }
                });
                for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                    self.log(line);
                }
            });
            ensure!(
                child.wait()?.success(),
                "Failed to run {}",
                cmd.get_program().to_string_lossy()
            );
            Ok(())
        };
        for (bin, features) in [
            ("simulator-server", "physics,distributed"),
            ("simulator-robot", "robot,distributed"),
        ] {
            if robot_only && bin == "simulator-server" {
                continue;
            }
            self.log(format!("Building {bin} in {}", self.root.display()));
            run(Command::new("cargo")
                .env("CARGO_TERM_COLOR", self.cargo_color)
                .args([
                    "build",
                    "--locked",
                    "--release",
                    "-p",
                    "simulate",
                    "--no-default-features",
                    "--features",
                    features,
                    "--bin",
                    bin,
                    "--target-dir",
                ])
                .arg(&target))?;
        }
        let roles = folder.join("roles");
        let mut cmd = Command::new("python3");
        cmd.args(["tools/simulate/distributed/package.py", "--bin-dir"])
            .arg(target.join("release"))
            .arg("--output")
            .arg(&roles);
        if !robot_only {
            cmd.args(["--role", "server"]);
        }
        run(cmd.args(["--role", "robot"]))?;
        Ok(roles)
    }

    pub(super) fn stage(&self, run: &str, scenario: &Scenario, transfer: bool) -> Result<Pins> {
        let folder = self.run_dir(run)?;
        fs::create_dir(&folder)?;
        let manifest = folder.join("match.toml");
        fs::write(&manifest, scenario.manifest()?)?;
        let roles = self.build(&folder, true)?;
        let pins = fingerprint(&roles, &manifest)?;
        fs::write(
            folder.join("roles.path"),
            roles.to_string_lossy().as_bytes(),
        )?;
        if transfer {
            archive(&self.root, &folder, &roles)?;
        }
        Ok(pins)
    }

    pub(super) fn candidates(
        &self,
        run: &str,
        server: &str,
        group: &str,
        players: &[String],
    ) -> Result<()> {
        let folder = self.run_dir(run)?;
        let roles = if folder.join("roles.path").is_file() {
            PathBuf::from(fs::read_to_string(folder.join("roles.path"))?)
        } else {
            folder.clone()
        };
        let mut children = Vec::new();
        for player in players {
            ensure!(
                simulator_protocol::robot_id(player).is_some(),
                "Invalid robot {player}"
            );
            let mut cmd = Command::new(roles.join("robot/bin/simulator-robot"));
            cmd.args([
                "--robot",
                player,
                "--server",
                server,
                "--host",
                group,
                "--replace",
                run,
                "--output",
            ])
            .arg(folder.join("players"));
            network(&mut cmd, server);
            children.push(spawn(&folder, &player.replace('/', "-"), &mut cmd)?);
        }
        thread::sleep(Duration::from_millis(150));
        for child in &mut children {
            if child.try_wait()?.is_some() {
                diagnostics(&folder);
                bail!("Candidate exited early. Inspect {}", folder.display());
            }
        }
        // The Twix process can outlive local workers by hours. Reap them
        // without tying their lifetime to the viewer.
        for mut child in children {
            thread::spawn(move || {
                let _ = child.wait();
            });
        }
        Ok(())
    }

    fn run_dir(&self, run: &str) -> Result<PathBuf> {
        Uuid::parse_str(run)?;
        let base = self.root.join(BASE);
        fs::create_dir_all(&base)?;
        Ok(base.join(run))
    }
}

#[derive(Deserialize)]
struct Start {
    run: String,
    scenario: Scenario,
    restart: bool,
    workers: Vec<String>,
}

fn endpoint(folder: &Path, server: &mut Child) -> Result<Report> {
    let deadline = Instant::now() + Duration::from_secs(30);
    loop {
        ensure!(
            server.try_wait()?.is_none(),
            "Server exited before opening the match"
        );
        for entry in fs::read_dir(folder.join("matches"))
            .into_iter()
            .flatten()
            .flatten()
        {
            if let Ok(data) = fs::read(entry.path().join("endpoints.json"))
                && let Ok(report) = serde_json::from_slice::<Report>(&data)
                && report.server.is_some()
                && report.session.is_some()
            {
                return Ok(report);
            }
        }
        ensure!(
            Instant::now() < deadline,
            "No server endpoint after 30 seconds"
        );
        thread::sleep(Duration::from_millis(50));
    }
}

impl Manager {
    fn begin(&self, request: Start, old: Option<&State>, current: &Path) -> Result<Report> {
        let Start {
            run,
            scenario,
            restart,
            workers: remote,
        } = request;
        scenario.validate()?;
        ensure!(
            restart || !old.is_some_and(State::alive),
            "A managed server is already running. Use restart"
        );
        let settings = &scenario.server;
        let mut address = settings.listen.clone();
        if let Some(port) = address.strip_prefix("auto:") {
            let ip = env::var("SSH_CONNECTION")
                .unwrap_or_default()
                .split_whitespace()
                .nth(2)
                .and_then(|s| s.parse::<std::net::Ipv4Addr>().ok())
                .ok_or_else(|| eyre!("Specify --listen IPv4:port for this workspace"))?;
            address = format!("{ip}:{port}");
        }
        ensure!(
            remote.is_empty() || !address.starts_with("127."),
            "Split hosts require a LAN address"
        );
        let folder = self.run_dir(&run)?;
        fs::create_dir(&folder)?;
        let manifest = folder.join("match.toml");
        fs::write(&manifest, scenario.manifest()?)?;
        scenario.save(&folder.join("scenario.toml"))?;
        let roles = self.build(&folder, false)?;
        let binary = roles.join("server/bin/simulator-server");
        ensure!(
            binary.is_file(),
            "Missing server executable in the role package"
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            ensure!(
                binary.metadata()?.permissions().mode() & 0o111 != 0,
                "Server package is not executable"
            );
        }
        let pins = fingerprint(&roles, &manifest)?;
        ensure!(
            scenario
                .reference
                .as_ref()
                .is_none_or(|expected| *expected == pins),
            "The robot package does not match the scenario reference digests"
        );
        if !remote.is_empty() {
            archive(&self.root, &folder, &roles)?;
        }
        if let Some(previous) = old {
            previous.stop()?;
        }
        self.log(format!("Starting a fresh paused match on {address}"));
        let mut cmd = Command::new(binary);
        cmd.env(
            "HULK_SIMULATOR_MUJOCO_THREADS",
            settings.threads.to_string(),
        )
        .arg("--manifest")
        .arg(manifest)
        .args([
            "--listen",
            &address,
            "--advertise",
            &address,
            "--router-port",
            &settings.router_port.to_string(),
            "--relay-port",
            &settings.relay_port.to_string(),
            "--output",
        ])
        .arg(folder.join("matches"));
        network(&mut cmd, &address);
        let mut process = spawn(&folder, "server", &mut cmd)?;
        let result = (|| {
            let pid = process.id();
            let mut report = endpoint(&folder, &mut process)?;
            report.directory = Some(folder.clone());
            let mut worker_pid = None;
            for group in scenario
                .placement
                .keys()
                .filter(|name| !remote.contains(name))
            {
                let child = workers(&folder, &roles, group, report.server.as_deref().unwrap())?;
                worker_pid = Some(child.id());
            }
            report.scenario = Some(scenario);
            let state = State {
                pid,
                birth: birth(pid).ok_or_else(|| eyre!("Server exited"))?,
                boot: boot()?,
                run,
                worker_pid,
                worker_birth: worker_pid.and_then(birth),
                report,
            };
            let temp = current.with_extension("tmp");
            fs::write(&temp, serde_json::to_vec(&state)?)?;
            fs::rename(&temp, current)?;
            if remote.is_empty() {
                state.finish()
            } else {
                Ok(state.report)
            }
        })();
        if result.is_err() {
            #[cfg(target_os = "linux")]
            if process.try_wait().is_ok_and(|status| status.is_none())
                && let Some(pid) = rustix::process::Pid::from_raw(process.id() as i32)
            {
                let _ = rustix::process::kill_process(pid, rustix::process::Signal::TERM);
            }
            let _ = process.wait();
            diagnostics(&folder);
        }
        result
    }

    fn manage(&self, action: &str, request: Value) -> Result<Report> {
        let base = self.root.join(BASE);
        fs::create_dir_all(&base)?;
        let lock = File::options()
            .create(true)
            .append(true)
            .open(base.join("management.lock"))?;
        lock.try_lock()
            .wrap_err("Another workspace manager is active")?;
        let current = base.join("current.json");
        let state: Option<State> = if current.is_file() {
            Some(serde_json::from_slice(&fs::read(&current)?)?)
        } else {
            None
        };
        let stopped = Report {
            phase: "Stopped".into(),
            ..Default::default()
        };
        if let Some(session) = request["session"].as_str() {
            ensure!(
                state.as_ref().and_then(|s| s.report.session.as_deref()) == Some(session),
                "Session changed. Refresh before managing it"
            );
        }
        if action == "start" {
            return self.begin(serde_json::from_value(request)?, state.as_ref(), &current);
        }
        let Some(mut state) = state else {
            return Ok(stopped);
        };
        if matches!(action, "abort" | "ready") {
            if request["run"].as_str() != Some(&state.run) {
                ensure!(action == "abort", "Match was superseded");
                return Ok(stopped);
            }
            let dir = self.run_dir(&state.run)?;
            let _ = fs::remove_file(dir.join("robot.tar"));
            if action == "ready" {
                return state.finish().inspect_err(|_| diagnostics(&dir));
            }
            state.stop()?;
            return Ok(stopped);
        }
        match action {
            "stop" => state.stop()?,
            "status" if state.alive() => {
                let server = state
                    .report
                    .server
                    .as_deref()
                    .ok_or_else(|| eyre!("Missing server"))?;
                let (_, frame) = live::connect(server, state.report.session.as_deref())?;
                state.report.snapshot(&frame);
                return Ok(state.report);
            }
            "status" | "previous" => (),
            _ => bail!("Unknown host operation {action}"),
        }
        Ok(Report {
            session: state.report.session,
            scenario: state.report.scenario,
            ..stopped
        })
    }
}

/// Entry point of the remote-only helper installed by scripts/remote_workspace.
pub fn serve() -> Result<()> {
    let mut args = env::args().skip(1);
    let action = args
        .next()
        .ok_or_else(|| eyre!("Expected a host operation"))?;
    let request: Value = if matches!(action.as_str(), "join" | "unpack") {
        Value::Null
    } else {
        serde_json::from_reader(io::stdin().lock())?
    };
    let workspaces = Workspaces {
        package: request["package"].as_str().map(PathBuf::from),
        ..Default::default()
    };
    let manager = Manager::with_stderr(env::current_dir()?, workspaces);
    let run = request["run"].as_str().unwrap_or_default();
    let result = match action.as_str() {
        "stage" => {
            let scenario = serde_json::from_value(request["scenario"].clone())?;
            json!(manager.stage(run, &scenario, request["archive"] == true)?)
        }
        "join" | "unpack" => {
            let mut next = || args.next().ok_or_else(|| eyre!("Missing worker argument"));
            let folder = manager.run_dir(&next()?)?;
            if action == "join" {
                workers(&folder, &folder, &next()?, &next()?)?;
            }
            json!({})
        }
        "candidates" => {
            let field = |key: &str| request[key].as_str().ok_or_else(|| eyre!("Missing {key}"));
            manager.candidates(
                run,
                field("server")?,
                field("host")?,
                &serde_json::from_value::<Vec<String>>(request["players"].clone())?,
            )?;
            json!({})
        }
        "discard-archive" => {
            let _ = fs::remove_file(manager.run_dir(run)?.join("robot.tar"));
            json!({})
        }
        _ => json!(manager.manage(&action, request)?),
    };
    writeln!(io::stdout().lock(), "{result}")?;
    Ok(())
}
