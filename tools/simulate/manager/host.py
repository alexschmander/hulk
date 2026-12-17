"""One short-lived process in a dedicated Linux remote workspace."""

import fcntl
import json
import math
import os
import select
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import BinaryIO

import tomllib

from .client import Client, Json, aligned, check, players, robots
from .scenario import ROOT, render, validate

BASE = ROOT / "target/managed-simulator"
CURRENT = BASE / "current.json"


def progress(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


def run(*args: str | Path) -> None:
    subprocess.run(  # noqa: S603
        args, check=True, stdout=sys.stderr, stdin=subprocess.DEVNULL
    )


def prepare(folder: Path, request: Json, *, robot_only: bool = False) -> Path:
    if request.get("package"):
        return (ROOT / request["package"]).resolve(strict=True)
    env = os.environ
    cache = Path(env.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    mujoco = Path(
        env.setdefault("MUJOCO_DOWNLOAD_DIR", str(cache / "mujoco-rs"))
    )
    libs = [
        str(mujoco / "mujoco-3.17.0/lib"),
        env.get("ORT_LIB_PATH"),
        env.get("LD_LIBRARY_PATH"),
    ]
    env["LD_LIBRARY_PATH"] = ":".join(v for v in libs if v)
    target = Path(env.get("CARGO_TARGET_DIR", "target"))
    for binary, feature in (
        ("simulator-server", "physics"),
        ("simulator-robot", "robot"),
    ):
        if robot_only and feature == "physics":
            continue
        progress(f"Building {binary} in {ROOT}")
        run(
            "cargo",
            "build",
            "--locked",
            "--release",
            "--target-dir",
            target,
            "-p",
            "simulate",
            "--no-default-features",
            "--features",
            f"{feature},distributed",
            "--bin",
            binary,
        )
    roles = folder / "roles"
    run(
        sys.executable,
        ROOT / "tools/simulate/distributed/package.py",
        "--bin-dir",
        target / "release",
        "--output",
        roles,
        *([] if robot_only else ["--role", "server"]),
        "--role",
        "robot",
    )
    return roles


def fingerprint(roles: Path, manifest: Path) -> Json:
    output = subprocess.check_output(  # noqa: S603
        [roles / "robot/bin/simulator-robot", "--fingerprint", manifest],
        stdin=subprocess.DEVNULL,
        text=True,
    )
    return tomllib.loads(output)["reference"]


def stage(request: Json) -> Json:
    """Stage an immutable robot package before requesting a pause."""
    folder = BASE / request["run"]
    folder.mkdir(parents=True)
    roles = prepare(folder, request, robot_only=True)
    manifest = folder / "match.toml"
    manifest.write_text(render(request["scenario"], manifest=True))
    pins = fingerprint(roles, manifest)
    (folder / "roles.path").write_text(str(roles))
    if request["archive"]:
        run("tar", "-C", roles, "-cf", folder / "robot.tar", "robot")
    return pins


def launch_candidates(request: Json) -> Json:
    folder = BASE / request["run"]
    roles = Path((folder / "roles.path").read_text())
    server = request["server"]
    processes = []
    for player in request["players"]:
        processes.append(
            spawn(
                folder,
                player.replace("/", "-"),
                roles / "robot/bin/simulator-robot",
                "--robot",
                player,
                "--server",
                server,
                *lan(server),
                "--host",
                request["host"],
                "--replace",
                request["run"],
                "--output",
                folder / "players",
            )
        )
    time.sleep(0.15)
    if any(p.poll() is not None for p in processes):
        diagnostics(folder)
        message = f"A candidate exited early. Inspect {folder}"
        raise RuntimeError(message)
    return {"directory": str(folder)}


def identity(pid: int) -> str | None:
    """Process birth tick distinguishes a reused PID from our own child."""
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    except ProcessLookupError:
        return None
    except FileNotFoundError:
        return None
    if fields[0] in ("Z", "X"):
        return None
    return fields[19]


def alive(state: Json) -> bool:
    return bool(
        state.get("birth")
        and identity(state["pid"]) == state["birth"]
        and state["boot"]
        == Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    )


def stop(state: Json) -> None:
    if not alive(state):
        return
    try:
        descriptor = os.pidfd_open(state["pid"])
    except ProcessLookupError:
        return
    try:
        if alive(state):
            progress("Stopping the previous match and finalizing recordings")
            signal.pidfd_send_signal(descriptor, signal.SIGTERM)
            check(
                select.select([descriptor], [], [], 35)[0],
                "Server is still shutting down. Inspect the session log",
            )
    except ProcessLookupError:
        return
    finally:
        os.close(descriptor)


def spawn(
    folder: Path, name: str, *argv: str | Path
) -> subprocess.Popen[bytes]:
    with (folder / f"{name}.log").open("xb") as log:
        return subprocess.Popen(  # noqa: S603
            argv,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=log,
            start_new_session=True,
        )


def lan(address: str) -> list[str]:
    return [] if address.startswith("127.") else ["--lan"]


def start_workers(
    folder: Path, roles: Path, host: str, server: str
) -> subprocess.Popen[bytes]:
    progress(f"Starting robots assigned to {host}")
    return spawn(
        folder,
        "robots-" + host,
        roles / "robot/bin/simulator-robot",
        "--server",
        server,
        *lan(server),
        "--host",
        host,
        "--output",
        folder / "players",
    )


def store(state: Json) -> None:
    temp = CURRENT.with_suffix(".tmp")
    temp.write_text(json.dumps(state))
    temp.replace(CURRENT)


def endpoint(folder: Path, server: subprocess.Popen[bytes]) -> Json:
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        check(server.poll() is None, "Server exited before opening the match")
        for path in (folder / "matches").glob("*/endpoints.json"):
            try:
                return json.loads(path.read_text())
            except json.JSONDecodeError:
                pass
        time.sleep(0.05)
    message = "No server endpoint after 30 seconds"
    raise TimeoutError(message)


def summarize(state: Json, frame: Json) -> Json:
    return {
        key: state[key]
        for key in (
            "server",
            "session",
            "router",
            "relay",
            "directory",
            "scenario",
        )
    } | {
        "phase": frame["phase"],
        "tick": frame["tick"],
        "error": frame["error"],
        "players": {
            key: value["state"] for key, value in players(frame).items()
        },
        "roster": {
            key: {
                "host": player["host"],
                "instance": player["instance"],
                "build": player["build"],
                "primary": (player["status"] or {}).get("primary"),
            }
            for key, player in players(frame).items()
        },
        "pinned_teams": frame.get("pinned_teams"),
        "deployment": frame.get("deployment"),
    }


def inspect(state: Json) -> Json:
    if not alive(state):
        return {
            "phase": "Stopped",
            "scenario": state.get("scenario"),
            "session": state.get("session"),
        }
    with Client(state["server"]) as client:
        check(
            client.session == state["session"],
            "The address belongs to a different match",
        )
        return summarize(state, client.snapshot())


def arrange(client: Client, scene: Json) -> None:
    def edit(action: Json) -> None:
        result = client.send({"Edit": action})
        client.wait(
            lambda frame: (
                aligned(frame) and frame["revision"] >= result["revision"]
            ),
            5,
            "initial scene",
        )

    for slot, (x, y, heading) in scene.get("robots", {}).items():
        robot = robots(client.last)[slot]
        yaw = math.radians(heading) / 2
        pose = {
            "position_m": [x, y, robot["pose"]["position_m"][2]],
            "orientation_xyzw": [0, 0, math.sin(yaw), math.cos(yaw)],
        }
        edit(
            {
                "move": {
                    "object": {"robot": robot["id"]},
                    "pose": pose,
                    "clear_velocity": True,
                }
            }
        )
    if "ball" in scene:
        view = client.last["scene"]
        pose = {
            "position_m": [*scene["ball"], view["field"]["ball_radius"]],
            "orientation_xyzw": [0, 0, 0, 1],
        }
        if view["balls"]:
            edit(
                {
                    "move": {
                        "object": {"ball": view["balls"][0]["id"]},
                        "pose": pose,
                        "clear_velocity": True,
                    }
                }
            )
        else:
            edit({"add_ball": {"pose": pose, "velocity_m_s": [0, 0, 0]}})


def finish(state: Json) -> Json:
    def ready(frame: Json) -> bool:
        if "worker_pid" in state:
            check(
                state["worker_birth"]
                and identity(state["worker_pid"]) == state["worker_birth"],
                f"Robot supervisor exited. Inspect {state['directory']}",
            )
        return aligned(frame)

    progress("Waiting for all robot clocks to agree at tick zero")
    with Client(state["server"]) as client:
        check(
            client.session == state["session"], "Server changed while joining"
        )
        client.acquire()
        client.wait(ready, 120, "paused players and matching clocks")
        arrange(client, state["scenario"]["scene"])
        check(
            client.last["tick"] == 0 and aligned(client.last),
            "Unexpected startup clock",
        )
        client.send("Release")
        return summarize(state, client.last)


def listen_address(value: str) -> str:
    host, port = value.split(":")
    if host == "auto":
        connection = os.environ.get("SSH_CONNECTION", "").split()
        check(
            len(connection) == 4 and "." in connection[2],
            "Specify --listen IPv4:port for this workspace",
        )
        host = connection[2]
    return f"{host}:{port}"


def diagnostics(folder: Path) -> None:
    for log in folder.glob("*.log"):
        with log.open("rb") as f:
            f.seek(max(0, log.stat().st_size - 1600))
            progress(f"{log.name}\n" + f.read().decode(errors="replace"))


def begin(request: Json, old: Json, folder: Path) -> Json:
    scenario = request["scenario"]
    validate(scenario)
    settings = scenario["server"]
    address = listen_address(settings["listen"])
    check(
        not request["workers"] or lan(address),
        "Split hosts require a LAN address",
    )
    check(
        request["restart"] or not alive(old),
        "A managed server is already running. Use restart",
    )
    folder.mkdir()
    manifest = folder / "match.toml"
    manifest.write_text(render(scenario, manifest=True))
    (folder / "scenario.toml").write_text(render(scenario))
    roles = prepare(folder, request)
    binary = roles / "server/bin/simulator-server"
    check(
        os.access(binary, os.X_OK),
        "Missing server executable in the role package",
    )
    pins = fingerprint(roles, manifest)
    if "reference" in scenario:
        check(
            pins == scenario["reference"],
            "The robot package does not match the scenario reference digests",
        )
    if request["workers"]:
        run("tar", "-C", roles, "-cf", folder / "robot.tar", "robot")
    stop(old)
    os.environ["HULK_SIMULATOR_MUJOCO_THREADS"] = str(settings["threads"])
    progress(f"Starting a fresh paused match on {address}")
    process = spawn(
        folder,
        "server",
        binary,
        "--manifest",
        manifest,
        "--listen",
        address,
        "--advertise",
        address,
        *lan(address),
        "--router-port",
        str(settings["router_port"]),
        "--relay-port",
        str(settings["relay_port"]),
        "--output",
        folder / "matches",
    )
    try:
        state = {
            "pid": process.pid,
            "birth": identity(process.pid),
            "boot": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "directory": str(folder),
            "scenario": scenario,
            "run": folder.name,
        }
        state.update(endpoint(folder, process))
        for group in scenario["placement"]:
            if group not in request["workers"]:
                worker = start_workers(folder, roles, group, state["server"])
                state["worker_pid"] = worker.pid
                state["worker_birth"] = identity(worker.pid)
        store(state)
        if request["workers"]:
            return {"server": state["server"], "session": state["session"]}
        return finish(state)
    except BaseException:
        process.terminate()
        process.wait(timeout=35)
        diagnostics(folder)
        raise


def handle(action: str, request: Json) -> Json:
    BASE.mkdir(parents=True, exist_ok=True)
    with (BASE / "management.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        current = json.loads(CURRENT.read_text()) if CURRENT.exists() else {}
        if request.get("session"):
            check(
                request["session"] == current.get("session"),
                "Session changed. Refresh before managing it",
            )
        if action == "previous":
            return {k: current.get(k) for k in ("session", "scenario")}
        if action == "status":
            return inspect(current)
        if action == "stop":
            stop(current)
            return inspect(current)
        folder = BASE / request["run"]
        if action == "start":
            return begin(request, current, folder)
        if action == "abort":
            if current.get("run") == folder.name:
                stop(current)
                (folder / "robot.tar").unlink(missing_ok=True)
            return {}
        check(
            action == "ready" and current.get("run") == folder.name,
            "Match was superseded",
        )
        try:
            return finish(current)
        except BaseException:
            diagnostics(folder)
            raise
        finally:
            (folder / "robot.tar").unlink(missing_ok=True)


def unpack(folder: Path, stream: BinaryIO) -> None:
    command = ["tar", "-C", str(folder), "-xf", "-"]
    subprocess.run(  # noqa: S603
        command,
        stdin=stream,
        check=True,
        stdout=sys.stderr,
    )
    (folder / "roles.path").write_text(str(folder))


def main() -> None:
    action = sys.argv[1]
    if action in ("join", "unpack"):
        token = sys.argv[2]
        folder = BASE / token
        folder.mkdir(parents=True)
        unpack(folder, sys.stdin.buffer)
        if action == "join":
            start_workers(folder, folder, sys.argv[3], sys.argv[4])
        result = {}
    elif action == "stage":
        result = stage(json.load(sys.stdin))
    elif action == "candidates":
        result = launch_candidates(json.load(sys.stdin))
    elif action == "discard-archive":
        (BASE / sys.argv[2] / "robot.tar").unlink(missing_ok=True)
        result = {}
    else:
        result = handle(action, json.load(sys.stdin))
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    try:
        main()
    except (
        OSError,
        ValueError,
        RuntimeError,
        subprocess.SubprocessError,
        EOFError,
    ) as error:
        sys.exit(str(error))
