"""Synchronous viewer and loopback launcher for simulator tests.

The accepted response and the published frame can have different revisions.
Tests should wait for the intended postcondition before using the next frame.
"""

from __future__ import annotations

import json
import os
import select
import signal
import socket
import struct
import subprocess
import time
import uuid
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any, Self

VERSION = 1
STEP_NS = 2_000_000
TICKS_PER_SECOND = 1_000_000_000 // STEP_NS
PROFILES = (
    "motion_behavior",
    "filtering",
    "body_state_odometry",
    "localization",
)
SPEEDS = (0.25, 0.5, 1, 2, 4, 8, 16)
Json = dict[str, Any]


class CheckFailed(RuntimeError):
    """A simulator invariant or test precondition did not hold."""


class CommandError(CheckFailed):
    """An explicit command rejection, distinct from a transport failure."""


def check(condition: object, message: str) -> None:
    if not condition:
        raise CheckFailed(message)


def name(robot_id: Json) -> str:
    return f"{robot_id['team']}/{robot_id['number']}"


def players(snapshot: Json) -> dict[str, Json]:
    result = {name(player["id"]): player for player in snapshot["players"]}
    check(len(result) == len(snapshot["players"]), "Duplicate player in roster")
    return result


def robots(snapshot: Json) -> dict[str, Json]:
    return {name(robot["id"]): robot for robot in snapshot["scene"]["robots"]}


def aligned(snapshot: Json) -> bool:
    """Check all clocks and the sampled world at an acknowledged pause."""
    tick = snapshot["tick"]
    return (
        snapshot["phase"] == "Paused"
        and snapshot["scene"] is not None
        and snapshot["scene"]["sampled_tick"] == tick
        and bool(snapshot["players"])
        and all(
            player["instance"]
            and player["status"]
            and player["status"]["samples"] > 0
            and player["last_tick"] == tick
            and player["status"]["clock_ns"]
            == snapshot["origin_ns"] + tick * STEP_NS
            for player in snapshot["players"]
        )
    )


def _read(sock: socket.socket, length: int) -> bytes:
    data = bytearray()
    while len(data) < length:
        chunk = sock.recv(length - len(data))
        if not chunk:
            msg = "Simulator closed the viewer connection"
            raise EOFError(msg)
        data.extend(chunk)
    return bytes(data)


def exchange(sock: socket.socket, request: str | Json) -> Json:
    """One bounded frame in each direction, identical to simulator_protocol."""
    data = json.dumps(request, allow_nan=False).encode()
    check(len(data) <= 32 * 1024, "Oversized viewer request")
    sock.sendall(struct.pack("!I", len(data)) + data)
    (size,) = struct.unpack("!I", _read(sock, 4))
    check(0 < size <= 2 * 1024 * 1024, f"Bad viewer frame size {size}")
    return json.loads(_read(sock, size))


class Client:
    """Closing the connection detaches. Only stop() terminates a match."""

    def __init__(self, address: str) -> None:
        self.address = address
        self.id = uuid.uuid4().hex
        host, port = address.rsplit(":", 1)
        self.socket = socket.create_connection(
            (host.strip("[]"), int(port)), timeout=5
        )
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            hello = {
                "version": VERSION,
                "role": {"Viewer": {"client": self.id}},
            }
            self.last = exchange(self.socket, hello)["snapshot"]
            self.session = self.last["session"]
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        self.socket.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _request(self, request: str | Json) -> Json | None:
        reply = exchange(self.socket, request)
        snapshot = reply["snapshot"]
        check(snapshot["session"] == self.session, "Backend restarted")
        check(
            snapshot["sequence"] >= self.last["sequence"], "Out-of-order frame"
        )
        check(snapshot["tick"] >= self.last["tick"], "Time went backwards")
        self.last = snapshot
        return reply["outcome"]

    def snapshot(self) -> Json:
        self._request("Poll")
        return self.last

    def send(
        self,
        command: str | Json,
        *,
        request: str | None = None,
        revision: int | None = None,
    ) -> Json:
        if (
            revision is None
            and isinstance(command, dict)
            and command.keys()
            & {
                "Begin",
                "Edit",
                "PrepareReplacement",
                "PrepareDeployment",
            }
        ):
            revision = self.last["revision"]
        token = request or uuid.uuid4().hex
        outcome = self._request(
            {
                "Apply": {
                    "session": self.session,
                    "request": token,
                    "revision": revision,
                    "command": command,
                }
            }
        )
        if not outcome or outcome["request"] != token:
            msg = f"Missing or mismatched outcome for {command}"
            raise CheckFailed(msg)
        if outcome["error"] is not None:
            msg = f"{command} rejected at {outcome['tick']}: {outcome['error']}"
            raise CommandError(msg)
        return outcome

    def wait(
        self,
        predicate: Callable[[Json], bool],
        timeout: float = 30,
        description: str = "postcondition",
        *,
        allow_failed: bool = False,
    ) -> Json:
        deadline = time.monotonic() + timeout
        while True:
            snapshot = self.snapshot()
            if predicate(snapshot):
                return snapshot
            if (
                snapshot["phase"] == "Stopped"
                or (snapshot["phase"] == "Failed" and not allow_failed)
                or time.monotonic() >= deadline
            ):
                states = {k: v["state"] for k, v in players(snapshot).items()}
                msg = (
                    f"Waiting for {description} at tick {snapshot['tick']} "
                    f"({snapshot['phase']}, {states}): {snapshot['error']}"
                )
                raise CheckFailed(msg)
            time.sleep(1 / 30)

    def acquire(self) -> None:
        self.send("Acquire")
        self.wait(lambda s: s["operator"] == self.id, 5, "operator lease")

    def ready(self, timeout: float = 90) -> Json:
        self.acquire()
        return self.wait(aligned, timeout, "paused players and matching clocks")

    def advance(self, steps: int, timeout: float = 120) -> Json:
        check(steps > 0, "Advance requires a positive step count")
        start = self.snapshot()
        check(start["phase"] == "Paused", "Advance requires pause")
        target = start["tick"] + steps
        self.send({"Advance": steps})

        def reached(snapshot: Json) -> bool:
            check(snapshot["tick"] <= target, f"Advance overshot tick {target}")
            return snapshot["tick"] == target and aligned(snapshot)

        return self.wait(reached, timeout, f"acknowledged tick {target}")

    def button(self, robot: Json, number: int, *, hold: bool = False) -> None:
        self.send({"Button": [robot, {"Press": number}]})
        if hold:
            deadline = time.monotonic() + 1.1
            self.wait(lambda _: time.monotonic() >= deadline, 3, "held button")
        self.send({"Button": [robot, {"Release": number}]})

    def stop(self) -> None:
        self.send("Stop")


def roster(hulks: int, opponents: int) -> list[str]:
    check(1 <= hulks <= 5 and 0 <= opponents <= 5, "Invalid roster")
    return [
        f"{team}/{number}"
        for team, count in (("hulks", hulks), ("opponents", opponents))
        for number in range(1, count + 1)
    ]


def manifest(
    placement: dict[str, list[str]],
    *,
    profile: str | dict[str, dict[str, bool]] = "motion_behavior",
    referee: str = "external",
    record: bool = False,
    speed: float = 1,
    location: str = "hsl_middle",
    competition: str = "middle",
    workspace: str | None = None,
    reference: dict[str, str] | None = None,
) -> str:
    """Generate the same match table for all placements in a comparison."""
    if isinstance(profile, dict):
        flags = ", ".join(
            f"{k} = {json.dumps(v)}" for k, v in profile["custom"].items()
        )
        selection = "{ custom = { " + flags + " } }"
    else:
        selection = json.dumps(profile)
    lines = [
        f"version = {VERSION}",
        "",
        "[match]",
        f"location = {json.dumps(location)}",
        f"profile = {selection}",
        f"referee = {json.dumps(referee)}",
        'ball = "location"',
        f"competition = {json.dumps(competition)}",
        f"speed = {float(speed)}",
        f"record_mcap = {json.dumps(record)}",
        "",
        "[placement]",
    ]
    lines.extend(
        f"{json.dumps(host)} = {json.dumps(slots)}"
        for host, slots in placement.items()
    )
    if workspace:
        lines.extend(
            [
                "",
                "[build]",
                'default = "reference"',
                f'{json.dumps(workspace)} = "workspace"',
            ]
        )
    if reference is not None:
        lines.extend(["", "[reference]"])
        lines.extend(
            f"{key} = {json.dumps(reference[key])}"
            for key in ("binary", "models")
        )
    return "\n".join(lines) + "\n"


def _stop_owned(process: subprocess.Popen) -> None:
    """Kill only our process group and only if orderly shutdown failed."""
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5)


class LocalMatch:
    """Own a server and workers, keeping all output in one directory."""

    def __init__(
        self,
        directory: Path,
        server: Path,
        robot: Path,
        *,
        hulks: int = 5,
        opponents: int = 5,
        grouped: bool = False,
        listen: str = "127.0.0.1:0",
        worker_prefixes: dict[str, list[str]] | None = None,
        worker_binaries: dict[str, Path] | None = None,
        placement: dict[str, list[str]] | None = None,
        file_limit_test: bool = False,
        **settings: Any,
    ) -> None:
        self.directory = directory.resolve()
        self.server = server.resolve(strict=True)
        self.robot = robot.resolve(strict=True)
        self.slots = roster(hulks, opponents)
        self.placement = placement or {"local": self.slots}
        check(
            sorted(s for v in self.placement.values() for s in v)
            == sorted(self.slots),
            "Placement must assign every requested player exactly once",
        )
        self.settings = settings
        self.grouped = grouped
        self.listen = listen
        self.lan = [] if listen.startswith("127.0.0.1:") else ["--lan"]
        self.worker_prefixes = worker_prefixes or {}
        self.worker_binaries = worker_binaries or {}
        check(
            self.worker_binaries.keys() <= set(self.slots),
            "Worker executable requested for a player outside the roster",
        )
        self.file_limit_test = file_limit_test
        if file_limit_test:
            check(
                signal.getsignal(signal.SIGXFSZ) == signal.SIG_IGN,
                "The disk test requires ignored SIGXFSZ for EFBIG",
            )
        check(
            not grouped
            or not (self.worker_prefixes or self.worker_binaries or placement),
            "Use individual workers for prefixes or multiple binaries or hosts",
        )
        self.processes: dict[str, subprocess.Popen] = {}
        self.workers: dict[str, subprocess.Popen] = {}
        self.stopped = False

    def _launch(
        self, label: str, args: list[str | Path], *, endpoint: bool = False
    ) -> subprocess.Popen:
        path = self.directory / f"{label.replace('/', '-')}.log"
        with path.open("xb") as log:
            process = subprocess.Popen(  # noqa: S603
                args,
                stdout=subprocess.PIPE if endpoint else log,
                stderr=log,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
                # Only the disk test needs the worker to get an EFBIG error
                # instead of terminating when it reaches the injected limit.
                restore_signals=endpoint or not self.file_limit_test,
            )
        self.processes[label] = process
        return process

    def rebuild_worker(self, slot: str, build: list[str]) -> tuple[float, Json]:
        """Compile on the player's network while keeping play and lease live."""
        client = self.client
        initial = client.snapshot()
        check(aligned(initial), "Start the rebuild from a confirmed pause")
        client.send("Resume")
        playing = client.wait(
            lambda s: s["phase"] == "Running" and s["tick"] > initial["tick"],
            description="playback before compilation",
        )
        started = time.monotonic()
        process = self._launch(
            "rebuild", [*self.worker_prefixes.get(slot, []), *build]
        )
        try:
            # Poll the server throughout the build. A blocking subprocess.run
            # here would let the operator lease expire during compilation.
            finished = client.wait(
                lambda _: process.poll() is not None, 1800, "worker build"
            )
            elapsed = time.monotonic() - started
            check(
                process.returncode == 0,
                f"Worker build failed. See {self.directory / 'rebuild.log'}",
            )
        finally:
            _stop_owned(process)
        check(
            finished["phase"] == "Running"
            and finished["tick"] > playing["tick"],
            "Match did not advance during compilation",
        )
        client.send("Pause")
        paused = client.wait(aligned)
        check(paused["tick"] >= finished["tick"], "Match clock moved back")
        before, after = players(initial), players(paused)
        check(
            before.keys() == after.keys(), "Roster changed during compilation"
        )
        for key, original in before.items():
            current = after[key]
            check(
                current["instance"] == original["instance"]
                and current["status"]["process_id"]
                == original["status"]["process_id"],
                f"{key} changed before handover",
            )
        return started, {
            "start_tick": playing["tick"],
            "end_tick": finished["tick"],
            "paused_tick": paused["tick"],
            "build_s": elapsed,
        }

    def start_worker(
        self,
        slot: str,
        *,
        replace: str | None = None,
        binary: Path | None = None,
        output: Path | None = None,
        extra: Iterable[str | Path] = (),
    ) -> subprocess.Popen:
        args = [
            *self.worker_prefixes.get(slot, []),
            binary or self.robot,
            *self.lan,
            "--server",
            self.address,
            "--robot",
            f"/{slot}",
            "--output",
            output or self.directory / "workers",
        ]
        if replace:
            args.extend(["--replace", replace])
        return self._launch(f"{slot}-{len(self.processes)}", [*args, *extra])

    def __enter__(self) -> Self:
        self.directory.mkdir(parents=True, exist_ok=True)
        check(
            not any(self.directory.iterdir()),
            f"Test directory is not empty: {self.directory}",
        )
        config = self.directory / "match.toml"
        config.write_text(manifest(self.placement, **self.settings))
        self.started = time.monotonic()
        try:
            server = self._launch(
                "server",
                [
                    self.server,
                    "--manifest",
                    config,
                    "--listen",
                    self.listen,
                    *self.lan,
                    *(["--advertise", self.listen] if self.lan else []),
                    "--output",
                    self.directory / "sessions",
                ],
                endpoint=True,
            )
            with server.stdout as stream:
                check(
                    select.select([stream], [], [], 30)[0],
                    "No server announcement",
                )
                line = stream.readline()
                check(
                    line,
                    f"Server failed. See {self.directory / 'server.log'}",
                )
                self.address = json.loads(line)["server"]
            self.client = Client(self.address)
            if self.grouped:
                self._launch(
                    "host",
                    [
                        self.robot,
                        *self.lan,
                        "--server",
                        self.address,
                        "--host",
                        "local",
                        "--output",
                        self.directory / "workers",
                    ],
                )
            else:
                self.workers = {
                    slot: self.start_worker(
                        slot, binary=self.worker_binaries.get(slot)
                    )
                    for slot in self.slots
                }
            self.client.acquire()

            def ready(snapshot: Json) -> bool:
                for label, process in self.processes.items():
                    check(
                        process.poll() is None,
                        f"{label} exited. See {self.directory}",
                    )
                return aligned(snapshot)

            self.client.wait(ready, 90, "worker warm-up")
            self.startup_seconds = time.monotonic() - self.started
        except BaseException:
            self._cleanup()
            raise
        return self

    @property
    def index(self) -> Path:
        return self.directory / "sessions" / self.client.session / "index.json"

    def stop(
        self, *, requested: bool = False, suspended: str | None = None
    ) -> None:
        if self.stopped:
            return
        if not requested:
            self.client.stop()
        self.stopped = True
        server = self.processes["server"]
        check(
            server.wait(timeout=30) == 0,
            f"Server failed on stop. See {self.directory}",
        )
        # Some negative tests include deliberately rejected workers.
        deadline = time.monotonic() + 10
        for process in self.processes.values():
            process.wait(timeout=max(0, deadline - time.monotonic()))
        active = (
            {"host": self.processes["host"]} if self.grouped else self.workers
        )
        for label, process in active.items():
            if label == suspended and process.returncode == 1:
                # SIGSTOP can catch the worker inside the local SDK wait.
                # Require the exact injected fault and its final recorder
                # acknowledgement. All unaffected processes must exit cleanly.
                data = json.loads(self.index.read_text())
                (failed,) = [
                    p for p in data["players"] if name(p["id"]) == suspended
                ]
                check(
                    "Timed out waiting for a fresh simulator actuator packet"
                    in (failed["failure"] or "")
                    and failed["recording"]["complete"],
                    f"Unexpected {label} failure: {failed['failure']}",
                )
                continue
            check(
                process.returncode == 0,
                f"Active {label} exited with {process.returncode}",
            )

    def _cleanup(self) -> None:
        if hasattr(self, "client"):
            self.client.close()
        for process in reversed(self.processes.values()):
            _stop_owned(process)

    def __exit__(self, kind: type[BaseException] | None, *_: object) -> None:
        try:
            self.stop()
        except (CheckFailed, OSError, EOFError, subprocess.TimeoutExpired):
            if kind is None:
                raise
        finally:
            self._cleanup()
