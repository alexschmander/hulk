"""Synchronous viewer and loopback launcher for simulator tests.

The accepted response and the published frame can have different revisions.
Tests should wait for the intended postcondition before using the next frame.
"""

from __future__ import annotations

import json
import os
import select
import signal
import subprocess
import sys
import time
from collections.abc import Iterable
from pathlib import Path
from typing import Any, Self

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from manager.client import (  # noqa: F401
    PROFILES,
    SPEEDS,
    STEP_NS,
    TICKS_PER_SECOND,
    VERSION,
    CheckFailed,
    Client,
    CommandError,
    Json,
    aligned,
    check,
    exchange,
    name,
    players,
    robots,
    roster,
)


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
