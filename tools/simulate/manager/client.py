"""Synchronous simulator viewer shared by the workspace CLI and live tests."""

from __future__ import annotations

import json
import socket
import struct
import time
import uuid
from collections.abc import Callable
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
