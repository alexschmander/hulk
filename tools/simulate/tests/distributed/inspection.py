"""Use the ordinary ROS-Z client on exactly one active instance scope."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
from collections.abc import Callable, Iterable, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from functools import partial
from pathlib import Path
from typing import TypeVar

from match_client import (
    CheckFailed,
    Client,
    Json,
    aligned,
    check,
    players,
    robots,
)

T = TypeVar("T")
MOTION_PATH = "control.injected_motion_command"
# Keep the walk and kick at fixed logical times in both backends. Discovering
# and reading topics takes variable wall time, even on loopback.
BALL_SETTLE_STEPS = 1000
BALL_OBSERVE_STEPS = 1000
WALK_START_TICK = 1 + BALL_SETTLE_STEPS + BALL_OBSERVE_STEPS
HEAD = {"Center": {"image_region_target": "Center"}}
WALK = {
    "WalkWithVelocity": {
        "head": HEAD,
        "velocity": [0.08, 0.0],
        "angular_velocity": 0.0,
    }
}
TURN = {
    "WalkWithVelocity": {
        "head": HEAD,
        "velocity": [0.0, 0.0],
        "angular_velocity": 0.3,
    }
}
KICK = {
    "Kick": {
        "head": HEAD,
        "target_speed": 2.0,
        "soft": False,
        "quick": False,
        "strong": False,
        "ball_position": [0.22, 0.03],
        "ball_velocity": [0.0, 0.0],
        "kick_direction": [1.0, 0.0],
    }
}


class Inspection:
    def __init__(self, binary: Path, snapshot: Json, slot: str) -> None:
        self.binary = binary.resolve(strict=True)
        self.slot = slot
        player = players(snapshot)[slot]
        scope = player["scope"]
        check(
            scope
            and scope
            == f"hulk_simulator/instances/{player['instance']}/{slot}",
            f"Missing or incorrect active scope for {slot}",
        )
        self.config = {
            "mode": "client",
            "namespace": scope,
            "listen": {"endpoints": []},
            "connect": {"endpoints": [snapshot["router"]]},
            "scouting": {
                "multicast": {"enabled": False},
                "gossip": {"enabled": False},
            },
        }

    def run(self, *args: str) -> Json | list[Json]:
        with tempfile.NamedTemporaryFile("w", suffix=".json5") as config:
            json.dump(self.config, config)
            config.flush()
            result = subprocess.run(  # noqa: S603
                [self.binary, "--config", config.name, "--json", *args],
                env={**os.environ, "TOKIO_WORKER_THREADS": "2"},
                timeout=20,
                text=True,
                capture_output=True,
                check=False,
            )
        check(
            result.returncode == 0,
            f"{self.slot} {args} failed: {result.stderr[-1000:]}",
        )
        return json.loads(result.stdout)

    def motion(
        self, command: Json | None, *, require_empty: bool = False
    ) -> Callable[[], None]:
        """Write to the live layer with a revision check."""
        node = f"/{self.slot}/behavior_node"
        params = self.run("parameter", "snapshot", "--node", node)
        layer = params["layers"][-1]
        check(Path(layer).name == "live", f"No live layer on {node}: {layer}")
        if require_empty:
            check(
                params["effective"]["control"].get("injected_motion_command")
                is None,
                f"Refusing to overwrite a motion override on {node}",
            )
        mutation = self.run(
            "parameter",
            "set",
            MOTION_PATH,
            json.dumps(command),
            "--node",
            node,
            "--layer",
            layer,
            "--expected-revision",
            str(params["revision"]),
        )
        check(mutation["successful"], f"{node} rejected motion override")

        def restore() -> None:
            control = params["layer_overlays"][-1].get("control", {})
            path = "injected_motion_command"
            action = (
                ["set", MOTION_PATH, json.dumps(control[path])]
                if path in control
                else ["reset", MOTION_PATH]
            )
            result = self.run(
                "parameter",
                *action,
                "--node",
                node,
                "--layer",
                layer,
                "--expected-revision",
                str(mutation["committed_revision"]),
            )
            check(result["successful"], f"Could not restore {node}")

        return restore

    def topics(self) -> set[str]:
        rows = self.run("list", "topics")
        return {row["name"] for row in rows if row["publishers"]}

    def echo(self, topic: str) -> Json:
        full_name = f"/{self.slot}/{topic}"
        result = self.run("echo", full_name, "--count", "1", "--timeout", "8")
        check(
            result["topic"] == full_name and result["schema_hash"],
            f"Missing payload for {full_name}",
        )
        return result


def _queries(
    client: Client, queries: dict[str, Callable[[], T]]
) -> dict[str, T]:
    """Renew the operator lease during ROS-Z discovery and parameter writes."""
    with ThreadPoolExecutor(max_workers=4) as pool:
        pending = {slot: pool.submit(query) for slot, query in queries.items()}
        client.wait(
            lambda _: all(task.done() for task in pending.values()), 90, "ROS-Z"
        )
        return {slot: task.result() for slot, task in pending.items()}


def inspect_slots(
    client: Client,
    binary: Path,
    slots: Iterable[str],
    operation: Callable[[Inspection], T],
) -> dict[str, T]:
    snapshot = client.snapshot()
    return _queries(
        client,
        {
            slot: partial(operation, Inspection(binary, snapshot, slot))
            for slot in slots
        },
    )


@contextmanager
def temporary_walk(
    client: Client, binary: Path, slots: Iterable[str]
) -> Iterator[None]:
    """Release every successful override even if another player rejected it."""
    rollback: dict[str, Callable[[], None]] = {}

    def inject(probe: Inspection) -> None:
        rollback[probe.slot] = probe.motion(WALK, require_empty=True)

    try:
        inspect_slots(client, binary, slots, inject)
        yield
    finally:
        # A terminal session has retired every scope. For a live session
        # restore only the original instances and their original revisions.
        if rollback and client.last["phase"] not in ("Failed", "Stopped"):
            primary = sys.exception()
            try:
                _queries(client, rollback)
            except Exception as cleanup:
                if isinstance(primary, Exception):
                    msg = f"{primary}. Motion cleanup also failed: {cleanup}"
                    raise CheckFailed(msg) from primary
                raise


def yaw(pose: Json) -> float:
    x, y, z, w = pose["orientation_xyzw"]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def relative_position(
    pose: Json, forward: float, left: float, z: float
) -> list[float]:
    x, y, _ = pose["position_m"]
    c, s = math.cos(yaw(pose)), math.sin(yaw(pose))
    return [x + c * forward - s * left, y + s * forward + c * left, z]


def look_at_ball(radius: float) -> Json:
    return {
        "Stand": {
            "head": {
                "LookAt": {
                    "target": [1.0, 0],
                    "height_above_ground": radius,
                    "image_region_target": "Center",
                }
            }
        }
    }


def _ball_probe(client: Client, binary: Path, slot: str) -> Json:
    robot = robots(client.last)[slot]["pose"]
    radius = client.last["scene"]["field"]["ball_radius"]
    position = relative_position(robot, 1.0, 0, radius)
    client.send(
        {
            "Edit": {
                "add_ball": {
                    "pose": {
                        "position_m": position,
                        "orientation_xyzw": [0, 0, 0, 1],
                    },
                    "velocity_m_s": [0, 0, 0],
                }
            }
        }
    )
    client.wait(lambda s: s["scene"]["balls"] and aligned(s))
    stand = look_at_ball(radius)
    inspect_slots(client, binary, [slot], lambda probe: probe.motion(stand))
    client.advance(BALL_SETTLE_STEPS)
    robot_probe = Inspection(binary, client.last, slot)
    topics = (
        "ground_truth/ball_filter/ball_position",
        "ball_filter/ball_position",
    )
    with ThreadPoolExecutor(max_workers=2) as pool:
        reads = [pool.submit(robot_probe.echo, topic) for topic in topics]
        client.advance(BALL_OBSERVE_STEPS)
        client.wait(
            lambda _: all(task.done() for task in reads),
            20,
            "ball observations",
        )
        truth, estimate = (task.result()["data"] for task in reads)
    check(truth and estimate, f"No ball estimate at {slot}")
    errors = {
        key: math.dist(estimate[key], truth[key])
        for key in ("position", "velocity")
    }
    check(max(errors.values()) < 0.15, f"Ball tracking errors: {errors}")
    return errors


def exercise_motion(client: Client, binary: Path, slot: str) -> Json:
    """Drive real behavior parameters and observe independent physics."""
    graph = inspect_slots(
        client, binary, players(client.last), lambda probe: probe.topics()
    )
    for selected, topics in graph.items():
        check(
            {
                f"/{selected}/logs",
                f"/{selected}/ground_truth/robot_kinematics",
                f"/{selected}/inputs/low_state",
            }
            <= topics,
            f"Missing robot observation topics on {selected}",
        )
        check(
            not any(
                f"/{other}/logs" in topics
                for other in graph
                if other != selected
            ),
            f"Another player's logs appeared in {selected}",
        )
    client.send({"SetSpeed": 1})
    client.advance(1)
    errors = _ball_probe(client, binary, slot)
    ball = client.last["scene"]["balls"][0]
    client.send({"Edit": {"remove_ball": {"id": ball["id"]}}})
    client.wait(lambda s: not s["scene"]["balls"] and aligned(s))

    def pose() -> Json:
        return robots(client.last)[slot]["pose"]

    start = pose()
    inspect_slots(client, binary, [slot], lambda p: p.motion(WALK))
    walking_start_tick = client.last["tick"]
    check(walking_start_tick == WALK_START_TICK, "Unexpected walk start tick")
    walking_start_ns = players(client.last)[slot]["status"]["clock_ns"]
    client.advance(1500)
    distance = math.dist(start["position_m"][:2], pose()["position_m"][:2])
    check(distance > 0.05, f"Insufficient walking distance {distance}")
    start = pose()
    inspect_slots(client, binary, [slot], lambda p: p.motion(TURN))
    client.advance(1000)
    turn = math.remainder(yaw(pose()) - yaw(start), math.tau)
    check(turn > 0.1, f"No positive turn, measured {turn} rad")
    inspect_slots(
        client, binary, [slot], lambda p: p.motion({"Stand": {"head": HEAD}})
    )
    client.advance(500)
    position = relative_position(
        pose(),
        *KICK["Kick"]["ball_position"],
        client.last["scene"]["field"]["ball_radius"],
    )
    client.send(
        {
            "Edit": {
                "add_ball": {
                    "pose": {
                        "position_m": position,
                        "orientation_xyzw": [0, 0, 0, 1],
                    },
                    "velocity_m_s": [0, 0, 0],
                }
            }
        }
    )
    client.wait(lambda s: s["scene"]["balls"] and aligned(s))
    inspect_slots(client, binary, [slot], lambda p: p.motion(KICK))
    client.advance(1000)
    status = players(client.last)[slot]["status"]
    check(status["kick"], "No kick command reached the robot")
    ball = client.last["scene"]["balls"][0]
    travel = math.dist(ball["pose"]["position_m"][:2], position[:2])
    check(travel > 0.05, f"Kick did not move the ball: {travel}")
    inspect_slots(client, binary, [slot], lambda p: p.motion(None))
    player_id = players(client.last)[slot]["id"]
    old_epoch = robots(client.last)[slot]["epoch"]
    rotation = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    client.send(
        {
            "Edit": {
                "move": {
                    "object": {"robot": player_id},
                    "pose": pose() | {"orientation_xyzw": rotation},
                    "clear_velocity": True,
                }
            }
        }
    )
    client.send("Resume")
    client.wait(
        lambda s: players(s)[slot]["status"]["posture"] == "Fallen",
        8,
        "fall detection",
    )
    client.send("Pause")
    fallen = client.wait(aligned)
    posture = players(fallen)[slot]["status"]["posture"]
    displaced = robots(fallen)[slot]["epoch"]
    check(displaced > old_epoch, "Moving the robot kept its old camera epoch")
    # Fall protection enters Damping. Use the same Stand sequence as a robot
    # operator so a dropped, unprepared Custom request cannot look like success.
    client.button(player_id, 1)
    client.send({"Edit": {"reset_robot": {"id": player_id}}})
    client.advance(500)
    prepared = players(client.last)[slot]["status"]
    check(
        prepared["posture"] == "Upright"
        and prepared["mode"] == "Prepare"
        and robots(client.last)[slot]["epoch"] > displaced,
        "Reset did not reach upright Prepare with a new camera epoch",
    )
    client.button(player_id, 1, hold=True)
    client.advance(500)
    reset = players(client.last)[slot]["status"]
    check(
        reset["posture"] == "Upright"
        and reset["mode"] == "Custom"
        and reset["primary"] == "Initial"
        and pose()["position_m"][2] > 0.35,
        "Reset did not restore standing control",
    )
    return {
        "walking_start_tick": walking_start_tick,
        "walking_start_ns": walking_start_ns,
        "distance_m": distance,
        "turn_rad": turn,
        "ball_travel_m": travel,
        "ball_tracking_errors": errors,
        "fall": posture,
    }
