#!/usr/bin/env python3
"""Compare distributed motion with an in-process MCP build."""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path

from inspection import (
    BALL_OBSERVE_STEPS,
    BALL_SETTLE_STEPS,
    HEAD,
    KICK,
    MOTION_PATH,
    TURN,
    WALK,
    WALK_START_TICK,
    look_at_ball,
    relative_position,
    yaw,
)
from match_client import Json, check

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mcp_smoke import Client

POSTURE = "fall_detection/status"
TRUTH = "ground_truth/ball_filter/ball_position"
ESTIMATE = "ball_filter/ball_position"


class LocalPlayer:
    """Control one owned H1 through the existing headless interface."""

    def __init__(
        self, client: Client, directory: Path, profile: str | Json
    ) -> None:
        self.client = client
        session = client.complete(
            "simulator_start",
            configuration={
                "location": "hsl_middle",
                "profile": profile["custom"]
                if isinstance(profile, dict)
                else profile,
                "referee": "external",
                "competition": "middle",
                "robot_count": 1,
                "opponent_count": 0,
                "rendering": "disabled",
                "recording_root": str(directory / "recordings"),
            },
        )
        self.sid = session["session_id"]
        (self.target,) = (
            t["target_id"] for t in session["targets"] if t["kind"] == "robot"
        )
        client.begin(
            "rosz_observe",
            target_id=self.target,
            sources=[
                {"topic": topic}
                for topic in (
                    POSTURE,
                    TRUTH,
                    ESTIMATE,
                    "primary_state",
                    "field_dimensions",
                )
            ],
            retention={"max_samples_per_topic": 1, "max_bytes": 131072},
        )

    def latest(self, topic: str) -> Json:
        read = self.client.call(
            "rosz_read",
            target_id=self.target,
            sources=[{"topic": topic}],
            query={"kind": "latest"},
        )
        check(len(read["samples"]) == 1, f"No sample for {topic}")
        value = read["samples"][0]["value"]
        if isinstance(value, dict) and value.get("$type") == "some":
            return value["value"]
        return value

    def control(self, kind: str, **args: object) -> Json:
        return self.client.complete(
            "simulator_control",
            session_id=self.sid,
            command={"kind": kind, **args},
        )

    def advance(self, steps: int) -> None:
        result = self.control("advance", steps=steps)
        check(
            result["advanced_steps"] == steps
            and result["session"]["state"] == "paused",
            f"Failed to advance {steps} steps",
        )

    def entity(self, kind: str) -> Json:
        scene = self.client.call("scene_read", session_id=self.sid)
        (obj,) = (e for e in scene["entities"] if e["kind"] == kind)
        return obj

    def pose(self) -> Json:
        return self.entity("robot")["pose"]

    def edit(self, kind: str, **args: object) -> None:
        scene = self.client.call("scene_read", session_id=self.sid)
        self.client.complete(
            "scene_edit",
            session_id=self.sid,
            expected_scene_revision=scene["scene_revision"],
            edit={"kind": kind, **args},
        )

    def motion(self, value: Json | None) -> None:
        params = self.client.call(
            "rosz_parameter_read", target_id=self.target, node="behavior_node"
        )
        self.client.complete(
            "rosz_parameter_write",
            target_id=self.target,
            node="behavior_node",
            action={
                "kind": "set",
                "expected_revision": params["revision"],
                "writes": [
                    {
                        "path": MOTION_PATH,
                        "layer": params["layers"][-1],
                        "value": value,
                    }
                ],
            },
        )

    def stand(self, gesture: str) -> None:
        self.client.complete(
            "simulator_input",
            session_id=self.sid,
            input={
                "kind": "body_button",
                "button": "stand",
                "target_id": self.target,
                "gesture": gesture,
            },
        )

    @property
    def radius(self) -> float:
        return self.latest("field_dimensions")["ball_radius"]

    def ball(self, forward: float, left: float) -> list[float]:
        position = relative_position(self.pose(), forward, left, self.radius)
        self.edit(
            "add_ball",
            pose={
                "frame": "world",
                "position_m": position,
                "orientation_xyzw": [0, 0, 0, 1],
            },
            linear_velocity_m_s=[0, 0, 0],
        )
        return position


def exercise(player: LocalPlayer, *, recover: bool) -> Json:
    player.control("set_speed", factor=1)
    player.advance(1)
    player.ball(1, 0)
    player.motion(look_at_ball(player.radius))
    player.advance(BALL_SETTLE_STEPS)
    player.advance(BALL_OBSERVE_STEPS)
    truth, estimate = player.latest(TRUTH), player.latest(ESTIMATE)
    check(truth and estimate, "Missing local ball observation")
    errors = {
        key: math.dist(estimate[key], truth[key])
        for key in ("position", "velocity")
    }
    check(max(errors.values()) < 0.15, f"Local ball tracking errors {errors}")
    player.edit("remove_ball", entity_id=player.entity("ball")["entity_id"])
    start = player.pose()
    player.motion(WALK)
    player.advance(1500)
    distance = math.dist(
        start["position_m"][:2], player.pose()["position_m"][:2]
    )
    check(distance > 0.05, f"Insufficient local walking distance {distance}")
    start = player.pose()
    player.motion(TURN)
    player.advance(1000)
    turn = math.remainder(yaw(player.pose()) - yaw(start), math.tau)
    check(turn > 0.1, f"No local turn, measured {turn} rad")
    player.motion({"Stand": {"head": HEAD}})
    player.advance(500)
    position = player.ball(*KICK["Kick"]["ball_position"])
    player.motion(KICK)
    player.advance(1000)
    travel = math.dist(
        player.entity("ball")["pose"]["position_m"][:2], position[:2]
    )
    check(travel > 0.05, f"Local kick did not move the ball {travel}")
    player.motion(None)

    robot = player.entity("robot")
    rotation = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    player.edit(
        "move_object",
        entity_id=robot["entity_id"],
        pose=robot["pose"] | {"orientation_xyzw": rotation},
        clear_velocity=True,
    )
    for _ in range(40):
        player.advance(50)
        posture = player.latest(POSTURE)["posture"]["variant_name"]
        if posture == "Fallen":
            break
    check(posture == "Fallen", f"No local fall, observed {posture}")
    if recover:
        player.stand("tap")
        player.edit("reset_robot_pose", target_id=player.target)
        player.advance(500)
        player.stand("hold")
        player.advance(500)
        check(
            player.latest(POSTURE)["posture"]["variant_name"] == "Upright"
            and player.pose()["position_m"][2] > 0.35
            and player.latest("primary_state")["variant_name"] == "Initial",
            "Failed to recover after local fall",
        )
    player.control("stop")
    return {
        "distance_m": distance,
        "turn_rad": turn,
        "ball_travel_m": travel,
        "ball_tracking_errors": errors,
        "fall": posture,
        "recovered": True if recover else None,
    }


def compare(binary: Path, row: Json, *, recover: bool) -> Json:
    check(row["success"], "Refusing to compare a failed distributed run")
    check(len(row["recordings"]) == 1, "Use a one-player motion trial")
    check(
        row["motion"].get("walking_start_tick") == WALK_START_TICK,
        "Repeat the distributed motion trial with the same timing",
    )
    with tempfile.TemporaryDirectory(prefix="local-motion-") as name:
        directory = Path(name)
        client = Client(str(binary.resolve(strict=True)), directory)
        try:
            player = LocalPlayer(client, directory, row["profile"])
            local = exercise(player, recover=recover)
        except Exception:
            print(
                (directory / "stderr.log").read_text()[-2000:], file=sys.stderr
            )
            raise
        finally:
            client.close()
        (finished,) = (
            json.loads(path.read_text())
            for path in directory.rglob("finished.json")
        )
        check(not finished["error"], f"Local recorder failure {finished}")
    remote = row["motion"]
    return {
        "session": row["session"],
        "profile": row["profile"],
        "local": local,
        "distributed": remote,
        "difference": {
            key: remote[key] - local[key]
            for key in ("distance_m", "turn_rad", "ball_travel_m")
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--binary", required=True, type=Path, help="Local simulator-mcp build"
    )
    parser.add_argument(
        "--distributed",
        required=True,
        type=Path,
        help="Single-H1 motion results.jsonl",
    )
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument(
        "--until-fall",
        action="store_true",
        help="For old MCP builds without working body buttons, omit recovery",
    )
    args = parser.parse_args()
    with args.distributed.open() as source, args.output.open("x") as output:
        for row in map(json.loads, source):
            if row["case"] == "motion":
                result = compare(args.binary, row, recover=not args.until_fall)
                print(json.dumps(result), file=output, flush=True)
                print(
                    f"PASS {row['profile']} {result['difference']}", flush=True
                )
        check(output.tell(), "No distributed motion trials")


if __name__ == "__main__":
    main()
