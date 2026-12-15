#!/usr/bin/env python3
"""Live release checks. Each fixture owns its server and worker processes."""

from __future__ import annotations

import argparse
import itertools
import json
import math
import resource
import signal
import time
import traceback
import uuid
from pathlib import Path

from inspection import (
    Inspection,
    exercise_motion,
    inspect_slots,
    temporary_walk,
)
from match_client import (
    PROFILES,
    SPEEDS,
    STEP_NS,
    TICKS_PER_SECOND,
    Client,
    Json,
    LocalMatch,
    aligned,
    check,
    exchange,
    name,
    players,
    robots,
    roster,
)
from qualification import (
    check_files,
    check_index,
    localization_enabled,
    measure,
)
from replacement import (
    cancel,
    negative_cases,
    prepare,
    rejected,
    swap,
    unchanged,
)

CASES = (
    "controls",
    "isolation",
    "parameters",
    "replacement",
    "penalty_swap",
    "lost",
    "stall",
    "jitter",
    "stop_blocked",
    "restart",
    "disk",
    "segment_fault",
    "index_fault",
    "profiles",
    "automatic",
    "motion",
)


def add_ball(client: Client, x: float = 0, y: float = 0) -> Json:
    """Retry a committed mutation with the original ID and original revision."""
    start = client.snapshot()
    radius = start["scene"]["field"]["ball_radius"]
    pose = {"position_m": [x, y, radius], "orientation_xyzw": [0, 0, 0, 1]}
    add = {"Edit": {"add_ball": {"pose": pose, "velocity_m_s": [0, 0, 0]}}}
    key = uuid.uuid4().hex
    revision = start["revision"]
    effect = client.send(add, request=key, revision=revision)
    retry = client.send(add, request=key, revision=revision)
    check(effect == retry, "Retry changed command outcome")
    check(effect["revision"] > revision, "Missing edit revision")
    rejected(client, add, revision=revision)
    frame = client.wait(lambda s: s["revision"] >= effect["revision"])
    old = {ball["id"] for ball in start["scene"]["balls"]}
    (added,) = [b for b in frame["scene"]["balls"] if b["id"] not in old]
    return added


def edit(client: Client, action: Json) -> Json:
    outcome = client.send({"Edit": action})
    return client.wait(
        lambda s: s["revision"] >= outcome["revision"] and aligned(s),
        description="paused edit",
    )


def bounded_edits(client: Client, ball: Json) -> None:
    """Two temporary pauses must preserve the exact advance target."""
    client.send({"SetSpeed": 1})
    target = client.last["tick"] + 500
    obj = {"ball": ball["id"]}
    pose = ball["pose"]
    client.send({"Advance": 500})
    client.wait(lambda s: s["phase"] == "Running")
    client.send(
        {
            "Edit": {
                "move": {
                    "object": obj,
                    "pose": pose,
                    "clear_velocity": True,
                }
            }
        }
    )
    client.send({"Begin": obj})
    frozen = client.wait(aligned)
    check(frozen["tick"] < target, "Missed the advance under test")
    client.send({"Update": pose | {"position_m": [0.2, 0.1, 0.3]}})
    client.send({"Commit": pose})
    end = client.wait(lambda s: aligned(s) or s["tick"] > target, 4)
    check(end["tick"] == target, "Edit lost the bounded step count")
    client.send({"SetSpeed": 16})


def controls(match: LocalMatch) -> None:
    client = match.client
    roster = players(client.last)
    check(set(roster) == set(match.slots), "Unexpected roster")
    check(
        len({p["scope"] for p in roster.values()}) == len(roster), "Scope alias"
    )
    for slot, player in roster.items():
        check(
            player["scope"]
            == f"hulk_simulator/instances/{player['instance']}/{slot}",
            f"Bad active scope for {slot}",
        )
        check(
            len(robots(client.last)[slot]["links"]) == 24,
            "Missing articulated link",
        )
    with Client(client.address) as observer:
        rejected(observer, "Acquire")
        rejected(observer, "Resume")
        rejected(observer, "Stop")
        check(observer.last["session"] == client.session, "Wrong match")

    rejected(client, {"SetSpeed": 3.0})
    for speed in SPEEDS:
        client.send({"SetSpeed": speed})
        before = client.wait(lambda s, x=speed: s["speed"] == x)
        after = client.advance(1)
        for key, player in players(after).items():
            old = players(before)[key]["status"]
            status = player["status"]
            check(
                status["samples"] == old["samples"] + 1,
                f"{key} at {speed}x: {old['samples']} to {status['samples']}",
            )
            check(
                status["command_sequence"] > old["command_sequence"],
                "Stale motor command",
            )

    ball = add_ball(client)
    bounded_edits(client, ball)
    obj = {"ball": ball["id"]}
    point = ball["pose"]
    client.send("Resume")
    client.wait(lambda s: s["phase"] == "Running")
    client.send({"Begin": obj})
    frozen = client.wait(aligned)
    moved = point | {"position_m": [0.6, 0.1, point["position_m"][2]]}
    client.send({"Update": moved})
    client.send({"Commit": moved})
    client.wait(
        lambda s: s["phase"] == "Running" and s["tick"] > frozen["tick"]
    )
    client.send({"Begin": obj})
    frozen = client.wait(aligned)
    client.send({"Update": point})
    client.close()  # No release/cancel. The server must discard the gesture.
    match.client = client = Client(match.address)
    ready = client.wait(lambda s: s["operator"] is None and aligned(s))
    check(ready["tick"] == frozen["tick"], "Lost viewer restarted play")
    client.acquire()
    client.send("Whistle")
    edit(client, {"remove_ball": {"id": ball["id"]}})
    robot = roster["hulks/1"]["id"]
    edit(client, {"reset_robot": {"id": robot}})
    client.button(robot, 2, hold=True)
    frame = client.advance(100)
    check(
        players(frame)["hulks/1"]["status"]["primary"] == "Playing",
        "Held Walk ignored",
    )


def check_penalty(client: Client, slot: str) -> None:
    robot = players(client.last)[slot]["id"]
    client.send({"Referee": {"penalize": [robot, "pushing"]}})
    frame = client.advance(TICKS_PER_SECOND)
    for key, player in players(frame).items():
        check(
            (player["status"]["primary"] == "Penalized") == (key == slot),
            f"Penalty for {slot} misrouted to {key}",
        )
    client.send({"Referee": {"release": robot}})
    after = client.advance(TICKS_PER_SECOND)
    check(
        players(after)[slot]["status"]["primary"] != "Penalized",
        f"Release for {slot} ignored",
    )


def team_traffic(
    first: Json, end: Json, initial_budgets: list[int], final_budgets: list[int]
) -> bool:
    """Wait for the last adapter sends and budget debits after pausing."""
    baseline = players(first)
    delta = {}
    for slot, player in players(end).items():
        before = baseline[slot]["status"]["udp"]
        now = player["status"]["udp"]
        delta[slot] = (
            now["broadcasts"] - before["broadcasts"],
            [
                n - b
                for n, b in zip(
                    now["received_by_player"],
                    before["received_by_player"],
                    strict=True,
                )
            ],
        )
    for index, team in enumerate(("hulks", "opponents")):
        group = [slot for slot in delta if slot.startswith(f"{team}/")]
        if not group:
            continue
        initial = initial_budgets[index]
        final = final_budgets[index]
        if initial <= final or initial - final != sum(
            delta[s][0] for s in group
        ):
            return False
        for receiver in group:
            expected = [0] * 5
            for sender in group:
                if sender != receiver:
                    expected[baseline[sender]["id"]["number"] - 1] = delta[
                        sender
                    ][0]
            if delta[receiver][1] != expected:
                return False
    return True


def automatic(client: Client, seconds: float) -> Json:
    first = client.last
    desk = client.last["scene"]["referee"]
    check(desk["next"] == "kickoff", "Unexpected initial referee state")
    rejected(client, {"Referee": {"goal": "hulks"}})
    key = uuid.uuid4().hex
    call = {"Referee": "kickoff"}
    check(
        client.send(call, request=key) == client.send(call, request=key),
        "Duplicate call",
    )
    frame = client.advance(TICKS_PER_SECOND * 2)
    referee = frame["scene"]["referee"]
    check(referee["state"] == "Ready", f"Not Ready: {referee['state']}")
    check(
        {name(slot) for slot, _ in referee["returns"]} == players(frame).keys(),
        f"Incomplete GameController returns: {referee['returns']}",
    )
    for slot, player in players(frame).items():
        status = player["status"]
        check(
            status["away"] == slot.startswith("opponents/"),
            f"Wrong field side for {slot}",
        )
    check_penalty(client, "hulks/1")
    if "opponents/1" in players(frame):
        check_penalty(client, "opponents/1")
    client.send({"Referee": "set"})
    client.advance(TICKS_PER_SECOND)
    client.send({"Referee": "whistle"})
    client.advance(TICKS_PER_SECOND)
    client.send("Resume")
    start = client.last["tick"]
    target = start + round(seconds * TICKS_PER_SECOND)
    active_players = set()

    def reached(frame: Json, tick: int) -> bool:
        for key, player in players(frame).items():
            status = player["status"]
            if (
                status
                and status["primary"] == "Playing"
                and status["motion"] in ("Walk", "WalkWithVelocity", "Kick")
            ):
                active_players.add(key)
        return frame["tick"] >= tick

    live_edit = None
    if seconds >= 10:
        midway = client.wait(
            lambda s: reached(s, (start + target) // 2),
            max(60, seconds * 5),
            "mid-match edit",
        )
        ball = midway["scene"]["balls"][0]
        move = {
            "object": {"ball": ball["id"]},
            "pose": ball["pose"] | {"position_m": [0.4, -0.5, 0.3]},
            "clear_velocity": True,
        }
        live_edit = client.send({"Edit": {"move": move}})
        check(live_edit["revision"] > midway["revision"], "Lost live edit")
        client.wait(
            lambda s: (
                s["phase"] == "Running"
                and s["tick"] > live_edit["tick"]
                and s["revision"] >= live_edit["revision"]
            ),
            5,
            "playback after live edit",
        )
    client.wait(
        lambda s: reached(s, target), max(120, seconds * 10), "sustained match"
    )
    client.send("Pause")
    end = client.wait(
        lambda s: (
            aligned(s)
            and team_traffic(
                first,
                s,
                desk["budgets"],
                s["scene"]["referee"]["budgets"],
            )
        ),
        5,
        "automatic referee accounting and team delivery",
    )
    final = end["scene"]["referee"]
    if seconds >= 10 and len(players(end)) == 10:
        for team in ("hulks/", "opponents/"):
            check(
                any(slot.startswith(team) for slot in active_players),
                f"No active player on {team} during play",
            )
    check(final["decisions"], "No decisions")
    check(not end["metrics"]["watchdogs"], "Unexpected watchdog")
    ball = end["scene"]["balls"][0]
    edit(
        client,
        {
            "move": {
                "object": {"ball": ball["id"]},
                "pose": ball["pose"] | {"position_m": [1, 0, 0.2]},
                "clear_velocity": True,
            }
        },
    )
    client.advance(1)
    return {
        "initial_budgets": desk["budgets"],
        "final_budgets": final["budgets"],
        "traffic": {key: p["status"]["udp"] for key, p in players(end).items()},
        "score": final["score"],
        "live_edit": live_edit,
        "active_players": sorted(active_players),
        "metrics": end["metrics"],
    }


def replacement(
    match: LocalMatch, slot: str, args: argparse.Namespace
) -> list[Json]:
    client = match.client
    opening = client.advance(50)
    xy = robots(opening)[slot]["pose"]["position_m"][:2]
    blocking = add_ball(client, *xy)
    ticket = prepare(client, slot)
    check(ticket["placement"]["blocked"], "Occupied handover accepted")
    client.send({"Reposition": True})
    client.wait(lambda s: not s["replacement"]["placement"]["blocked"])
    cancel(client)
    edit(client, {"remove_ball": {"id": blocking["id"]}})
    add_ball(client, 0.5)
    negative_cases(match, slot)
    change = swap(
        client,
        slot,
        match=match,
        candidate=args.candidate,
        rosz=args.rosz,
        diagnostic=args.diagnostic,
    )
    client.advance(100)
    restore = swap(client, slot, match=match)
    check(
        restore["new_binary"] == change["old_binary"],
        "Failed to restore reference",
    )
    if args.diagnostic:
        topics = inspect_slots(client, args.rosz, [slot], lambda p: p.topics())
        check(
            change["diagnostic"] not in topics[slot],
            "Stale diagnostic after restoring the reference worker",
        )
    client.advance(100)
    return [change, restore]


def penalty_swap(
    match: LocalMatch, slot: str, args: argparse.Namespace
) -> Json:
    """Keep live game state and the assigned penalty position across builds."""
    client = match.client
    player = players(client.last)[slot]["id"]
    opening = client.last["scene"]["referee"]
    for action, seconds in (("kickoff", 2), ("set", 1), ("whistle", 2)):
        client.send({"Referee": action})
        client.advance(seconds * TICKS_PER_SECOND)
    goal = {"Referee": {"goal": "hulks"}}
    request = uuid.uuid4().hex
    check(
        client.send(goal, request=request)
        == client.send(goal, request=request),
        "Different receipts for a retried goal",
    )
    client.advance(TICKS_PER_SECOND)
    client.send({"Referee": {"penalize": [player, "pushing"]}})
    client.advance(TICKS_PER_SECOND)
    before = client.wait(
        lambda s: (
            aligned(s) and players(s)[slot]["status"]["primary"] == "Penalized"
        ),
        5,
        "penalty before replacement",
    )
    desk = before["scene"]["referee"]
    check(desk["score"] == [1, 0], f"Wrong score {desk['score']}")
    check(desk["budgets"] != opening["budgets"], "No budget debits")
    check(any(p["id"] == player for p in desk["penalties"]), "No penalty")
    position = robots(before)[slot]["pose"]["position_m"][:2]
    ticket = prepare(client, slot)
    client.send({"Reposition": True})
    preview = client.wait(
        lambda s: s["replacement"]["placement"]["reposition"],
        description="penalty placement preview",
    )["replacement"]["placement"]
    check(
        preview["blocked"] and preview["pose"] == ticket["placement"]["pose"],
        "Vacant spawn bypassed the penalty",
    )
    unchanged(before, cancel(client))
    change = swap(
        client,
        slot,
        match=match,
        candidate=args.candidate,
        rosz=args.rosz,
        diagnostic=args.diagnostic,
    )
    unchanged(before, client.last, except_slot=slot)
    new_position = robots(client.last)[slot]["pose"]["position_m"][:2]
    check(math.dist(position, new_position) < 0.001, "Penalty position changed")
    after = client.advance(TICKS_PER_SECOND)
    status = players(after)[slot]["status"]
    check(
        status["primary"] == "Penalized"
        and player["number"] in status["penalized"],
        "Fresh worker lost its penalty",
    )
    client.send({"Referee": {"release": player}})
    released = client.advance(TICKS_PER_SECOND)
    check(
        players(released)[slot]["status"]["primary"] != "Penalized",
        "Replacement did not receive the release",
    )
    return change | {"position": position, "referee": desk}


def lost(match: LocalMatch, slot: str) -> str:
    """A lost acknowledged worker leaves a vacant slot, never a rollback."""
    client = match.client
    swap(client, slot, match=match)
    frozen = client.snapshot()
    active = players(frozen)[slot]["instance"]
    match.workers[slot].kill()
    client.wait(
        lambda s: players(s)[slot]["instance"] != active,
        10,
        "vacant slot",
    )
    rejected(client, "Resume")
    ticket = prepare(client, slot)
    process = match.start_worker(slot, replace=ticket["token"])
    client.wait(lambda s: s["replacement"]["ready"], 90, "recovery warm-up")
    check(process.poll() is None, "Recovery candidate failed")
    client.send("CommitReplacement")
    after = client.wait(lambda s: not s["replacement"] and aligned(s))
    unchanged(frozen, after, except_slot=slot)
    match.workers[slot] = process
    client.advance(1)
    return active


def stall(match: LocalMatch, slot: str) -> None:
    """SIGSTOP only a child owned by this test, then release it for cleanup."""
    client = match.client
    worker = match.workers[slot]
    client.send("Resume")
    client.wait(lambda s: s["tick"] > 10)
    worker.send_signal(signal.SIGSTOP)
    try:
        frozen = client.wait(lambda s: s["phase"] == "Failed", 3, "watchdog")
        check(slot in frozen["error"], f"Missing blocker: {frozen['error']}")
        check(frozen["metrics"]["watchdogs"] > 0, "Missing watchdog count")
        check(
            frozen["scene"]["sampled_tick"] == frozen["tick"]
            and all(
                p["last_tick"] == frozen["tick"] for p in frozen["players"]
            ),
            "Failed match exposed a partially acknowledged step",
        )
        rejected(client, "Resume")
        check(
            client.snapshot()["tick"] == frozen["tick"],
            "Advanced with a stale motor command",
        )
    finally:
        worker.send_signal(signal.SIGCONT)
    drained = client.wait(
        lambda s: all(
            p["status"] and p["status"]["recording"]["complete"]
            for p in s["players"]
        ),
        12,
        "terminal recording acknowledgements",
        allow_failed=True,
    )
    check(
        drained["phase"] == "Failed"
        and drained["tick"] == frozen["tick"]
        and drained["scene"] == frozen["scene"]
        and all(p["scope"] is None for p in drained["players"]),
        "Finalizing workers changed the scene or left an active binding",
    )
    match.stop(suspended=slot)


def jitter(match: LocalMatch, slot: str) -> None:
    """Keep one slow grant in flight, then continue with normal short delays."""
    client = match.client
    before = client.advance(10)
    worker = match.workers[slot]
    client.send("ResetMetrics")
    worker.send_signal(signal.SIGSTOP)
    try:
        client.send({"Advance": 1})
        time.sleep(1.15)
    finally:
        worker.send_signal(signal.SIGCONT)
    recovered = client.wait(
        lambda s: s["tick"] == before["tick"] + 1 and aligned(s),
        5,
        "completion of the delayed tick",
    )
    check(
        players(recovered)[slot]["metrics"]["round_trip"]["max_ns"]
        > 1_000_000_000,
        "Suspension missed the delayed step",
    )
    check(not recovered["metrics"]["watchdogs"], "Delayed step timed out")
    for key, player in players(recovered).items():
        old = players(before)[key]
        status = player["status"]
        check(
            player["instance"] == old["instance"]
            and status["samples"] == old["status"]["samples"] + 1
            and status["generation"] == old["status"]["generation"]
            and player["metrics"]["command_age"]["count"] == 1
            and status["command_sequence"] > old["status"]["command_sequence"],
            f"Invalid sample or motor sequence after delay on {key}",
        )
    before = recovered
    client.send("ResetMetrics")
    client.send("Resume")
    for delay_ms in (4, 9, 15, 3, 10):
        target = client.last["tick"] + 5
        client.wait(lambda s, t=target: s["tick"] >= t)
        worker.send_signal(signal.SIGSTOP)
        try:
            time.sleep(delay_ms / 1000)
        finally:
            worker.send_signal(signal.SIGCONT)
    client.send("Pause")
    end = client.wait(aligned)
    steps = end["tick"] - before["tick"]
    check(not end["metrics"]["watchdogs"], "Unexpected watchdog")
    check(
        players(end)[slot]["metrics"]["round_trip"]["max_ns"] > 4_000_000,
        "Jitter injection missed worker requests",
    )
    for key, player in players(end).items():
        old = players(before)[key]["status"]
        check(
            player["status"]["samples"] - old["samples"] == steps
            and player["metrics"]["command_age"]["count"] == steps,
            f"Missing samples or motor commands on {key}",
        )


def stop_blocked(match: LocalMatch, slot: str) -> None:
    client = match.client
    worker = match.workers[slot]
    client.send("Resume")
    client.wait(lambda s: s["tick"] > 10)
    worker.send_signal(signal.SIGSTOP)
    try:
        # Stop must still interrupt the grace period after the old deadline.
        time.sleep(0.15)
        started = time.monotonic()
        client.stop()
        check(time.monotonic() - started < 0.09, "Stop waited for watchdog")
        check(client.last["phase"] == "Stopped", "Stop not acknowledged")
        check(not client.last["metrics"]["watchdogs"], "Stop fired watchdog")
    finally:
        worker.send_signal(signal.SIGCONT)
    match.stop(requested=True)


def disk(match: LocalMatch, slot: str) -> str:
    """Trigger EFBIG in one owned writer without filling the disk."""
    client = match.client
    worker = match.workers[slot]
    old = resource.prlimit(worker.pid, resource.RLIMIT_FSIZE)
    try:
        resource.prlimit(worker.pid, resource.RLIMIT_FSIZE, (4096, old[1]))
        client.send("Resume")
        client.wait(
            lambda s: players(s)[slot]["status"]["recording"]["error"],
            20,
            "visible recording error",
        )
        at = client.last["tick"]
        client.wait(lambda s: s["tick"] > at, 3, "play after recorder failure")
    finally:
        if worker.poll() is None:
            resource.prlimit(worker.pid, resource.RLIMIT_FSIZE, old)
    client.send("Pause")
    client.wait(aligned)
    return players(client.last)[slot]["instance"]


def segment_fault(match: LocalMatch, slot: str) -> str:
    """Prevent only the last worker-local receipt from being written."""
    snapshot = match.client.advance(20)
    worker = players(snapshot)[slot]
    directory = Path(worker["status"]["recording"]["directory"]).resolve()
    check(
        directory.is_relative_to((match.directory / "workers").resolve()),
        "Unexpected worker directory",
    )
    (directory / "segment.json").mkdir()
    return worker["instance"]


def index_fault(match: LocalMatch) -> None:
    """Block only the owned index destination until the error is visible."""
    client = match.client
    temporary = match.index.with_name("index.json.tmp")
    client.send("Resume")
    temporary.mkdir()
    try:
        failed = client.wait(
            lambda s: "Recording index" in (s["error"] or ""),
            6,
            "index write failure",
        )
        client.wait(lambda s: s["tick"] > failed["tick"] + 20)
    finally:
        temporary.rmdir()
    client.wait(lambda s: not s["error"], 6, "index write recovery")
    client.send("Pause")
    client.wait(aligned)


def isolation(match: LocalMatch, rosz: Path) -> Json:
    """Two private routers, independent clocks and identical ROS names."""
    first = match.client.last
    match.client.send("Release")
    match.client.close()
    with LocalMatch(
        match.directory / "second",
        match.server,
        match.robot,
        hulks=1,
        opponents=0,
        referee="automatic",
    ) as second:
        match.client = a = Client(match.address)
        unchanged(first, a.ready())
        b = second.client
        # Otherwise B starts its own kickoff on the first advancing tick.
        b.send({"Referee": {"enable": False}})
        initial = b.wait(
            lambda s: aligned(s) and not s["scene"]["referee"]["enabled"]
        )
        slot = "hulks/1"
        check(
            a.session != b.session
            and a.last["router"] != b.last["router"]
            and players(first)[slot]["scope"]
            != players(initial)[slot]["scope"],
            "Matches share a session, router or worker scope",
        )
        # Connect to the other router while explicitly requesting A's scope.
        crossed = first | {"router": initial["router"]}
        wrong = Inspection(rosz, crossed, slot)
        check(not wrong.topics(), "An instance leaked to the other router")
        a.acquire()
        a.send({"Referee": "kickoff"})
        played = a.advance(250)
        check(played["scene"]["referee"]["state"] == "Ready", "No kickoff")
        b.acquire()
        unchanged(initial, b.snapshot())
        other = b.advance(50)
        check(
            other["scene"]["referee"]["state"] == "Initial"
            and players(other)[slot]["status"]["primary"] == "Initial",
            f"Other match received unexpected state "
            f"{other['scene']['referee']['state']}/"
            f"{players(other)[slot]['status']['primary']}",
        )
        second.stop()
        check_index(
            second.index,
            b.session,
            {players(initial)[slot]["instance"]},
            enabled=False,
            worker_root=second.directory / "workers",
        )
    a.acquire()
    check(a.advance(1)["tick"] == 251, "Stopping B disturbed A")
    return {"session": b.session, "tick": other["tick"]}


def expected_failure(match: LocalMatch, case: str, affected: str) -> Json:
    data = json.loads(match.index.read_text())
    check(data["session"] == match.client.session, "Wrong failure index")
    (failed,) = [p for p in data["players"] if p["instance"] == affected]
    check(not failed["recording"]["complete"], "Failed recording marked clean")
    check(
        failed["failure"] if case == "lost" else failed["recording"]["error"],
        "Missing final worker or recorder failure",
    )
    if case == "segment_fault":
        check(
            not failed["failure"]
            and "segment.json" in failed["recording"]["error"],
            "The local write failure lost the remote recording receipt",
        )
    for row in data["players"]:
        if row["instance"] != affected and row["joined_tick"] is not None:
            check(row["recording"]["complete"], "Reachable peer lost recording")
    return {
        "instance": affected,
        "reason": failed["failure"] or failed["recording"]["error"],
        "index": str(match.index),
    }


def profiles() -> list[str | Json]:
    flags = ("filtering", "body_state", "localization")
    presets = {
        (False, False, False),
        (True, False, False),
        (True, True, False),
        (True, True, True),
    }
    return [
        *PROFILES,
        *(
            {"custom": dict(zip(flags, selected, strict=True))}
            for selected in itertools.product((False, True), repeat=3)
            if selected not in presets
        ),
    ]


def shared_parameters(match: LocalMatch, rosz: Path) -> Json:
    """A ROS-Z ball edit changes the match, including future replacements."""
    client = match.client
    slot = match.slots[-1]
    other = match.slots[0]

    def mass(player: str, new: float | None = None) -> float:
        inspection = Inspection(rosz, client.snapshot(), player)
        node = f"/{player}/simulator"
        settings = inspection.run("parameter", "snapshot", "--node", node)
        if new is not None:
            result = inspection.run(
                "parameter",
                "set",
                "ball.mass",
                str(new),
                "--node",
                node,
                "--layer",
                settings["layers"][-1],
                "--expected-revision",
                str(settings["revision"]),
            )
            check(result["successful"], "Shared ball mutation failed")
        return settings["effective"]["ball"]["mass"]

    original = client.advance(40)
    mass(slot, 0.42)
    ready = client.wait(
        lambda s: s["revision"] > original["revision"] and aligned(s),
        description="shared ball update",
    )
    unchanged(original, ready)
    check(abs(mass(other) - 0.42) < 1e-6, "Stale ball on peer")
    change = swap(client, slot, match=match)
    check(abs(mass(slot) - 0.42) < 1e-6, "New player lost shared ball")
    client.send({"SetSpeed": 1})
    client.send({"Advance": 1000})
    mass(other, 0.44)
    client.wait(
        lambda s: aligned(s) and s["tick"] == original["tick"] + 1000,
        description="resuming a bounded advance after a shared edit",
    )
    check(abs(mass(slot) - 0.44) < 1e-6, "Stale ball at final tick")
    return change


def check_profile(match: LocalMatch, rosz: Path | None, result: Json) -> None:
    client = match.client
    frame = client.advance(5 * TICKS_PER_SECOND)
    if localization_enabled(result["profile"]):
        # This is an acquisition test. The benchmark always preserves its
        # fixed warm-up, even if the worker has yet to acquire the field.
        while frame["tick"] < 15 * TICKS_PER_SECOND and any(
            not p["status"]["localized"] for p in frame["players"]
        ):
            frame = client.advance(TICKS_PER_SECOND)
    result["warmup_seconds"] = frame["tick"] / TICKS_PER_SECOND
    result["motion"] = "standing"
    measure(client, result, 3 * TICKS_PER_SECOND)
    if rosz:
        with temporary_walk(client, rosz, match.slots):
            client.advance(TICKS_PER_SECOND)
            result["walking"] = {"motion": "walking"}
            measure(client, result["walking"], 3 * TICKS_PER_SECOND)


def restart(match: LocalMatch, args: argparse.Namespace) -> Json:
    """Crash the owned backend, then reuse the endpoint with a new session."""
    client = match.client
    before = client.advance(30)
    old = {p["instance"] for p in before["players"]}
    tick_ns = before["origin_ns"] + before["tick"] * STEP_NS
    server = match.processes["server"]
    started = time.monotonic()
    server.kill()
    server.wait(timeout=5)
    match.stopped = True
    client.close()
    for label, process in match.workers.items():
        code = process.wait(timeout=max(0, 15 - (time.monotonic() - started)))
        check(code == 1, f"{label} did not report loss of the server ({code})")
    elapsed = time.monotonic() - started
    for player in before["players"]:
        directory = Path(player["status"]["recording"]["directory"])
        recording = json.loads((directory / "segment.json").read_text())
        check(
            recording["complete"], "Worker failed to finalize after server loss"
        )
        check(
            recording["end_ns"] == tick_ns, "Worker advanced without permission"
        )
        check_files(directory, enabled=args.record)
    with LocalMatch(
        match.directory / "restarted",
        match.server,
        match.robot,
        hulks=args.hulks,
        opponents=args.opponents,
        listen=match.address,
        **match.settings,
    ) as new:
        fresh = new.client
        current = {p["instance"] for p in fresh.last["players"]}
        check(
            new.address == match.address, "Restart did not reuse the listener"
        )
        check(fresh.session != client.session, "Session ID was reused")
        check(current.isdisjoint(old), "Worker ID was reused")
        stale = exchange(
            fresh.socket,
            {
                "Apply": {
                    "session": client.session,
                    "request": uuid.uuid4().hex,
                    "command": {"Advance": 200},
                    "revision": None,
                }
            },
        )
        check(
            "Wrong match session" in (stale["outcome"]["error"] or "")
            and stale["snapshot"]["tick"] == 0,
            "A stale request affected the new match",
        )
        final = fresh.advance(1)
        new.stop()
        return {
            "worker_exit_seconds": elapsed,
            "new_session": fresh.session,
            "end_tick": final["tick"],
            **check_index(
                new.index,
                fresh.session,
                current,
                enabled=args.record,
                worker_root=new.directory / "workers",
            ),
        }


def run(
    args: argparse.Namespace, case: str, profile: str | Json, directory: Path
) -> Json:
    slot = args.slot or ("hulks/3" if args.hulks >= 3 else "hulks/1")
    recording = args.record or case == "disk"
    with LocalMatch(
        directory,
        args.server,
        args.robot,
        hulks=args.hulks,
        opponents=args.opponents,
        profile=profile,
        record=recording,
        file_limit_test=case == "disk",
        speed=args.speed,
        referee="automatic"
        if case
        in (
            "automatic",
            "parameters",
            "isolation",
            "index_fault",
            "penalty_swap",
        )
        else "external",
        workspace=slot
        if case in ("replacement", "lost", "penalty_swap")
        else None,
    ) as match:
        client = match.client
        instances = {p["instance"] for p in client.last["players"]}
        result = {
            "case": case,
            "profile": profile,
            "session": client.session,
            "startup_s": match.startup_seconds,
        }
        if case in ("controls", "index_fault"):
            {"controls": controls, "index_fault": index_fault}[case](match)
        elif case == "isolation":
            result["other_match"] = isolation(match, args.rosz)
        elif case in ("parameters", "penalty_swap"):
            result["handover"] = (
                penalty_swap(match, slot, args)
                if case == "penalty_swap"
                else shared_parameters(match, args.rosz)
            )
            instances.add(result["handover"]["new"])
        elif case == "replacement":
            result["swaps"] = changes = replacement(match, slot, args)
            instances.update(change["new"] for change in changes)
        elif case == "automatic":
            result["automatic"] = automatic(client, args.seconds)
        elif case == "profiles":
            check_profile(match, args.rosz, result)
        elif case == "motion":
            result["motion"] = exercise_motion(client, args.rosz, slot)
        elif case == "restart":
            result.update(restart(match, args))
            return result
        else:
            affected = {
                "stall": stall,
                "jitter": jitter,
                "stop_blocked": stop_blocked,
                "lost": lost,
                "disk": disk,
                "segment_fault": segment_fault,
            }[case](match, slot)
        result["end_tick"] = match.client.last["tick"]
        match.stop()
        if case not in ("lost", "disk", "segment_fault"):
            result.update(
                check_index(
                    match.index,
                    client.session,
                    instances,
                    enabled=recording,
                    worker_root=directory.resolve() / "workers",
                )
            )
        else:
            result["injected_failure"] = expected_failure(match, case, affected)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", required=True, type=Path)
    parser.add_argument("--robot", required=True, type=Path)
    parser.add_argument(
        "--rosz", type=Path, help="Required for motion or diagnostics"
    )
    parser.add_argument(
        "--candidate", type=Path, help="Different compatible worker executable"
    )
    parser.add_argument(
        "--diagnostic", help="New candidate topic relative to robot namespace"
    )
    parser.add_argument("--hulks", choices=range(1, 6), type=int, default=1)
    parser.add_argument("--opponents", choices=range(6), type=int, default=0)
    parser.add_argument(
        "--slot",
        type=lambda name: name.removeprefix("/"),
        help="Target player for replacement, motion and worker faults",
    )
    parser.add_argument(
        "--profile", choices=PROFILES, default="motion_behavior"
    )
    parser.add_argument(
        "--all-profiles",
        action="store_true",
        help="Exercise each named case on all eight estimator combinations",
    )
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--speed", choices=SPEEDS, type=float, default=4)
    parser.add_argument(
        "--seconds", type=float, default=10, help="Automatic match duration"
    )
    parser.add_argument("--directory", type=Path, required=True)
    parser.add_argument("cases", choices=CASES, nargs="+")
    args = parser.parse_args()
    if args.slot is not None and args.slot not in roster(
        args.hulks, args.opponents
    ):
        parser.error("--slot must belong to the requested roster")
    if not 0.002 <= args.seconds <= 3600:
        parser.error("Use an automatic duration between 0.002 and 3600 s")
    if args.diagnostic and not args.candidate:
        parser.error("--diagnostic requires --candidate")
    if (
        args.diagnostic
        or {"motion", "parameters", "isolation"}.intersection(args.cases)
    ) and not args.rosz:
        parser.error("Pass --rosz /path/to/rosz")
    args.directory.mkdir(parents=True, exist_ok=False)
    ok = True
    with (args.directory / "results.jsonl").open("x") as stream:
        for index, case in enumerate(args.cases):
            for i, profile in enumerate(
                profiles()
                if case == "profiles" or args.all_profiles
                else [args.profile]
            ):
                path = args.directory / f"{index}-{case}-{i}"
                try:
                    row = run(args, case, profile, path)
                    row["success"] = True
                    print(
                        f"PASS {case} {profile} at tick {row['end_tick']}",
                        flush=True,
                    )
                except Exception as error:
                    ok = False
                    if path.is_dir():
                        (path / "failure.txt").write_text(
                            traceback.format_exc()
                        )
                    row = {
                        "case": case,
                        "profile": profile,
                        "success": False,
                        "error": f"{type(error).__name__}: {error}",
                    }
                    print(f"FAIL {case} {profile}: {row['error']}", flush=True)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                stream.flush()
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
