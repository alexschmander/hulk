"""Verify GameController through ten real workers and the match UDP gateway.

Use roundtrip.sh for the upstream driver build and network isolation.
An attached session is left paused. An owned session is explicitly stopped.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from contextlib import ExitStack, contextmanager
from pathlib import Path
from typing import TYPE_CHECKING

import virtual_lan

if TYPE_CHECKING:
    from collections.abc import Iterator

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
from acceptance import add_ball, automatic, team_traffic
from match_client import (
    Client,
    Json,
    LocalMatch,
    aligned,
    check,
    players,
    roster,
)
from replacement import swap


def statuses(snapshot: Json) -> dict[str, Json]:
    return {key: value["status"] for key, value in players(snapshot).items()}


def ready(snapshot: Json, penalized: str | None) -> bool:
    """Verify both teams' views and the affected individual primary state."""
    for name, state in statuses(snapshot).items():
        team, number = name.split("/")
        if not (
            state["filtered_game_state"] == "Ready"
            and state["raw_game_state"] == "Ready"
            and state["away"] == (team == "opponents")
            and state["kicking_team"]
            == ("Hulks" if team == "hulks" else "Opponent")
            and state["penalized"] == ([3] if team == penalized else [])
            and (state["primary"] == "Penalized")
            == (team == penalized and number == "3")
        ):
            return False
    return True


def playing(snapshot: Json) -> bool:
    states = statuses(snapshot)
    return all(
        state["raw_game_state"] == "Playing" for state in states.values()
    ) and all(
        any(
            name.startswith(f"{team}/")
            and state["motion"] in ("Walk", "WalkWithVelocity")
            for name, state in states.items()
        )
        for team in ("hulks", "opponents")
    )


def balanced(snapshot: Json, baseline: Json) -> bool:
    """Check all 40 peer routes and one real budget charge per original."""
    start = statuses(baseline)
    end = statuses(snapshot)
    first, last = [], []
    for side in ("hulks", "opponents"):
        leader = f"{side}/1"
        first.append(start[leader]["remaining_messages"])
        last.append(end[leader]["remaining_messages"])
    if None in first or None in last:
        return False
    return team_traffic(baseline, snapshot, first, last) and all(
        state["udp"][counter] > start[name]["udp"][counter]
        for name, state in end.items()
        for counter in ("returns", "states")
    )


def exercise(
    client: Client, exchange: Path, relocation: LocalMatch | None
) -> None:
    def mark(stage: str) -> None:
        print(f"Observed {stage} at tick {client.last['tick']}", flush=True)
        (exchange / stage).write_text(json.dumps(statuses(client.last)))

    client.send({"SetSpeed": 1.0})
    client.send("Resume")
    baseline = {}
    for stage, side in (
        ("ready", None),
        ("penalized", "hulks"),
        ("unpenalized", None),
        ("opponent_penalized", "opponents"),
        ("opponent_unpenalized", None),
    ):
        client.wait(
            lambda frame, team=side: ready(frame, team),
            description=stage,
        )
        if stage == "ready":
            if relocation:
                relocate(relocation, exchange)
            baseline = client.last
            client.send({"SetSpeed": 0.5})
        elif stage == "unpenalized":
            client.send({"SetSpeed": 2.0})
        elif stage == "opponent_unpenalized":
            client.send({"SetSpeed": 1.0})
        mark(stage)
    client.wait(
        lambda frame: all(
            state["filtered_game_state"] == "Set"
            for state in statuses(frame).values()
        ),
        description="Set for all players",
    )
    client.send("Whistle")
    client.wait(
        lambda frame: all(
            state["filtered_game_state"] == "Playing"
            and state["raw_game_state"] == "Set"
            for state in statuses(frame).values()
        ),
        description="whistle starts play before the controller",
    )
    mark("whistle_in_set")
    client.wait(playing, description="Playing and walking on both sides")
    counts = statuses(baseline)
    client.wait(
        lambda frame: all(
            state["udp"]["broadcasts"] > counts[name]["udp"]["broadcasts"]
            for name, state in statuses(frame).items()
        ),
        description="HSL broadcast from every player",
    )
    client.send("Pause")
    frozen = client.wait(aligned, description="paused clocks")
    before = {k: v["remaining_time_s"] for k, v in statuses(frozen).items()}

    def countdown(frame: Json) -> bool:
        check(
            aligned(frame) and frame["tick"] == frozen["tick"],
            "A robot clock moved during the controller countdown",
        )
        return all(
            state["remaining_time_s"] is not None
            and before[name] - state["remaining_time_s"] >= 2
            for name, state in statuses(frame).items()
        )

    client.wait(countdown, 10, "external clock advances during pause")
    client.wait(
        lambda frame: countdown(frame) and balanced(frame, baseline),
        5,
        "all teammate deliveries and one budget charge per broadcast",
    )
    mark("paused_clock")
    client.wait(
        lambda frame: (
            (exchange / "returns_paused").exists() and countdown(frame)
        ),
        12,
        "upstream lost fresh returns",
    )
    budgets = json.loads((exchange / "paused_budgets.json").read_text())
    for key, state in statuses(client.last).items():
        check(
            state["remaining_messages"] == budgets[key.split("/")[0]],
            f"{key} sees a different budget from the GameController",
        )
    print(f"Confirmed upstream paused budgets {budgets}", flush=True)
    client.send("Resume")
    client.wait(
        lambda frame: (
            (exchange / "returns_resumed").exists()
            and frame["tick"] > frozen["tick"]
        ),
        12,
        "upstream accepted all ten fresh returns",
    )


def relocate(owned: LocalMatch, exchange: Path) -> None:
    """Move H3 off and back onto its own network without moving the world."""
    slot = "hulks/3"
    initial = owned.worker_prefixes[slot]
    compute = owned.worker_prefixes["hulks/1"]

    def network(key: str) -> str:
        return os.readlink(f"/proc/{owned.workers[key].pid}/ns/net")

    developer_net = network(slot)
    compute_net = network("hulks/1")
    check(developer_net != compute_net, "Missing private developer network")
    client = owned.client
    moves = []
    for prefix, destination, host in (
        (compute, compute_net, "compute_a"),
        (initial, developer_net, "developer"),
    ):
        client.send("Pause")
        frozen = client.wait(aligned, description="paused handover")
        owned.worker_prefixes[slot] = prefix
        move = swap(client, slot, match=owned, host=host)
        check(
            network(slot) == destination, "Replacement used the wrong network"
        )
        frame = client.wait(
            lambda s: statuses(s)[slot]["raw_game_state"] == "Ready",
            5,
            "current GameController state at the frozen tick",
        )
        check(aligned(frame) and frame["tick"] == frozen["tick"], "Unpaused")
        udp = statuses(frame)[slot]["udp"]
        check(
            udp["states"] and not udp["broadcasts"] and not udp["returns"],
            f"Unexpected traffic on a newly activated paused H3: {udp}",
        )
        moves.append({**move, "network": destination, "paused_udp": udp})
        print(json.dumps(moves[-1]), flush=True)
        (exchange / "handover.json").write_text(json.dumps(moves, indent=2))
        client.send("Resume")
        client.wait(
            lambda s, previous=udp["returns"]: (
                ready(s, None)
                and statuses(s)[slot]["udp"]["returns"] > previous
            ),
            description="fresh return from the new H3",
        )


@contextmanager
def session(
    args: argparse.Namespace, exchange: Path
) -> Iterator[tuple[Client, str, list[str], LocalMatch | None]]:
    if args.distributed or args.namespaces:
        server, robot = map(Path, args.distributed or args.namespaces)
        with ExitStack() as stack:
            options = {}
            controller = []
            if args.namespaces:
                options["listen"] = virtual_lan.SERVER
                options["placement"] = virtual_lan.PLACEMENT
                options["worker_prefixes"], controller = stack.enter_context(
                    virtual_lan.hosts(exchange)
                )
            with LocalMatch(
                exchange / "match", server, robot, referee="external", **options
            ) as owned:
                if not owned.client.last["scene"]["balls"]:
                    add_ball(owned.client)
                interface = "eth0" if args.namespaces else "lo"
                move = owned if args.namespaces else None
                yield owned.client, interface, controller, move
            if args.namespaces:
                # Restart on the same addresses with a private controller.
                with LocalMatch(
                    exchange / "automatic",
                    server,
                    robot,
                    referee="automatic",
                    **options,
                ) as replay:
                    result = automatic(replay.client, seconds=5)
                    (exchange / "automatic.json").write_text(
                        json.dumps(result, indent=2)
                    )
                    print(
                        "Confirmed automatic referee delivery and accounting",
                        flush=True,
                    )
    else:
        address, interface = args.attach
        with Client(address) as attached:
            attached.ready()
            try:
                yield attached, interface, [], None
            finally:
                if attached.last["phase"] == "Running":
                    attached.send("Pause")
                    attached.wait(aligned, description="final pause")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("driver", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--distributed", nargs=2, metavar=("SERVER", "ROBOT"))
    mode.add_argument("--namespaces", nargs=2, metavar=("SERVER", "ROBOT"))
    mode.add_argument("--attach", nargs=2, metavar=("MATCH", "INTERFACE"))
    args = parser.parse_args()
    exchange = Path(os.environ["HSL_EXCHANGE"])
    with session(args, exchange) as (client, interface, controller, move):
        check(
            set(players(client.last)) == set(roster(5, 5))
            and client.last["settings"]["referee"] == "external",
            "The GameController test requires an external 5v5 match",
        )
        env = {
            **os.environ,
            "HSL_INTERFACE": interface,
            "HSL_PLAYERS": "5",
            "SIMULATOR_TEST_OPPONENTS": "5",
        }
        command = [*controller, args.driver]
        with subprocess.Popen(command, env=env) as driver:  # noqa: S603
            try:
                exercise(client, exchange, move)
                check(driver.wait(timeout=10) == 0, "Upstream driver failed")
            finally:
                if driver.poll() is None:
                    driver.terminate()
                (exchange / "last-snapshot.json").write_text(
                    json.dumps(client.last, indent=2)
                )


if __name__ == "__main__":
    main()
