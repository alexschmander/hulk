#!/usr/bin/env python3
"""Exercise paused handover on a local fixture or an existing LAN match."""

from __future__ import annotations

import argparse
import json
import shlex
import shutil
import socket
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

from inspection import inspect_slots
from match_client import (
    STEP_NS,
    VERSION,
    Client,
    CommandError,
    Json,
    LocalMatch,
    aligned,
    check,
    exchange,
    players,
    robots,
)


def rejected(client: Client, command: str | Json, **options: int) -> None:
    try:
        client.send(command, **options)
    except CommandError:
        return
    msg = f"Unexpectedly accepted {command}"
    raise AssertionError(msg)


def active_identity(player: Json) -> tuple:
    return (
        player["instance"],
        player["scope"],
        (player["metrics"]["process"]["host"], player["status"]["process_id"]),
        player["build"],
        player["status"]["recording"]["directory"],
    )


def unchanged(
    before: Json, after: Json, except_slot: str | None = None
) -> None:
    check(
        aligned(after) and before["tick"] == after["tick"],
        "Frozen clock changed",
    )
    check(before["session"] == after["session"], "Session changed")
    check(before["scene"]["balls"] == after["scene"]["balls"], "Ball moved")
    old, new = players(before), players(after)
    check(old.keys() == new.keys(), "Roster changed")
    for slot in old.keys() - {except_slot}:
        check(
            active_identity(old[slot]) == active_identity(new[slot]),
            f"Restarted {slot}",
        )
        check(robots(before)[slot] == robots(after)[slot], f"Moved {slot}")
    if before["scene"]["referee"]:
        for key in ("score", "clock", "phase", "budgets", "penalties"):
            check(
                before["scene"]["referee"][key]
                == after["scene"]["referee"][key],
                f"Referee {key} changed during swap",
            )


def prepare(client: Client, slot: str) -> Json:
    client.send({"PrepareReplacement": players(client.snapshot())[slot]["id"]})
    snapshot = client.wait(
        lambda s: s["phase"] == "Paused" and s["replacement"] is not None,
        description="replacement ticket",
    )
    ticket = snapshot["replacement"]
    check(ticket["id"] == players(snapshot)[slot]["id"], "Wrong reservation")
    rejected(client, "Resume")
    rejected(client, {"Advance": 1})
    rejected(client, {"PrepareReplacement": ticket["id"]})
    rejected(client, {"Edit": {"reset_robot": {"id": ticket["id"]}}})
    return ticket


def cancel(client: Client) -> Json:
    if client.snapshot()["replacement"]:
        client.send("CancelReplacement")
    return client.wait(
        lambda s: s["replacement"] is None and aligned(s),
        description="old worker after cancellation",
    )


def incompatible_schema(match: LocalMatch, slot: str) -> None:
    """Offer the active worker's build with only the required schema changed."""
    client = match.client
    before = client.snapshot()
    player = players(before)[slot]
    ticket = prepare(client, slot)
    original = player["build"]["contract"]
    wrong = ("0" if original[0] != "0" else "1") + original[1:]
    registration = {
        "session": client.session,
        "id": player["id"],
        "host": player["host"],
        "replace": ticket["token"],
        "build": player["build"] | {"contract": wrong},
    }
    host, port = match.address.rsplit(":", 1)
    with socket.create_connection((host.strip("[]"), int(port)), 3) as sock:
        answer = exchange(
            sock, {"version": VERSION, "role": {"Worker": registration}}
        )
    check(
        "Incompatible" in answer.get("Err", ""),
        f"Expected an explicit incompatible schema response: {answer}",
    )
    unchanged(before, cancel(client))


def reject_emergency_stop(match: LocalMatch, slot: str) -> None:
    """Force an emergency in a candidate without editing the live workers."""
    client = match.client
    before = client.snapshot()
    root = match.directory / "short-command-age"
    shutil.copytree(
        Path(__file__).resolve().parents[4] / "etc/parameters", root
    )
    location = before["settings"]["location"]
    # Shorter than a single motion period. This is a private copy of the
    # location overlay, used only by the deliberately failing candidate.
    (root / "location" / location / "motion.json5").write_text(
        "{maximum_command_age: {secs: 0, nanos: 1000000}}"
    )
    ticket = prepare(client, slot)
    candidate = match.start_worker(
        slot, replace=ticket["token"], extra=["--parameter-root", root]
    )
    frame = client.wait(
        lambda s: (
            s["replacement"]["ready"]
            or (
                candidate.poll() is not None
                and "Emergency stop" in s["replacement"]["stage"]
            )
        ),
        30,
        "candidate emergency stop during warm-up",
    )
    check(
        not frame["replacement"]["ready"] and candidate.returncode > 0,
        "Worker with an emergency stop reached the join barrier",
    )
    rejected(client, "CommitReplacement")
    unchanged(before, cancel(client))


def negative_cases(match: LocalMatch, slot: str) -> None:
    client = match.client
    incompatible_schema(match, slot)
    reject_emergency_stop(match, slot)
    before = client.snapshot()
    empty = match.directory / "no-models"
    empty.mkdir()
    ticket = prepare(client, slot)
    bad = match.start_worker(
        slot,
        replace=ticket["token"],
        extra=["--model-directory", empty],
    )
    client.wait(lambda _: bad.poll() is not None, 15, "missing-model rejection")
    check(bad.returncode > 0, "Missing model did not give a clean rejection")
    unchanged(before, cancel(client))

    # A regular file cannot act as a directory, even when running as root.
    path = match.directory / "not-a-directory"
    path.touch(exist_ok=False)
    ticket = prepare(client, slot)
    bad = match.start_worker(slot, replace=ticket["token"], output=path)
    client.wait(lambda _: bad.poll() is not None, 15, "recording rejection")
    check(bad.returncode > 0, "Bad output did not give a clean rejection")
    unchanged(before, cancel(client))

    # A reservation is mandatory even if the robot executable is identical.
    for replace in (None, ticket["token"]):
        duplicate = match.start_worker(slot, replace=replace)
        client.wait(
            lambda _, p=duplicate: p.poll() is not None,
            15,
            "duplicate rejection",
        )
        check(duplicate.returncode > 0, "Duplicate or stale claim not rejected")
    ticket = prepare(client, slot)
    warming = match.start_worker(slot, replace=ticket["token"])
    client.wait(
        lambda s: (
            s["replacement"] and s["replacement"]["stage"] != ticket["stage"]
        ),
        30,
        "private warm-up",
    )
    check(
        not client.last["replacement"]["ready"],
        "Warm-up finished before cancellation",
    )
    unchanged(before, cancel(client))
    client.wait(
        lambda _: warming.poll() is not None, 30, "cancelled candidate shutdown"
    )
    check(
        warming.returncode >= 0,
        f"Cancelled worker died from signal {-warming.returncode}",
    )
    client.advance(1)


@contextmanager
def reservation(client: Client, slot: str) -> Iterator[Json]:
    ticket = prepare(client, slot)
    try:
        yield ticket
        client.send("CommitReplacement")
    except BaseException as error:
        try:
            cancel(client)
        except Exception as cleanup:
            error.add_note(f"Could not cancel replacement: {cleanup}")
        raise


def swap(
    client: Client,
    slot: str,
    *,
    match: LocalMatch | None = None,
    candidate: Path | None = None,
    rosz: Path | None = None,
    diagnostic: str | None = None,
    host: str | None = None,
) -> Json:
    before = client.snapshot()
    player = players(before)[slot]
    topic = f"/{slot}/{diagnostic}"
    if diagnostic:
        topics = inspect_slots(
            client, rosz, [slot], lambda probe: probe.topics()
        )
        check(
            topic not in topics[slot],
            f"Existing build already publishes {topic}",
        )
    started = time.monotonic()
    with reservation(client, slot) as ticket:
        check(
            not ticket["placement"]["blocked"],
            f"Blocked pose: {ticket['placement']}",
        )
        extra = ["--host", host] if host else []
        if match:
            process = match.start_worker(
                slot, replace=ticket["token"], binary=candidate, extra=extra
            )
        else:
            print(
                "Run on the chosen worker host on the trusted LAN:", flush=True
            )
            print(
                shlex.join(
                    [
                        "simulator-robot",
                        "--server",
                        client.address,
                        "--robot",
                        f"/{slot}",
                        "--lan",
                        "--replace",
                        ticket["token"],
                        *extra,
                    ]
                ),
                flush=True,
            )

        def staged(s: Json) -> bool:
            check(s["replacement"], f"Staging cancelled: {s['error']}")
            if match:
                check(
                    process.poll() is None,
                    f"Candidate exited. See {match.directory}",
                )
            return s["replacement"]["ready"]

        staged_frame = client.wait(
            staged, 90 if match else 300, "private warm-up"
        )
        unchanged(before, staged_frame)
        candidate_build = staged_frame["replacement"]["candidate"]
        if candidate or diagnostic:
            check(
                player["build"]["binary"] != candidate_build["binary"],
                "Expected a different executable",
            )
    after = client.wait(
        lambda s: (
            aligned(s)
            and not s["replacement"]
            and players(s)[slot]["instance"] != player["instance"]
        ),
        description="new worker activation",
    )
    seconds = time.monotonic() - started
    unchanged(before, after, except_slot=slot)
    active = players(after)[slot]
    check(not host or active["host"] == host, "Incorrect replacement host")
    for old, new in zip(
        active_identity(player)[:3], active_identity(active)[:3], strict=True
    ):
        check(old != new, f"Replacement reused active identity {old}")
    check(active["build"] == candidate_build, "Staged build changed at commit")
    check(
        active["status"]["recording"]["join_ns"]
        == before["origin_ns"] + before["tick"] * STEP_NS,
        "Incorrect replacement timeline",
    )
    check(
        active["status"]["recording"]["directory"]
        != player["status"]["recording"]["directory"],
        "Old and new logs share a directory",
    )
    check(
        robots(after)[slot]["epoch"] > robots(before)[slot]["epoch"],
        "Missing reset epoch",
    )
    if match:
        match.workers[slot] = process
    if diagnostic:
        topics = inspect_slots(
            client, rosz, [slot], lambda probe: probe.topics()
        )
        check(topic in topics[slot], f"Missing candidate diagnostic {topic}")
    return {
        "slot": slot,
        "tick": after["tick"],
        "diagnostic": topic if diagnostic else None,
        "old": player["instance"],
        "new": active["instance"],
        "old_pid": player["status"]["process_id"],
        "new_pid": active["status"]["process_id"],
        "unchanged_peers": {
            key: {
                "instance": p["instance"],
                "pid": p["status"]["process_id"],
                "host": p["metrics"]["process"]["host"],
            }
            for key, p in players(before).items()
            if key != slot
        },
        "old_host": player["host"],
        "new_host": active["host"],
        "old_machine": player["metrics"]["process"]["host"],
        "new_machine": active["metrics"]["process"]["host"],
        "old_binary": player["build"]["binary"],
        "new_binary": active["build"]["binary"],
        "elapsed_s": seconds,
        "backend_ns": after["metrics"]["replacement_ns"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", help="HOST:PORT on a trusted LAN")
    parser.add_argument("--slot", default="hulks/3")
    parser.add_argument("--host", help="Placement label of the new worker")
    parser.add_argument("--rosz", type=Path)
    parser.add_argument(
        "--diagnostic", help="New relative topic in the candidate"
    )
    args = parser.parse_args()
    if args.diagnostic and not args.rosz:
        parser.error("--diagnostic requires --rosz")
    with Client(args.address) as client:
        client.ready()
        print(
            json.dumps(
                swap(
                    client,
                    args.slot.strip("/"),
                    rosz=args.rosz,
                    diagnostic=args.diagnostic,
                    host=args.host,
                )
            )
        )


if __name__ == "__main__":
    main()
