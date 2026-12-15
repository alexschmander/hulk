#!/usr/bin/env python3
"""Measure a fresh match. See README.md in this directory for the matrix."""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import shutil
import statistics
import tempfile
import time
from collections import defaultdict
from collections.abc import Iterator
from contextlib import contextmanager, nullcontext
from pathlib import Path

from inspection import temporary_walk
from match_client import (
    PROFILES,
    SPEEDS,
    TICKS_PER_SECOND,
    Client,
    Json,
    LocalMatch,
    check,
    manifest,
    players,
    roster,
)
from qualification import check_index, counters, measure, measurements
from viewer import twix_observer


def pressure() -> dict[str, int]:
    """Linux time in µs with at least one task waiting for a resource."""
    totals = {}
    for resource in ("cpu", "memory", "io"):
        try:
            data = (Path("/proc/pressure") / resource).read_text()
            some = data.splitlines()[0]
            totals[resource] = int(some.rsplit("total=", 1)[1])
        except (OSError, ValueError, IndexError):
            continue  # PSI is optional on the machine running the benchmark.
    return totals


@contextmanager
def runner_load(row: Json) -> Iterator[None]:
    """Include setup, shutdown and failed attempts in the runner sample."""
    started = time.monotonic()
    before = pressure()
    try:
        yield
    finally:
        after = pressure()
        elapsed = time.monotonic() - started
        row["runner_wall_seconds"] = elapsed
        row["runner_stall_fraction"] = {
            key: (after[key] - value) / 1e6 / elapsed
            for key, value in before.items()
            if key in after and after[key] >= value and elapsed > 0
        }


def placements(count: int) -> dict[str, dict[str, list[str]]]:
    slots = roster(count, count)
    selected = "hulks/3" if count >= 3 else "hulks/1"
    result = {
        "colocated": {"compute_a": slots},
        "one_remote": {
            "compute_a": [s for s in slots if s != selected],
            "compute_b": [selected],
        },
        "all_remote": {"compute_b": slots},
        "teams": {"compute_a": slots[:count], "compute_b": slots[count:]},
    }
    if count >= 3:
        result["mixed"] = {"compute_a": slots[::2], "compute_b": slots[1::2]}
        result["developer"] = {
            "compute_a": [s for s in slots[:count] if s != selected],
            "compute_b": slots[count:],
            "laptop": [selected],
        }
    return result


def cases(args: argparse.Namespace) -> Iterator[Json]:
    """Alternate trial order, starting with reference, then mixed builds."""
    for repeat in range(args.repeats):
        workload = list(
            itertools.product(
                args.profiles, args.players, args.motion, args.recording
            )
        )
        if repeat % 2:
            workload.reverse()
        for profile, count, motion, record in workload:
            yield {
                "profile": profile,
                "hulks": count,
                "opponents": count
                if args.opponents is None
                else args.opponents,
                "motion": motion,
                "record": record == "on",
                "repeat": repeat + 1,
            }


def plans(args: argparse.Namespace) -> None:
    args.directory.mkdir(parents=True, exist_ok=False)
    order = []
    for case in cases(args):
        layouts = list(placements(case["hulks"]).items())
        if case["repeat"] % 2 == 0:
            layouts.reverse()
        for layout, assignment in layouts:
            for candidate in (
                [False, True] if layout == "developer" else [False]
            ):
                item = f"{len(order) + 1:04}-{layout}.toml"
                data = manifest(
                    assignment,
                    speed=args.speed,
                    competition="large",
                    profile=case["profile"],
                    record=case["record"],
                    workspace="hulks/3" if candidate else None,
                )
                (args.directory / item).write_text(data)
                order.append(
                    {
                        **case,
                        "manifest": item,
                        "layout": layout,
                        "workspace_H3": candidate,
                        "server_host": "compute_a",
                        "warmup": args.warmup,
                        "seconds": args.seconds,
                        "speed": args.speed,
                    }
                )
    (args.directory / "matrix.json").write_text(
        json.dumps(order, indent=2) + "\n"
    )
    print(f"Wrote {len(order)} trial manifests to {args.directory}")


def run(client: Client, args: argparse.Namespace, row: Json) -> None:
    frame = client.snapshot()
    roster = players(frame)
    settings = frame["settings"]
    row.update(
        session=client.session,
        settings=settings,
        server_binary=frame["server_binary"],
        initial_poses=frame["scene"],
        builds={slot: p["build"] for slot, p in roster.items()},
        placement={
            role: process["host"] for role, process in counters(frame).items()
        },
        startup_ns=frame["metrics"]["startup_ns"],
        requested_speed=args.speed,
        warmup_seconds=args.warmup,
        simulation_seconds=args.seconds,
        viewer=args.viewer,
    )
    row["topology"] = (
        "co-located"
        if len(set(row["placement"].values())) == 1
        else "multi-host"
    )
    check(
        all(row["placement"].values()),
        "Missing host identification",
    )
    check(
        frame["tick"] == 0 and not frame["replacement"],
        "Use a fresh match at tick zero",
    )
    check(
        settings["referee"] == "external",
        "Timing requires external referee in Initial",
    )
    check(
        all(p["status"]["primary"] == "Initial" for p in roster.values()),
        "Wrong initial state",
    )
    client.send({"SetSpeed": args.speed})
    client.wait(
        lambda s: s["speed"] == args.speed, description="playback ceiling"
    )
    walking = row["motion"] == "walking"
    with (
        temporary_walk(client, args.rosz, roster) if walking else nullcontext()
    ):
        warm = client.advance(
            round(args.warmup * TICKS_PER_SECOND),
            timeout=max(120, args.warmup * 10),
        )
        if walking:
            for slot, player in players(warm).items():
                check(
                    player["status"]["motion"] == "WalkWithVelocity",
                    f"No walking on {slot}",
                )
        measure(client, row, round(args.seconds * TICKS_PER_SECOND))


def finalize(
    row: Json, client: Client, path: Path, worker_root: Path | None
) -> None:
    instances = {p["instance"] for p in client.last["players"]}
    row.update(
        check_index(
            path,
            client.session,
            instances,
            enabled=row["settings"]["record_mcap"],
            worker_root=worker_root,
        )
    )
    row["finalized"] = True


def launch(args: argparse.Namespace, row: Json) -> None:
    if args.artifacts:
        run_dir = args.artifacts / (
            f"{row['repeat']}-{row['profile']}-{row['hulks']}v"
            f"{row['opponents']}-{row['motion']}-mcap{int(row['record'])}"
        )
        row["artifacts"] = str(run_dir)
        _run_local(args, row, run_dir)
        return
    with tempfile.TemporaryDirectory(
        prefix="distributed-",
        dir=args.output.parent,
    ) as directory:
        try:
            _run_local(args, row, Path(directory))
        except BaseException:
            logs = args.output.with_name(
                f"{args.output.stem}-{Path(directory).name}"
            )
            logs.mkdir()
            for source in Path(directory).glob("*.log"):
                shutil.copyfile(source, logs / source.name)
            # The robot graph logs to its own recorder. Host stderr alone
            # cannot explain e.g. a production motion emergency stop.
            workers = Path(directory) / "workers"
            for source in workers.glob("*/*/*/*/logs.jsonl"):
                destination = logs / source.relative_to(directory)
                destination.parent.mkdir(parents=True, exist_ok=True)
                with source.open("rb") as stream:
                    if source.stat().st_size > 512 * 1024:
                        stream.seek(-512 * 1024, 2)
                        stream.readline()  # discard a partial record
                    destination.write_bytes(stream.read())
            row["failed_logs"] = str(logs)
            raise


def _run_local(args: argparse.Namespace, row: Json, directory: Path) -> None:
    with LocalMatch(
        directory,
        args.server,
        args.robot,
        grouped=True,
        hulks=row["hulks"],
        opponents=row["opponents"],
        profile=row["profile"],
        competition="large",
        record=row["record"],
        speed=args.speed,
    ) as match:
        row["launch_seconds"] = match.startup_seconds
        with twix_observer(
            match.client, args.twix, args.viewer, directory, row
        ):
            run(match.client, args, row)
        match.stop()
        finalize(row, match.client, match.index, match.directory / "workers")


def attach(args: argparse.Namespace, row: Json) -> None:
    with Client(args.address) as client:
        client.ready()
        run(client, args, row)
        if args.stop_index_root:
            client.stop()
            path = args.stop_index_root / client.session / "index.json"
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                if path.exists() and all(
                    p["recording"]["complete"]
                    for p in json.loads(path.read_text())["players"]
                ):
                    break
                time.sleep(0.1)
            finalize(row, client, path, None)


def fingerprint(row: Json) -> str:
    fields = (
        "settings",
        "motion",
        "initial_poses",
        "builds",
        "server_binary",
        "requested_speed",
        "warmup_seconds",
        "simulation_seconds",
    )
    data = json.dumps({k: row[k] for k in fields}, sort_keys=True)
    return hashlib.sha256(data.encode()).hexdigest()


def compare(row: Json, variants: list[Json]) -> None:
    """Require at least three repeats and nonoverlapping ranges for a split."""
    comparable = [v for v in variants if v["sustained"] is not None]
    if row["sustained"] is None:
        return
    baseline = [
        v
        for v in comparable
        if v["topology"] == "co-located" and v["viewer"] == row["viewer"]
    ]
    if baseline and row["topology"] == "multi-host":
        row["faster_than_colocated"] = min(row["speeds"]) > max(
            max(v["speeds"]) for v in baseline
        )
    for v in comparable:
        if v["placement"] == row["placement"] and v["viewer"] == "none":
            row["viewer_overhead"] = 1 - row["median"] / v["median"]


def summarize(trials: list[Json]) -> Json:
    """Rank completed trials with identical inputs and fresh sessions."""
    groups = defaultdict(lambda: defaultdict(list))
    failures = defaultdict(list)
    skipped = []
    seen = set()
    for trial in trials:
        if trial.get("source") == "virtual":
            skipped.append("Virtual networks share one machine")
            continue
        if not trial.get("success") or not trial["finalized"]:
            skipped.append(
                trial.get("error", "awaiting recording finalization")
            )
            # Startup can fail before the topology and build fingerprints
            # are known. Once known, attribute failures to their own variant
            # so that successful repeats alone cannot establish reliability.
            if "topology" in trial:
                layout = tuple(sorted(trial["placement"].items()))
                failures[fingerprint(trial), layout, trial["viewer"]].append(
                    trial["session"]
                )
            continue
        check(
            trial["session"] not in seen, f"Repeated session {trial['session']}"
        )
        seen.add(trial["session"])
        key = (tuple(sorted(trial["placement"].items())), trial["viewer"])
        groups[fingerprint(trial)][key].append(trial)

    summary = {}
    for case, variants in groups.items():
        rows = []
        for (layout, viewer), runs in variants.items():
            speeds = [r["speed"] for r in runs]
            failed = failures[case, layout, viewer]
            rows.append(
                {
                    "placement": dict(layout),
                    "topology": runs[0]["topology"],
                    "viewer": viewer,
                    "sessions": [r["session"] for r in runs],
                    "measurements": measurements(runs),
                    "speeds": speeds,
                    "median": statistics.median(speeds),
                    "failed_sessions": failed,
                    "sustained": {f"{x}x": min(speeds) >= x for x in (1, 2, 4)}
                    if not failed and len(speeds) >= 3
                    else None,
                }
            )
        specimen = next(iter(variants.values()))[0]
        for row in rows:
            compare(row, rows)
        summary[case] = {
            "settings": specimen["settings"],
            "motion": specimen["motion"],
            "server_binary": specimen["server_binary"],
            "requested_speed": specimen["requested_speed"],
            "warmup_seconds": specimen["warmup_seconds"],
            "simulation_seconds": specimen["simulation_seconds"],
            "results": sorted(rows, key=lambda row: -row["median"]),
        }
    return {"excluded": skipped, "comparisons": summary}


def record(args: argparse.Namespace) -> bool:
    args.output.parent.mkdir(exist_ok=True, parents=True)
    trials = (
        cases(args) if args.mode == "loopback" else [{"motion": args.motion}]
    )
    ok = True
    with args.output.open("x") as stream:
        for case in trials:
            row = {
                **case,
                "source": args.mode,
                "finalized": False,
                "success": False,
            }
            try:
                with runner_load(row):
                    if args.mode == "loopback":
                        launch(args, row)
                    else:
                        attach(args, row)
                row["success"] = True
                print(
                    f"{row['session']} {row['topology']} {row['speed']:.3f}x "
                    f"finalized={row['finalized']}",
                    flush=True,
                )
            except Exception as error:
                ok = False
                row["error"] = f"{type(error).__name__}: {error}"
                print(f"FAILED {case}: {row['error']}", flush=True)
            stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.flush()
    return ok


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    local = modes.add_parser(
        "loopback", help="Launch new processes for each trial"
    )
    local.add_argument("--server", required=True, type=Path)
    local.add_argument("--robot", required=True, type=Path)
    local.add_argument(
        "--twix",
        type=Path,
        help="Launch an additional native viewer with --viewer",
    )
    local.add_argument(
        "--artifacts",
        type=Path,
        help="Retain all sessions and recordings here for local auditing",
    )
    local.add_argument(
        "--opponents", type=int, choices=range(6), help="Default is symmetric"
    )
    remote = modes.add_parser(
        "attach", help="Measure one paused session at tick 0"
    )
    remote.add_argument("address", help="HOST:PORT on a trusted LAN")
    remote.add_argument(
        "--motion", choices=("standing", "walking"), default="standing"
    )
    remote.add_argument(
        "--stop-index-root",
        type=Path,
        help="Stop and check the index below this server output directory",
    )
    plan = modes.add_parser(
        "manifests", help="Emit comparable single and multi-host manifests"
    )
    plan.add_argument("directory", type=Path)
    plan.set_defaults(opponents=None)
    rank = modes.add_parser(
        "rank", help="Report medians for identical settings and builds"
    )
    rank.add_argument("results", nargs="+", type=Path)
    for sub in (local, remote, plan):
        sub.add_argument("--warmup", type=float, default=5)
        sub.add_argument("--seconds", type=float, default=30)
        sub.add_argument("--speed", choices=SPEEDS, type=float, default=16)
    for sub in (local, remote):
        sub.add_argument(
            "--output", type=Path, required=True, help="New JSON Lines file"
        )
        sub.add_argument("--rosz", type=Path, help="rosz binary for walking")
        sub.add_argument(
            "--viewer",
            choices=("none", "idle", "panels", "heavy"),
            default="none",
            help="Launch this Twix workload or label a manual viewer",
        )
    for sub in (local, plan):
        sub.add_argument(
            "--motion",
            nargs="+",
            choices=("standing", "walking"),
            default=["standing"],
        )
        sub.add_argument(
            "--profiles", nargs="+", choices=PROFILES, default=["localization"]
        )
        sub.add_argument(
            "--players", nargs="+", choices=range(1, 6), type=int, default=[5]
        )
        sub.add_argument(
            "--recording", nargs="+", choices=("on", "off"), default=["off"]
        )
        sub.add_argument("--repeats", type=int, default=1)
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.mode == "rank":
        trials = [
            json.loads(line)
            for path in args.results
            for line in path.read_text().splitlines()
        ]
        print(json.dumps(summarize(trials), indent=2))
        return
    if not (0.002 <= args.seconds <= 3600 and 0.002 <= args.warmup <= 3600):
        parser.error("Use positive durations between 0.002 and 3600 s")
    if args.mode != "attach" and args.repeats < 1:
        parser.error("Use at least one fresh repeat")
    if args.mode == "manifests":
        plans(args)
        return
    if args.mode == "loopback" and args.twix and args.viewer == "none":
        parser.error("--twix requires --viewer idle, panels or heavy")
    if "walking" in args.motion and not args.rosz:
        parser.error("Walking needs --rosz /path/to/rosz")
    if not record(args):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
