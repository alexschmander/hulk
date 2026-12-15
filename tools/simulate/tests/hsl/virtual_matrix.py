"""Exercise the 5v5 placements on a private bridge on one Linux machine."""

from __future__ import annotations

import argparse
import json
import os
import select
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import virtual_lan

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
import build_candidate
from benchmark import finalize, placements, run, runner_load
from inspection import inspect_slots
from match_client import Client, Json, LocalMatch, aligned, check, players
from qualification import check_index
from replacement import swap
from viewer import twix_observer, wait_binding


def network(process: subprocess.Popen) -> str:
    return os.readlink(f"/proc/{process.pid}/ns/net")


def echo(args: argparse.Namespace, prefix: list[str]) -> None:
    """Measure one ten-peer exchange across compute B's link before startup."""
    address = virtual_lan.SERVER.rsplit(":", 1)[0] + ":7610"
    command = [args.barrier_echo.resolve(strict=True), "--lan", "--peers", "10"]
    row = {
        "source": "virtual",
        "link_delay_us": args.delay_us,
        "link_rate_mbit": args.rate_mbit,
    }
    with (
        runner_load(row),
        subprocess.Popen(  # noqa: S603
            [*command, "--listen", address],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ) as listener,
    ):
        try:
            check(
                select.select([listener.stderr], [], [], 10)[0]
                and listener.stderr.readline().strip()
                == f"Listening on {address}",
                "The barrier echo listener did not start",
            )
            subprocess.run(  # noqa: S603
                [*prefix, *command, "--connect", address],
                check=True,
                timeout=180,
            )
            output, error = listener.communicate(timeout=10)
            check(listener.returncode == 0, f"Barrier echo failed: {error}")
            row.update(json.loads(output))
        finally:
            if listener.poll() is None:
                listener.kill()
    (args.directory / "echo.json").write_text(json.dumps(row, indent=2))
    print(
        f"Echo p50 across ten peers: {row['p50_ns'] / 1e3:.1f} µs", flush=True
    )


def reconnect(
    client: Client, executable: Path, prefix: list[str], directory: Path
) -> Json:
    """Suspend the operator beyond both the lease and socket timeouts."""
    directory.mkdir()
    result = {}
    client.send("Resume")
    client.send("Release")
    with twix_observer(
        client, executable, "idle", directory, result, prefix=tuple(prefix)
    ) as viewer:
        attached = client.wait(lambda s: s["operator"], 10, "Twix lease")
        operator = attached["operator"]
        check(operator != client.id, "The fixture retained the lease")
        start = time.monotonic()
        viewer.send_signal(signal.SIGSTOP)
        try:
            released = client.wait(
                lambda s: (
                    s["operator"] is None and time.monotonic() - start > 6
                ),
                10,
                "suspended operator expiry",
            )
        finally:
            viewer.send_signal(signal.SIGCONT)
        restored = client.wait(
            lambda s: s["operator"] == operator, 15, "Twix reconnection"
        )
        check(
            attached["tick"] < released["tick"] < restored["tick"],
            "Suspending Twix stopped the match",
        )
        result.update(
            operator=operator,
            before=attached["tick"],
            expired=released["tick"],
            reconnected=restored["tick"],
        )
    client.wait(lambda s: s["operator"] is None, 10, "viewer exit")
    client.acquire()
    client.send("Pause")
    client.wait(aligned)
    return result


def handover(args: argparse.Namespace, prefixes: dict[str, list[str]]) -> None:
    """Keep the native viewer on the developer network across both commits."""
    slot = "hulks/3"
    directory = args.directory / "handover"
    with LocalMatch(
        directory,
        args.server,
        args.robot,
        listen=virtual_lan.SERVER,
        placement=virtual_lan.PLACEMENT,
        worker_prefixes=prefixes.copy(),
        workspace=slot,
        profile="localization",
        referee="automatic",
        speed=1,
        record=True,
    ) as match:
        client = match.client
        initial = client.advance(50)
        roster = players(initial)
        instances = {p["instance"] for p in roster.values()}
        developer = network(match.workers[slot])
        compute = network(match.workers["hulks/1"])
        check(developer != compute, "Worker networks are not isolated")
        result = {
            "session": client.session,
            "developer_network": developer,
            "compute_network": compute,
        }
        with twix_observer(
            client,
            args.twix,
            "panels",
            directory,
            result,
            prefix=tuple(prefixes[slot]),
            diagnostic=args.diagnostic,
        ) as viewer:
            check(network(viewer) == developer, "Twix left the laptop network")
            if args.rebuild_candidate:
                command = [sys.executable, build_candidate.__file__]
                if args.rebuild_candidate == "release":
                    command.append("--release")
                started, rebuild = match.rebuild_worker(slot, command)
                rebuild["mode"] = args.rebuild_candidate
                result["rebuild"] = rebuild
            candidate = swap(
                client,
                slot,
                match=match,
                candidate=args.candidate,
                rosz=args.rosz,
                diagnostic=args.diagnostic,
            )
            check(
                network(match.workers[slot]) == developer,
                "Wrong candidate network",
            )
            wait_binding(client, viewer, directory, slot)
            topic = candidate["diagnostic"]
            info = inspect_slots(
                client,
                args.rosz,
                [slot],
                lambda probe: probe.run("info", "topic", topic),
            )[slot]
            result["diagnostic"] = info
            check(
                any("twix_" in sub["node"] for sub in info["subscribers"]),
                f"Twix did not subscribe to the candidate diagnostic: {info}",
            )
            if args.rebuild_candidate:
                check(candidate["tick"] == rebuild["paused_tick"], "Lost pause")
                rebuild["build_to_inspection_s"] = time.monotonic() - started
            client.advance(100)
            match.worker_prefixes[slot] = prefixes["hulks/1"]
            restored = swap(client, slot, match=match, host="compute_a")
            wait_binding(client, viewer, directory, slot)
            check(
                network(match.workers[slot]) == compute
                and network(viewer) == developer
                and restored["new_binary"] == candidate["old_binary"],
                "Reference H3 did not return to compute A separately from Twix",
            )
            topics = inspect_slots(
                client, args.rosz, [slot], lambda probe: probe.topics()
            )
            check(topic not in topics[slot], "Retired candidate topic leaked")
            result["swaps"] = [candidate, restored]
            instances.update((candidate["new"], restored["new"]))
            client.advance(100)
        check(
            client.advance(1)["tick"] == candidate["tick"] + 201,
            "Viewer exit altered the match",
        )
        result["reconnect"] = reconnect(
            client, args.twix, prefixes[slot], directory / "reconnect"
        )
        match.stop()
        result.update(
            check_index(
                match.index,
                client.session,
                instances,
                enabled=True,
                worker_root=directory.resolve() / "workers",
            )
        )
        (args.directory / "handover.json").write_text(
            json.dumps(result, indent=2)
        )
        print(
            "Twix followed both H3 handovers and recovered after suspension",
            flush=True,
        )


def trial(
    args: argparse.Namespace,
    row: Json,
    hosts: dict[str, list[str]],
) -> None:
    assignment = row["assignment"]
    prefix = {
        slot: hosts[host]
        for host, slots in assignment.items()
        for slot in slots
    }
    candidate = row["candidate"]
    label = row["layout"] + ("-candidate" if candidate else "")
    with LocalMatch(
        args.directory / label,
        args.server,
        args.robot,
        listen=virtual_lan.SERVER,
        placement=assignment,
        worker_prefixes=prefix,
        worker_binaries={"hulks/3": args.candidate} if candidate else None,
        workspace="hulks/3" if candidate else None,
        profile="localization",
        competition="large",
        speed=args.speed,
        record=args.record,
    ) as match:
        row["launch_seconds"] = match.startup_seconds
        run(match.client, args, row)
        match.stop()
        finalize(row, match.client, match.index, match.directory / "workers")
    builds = row["builds"]
    reference = builds["hulks/1"]["binary"]
    distinct = {k for k, v in builds.items() if v["binary"] != reference}
    check(
        distinct == ({"hulks/3"} if candidate else set()),
        f"Unexpected changes to reference builds on {distinct}",
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", required=True, type=Path)
    parser.add_argument("--robot", required=True, type=Path)
    parser.add_argument("--candidate", type=Path)
    parser.add_argument(
        "--rebuild-candidate",
        choices=("debug", "release"),
        help="Build the edited behavior fixture while the match runs",
    )
    parser.add_argument(
        "--barrier-echo",
        type=Path,
        help="Run the ten-peer TCP example on the same virtual link first",
    )
    parser.add_argument(
        "--handover",
        action="store_true",
        help="Exercise native Twix and H3 replacement instead of timing",
    )
    parser.add_argument("--twix", type=Path)
    parser.add_argument("--rosz", type=Path)
    parser.add_argument("--diagnostic")
    parser.add_argument("--directory", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=6)
    parser.add_argument("--layouts", choices=tuple(placements(5)), nargs="+")
    parser.add_argument(
        "--motion", choices=("standing", "walking"), default="standing"
    )
    parser.add_argument("--record", action="store_true", help="Enable MCAP")
    parser.add_argument(
        "--delay-us",
        type=int,
        default=0,
        help="One-way netem delay in microseconds on each virtual host link",
    )
    parser.add_argument(
        "--rate-mbit",
        type=int,
        default=0,
        help="Per-direction netem rate on each link in Mbit/s (0 = unlimited)",
    )
    parser.set_defaults(speed=16, viewer="none", warmup=5, rosz=None)
    args = parser.parse_args()
    if args.rebuild_candidate:
        if not args.handover or args.candidate or args.diagnostic:
            parser.error(
                "--rebuild-candidate requires --handover and supplies both "
                "--candidate and --diagnostic"
            )
        args.candidate = build_candidate.binary_path(args.rebuild_candidate)
        args.diagnostic = build_candidate.TOPIC
    if args.handover and not all(
        (args.candidate, args.twix, args.rosz, args.diagnostic)
    ):
        parser.error(
            "--handover needs --candidate, --twix, --rosz and --diagnostic"
        )
    if not 0.002 <= args.seconds <= 3600:
        parser.error("Use a duration between 0.002 and 3600 s")
    if args.motion == "walking" and not args.rosz:
        parser.error("Walking needs --rosz")
    if args.handover and (
        args.layouts or args.motion == "walking" or args.record
    ):
        parser.error("--layouts, --motion and --record are for timing trials")
    if args.delay_us < 0 or args.rate_mbit < 0:
        parser.error("Use nonnegative link delay and rate values")
    if (args.delay_us or args.rate_mbit) and not shutil.which("tc"):
        parser.error("Install iproute2 tc for link emulation")
    return args


def main() -> None:
    args = parse_args()
    if os.environ.get("HSL_PARENT_NETWORK") is None:
        env = dict(
            os.environ, HSL_PARENT_NETWORK=os.readlink("/proc/self/ns/net")
        )
        unshare = shutil.which("unshare")
        if not unshare:
            message = "Missing util-linux unshare"
            raise SystemExit(message)
        result = subprocess.run(  # noqa: S603
            [
                unshare,
                "--user",
                "--map-root-user",
                "--net",
                sys.executable,
                *sys.argv,
            ],
            env=env,
            check=False,
        )
        raise SystemExit(result.returncode)
    args.directory.mkdir(parents=True, exist_ok=False)
    with virtual_lan.hosts(
        args.directory, delay_us=args.delay_us, rate_mbit=args.rate_mbit
    ) as (prefixes, _):
        if args.barrier_echo:
            echo(args, prefixes[virtual_lan.PLACEMENT["compute_b"][0]])
        if args.handover:
            handover(args, prefixes)
            return
        matrix(args, prefixes)


def matrix(args: argparse.Namespace, prefixes: dict[str, list[str]]) -> None:
    success = True
    with (args.directory / "results.jsonl").open("x") as stream:
        # The backend and compute_a share loopback. The other two groups
        # reach the backend through distinct virtual Ethernet interfaces.
        hosts = {
            "compute_a": [],
            "compute_b": prefixes[virtual_lan.PLACEMENT["compute_b"][0]],
            "laptop": prefixes[virtual_lan.PLACEMENT["developer"][0]],
        }
        for layout, assignment in placements(5).items():
            if args.layouts and layout not in args.layouts:
                continue
            mixed = layout == "developer" and args.candidate is not None
            for candidate in [False, True] if mixed else [False]:
                row = {
                    "source": "virtual",
                    "link_delay_us": args.delay_us,
                    "link_rate_mbit": args.rate_mbit,
                    "motion": args.motion,
                    "record": args.record,
                    "layout": layout,
                    "assignment": assignment,
                    "candidate": candidate,
                    "success": False,
                    "finalized": False,
                }
                try:
                    with runner_load(row):
                        trial(args, row, hosts)
                    row["success"] = True
                    print(
                        f"{layout} candidate={candidate} {row['speed']:.3f}x",
                        flush=True,
                    )
                except Exception as error:
                    success = False
                    row["error"] = f"{type(error).__name__}: {error}"
                    print(f"{layout} FAILED {row['error']}", flush=True)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                stream.flush()
    if not success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
