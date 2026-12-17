"""Manage a simulator through scripts/remote_workspace."""

import argparse
import contextlib
import json
import os
import subprocess
import sys
import uuid
from pathlib import Path
from typing import BinaryIO

from . import scenario
from .client import Json, check
from .scenario import ROOT


def target(value: str | None) -> str:
    location = os.environ.get("REMOTE_WORKSPACE") if value is None else value
    if (
        value is None
        and not location
        and (ROOT / ".REMOTE_WORKSPACE").is_file()
    ):
        location = (ROOT / ".REMOTE_WORKSPACE").read_text().strip()
    check(
        location,
        "Set REMOTE_WORKSPACE, .REMOTE_WORKSPACE or --remote user@host:path",
    )
    login, _, path = location.partition(":")
    check(
        login
        and not login.startswith("-")
        and not any(c.isspace() for c in login)
        and not path.startswith((":", "~"))
        and ".." not in Path(path).parts
        and str(Path(path.strip())) not in (".", "/", "//", "~"),
        "Expected user@host:path to a dedicated workspace",
    )
    return location


def call(
    remote: str,
    action: str,
    request: Json | None = None,
    *,
    archive: Path | None = None,
    stream: BinaryIO | None = None,
    extra: tuple[str, ...] = (),
) -> Json:
    args = [
        str(ROOT / "scripts/remote_workspace"),
        "--quiet",
        "--remote",
        remote,
    ]
    if action not in ("start", "join", "stage", "unpack"):
        args.append("--no-sync")
    if archive:
        args.extend(["--return-file", str(archive.relative_to(ROOT))])
    args.extend(
        ["python3", "-B", "-m", "tools.simulate.manager.host", action, *extra]
    )
    result = subprocess.run(  # noqa: S603
        args,
        cwd=ROOT,
        stdin=stream,
        stdout=subprocess.PIPE,
        check=False,
        input=None if stream else json.dumps(request or {}).encode(),
    )
    check(
        result.returncode == 0,
        f"Workspace {action} failed on {remote} (exit {result.returncode})",
    )
    return json.loads(result.stdout)


def placements(
    entries: list[str], groups: set[str], primary: str
) -> dict[str, str]:
    workers = {}
    for entry in entries:
        name, workspace = entry.split("=", 1)
        check(
            name in groups and name not in workers,
            f"Unknown or duplicate assignment {name}",
        )
        workers[name] = target(workspace)
    check(
        len(set(workers.values()) | {primary}) == len(workers) + 1,
        "Use a separate workspace for each compute host",
    )
    check(
        len(groups - workers.keys()) <= 1,
        "Set --worker HOST=user@host:path for each additional host",
    )
    return workers


def launch(args: argparse.Namespace, primary: str) -> Json:
    restart = args.action == "restart"
    base = None
    session = args.session if restart else None
    if restart:
        previous = call(primary, "previous", {"session": session})
        base = previous.get("scenario")
        session = previous.get("session")
        check(base is not None, "No previous managed match. Use start")
    plan = scenario.plan(args, base)
    workers = placements(args.worker, set(plan["placement"]), primary)
    token = uuid.uuid4().hex
    request = {
        "run": token,
        "session": session,
        "scenario": plan,
        "restart": restart,
        "package": args.package,
        "workers": list(workers),
    }
    print("Synchronizing the server workspace", file=sys.stderr)
    if not workers:
        return call(primary, "start", request)
    archive = ROOT / "target/managed-simulator" / token / "robot.tar"
    try:
        boot = call(primary, "start", request, archive=archive)
        guard = {"run": token, "session": boot["session"]}
        for name, remote in workers.items():
            print(f"Deploying the reference stack to {name}", file=sys.stderr)
            with archive.open("rb") as stream:
                call(
                    remote,
                    "join",
                    stream=stream,
                    extra=(token, name, boot["server"]),
                )
        return call(primary, "ready", guard)
    except BaseException:
        # --return-file can fail after boot, before we receive a session ID.
        # Never stop a different run, including a concurrent restart.
        try:
            call(primary, "abort", {"run": token})
        except (OSError, ValueError, RuntimeError) as error:
            print(
                f"Could not verify cleanup. Check status. {error}",
                file=sys.stderr,
            )
        raise
    finally:
        archive.unlink(missing_ok=True)
        with contextlib.suppress(OSError):
            archive.parent.rmdir()


def parse() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="./simulator",
        description=__doc__,
        epilog="Remote builds mirror the checkout with rsync --delete.",
    )
    actions = parser.add_subparsers(dest="action", required=True)
    for name, help_text in (
        ("plan", "Resolve and validate a scenario locally"),
        ("start", "Deploy and start a paused match"),
        ("restart", "Deploy and replace the managed match with a fresh one"),
        ("status", "Read the managed match without synchronizing"),
        ("stop", "Shut down the managed match without synchronizing"),
        ("deploy", "Replace all unpinned robots, one team or selected players"),
        ("pin", "Keep a team on its current build for this match"),
        ("unpin", "Allow deployments to a previously pinned team"),
    ):
        sub = actions.add_parser(name, help=help_text, description=help_text)
        sub.add_argument(
            "--json",
            action="store_true",
            help="Print a machine-readable result to stdout",
        )
        if name != "plan":
            sub.add_argument(
                "--remote",
                help="Override REMOTE_WORKSPACE or .REMOTE_WORKSPACE",
            )
        if name in ("plan", "start", "restart"):
            scenario.options(sub)
        if name in ("stop", "restart", "deploy", "pin", "unpin"):
            sub.add_argument("--session", help="Only manage this session ID")
        if name in ("start", "restart", "deploy"):
            sub.add_argument(
                "--worker",
                action="append",
                default=[],
                metavar="HOST=USER@MACHINE:PATH",
                help="Additional compute workspace, repeatable",
            )
            sub.add_argument(
                "--package",
                help="Use an existing role package directory on the build host",
            )
        if name in ("deploy", "pin", "unpin"):
            sub.add_argument(
                "--server",
                help="Live match address, defaults to managed session",
            )
        if name in ("pin", "unpin"):
            sub.add_argument("team", choices=("hulks", "opponents"))
        if name == "deploy":
            group = sub.add_mutually_exclusive_group()
            group.add_argument("--team", choices=("hulks", "opponents"))
            group.add_argument(
                "--player",
                action="append",
                help="Player such as hulks/3, repeatable",
            )
            location = sub.add_mutually_exclusive_group()
            location.add_argument(
                "--host", help="Move the selected players to this compute group"
            )
            location.add_argument(
                "--local",
                action="store_true",
                help="Build and run selected robots in this checkout",
            )
            sub.add_argument(
                "--twix", action="store_true", help=argparse.SUPPRESS
            )
        if name == "plan":
            sub.add_argument(
                "--save",
                type=Path,
                help="Write the scenario as a new local TOML file",
            )
    return parser.parse_args()


def execute(args: argparse.Namespace) -> Json:
    if args.action == "plan":
        result = scenario.plan(args)
        if args.save:
            with args.save.open("x") as output:
                output.write(scenario.render(result))
        return result
    if args.action in ("deploy", "pin", "unpin"):
        from .deploy import manage

        return manage(args)
    remote = target(args.remote)
    if args.action == "status":
        return call(remote, "status")
    if args.action == "stop":
        return call(remote, "stop", {"session": args.session})
    return launch(args, remote)


def main() -> None:
    args = parse()
    try:
        result = execute(args)
    except (
        OSError,
        EOFError,
        KeyError,
        ValueError,
        TypeError,
        AttributeError,
        RuntimeError,
        subprocess.SubprocessError,
    ) as error:
        sys.exit(str(error))
    if args.action == "deploy" and args.twix:
        return
    if args.json:
        print(json.dumps(result, allow_nan=False))
    elif args.action == "plan":
        print(scenario.render(result), end="")
    elif args.action in ("deploy", "pin", "unpin"):
        print(result["message"])
    elif result["phase"] == "Stopped":
        print("Stopped")
    else:
        active = sum(state == "Active" for state in result["players"].values())
        print(
            f"{result['phase']} at tick {result['tick']} "
            f"({active}/{len(result['players'])} active) "
            f"session {result['session']}"
        )
        print(f"Remote output {result['directory']}")
        if args.action == "status":
            pinned = result.get("pinned_teams") or []
            for slot, player in sorted(result.get("roster", {}).items()):
                digest = (player["build"] or {}).get("binary", "")[:10]
                state = player["primary"] or result["players"][slot]
                pin = " (pinned)" if slot.split("/")[0] in pinned else ""
                print(f"{slot}  {player['host']}  {state}  {digest}{pin}")
        if result.get("error"):
            print(result["error"], file=sys.stderr)
        print(f"./twix --connect-simulator {result['server']}")
