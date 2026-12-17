"""Build and distribute a single package before pausing a live match."""

import argparse
import contextlib
import json
import sys
import uuid
from concurrent.futures import ThreadPoolExecutor

from . import host, scenario
from .cli import call, placements, target
from .client import Client, Json, check, name, players

LOCAL = "laptop"


def select(args: argparse.Namespace, frame: Json) -> list[Json]:
    roster = players(frame)
    pinned = frame["pinned_teams"]
    check(args.host != LOCAL, "Use --local to move players to this laptop")
    if args.player:
        chosen = set(args.player)
        check(
            len(chosen) == len(args.player) and chosen <= roster.keys(),
            "Unknown or duplicate player",
        )
    else:
        chosen = {
            slot
            for slot, player in roster.items()
            if (
                player["id"]["team"] == args.team
                if args.team
                else player["id"]["team"] not in pinned
            )
        }
    check(chosen, "No unpinned players selected")
    targets = []
    for slot in sorted(chosen):
        player = roster[slot]
        check(
            player["id"]["team"] not in pinned,
            f"Unpin the team of {slot} first",
        )
        label = LOCAL if args.local else args.host or player["host"]
        check(scenario.label(label), "Invalid host name")
        if label == LOCAL and not args.local:
            # A different operator's laptop can have the same display name.
            # Only keep a local placement when this checkout owns the worker.
            instance = player["instance"]
            check(
                instance
                and any(
                    host.BASE.glob(
                        f"*/players/{frame['session']}/{slot}/{instance}"
                    )
                ),
                f"Cannot locate {slot} here. Choose --local or --host",
            )
        targets.append(
            {"id": player["id"], "instance": player["instance"], "host": label}
        )
    return targets


def stage(
    args: argparse.Namespace, frame: Json
) -> tuple[Json, dict[str, str | None]]:
    targets = select(args, frame)
    token = uuid.uuid4().hex
    groups = {item["host"] for item in targets}
    routes: dict[str, str | None] = {}
    if LOCAL in groups:
        routes[LOCAL] = None
    remote = groups - {LOCAL}
    primary = None
    if remote:
        primary = target(args.remote)
        # Resolve against the whole roster so selecting one team on a split
        # match never silently moves an unmapped worker to the physics host.
        known = {p["host"] for p in frame["players"]} - {LOCAL}
        known.update(remote)
        workers = placements(args.worker, known, primary)
        for group in remote:
            routes[group] = workers.get(group, primary)
    transfer = [
        label for label, workspace in routes.items() if workspace != primary
    ]
    request = {
        "run": token,
        "package": args.package,
        "archive": bool(transfer),
        "scenario": {
            "version": 1,
            "match": frame["settings"],
            "placement": {"roster": list(players(frame))},
        },
    }
    noun = "player" if len(targets) == 1 else "players"
    host.progress(f"Preparing code for {len(targets)} {noun}")
    if primary is None:
        pins = host.stage(request)
    elif not transfer:
        pins = call(primary, "stage", request)
    else:
        archive = host.BASE / token / "robot.tar"
        try:
            pins = call(primary, "stage", request, archive=archive)
            for label in transfer:
                host.progress(f"Staging robot package on {label}")
                workspace = routes[label]
                with archive.open("rb") as stream:
                    if workspace is None:
                        # The returned archive already lives inside BASE/token.
                        host.unpack(archive.parent, stream)
                    else:
                        call(workspace, "unpack", stream=stream, extra=(token,))
        finally:
            archive.unlink(missing_ok=True)
            with contextlib.suppress(OSError):
                archive.parent.rmdir()
            with contextlib.suppress(RuntimeError, ValueError, OSError):
                call(primary, "discard-archive", extra=(token,))
    return {"token": token, "targets": targets, **pins}, routes


def launch(server: str, plan: Json, routes: dict[str, str | None]) -> None:
    def start(group: str) -> None:
        slots = [name(t["id"]) for t in plan["targets"] if t["host"] == group]
        host.progress(f"Starting {', '.join(slots)} on {group}")
        request = {
            "run": plan["token"],
            "server": server,
            "host": group,
            "players": slots,
        }
        workspace = routes[group]
        if workspace is None:
            host.launch_candidates(request)
        else:
            call(workspace, "candidates", request)

    with ThreadPoolExecutor(max_workers=len(routes)) as pool:
        list(pool.map(start, routes))


def check_session(args: argparse.Namespace, frame: Json) -> None:
    check(
        args.session is None or frame["session"] == args.session,
        "Match session changed",
    )
    check(
        frame.get("pinned_teams") is not None,
        "Update the server to support deployment",
    )
    check(
        frame["phase"] in ("Running", "Paused"),
        "Match must be running or paused",
    )


def manage(args: argparse.Namespace) -> Json:
    if getattr(args, "twix", False):
        # Twix retains its existing lease throughout. No second viewer or
        # transfer of operator credentials is needed.
        frame = json.loads(sys.stdin.readline())
        check_session(args, frame)
        plan, routes = stage(args, frame)
        print(json.dumps(plan), flush=True)
        check(
            sys.stdin.readline().strip() == "start",
            "Deployment cancelled before launch",
        )
        launch(args.server, plan, routes)
        return {}

    if not args.server:
        state = call(target(args.remote), "status", {"session": args.session})
        check(state.get("server"), "No running managed match")
        args.server = state["server"]
        args.session = state["session"]
    with Client(args.server) as client:
        frame = client.snapshot()
        check_session(args, frame)
        if args.action in ("pin", "unpin"):
            pin = args.action == "pin"
            client.acquire()
            client.send({"PinTeam": [args.team, pin]})
            client.wait(
                lambda f: (args.team in f["pinned_teams"]) == pin, 5, "team pin"
            )
            client.send("Release")
            return {
                "message": f"{args.team} {'pinned' if pin else 'unpinned'}",
                "session": client.session,
                "pinned_teams": client.last["pinned_teams"],
            }
        check(
            frame["operator"] is None,
            "Another viewer has control. Deploy there or release control first",
        )
        args.session = client.session
    plan, routes = stage(args, frame)
    # No lease or idle connection during a potentially long source build.
    with Client(args.server) as client:
        check_session(args, client.last)
        client.acquire()
        client.send({"PrepareDeployment": plan})
        token = plan["token"]
        try:
            with ThreadPoolExecutor(max_workers=1) as pool:
                startup = pool.submit(launch, args.server, plan, routes)

                def done(snapshot: Json) -> bool:
                    if startup.done():
                        startup.result()
                    deployment = snapshot.get("deployment")
                    return bool(
                        deployment
                        and deployment["plan"]["token"] == token
                        and not deployment["pending"]
                    )

                client.wait(done, 100, "deployment")
            report = client.last["deployment"]
            check(not report["error"], report["error"])
        except BaseException:
            with contextlib.suppress(OSError, RuntimeError, EOFError):
                client.send({"CancelDeployment": token})
            raise
        client.send("Release")
        noun = "player" if report["ready"] == 1 else "players"
        return {
            "message": (
                f"Deployed {report['ready']} {noun} at tick {report['tick']}"
            ),
            "session": client.session,
            "deployment": report,
        }
