"""A match manifest plus optional launch and starting scene tables."""

import argparse
import ipaddress
import json
import math
import re
import sys
from pathlib import Path

import tomllib

from .client import PROFILES, SPEEDS, VERSION, Json, check, roster

ROOT = Path(__file__).resolve().parents[3]
PRESETS = ROOT / "tools/simulate/distributed"
ESTIMATORS = ("filtering", "body_state", "localization")
COMPETITIONS = (
    "small",
    "middle",
    "large",
    "small_foundation",
    "middle_foundation",
    "large_foundation",
)
BALLS = ("location", "mini", "size3", "size4", "size5")
DEFAULTS = {
    "location": "hsl_middle",
    "profile": "motion_behavior",
    "speed": 1.0,
    "referee": "automatic",
    "competition": "middle",
    "ball": "location",
    "record_mcap": False,
}
SERVER = {
    "listen": "auto:7600",
    "router_port": 0,
    "relay_port": 0,
    "threads": 1,
}


def options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--scenario",
        help="Preset name, local TOML file or - for JSON on stdin",
    )
    parser.add_argument("--hulks", type=int, choices=range(1, 6))
    parser.add_argument("--opponents", type=int, choices=range(6))
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--profile", choices=PROFILES)
    group.add_argument(
        "--estimators",
        help="Comma-separated filtering,body_state,localization or none",
    )
    parser.add_argument("--location")
    parser.add_argument("--referee", choices=("automatic", "external"))
    parser.add_argument("--competition", choices=COMPETITIONS)
    parser.add_argument("--speed", type=float, choices=SPEEDS)
    parser.add_argument("--ball", choices=BALLS)
    parser.add_argument(
        "--record", action=argparse.BooleanOptionalAction, default=None
    )
    parser.add_argument("--threads", type=int, help="Total MuJoCo threads")
    parser.add_argument(
        "--listen",
        help="Server IPv4:port. Use a reachable LAN address for split hosts",
    )
    parser.add_argument("--router-port", type=int)
    parser.add_argument("--relay-port", type=int)
    parser.add_argument(
        "--workspace-player",
        help="Player allowed a different build, e.g. hulks/3, or none",
    )
    parser.add_argument(
        "--place", action="append", default=[], metavar="PLAYER=HOST"
    )
    parser.add_argument(
        "--pose", action="append", default=[], metavar="PLAYER=X,Y,YAW_DEG"
    )
    parser.add_argument(
        "--ball-at", metavar="X,Y", help="Ball position in metres"
    )


def load(path: str) -> Json:
    if path == "-":
        return sections(json.load(sys.stdin))
    preset = PRESETS / f"{path}.toml"
    source = (
        preset if preset.parent == PRESETS and preset.is_file() else Path(path)
    )
    check(source.stat().st_size <= 65536, "Scenario exceeds 64 KiB")
    with source.open("rb") as file:
        data = tomllib.load(file)
    return sections(data)


def sections(data: Json) -> Json:
    check(data.get("version") == VERSION, "Expected a version 1 scenario")
    check({"match", "placement"} <= data.keys(), "Missing match or placement")
    check(
        data.keys()
        <= {
            "match",
            "version",
            "placement",
            "build",
            "reference",
            "scene",
            "server",
        },
        "Unknown scenario section",
    )
    return data


def label(value: str) -> bool:
    return bool(re.fullmatch(r"[a-zA-Z0-9._-]{1,64}", value)) and value not in (
        ".",
        "..",
    )


def assignments(placement: Json) -> dict[str, str]:
    result = {}
    for host, names in placement.items():
        check(
            label(host) and isinstance(names, list) and names,
            f"Invalid placement {host}",
        )
        for name in names:
            check(
                name in roster(5, 5) and name not in result,
                f"Invalid or duplicate player {name}",
            )
            result[name] = host
    check(
        any(name.startswith("hulks/") for name in result),
        "At least one HULK is required",
    )
    return result


def vector(values: list[float], size: int) -> None:
    check(
        isinstance(values, list)
        and len(values) == size
        and all(type(v) in (float, int) and math.isfinite(v) for v in values),
        f"Expected {size} finite coordinates",
    )


def validate(data: Json) -> None:
    slots = assignments(data["placement"])
    build = data["build"]
    check(
        build.keys() <= {*slots, "default"}
        and all(p in ("reference", "workspace") for p in build.values()),
        "Invalid build policy or unknown player",
    )
    check(
        sum(build.get(name, build["default"]) == "workspace" for name in slots)
        <= 1,
        "Only one workspace player is supported",
    )
    if "reference" in data:
        pins = data["reference"]
        check(
            pins.keys() == {"binary", "models"}
            and all(re.fullmatch("[0-9a-f]{64}", v) for v in pins.values()),
            "Invalid reference digests",
        )
    validate_settings(data["match"], data["server"])
    scene = data["scene"]
    check(scene.keys() <= {"ball", "robots"}, "Unknown scene option")
    if "ball" in scene:
        vector(scene["ball"], 2)
    for name, pose in scene.get("robots", {}).items():
        check(name in slots, f"Unknown scene player {name}")
        vector(pose, 3)


def validate_settings(settings: Json, server: Json) -> None:
    check(
        settings.keys() == DEFAULTS.keys() and server.keys() == SERVER.keys(),
        "Unknown match or server option",
    )
    profile = settings["profile"]
    if isinstance(profile, dict):
        check(
            profile.keys() == {"custom"}
            and profile["custom"].keys() == set(ESTIMATORS)
            and all(type(v) is bool for v in profile["custom"].values()),
            "Invalid custom profile",
        )
    else:
        check(profile in PROFILES, "Invalid profile")
    check(label(settings["location"]), "Invalid location")
    check(settings["referee"] in ("automatic", "external"), "Invalid referee")
    check(
        settings["ball"] in BALLS and settings["competition"] in COMPETITIONS,
        "Invalid ball or competition",
    )
    check(
        type(settings["record_mcap"]) is bool
        and type(settings["speed"]) in (int, float)
        and settings["speed"] in SPEEDS,
        "Invalid recording flag or speed",
    )
    check(
        type(server["threads"]) is int and server["threads"] > 0,
        "Expected a positive thread count",
    )
    host, port = server["listen"].split(":")
    address = ipaddress.IPv4Address("127.0.0.1" if host == "auto" else host)
    check(
        not address.is_unspecified and not address.is_multicast,
        "Use a specific IPv4 address",
    )
    check(
        port.isdecimal()
        and all(
            type(p) is int and 0 <= p <= 65535
            for p in (int(port), server["router_port"], server["relay_port"])
        ),
        "Invalid port",
    )
    check(
        not int(port) or int(port) != server["router_port"],
        "Server and router need distinct TCP ports",
    )


def update_roster(data: Json, args: argparse.Namespace) -> None:
    slots = assignments(data["placement"])
    original = set(slots)
    primary = next(iter(data["placement"]))
    for team, count in (("hulks", args.hulks), ("opponents", args.opponents)):
        if count is not None:
            prefix = team + "/"
            wanted = [prefix + str(i + 1) for i in range(count)]
            slots = {
                k: v
                for k, v in slots.items()
                if not k.startswith(prefix) or k in wanted
            }
            for name in wanted:
                slots.setdefault(name, primary)
    for removed in original - slots.keys():
        data["build"].pop(removed, None)
        data.get("scene", {}).get("robots", {}).pop(removed, None)
    for item in args.place:
        name, host = item.split("=", 1)
        check(name in slots and label(host), f"Invalid placement {item}")
        slots[name] = host
    data["placement"] = {}
    for name, host in sorted(slots.items()):
        data["placement"].setdefault(host, []).append(name)
    if args.workspace_player:
        data["build"] = {"default": "reference"}
        if args.workspace_player != "none":
            data["build"][args.workspace_player] = "workspace"


def plan(args: argparse.Namespace, base: Json | None = None) -> Json:
    data = load(args.scenario) if args.scenario else base or load("colocated")
    settings = DEFAULTS | data["match"]
    server = SERVER | data.get("server", {})
    for section in (settings, server):
        for key in section:
            value = getattr(
                args, "record" if key == "record_mcap" else key, None
            )
            if value is not None:
                section[key] = value
    if args.estimators is not None:
        enabled = (
            set()
            if args.estimators == "none"
            else set(args.estimators.split(","))
        )
        check(enabled <= set(ESTIMATORS), "Invalid estimator name")
        settings["profile"] = {"custom": {k: k in enabled for k in ESTIMATORS}}
    data.update(
        match=settings,
        server=server,
        build={"default": "reference"} | data.get("build", {}),
    )
    update_roster(data, args)
    scene = data.setdefault("scene", {})
    if args.ball_at:
        scene["ball"] = [float(x) for x in args.ball_at.split(",")]
    for item in args.pose:
        name, values = item.split("=", 1)
        scene.setdefault("robots", {})[name] = [
            float(x) for x in values.split(",")
        ]
    if scene.get("robots") == {}:
        del scene["robots"]
    validate(data)
    return data


def render(data: Json, *, manifest: bool = False) -> str:
    """Only supported manifest values can reach this TOML writer."""
    lines = [f"version = {VERSION}"]
    for table in (
        "match",
        "placement",
        "build",
        "reference",
        "server",
        "scene",
    ):
        if not data.get(table) or (manifest and table in ("scene", "server")):
            continue
        lines.append(f"\n[{table}]")
        for key, value in data[table].items():
            if table == "scene" and key == "robots":
                continue
            if (
                table == "match"
                and key == "profile"
                and isinstance(value, dict)
            ):
                flags = ", ".join(
                    f"{k} = {json.dumps(v)}" for k, v in value["custom"].items()
                )
                encoded = "{ custom = { " + flags + " } }"
            else:
                encoded = json.dumps(value, allow_nan=False)
            lines.append(f"{json.dumps(key)} = {encoded}")
        if table == "scene" and data[table].get("robots"):
            lines.append("[scene.robots]")
            for name, pose in data[table]["robots"].items():
                lines.append(f"{json.dumps(name)} = {json.dumps(pose)}")
    return "\n".join(lines) + "\n"
