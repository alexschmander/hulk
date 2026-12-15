"""Start an additional native Twix observer with an isolated saved layout."""

from __future__ import annotations

import json
import os
import subprocess
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

from match_client import Client, Json, check, players


def layout(load: str, diagnostic: str | None = None) -> Json:
    """Keep the viewport and all selected subscriptions visible together."""
    tiles: dict[str, Json] = {}

    def add(tile: Json) -> int:
        index = len(tiles) + 1
        tiles[str(index)] = tile
        return index

    def pane(kind: str, **state: object) -> int:
        child = add({"Pane": {"kind": kind, "state": state}})
        return add(
            {"Container": {"Tabs": {"children": [child], "active": child}}}
        )

    def split(children: list[int], direction: str) -> int:
        return add(
            {
                "Container": {
                    "Linear": {
                        "children": children,
                        "dir": direction,
                        "shares": {"shares": {}},
                    }
                }
            }
        )

    root = pane("motion_simulator")
    if load == "panels":
        side = [
            pane(
                "parameter",
                node="behavior_node",
                path="control.injected_motion_command",
            ),
            pane("logs"),
        ]
    elif load == "heavy":
        side = [
            pane("text", topic=topic, pretty=False)
            for topic in (
                "ground_truth/robot_kinematics",
                "ground_truth/camera_matrix",
                "ground_truth/robot_to_ground",
                "inputs/serial_motor_states",
            )
        ]
    else:
        check(load == "idle", f"Unknown viewer load {load}")
        side = []
    if diagnostic:
        side.append(pane("text", topic=diagnostic, pretty=False))
    if side:
        root = split([root, split(side, "Vertical")], "Horizontal")
    return {
        "tree": {
            "id": 1,
            "root": root,
            "height": None,
            "width": None,
            "tiles": {
                "tiles": tiles,
                "next_tile_id": len(tiles) + 1,
                "invisible": [],
            },
        },
        "focused": 1,
    }


def counters(pid: int) -> tuple[float, int, float]:
    stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    cpu_s = (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK")
    rss = int(stat[21]) * os.sysconf("SC_PAGE_SIZE")
    return cpu_s, rss, time.monotonic()


def wait_binding(
    client: Client, process: subprocess.Popen, directory: Path, slot: str
) -> None:
    """Wait for Twix to install this worker's ROS-Z connection."""
    instance = players(client.last)[slot]["instance"]
    marker = (
        f"Inspecting /{slot} in match {client.session} with instance {instance}"
    )
    log = directory / "twix.log"
    deadline = time.monotonic() + 30
    while marker not in log.read_text(errors="replace"):
        check(process.poll() is None, "Twix exited before attaching")
        check(
            time.monotonic() < deadline,
            f"Twix did not bind {slot} instance {instance}",
        )
        client.snapshot()
        time.sleep(0.1)


@contextmanager
def twix_observer(
    client: Client,
    executable: Path | None,
    load: str,
    directory: Path,
    row: Json,
    *,
    prefix: tuple[str, ...] = (),
    diagnostic: str | None = None,
) -> Iterator[subprocess.Popen | None]:
    if executable is None:
        yield
        return
    roster = players(client.last)
    slot = "hulks/3" if "hulks/3" in roster else next(iter(roster))
    instance = roster[slot]["instance"]
    root = directory.resolve() / "viewer"
    root.mkdir(mode=0o700)
    app = root / "data/twix/app.ron"
    app.parent.mkdir(parents=True)
    preset = layout(load, diagnostic)
    app.write_text(json.dumps({"workspace_session": json.dumps(preset)}))
    log = directory / "twix.log"
    env = dict(
        os.environ,
        HOME=str(root),
        XDG_DATA_HOME=str(root / "data"),
        XDG_CONFIG_HOME=str(root / "config"),
        RUST_LOG="warn,twix::remote=info",
    )
    with log.open("wb") as stream:
        process = subprocess.Popen(  # noqa: S603 - explicitly supplied binary
            [
                *prefix,
                executable,
                "--connect-simulator",
                client.address,
                f"/{slot}",
            ],
            stdout=stream,
            stderr=subprocess.STDOUT,
            env=env,
        )
    try:
        # Confirm the inspection binding before starting the timer.
        wait_binding(client, process, directory, slot)
        for _ in range(10):
            client.snapshot()
            time.sleep(0.1)
        start_cpu, _, started = counters(process.pid)
        yield process
        check(process.poll() is None, "Twix exited during the trial")
        cpu, rss, end = counters(process.pid)
        row["twix"] = {
            "player": slot,
            "instance": instance,
            "layout": preset,
            "rss_bytes": rss,
            "cpu_cores": (cpu - start_cpu) / (end - started),
            "interval_s": end - started,
        }
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
