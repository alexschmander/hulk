"""Discard invalid trials before comparing their speeds."""

from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from statistics import median

from match_client import (
    STEP_NS,
    TICKS_PER_SECOND,
    Client,
    Json,
    aligned,
    check,
    players,
    robots,
)


def check_recording(recording: Json, *, enabled: bool) -> None:
    check(recording["mcap_enabled"] == enabled, "MCAP setting changed")
    check(not recording["error"], f"Recorder failed: {recording['error']}")
    check(
        not recording["dropped_samples"] and not recording["dropped_logs"],
        f"Capture loss: {recording}",
    )


def check_files(directory: Path, *, enabled: bool) -> int:
    check((directory / "logs.jsonl").is_file(), f"Missing logs in {directory}")
    check((directory / "parameters").is_dir(), "No parameter snapshot")
    finished = json.loads((directory / "finished.json").read_text())
    check_recording(finished, enabled=enabled)
    files = sorted(directory.glob("*.mcap"))
    segments = directory / "recording-segments.json"
    if not enabled:
        check(not files and not segments.exists(), "Disabled MCAP wrote files")
        return 0
    checkpoint = json.loads(segments.read_text())
    check(checkpoint["finalized"], "Unfinalized checkpoint")
    check(not checkpoint["dropped_samples"], "Checkpoint contains lost data")
    check(
        checkpoint["files"]
        and sorted(checkpoint["files"]) == [path.name for path in files],
        "Segment inventory mismatch",
    )
    for path in files:
        with path.open("rb") as stream:
            stream.seek(-8, 2)
            check(
                stream.read() == b"\x89MCAP0\r\n",
                f"Missing MCAP footer: {path}",
            )
    return sum(path.stat().st_size for path in files)


def _local_artifacts(
    worker_root: Path, entry: Json, session: str, *, enabled: bool
) -> int:
    recording = entry["recording"]
    directory = Path(recording["directory"]).resolve(strict=True)
    check(directory.is_relative_to(worker_root), "Unexpected recording path")
    ticket = json.loads((directory / "assignment.json").read_text())
    check(
        ticket["session"] == session
        and ticket["instance"] == entry["instance"]
        and ticket["id"] == entry["id"],
        "Recording assigned to the wrong robot or execution",
    )
    check(
        json.loads((directory / "build.json").read_text()) == entry["build"],
        "Inconsistent build metadata",
    )
    check(
        json.loads((directory / "segment.json").read_text()) == recording,
        "Worker and server disagree on final recording status",
    )
    if enabled:
        segments = json.loads(
            (directory / "recording-segments.json").read_text()
        )
        warmup = json.loads((directory / "warmup.json").read_text())
        prefix_len = recording["warmup_segments"]
        check(
            0 < prefix_len < len(segments["files"])
            and recording["segments"] == segments["files"]
            and segments["files"][:prefix_len] == warmup["files"],
            "Private and in-match segment inventories disagree",
        )
    return check_files(directory, enabled=enabled)


def _history(data: Json, joined: dict[str, Json]) -> None:
    for swap in data["replacements"]:
        old, new = joined[swap["old"]], joined[swap["new"]]
        check(
            old["instance"] != new["instance"]
            and old["id"] == new["id"] == swap["id"]
            and old["retired_tick"] == new["joined_tick"] == swap["tick"]
            and old["recording"]["end_ns"] == new["recording"]["join_ns"],
            f"Discontinuous handover {swap}",
        )


def check_index(
    path: Path,
    session: str,
    expected: set[str],
    *,
    enabled: bool,
    worker_root: Path | None = None,
) -> Json:
    """Never open a path supplied by a remote worker on the benchmark host."""
    data = json.loads(path.read_text())
    check(data["session"] == session, "Recording index from another session")
    check(
        len(data["players"]) == len({p["instance"] for p in data["players"]}),
        "Duplicate execution in index",
    )
    joined = {
        row["instance"]: row
        for row in data["players"]
        if row["joined_tick"] is not None
    }
    check(set(joined) == expected, "Incorrect committed executions in index")
    _history(data, joined)
    origin = data["origin_ns"]
    last_tick = data["last_acknowledged_tick"]
    match_end = origin + last_tick * STEP_NS
    total_bytes = 0
    for instance, entry in joined.items():
        recording = entry["recording"]
        check(recording["complete"], f"Incomplete recording for {instance}")
        check_recording(recording, enabled=enabled)
        start = origin + entry["joined_tick"] * STEP_NS
        retired = entry["retired_tick"]
        end = match_end if retired is None else origin + retired * STEP_NS
        # A stop or fault can interrupt one outstanding grant. Only the
        # acknowledged prefix belongs to the match. Swaps happen at rest.
        allowed = {end, end + STEP_NS} if retired is None else {end}
        check(
            recording["start_ns"] <= recording["join_ns"] == start
            and start <= end <= match_end
            and recording["end_ns"] in allowed,
            f"Invalid recording boundaries for {instance}",
        )
        if worker_root is not None:
            total_bytes += _local_artifacts(
                worker_root, entry, session, enabled=enabled
            )
    return {
        "last_acknowledged_tick": last_tick,
        "recordings": {k: v["recording"] for k, v in joined.items()},
        "handovers": data["replacements"],
        "mcap_bytes": total_bytes if worker_root is not None else None,
    }


def counters(frame: Json) -> dict[str, Json]:
    return {
        "server": frame["metrics"]["process"],
        **{k: p["metrics"]["process"] for k, p in players(frame).items()},
    }


def _latency(samples: list[Json]) -> Json:
    """Median of trial percentiles, retaining the slowest individual reply."""
    return {
        key: median(s[key] for s in samples)
        for key in ("p50_ns", "p95_ns", "p99_ns", "p999_ns")
    } | {"max_ns": max(s["max_ns"] for s in samples)}


def measurements(runs: list[Json]) -> Json | None:
    """Aggregate only complete runs within one placement and build."""
    if any("hosts" not in r for r in runs):
        return None
    hosts = {}
    for name in runs[0]["hosts"]:
        samples = [r["hosts"][name] for r in runs]
        hosts[name] = {
            key: median(s[key] for s in samples)
            for key in ("cpu_cores", "rss_bytes")
        } | {
            f"{direction}_bits_s": median(
                8 * s[f"{direction}_bytes"] / s["network_interval_s"]
                for s in samples
            )
            for direction in ("rx", "tx")
        }
    per_player = {}
    for name in runs[0]["player_metrics"]:
        samples = [r["player_metrics"][name] for r in runs]
        per_player[name] = {
            "round_trip": _latency([s["round_trip"] for s in samples]),
            "limiting_ticks": sum(s["limiting_ticks"] for s in samples),
            "max_command_age_ns": max(
                s["command_age"]["max_ns"] for s in samples
            ),
        }
    quality = [q for r in runs for q in r["quality"].values()]
    recordings = [v for r in runs for v in r["recordings"].values()]
    localized = localization_enabled(runs[0]["settings"]["profile"])
    return {
        "startup_ns": median(r["metrics"]["startup_ns"] for r in runs),
        "barrier": _latency([r["metrics"]["barrier"] for r in runs]),
        "hosts": hosts,
        "players": per_player,
        "max_motor_age_ticks": max(q["max_motor_age_ticks"] for q in quality),
        **{
            key: max(q[key] for q in quality) if localized else None
            for key in (
                "max_age_ns",
                "max_position_error_m",
                "max_yaw_error_rad",
            )
        },
        **{
            key: sum(q[key] for q in quality)
            for key in ("samples", "camera_frames")
        },
        **{
            key: sum(r[key] for r in recordings)
            for key in ("dropped_samples", "dropped_logs")
        },
    }


def host_stats(before: Json, after: Json) -> Json:
    """Compute each delta using the same process, clock and physical host.

    Network data is a host counter. Take it from ONE stable source per host
    even when all ten workers and the physics service are co-located.
    """
    initial = counters(before)
    hosts = {}
    seen = set()
    for slot, end in counters(after).items():
        start = initial[slot]
        host = end["host"]
        key = (host, end["pid"])
        check(
            host and end["pid"] and key == (start["host"], start["pid"]),
            f"Invalid or changed process at {slot}",
        )
        check(key not in seen, f"Two slots have the same process: {key}")
        seen.add(key)
        wall = (end["sample_wall_ns"] - start["sample_wall_ns"]) / 1e9
        cpu = (end["cpu_ns"] - start["cpu_ns"]) / 1e9
        check(
            wall > 0 and cpu >= 0 and end["rss_bytes"] > 0,
            f"Missing counters on {slot}",
        )
        if host not in hosts:
            rx = end["net_rx_bytes"] - start["net_rx_bytes"]
            tx = end["net_tx_bytes"] - start["net_tx_bytes"]
            check(min(rx, tx) >= 0, f"Host {host} counters reset")
            hosts[host] = {
                "rx_bytes": rx,
                "tx_bytes": tx,
                "network_interval_s": wall,
                "network_sample": slot,
                "cpu_cores": 0.0,
                "rss_bytes": 0,
                "processes": {},
            }
        total = hosts[host]
        total["cpu_cores"] += cpu / wall
        total["rss_bytes"] += end["rss_bytes"]
        total["processes"][slot] = {
            "cpu_s": cpu,
            "interval_s": wall,
            "rss_bytes": end["rss_bytes"],
            "pid": end["pid"],
        }
    return hosts


@dataclass
class Quality:
    frames: int = 0
    min_height_m: float = math.inf
    min_vertical_cosine: float = math.inf
    max_age_ns: int = 0
    max_position_error_m: float = 0
    max_yaw_error_rad: float = 0
    max_motor_age_ticks: int = 0
    without_recent_field_marks: int = 0
    displacement_m: float = 0

    def observe(self, pose: Json, player: Json, *, localized: bool) -> None:
        self.frames += 1
        status = player["status"]
        x, y, _, _ = pose["orientation_xyzw"]
        vertical = 1 - 2 * (x * x + y * y)
        height = pose["position_m"][2]
        check(height > 0.35 and vertical > 0.8, f"Robot fell: {pose}")
        self.min_height_m = min(self.min_height_m, height)
        self.min_vertical_cosine = min(self.min_vertical_cosine, vertical)
        check("Emergency" not in status["detail"], status["detail"])
        if not status["ready"]:
            # A head scan can leave the field marks out of view. A prediction
            # is usable only with the same age and accuracy gates as a fix.
            check(
                localized
                and status["detail"].endswith(
                    "Waiting for field_mark_association/"
                    "visual_localization_local"
                ),
                status["detail"],
            )
            self.without_recent_field_marks += 1
        check(status["mode"] == "Custom", f"Lost Custom: {status['mode']}")
        check(status["posture"] == "Upright", f"Posture {status['posture']}")
        check(not status["skipped_frames"], "Camera frames skipped")
        motor = player["metrics"]["last_motor_tick"]
        check(motor is not None, "No active motor packet")
        age = player["last_tick"] - motor
        self.max_motor_age_ticks = max(self.max_motor_age_ticks, age)
        check(age == 0, f"Stale motor sequence, age {age} ticks")
        if localized:
            estimate = status["localization"]
            check(status["localized"] and estimate, "Field pose unavailable")
            check(
                0 <= estimate["age_ns"] <= 250_000_000
                and 0 <= estimate["position_error_m"] < 0.15
                and 0 <= estimate["yaw_error_rad"] < 0.1,
                f"Localization outside bounds: {estimate}",
            )
            self.max_age_ns = max(self.max_age_ns, estimate["age_ns"])
            self.max_position_error_m = max(
                self.max_position_error_m, estimate["position_error_m"]
            )
            self.max_yaw_error_rad = max(
                self.max_yaw_error_rad, estimate["yaw_error_rad"]
            )


def localization_enabled(profile: str | Json) -> bool:
    if isinstance(profile, dict):
        return profile["custom"]["localization"]
    return profile == "localization"


def check_cycle_counts(
    slot: str, original: Json, latest: Json, steps: int
) -> Json:
    first = original["status"]
    status = latest["status"]
    samples = status["samples"] - first["samples"]
    camera = status["camera_frames"] - first["camera_frames"]
    sequence = status["command_sequence"] - first["command_sequence"]
    age = latest["metrics"]["command_age"]
    check(samples == steps, f"Sensor gap on {slot}: {samples} for {steps}")
    check(
        sequence >= steps
        and age["count"] == steps
        and age["max_ns"] <= STEP_NS,
        f"Missing or stale motor packets on {slot}: {age}",
    )
    check(
        latest["metrics"]["round_trip"]["count"] == steps,
        f"Missing barrier timing on {slot}",
    )
    check(
        status["generation"] == first["generation"],
        f"Mode change on {slot}",
    )
    # Each camera sample is due at the first 2ms tick at or after 33ms.
    interval = math.ceil(33_000_000 / STEP_NS)
    check(
        steps // interval <= camera <= math.ceil(steps / interval),
        f"Expected a frame per {interval} ticks on {slot}, got {camera}",
    )
    return {
        "samples": samples,
        "camera_frames": camera,
        "skipped_frames": status["skipped_frames"],
        "command_sequence_delta": sequence,
    }


def measure(client: Client, row: Json, steps: int) -> None:
    """A single uninterrupted advance. Keep partial evidence on failure."""
    client.send("ResetMetrics")
    start = client.wait(
        lambda s: aligned(s) and s["metrics"]["step"]["count"] == 0,
        description="measurement reset",
    )
    roster = players(start)
    physical = robots(start)
    target = start["tick"] + steps
    quality = {key: Quality() for key in roster}
    settings = start["settings"]
    localized = localization_enabled(settings["profile"])
    enabled = settings["record_mcap"]
    last_tick = start["tick"]
    row["quality"] = {}
    row["start_tick"] = last_tick
    row["start_ns"] = start["origin_ns"] + last_tick * STEP_NS
    row["max_sample_gap_ticks"] = 0

    def sample(frame: Json) -> bool:
        nonlocal last_tick
        tick = frame["tick"]
        check(tick <= target, f"Advanced past requested tick {target}")
        at_end = tick == target and aligned(frame)
        if tick == target and not at_end:
            return False  # wait for all final health counters
        if tick == last_tick and not at_end:
            return False
        row["max_sample_gap_ticks"] = max(
            row["max_sample_gap_ticks"], tick - last_tick
        )
        current = players(frame)
        scene = robots(frame)
        row["last_tick"] = tick
        row["error_detail"] = frame["error"]
        row["limiting"] = frame["limiting"]
        check(scene.keys() == current.keys() == roster.keys(), "Roster changed")
        check(frame["revision"] == start["revision"], "Scene edited during run")
        for slot, player in current.items():
            check(player["last_tick"] == tick, f"Mixed ticks for {slot}")
            status = player["status"]
            check(
                status and player["instance"] == roster[slot]["instance"],
                f"Lost or replaced {slot} at tick {tick}",
            )
            check_recording(status["recording"], enabled=enabled)
            try:
                quality[slot].observe(
                    scene[slot]["pose"], player, localized=localized
                )
            except RuntimeError as error:
                msg = f"{slot} at tick {tick}: {error}"
                raise type(error)(msg) from error
        last_tick = tick
        return at_end

    started = time.monotonic()
    try:
        client.send({"Advance": steps})
        timeout = max(120, steps / TICKS_PER_SECOND * 10)
        final = client.wait(
            sample, timeout, f"uninterrupted advance to {target}"
        )
    finally:
        row["viewer_wall_seconds"] = time.monotonic() - started
        row["metrics"] = metrics = client.last["metrics"]
        row["player_metrics"] = {
            key: p["metrics"] for key, p in players(client.last).items()
        }
    row["hosts"] = host_stats(start, final)
    row["end_tick"] = final["tick"]
    # A busy physics loop used to starve readers through most of an advance.
    # Endpoint-only samples cannot qualify a sustained run.
    if steps >= 5 * TICKS_PER_SECOND:
        check(
            row["max_sample_gap_ticks"] * 2 < steps,
            "Too few intermediate snapshots to verify sustained accuracy",
        )
    check(metrics["watchdogs"] == 0, "Worker watchdog fired")
    check(
        metrics["step"]["count"] == steps == metrics["barrier"]["count"],
        "Timing sample count disagrees with advance",
    )
    check(
        metrics["elapsed_ns"] >= metrics["step"]["total_ns"] > 0,
        "Missing or inconsistent backend elapsed time",
    )
    final_poses = robots(final)
    for slot, player in players(final).items():
        item = quality[slot]
        item.displacement_m = math.dist(
            physical[slot]["pose"]["position_m"][:2],
            final_poses[slot]["pose"]["position_m"][:2],
        )
        if row["motion"] == "walking":
            check(item.displacement_m > 0.05, f"{slot} did not walk")
        row["quality"][slot] = {
            **asdict(item),
            **check_cycle_counts(slot, roster[slot], player, steps),
        }
    row["speed"] = steps * STEP_NS / metrics["elapsed_ns"]
