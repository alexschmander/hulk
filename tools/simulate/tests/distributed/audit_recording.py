#!/usr/bin/env python3
"""Check finalized worker recordings locally with Python's mcap package.

Use uv run --no-project --with mcap python audit_recording.py WORKER_DIR
where WORKER_DIR is an instance directory, or the root of a clean run.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
from collections import Counter
from pathlib import Path
from typing import Any

from match_client import Json, check
from qualification import check_files

# telemetry::recording::Receipt: after the CDR header, a u16 channel, the
# 16-byte binary publisher id, six bytes of padding and two aligned i64s.
# The optional transport timestamp follows these fields.
RECEIPT = struct.Struct("<H16s6xqq")
ODOMETRY = struct.Struct("<4x4f")
TRUTH = "ground_truth/inputs/odometry"
ESTIMATE = "inputs/odometry"


def read_receipt(data: bytes) -> tuple[int, bytes, int, int]:
    check(data[:4] == b"\x00\x01\x00\x00", "Invalid receipt CDR header")
    channel, publisher, sequence, wall = RECEIPT.unpack_from(data, 4)
    check(wall > 0, "Missing wall receipt timestamp")
    return channel, publisher, sequence, wall


def delta(samples: dict[int, tuple], timestamp: int, start: int) -> tuple:
    c, s, x, y = samples[timestamp]
    c0, s0, x0, y0 = samples[start]
    return x - x0, y - y0, math.atan2(s * c0 - c * s0, c * c0 + s * s0)


def walking_gate(truth: dict[int, tuple], estimate: dict[int, tuple]) -> Json:
    """Compare planar odometry at matching source times."""
    stamps = sorted(truth.keys() & estimate.keys())
    check(
        stamps and stamps[-1] - stamps[0] >= 2_900_000_000,
        "Need 3 s of walking",
    )
    position = yaw = 0.0
    for stamp in stamps:
        x, y, angle = delta(truth, stamp, stamps[0])
        a, b, estimated = delta(estimate, stamp, stamps[0])
        position = max(position, math.hypot(x - a, y - b))
        yaw = max(yaw, abs(math.remainder(angle - estimated, math.tau)))
    distance = math.hypot(*delta(truth, stamps[-1], stamps[0])[:2])
    check(distance > 0.05, f"Insufficient walking distance {distance}")
    check(
        position < 0.15 and yaw < 0.05,
        f"Odometry error {position} m / {yaw} rad",
    )
    return {
        "paired_samples": len(stamps),
        "distance_m": distance,
        "max_position_error_m": position,
        "max_yaw_error_rad": yaw,
    }


def _pair(sample: Any, receipt: Any, last: dict[bytes, int]) -> int:
    channel, publisher, sequence, wall = read_receipt(receipt.data)
    check(
        sample.channel_id == channel
        and sample.sequence == receipt.sequence == sequence
        and sample.log_time == receipt.log_time == receipt.publish_time,
        f"Mismatched receipt at {sample.log_time}",
    )
    if publisher in last:
        check(
            sequence == last[publisher] + 1,
            f"Publisher {publisher.hex()} gap {last[publisher]} -> {sequence}",
        )
    last[publisher] = sequence
    return wall


def audit(directory: Path, window: tuple[int, int] | None = None) -> Json:
    from mcap.reader import make_reader

    size = check_files(directory, enabled=True)
    checkpoint = json.loads((directory / "recording-segments.json").read_text())
    warmup = json.loads((directory / "warmup.json").read_text())
    prefix = warmup["files"]
    check(
        prefix
        and prefix == checkpoint["files"][: len(prefix)]
        and len(prefix) < len(checkpoint["files"]),
        "Private warm-up and match segments overlap",
    )
    last = {}
    counts = Counter()
    odometry = {TRUTH: {}, ESTIMATE: {}}
    samples = 0
    for index, file in enumerate(checkpoint["files"]):
        pending = None
        with (directory / file).open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            check(reader.get_summary(), "Missing MCAP summary")
            for _, channel, sample in reader.iter_messages(
                log_time_order=False
            ):
                if channel.topic == "_recording/receipt":
                    check(pending is not None, "Receipt without data")
                    _pair(pending, sample, last)
                    pending = None
                    continue
                check(pending is None, "Data without receipt")
                check(channel.metadata.get("ros_z.schema_hash"), "No schema")
                pending = sample
                samples += 1
                if index < len(prefix):
                    continue
                check(
                    sample.log_time >= warmup["simulation_time"],
                    "Pre-join sample leaked",
                )
                counts[channel.topic] += 1
                if (
                    window
                    and channel.topic in odometry
                    and window[0] <= sample.publish_time <= window[1]
                ):
                    odometry[channel.topic][sample.publish_time] = (
                        ODOMETRY.unpack(sample.data)
                    )
        check(pending is None, "Missing last receipt")
    check(samples == checkpoint["ingestion_sequence"], "Capture count mismatch")
    check(
        counts[TRUTH] and counts[ESTIMATE], "No truth and production odometry"
    )
    result = {
        "directory": str(directory),
        "mcap_bytes": size,
        "samples": samples,
        "publishers": len(last),
        "match_topics": len(counts),
    }
    if window:
        result["walking"] = walking_gate(odometry[TRUTH], odometry[ESTIMATE])
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--walking-start-ns",
        type=int,
        help="Also check 3 s of walking at this source timestamp",
    )
    args = parser.parse_args()
    window = None
    if args.walking_start_ns is not None:
        window = (args.walking_start_ns, args.walking_start_ns + 3_000_000_000)
    recordings = sorted(args.directory.rglob("recording-segments.json"))
    check(recordings, "No finalized recordings")
    for path in recordings:
        print(json.dumps(audit(path.parent, window)))


if __name__ == "__main__":
    main()
