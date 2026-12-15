"""Small regression tests for scoring rules. Live checks use acceptance.py."""

from __future__ import annotations

import json
import math
import tempfile
import tomllib
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from acceptance import profiles
from audit_recording import RECEIPT, _pair, walking_gate
from benchmark import placements, runner_load, summarize
from inspection import Inspection, temporary_walk
from match_client import (
    STEP_NS,
    CheckFailed,
    LocalMatch,
    aligned,
    manifest,
    roster,
)
from qualification import (
    Quality,
    check_cycle_counts,
    check_index,
    host_stats,
    localization_enabled,
)
from viewer import layout as viewer_layout


class Configuration(unittest.TestCase):
    def test_viewer_loads_keep_the_viewport_and_active_panes(self) -> None:
        for load, expected in (
            ("idle", []),
            ("panels", ["parameter", "logs"]),
            ("heavy", ["text"] * 4),
        ):
            tree = viewer_layout(load)["tree"]
            tiles = tree["tiles"]["tiles"]
            active = [
                tile["Container"]["Tabs"]["active"]
                for tile in tiles.values()
                if "Tabs" in tile.get("Container", {})
            ]
            self.assertIn(str(tree["root"]), tiles)
            self.assertEqual(
                [tiles[str(index)]["Pane"]["kind"] for index in active],
                ["motion_simulator", *expected],
            )
        with self.assertRaises(CheckFailed):
            viewer_layout("absent")
        preset = viewer_layout("panels", "behavior/workspace_command")
        self.assertIn("behavior/workspace_command", json.dumps(preset))

    def test_matrix_has_one_assignment_and_one_optional_workspace(self) -> None:
        for size in (1, 3, 5):
            for layout, assignment in placements(size).items():
                slot = "hulks/3" if layout == "developer" else None
                plan = tomllib.loads(manifest(assignment, workspace=slot))
                names = [
                    s for group in plan["placement"].values() for s in group
                ]
                self.assertCountEqual(roster(size, size), names)
                if slot:
                    self.assertEqual(plan["build"][slot], "workspace")
                    self.assertEqual(assignment["laptop"], [slot])
                else:
                    self.assertNotIn("build", plan)
        self.assertEqual(
            [4, 5, 1],
            [len(group) for group in placements(5)["developer"].values()],
        )

    def test_all_estimator_combinations(self) -> None:
        workload = profiles()
        self.assertEqual(len(workload), 8)
        self.assertEqual(sum(map(localization_enabled, workload)), 4)
        for profile in workload:
            plan = manifest({"local": ["hulks/1"]}, profile=profile)
            self.assertEqual(tomllib.loads(plan)["match"]["profile"], profile)


def on_host(host: str, pid: int, elapsed: int) -> dict:
    return {
        "process": {
            "host": host,
            "pid": pid,
            "sample_wall_ns": elapsed * 1_000_000_000,
            "cpu_ns": elapsed * 500_000_000,
            "rss_bytes": 100,
            "net_rx_bytes": elapsed * 100,
            "net_tx_bytes": elapsed * 80,
        }
    }


def counters(elapsed: int) -> dict:
    return {
        "metrics": on_host("first", 10, elapsed),
        "players": [
            {
                "id": {"team": team, "number": 1},
                "metrics": on_host(host, 11, elapsed),
            }
            for team, host in [("hulks", "first"), ("opponents", "second")]
        ],
    }


class QualityGates(unittest.TestCase):
    def test_build_requires_progress_and_the_original_processes(self) -> None:
        fixture = Path(__file__)
        match = LocalMatch(
            fixture.parent,
            fixture,
            fixture,
            hulks=1,
            opponents=0,
            worker_prefixes={"hulks/1": ["developer-network"]},
        )
        client = match.client = Mock()
        player = {
            "id": {"team": "hulks", "number": 1},
            "instance": "alive",
            "last_tick": 1,
            "status": {"clock_ns": STEP_NS, "samples": 1, "process_id": 25},
        }
        client.snapshot.return_value = {
            "phase": "Paused",
            "tick": 1,
            "origin_ns": 0,
            "scene": {"sampled_tick": 1},
            "players": [player],
        }
        running = {"phase": "Running", "tick": 2}
        process = Mock(returncode=0)
        process.poll.return_value = 0
        with patch.object(match, "_launch", return_value=process) as launch:
            client.wait.side_effect = [running, running]
            with self.assertRaisesRegex(CheckFailed, "did not advance"):
                match.rebuild_worker("hulks/1", ["build"])
            launch.assert_called_once_with(
                "rebuild", ["developer-network", "build"]
            )
            client.wait.side_effect = [
                running,
                running | {"tick": 3},
                {"tick": 4, "players": [player | {"instance": "other"}]},
            ]
            with self.assertRaisesRegex(CheckFailed, "changed before handover"):
                match.rebuild_worker("hulks/1", ["build"])

    def test_failed_trial_keeps_available_pressure_counters(self) -> None:
        row = {}
        before = {"cpu": 10, "memory": 5, "io": 10}
        after = {"cpu": 250_010, "memory": 0}
        with (
            patch("benchmark.pressure", side_effect=[before, after]),
            patch("benchmark.time.monotonic", side_effect=[1.0, 3.0]),
            self.assertRaisesRegex(CheckFailed, "late worker"),
            runner_load(row),
        ):
            msg = "late worker"
            raise CheckFailed(msg)
        self.assertEqual(row["runner_wall_seconds"], 2.0)
        self.assertEqual(row["runner_stall_fraction"], {"cpu": 0.125})

    def test_motion_cleanup_visits_every_original_worker_after_error(
        self,
    ) -> None:
        client = Mock()
        client.last = {
            "phase": "Paused",
            "router": "test",
            "players": [
                {
                    "id": {"team": "hulks", "number": n},
                    "scope": f"hulk_simulator/instances/a{n}/hulks/{n}",
                    "instance": f"a{n}",
                }
                for n in (1, 2)
            ],
        }
        client.snapshot.return_value = client.last
        restores = [Mock(side_effect=CheckFailed("revision changed")), Mock()]
        with (
            patch.object(Inspection, "motion", side_effect=restores),
            self.assertRaisesRegex(CheckFailed, "wrong pose.*revision changed"),
            temporary_walk(client, Path(__file__), ["hulks/1", "hulks/2"]),
        ):
            client.last["players"].clear()
            msg = "wrong pose"
            raise CheckFailed(msg)
        for restore in restores:
            restore.assert_called_once_with()

    def test_failed_match_preserves_original_walking_error(self) -> None:
        player = {
            "id": {"team": "hulks", "number": 1},
            "scope": "hulk_simulator/instances/a/hulks/1",
            "instance": "a",
        }
        client = Mock()
        client.last = {"phase": "Paused", "router": "test", "players": [player]}
        client.snapshot.return_value = client.last
        reason = "Player hulks/1 at last acknowledged tick 4573: deadline"
        with (
            patch.object(Inspection, "motion") as motion,
            self.assertRaisesRegex(CheckFailed, reason),
            temporary_walk(client, Path(__file__), ["hulks/1"]),
        ):
            player["scope"] = None
            client.last["phase"] = "Failed"
            raise CheckFailed(reason)
        motion.return_value.assert_not_called()

    def test_all_samples_count_before_scoring(self) -> None:
        start = {
            "samples": 90,
            "camera_frames": 4,
            "command_sequence": 111,
            "generation": 2,
            "skipped_frames": 0,
        }
        end = start | {
            "samples": 124,
            "camera_frames": 6,
            "command_sequence": 145,
        }
        metrics = {
            "command_age": {"count": 34, "max_ns": STEP_NS},
            "round_trip": {"count": 34},
        }
        before, after = {"status": start}, {"status": end, "metrics": metrics}
        observed = check_cycle_counts("h1", before, after, 34)
        self.assertEqual(observed["camera_frames"], 2)
        for field in (
            "samples",
            "command_sequence",
            "camera_frames",
            "generation",
        ):
            bad = {"status": end | {field: end[field] - 1}, "metrics": metrics}
            with self.assertRaises(CheckFailed):
                check_cycle_counts("h1", before, bad, 34)
        metrics["command_age"]["max_ns"] += 1
        with self.assertRaises(CheckFailed):
            check_cycle_counts("h1", before, after, 34)

    def test_one_network_sample_per_machine(self) -> None:
        before, after = counters(5), counters(7)
        hosts = host_stats(before, after)
        self.assertEqual(hosts["first"]["cpu_cores"], 1.0)
        self.assertEqual(hosts["first"]["rss_bytes"], 200)
        self.assertEqual(hosts["first"]["rx_bytes"], 200)
        self.assertEqual(hosts["second"]["tx_bytes"], 160)
        after["metrics"]["process"]["pid"] += 1
        with self.assertRaises(CheckFailed):
            host_stats(before, after)

    def test_pause_must_align_clock_and_robot_and_scene(self) -> None:
        frame = {
            "phase": "Paused",
            "origin_ns": 10,
            "tick": 1,
            "scene": {"sampled_tick": 1},
            "players": [
                {
                    "instance": "alive",
                    "last_tick": 1,
                    "status": {"clock_ns": 10 + STEP_NS, "samples": 1},
                }
            ],
        }
        self.assertTrue(aligned(frame))
        self.assertFalse(aligned(frame | {"scene": {"sampled_tick": 0}}))
        frame["players"][0]["status"]["clock_ns"] -= 1
        self.assertFalse(aligned(frame))

    def test_localization_limits_and_stale_motor(self) -> None:
        quality = Quality()
        pose = {"orientation_xyzw": [0, 0, 0, 1], "position_m": [0, 0, 0.6]}
        good = {
            "age_ns": 250_000_000,
            "position_error_m": 0.149,
            "yaw_error_rad": 0.099,
        }
        player = {
            "status": {
                "ready": True,
                "detail": "",
                "mode": "Custom",
                "posture": "Upright",
                "skipped_frames": 0,
                "localized": True,
                "localization": good,
            },
            "metrics": {"last_motor_tick": 5},
            "last_tick": 5,
        }
        quality.observe(pose, player, localized=True)
        for bad in [
            {"age_ns": 250_000_001},
            {"position_error_m": 0.15},
            {"yaw_error_rad": 0.1},
        ]:
            player["status"]["localization"] = good | bad
            with self.assertRaises(CheckFailed):
                quality.observe(pose, player, localized=True)
        player["metrics"]["last_motor_tick"] = 4
        with self.assertRaises(CheckFailed):
            quality.observe(pose, player, localized=False)

    def test_rank_separates_host_rates_and_keeps_worst_tick(self) -> None:
        def trial(n: int) -> dict:
            latency = {
                "p50_ns": 10,
                "p95_ns": 20,
                "p99_ns": 30 * n,
                "p999_ns": 40 * n,
                "max_ns": 50 * n,
            }
            host = {
                "cpu_cores": n,
                "rss_bytes": 100 * n,
                "rx_bytes": 1000 * n,
                "tx_bytes": 100 * n,
                "network_interval_s": float(n),
            }
            return {
                "success": True,
                "finalized": True,
                "session": str(n),
                "settings": {"profile": "localization"},
                "motion": "walking",
                "initial_poses": {},
                "builds": {},
                "server_binary": "a",
                "requested_speed": 16,
                "warmup_seconds": 5,
                "simulation_seconds": 30,
                "viewer": "none",
                "topology": "multi-host",
                "speed": float(n),
                "placement": {"server": "a", "hulks/1": "b"},
                "hosts": {"a": host, "b": host | {"rx_bytes": 20 * n}},
                "metrics": {"barrier": latency, "startup_ns": 200 * n},
                "player_metrics": {
                    "hulks/1": {
                        "round_trip": latency,
                        "limiting_ticks": 5,
                        "command_age": {"max_ns": n},
                    }
                },
                "quality": {
                    "hulks/1": {
                        "max_age_ns": 2000 * n,
                        "max_position_error_m": 0.01,
                        "max_yaw_error_rad": 0.02,
                        "max_motor_age_ticks": 0,
                        "samples": 5,
                        "camera_frames": 1,
                    }
                },
                "recordings": {
                    "instance": {
                        "dropped_samples": 0,
                        "dropped_logs": 0,
                    }
                },
            }

        result = summarize([trial(n) for n in (1, 3, 2)])
        case = next(iter(result["comparisons"].values()))
        row = case["results"][0]
        self.assertEqual(row["sessions"], ["1", "3", "2"])
        metrics = row["measurements"]
        self.assertEqual(metrics["hosts"]["a"]["rx_bits_s"], 8000)
        self.assertEqual(metrics["hosts"]["b"]["rx_bits_s"], 160)
        self.assertEqual(metrics["hosts"]["a"]["cpu_cores"], 2)
        self.assertEqual(metrics["barrier"]["p99_ns"], 60)
        self.assertEqual(metrics["barrier"]["max_ns"], 150)
        self.assertEqual(metrics["players"]["hulks/1"]["limiting_ticks"], 15)
        self.assertEqual(metrics["max_age_ns"], 6000)
        self.assertEqual(metrics["samples"], 15)

    def test_rank_holds_builds_fixed_and_requires_repeats(self) -> None:
        sample = {
            "success": True,
            "finalized": True,
            "settings": {},
            "motion": "standing",
            "initial_poses": {},
            "builds": {},
            "server_binary": "a",
            "requested_speed": 16,
            "warmup_seconds": 5,
            "simulation_seconds": 30,
            "viewer": "none",
            "topology": "co-located",
            "placement": {"server": "a", "hulks/1": "a"},
            "speed": 1.1,
        }
        runs = [sample | {"session": str(i)} for i in range(3)]
        split = sample | {
            "topology": "multi-host",
            "placement": {"server": "a", "hulks/1": "b"},
            "speed": 2.1,
        }
        runs += [split | {"session": str(i)} for i in range(3, 6)]
        runs.append(split | {"session": "6", "builds": {"hulks/1": "b"}})
        runs.extend(
            [
                {"success": False, "error": "failed"},
                {"success": True, "finalized": False},
                split | {"session": "7", "speed": 100, "source": "virtual"},
            ]
        )
        result = summarize(runs)
        self.assertEqual(len(result["excluded"]), 3)
        same, different = result["comparisons"].values()
        best = same["results"][0]
        self.assertTrue(best["faster_than_colocated"])
        self.assertFalse(best["sustained"]["4x"])
        self.assertNotIn("faster_than_colocated", different["results"][0])
        self.assertIsNone(different["results"][0]["sustained"])
        # A fourth failed run of the same layout disqualifies a speed
        # recommendation, even though its three successful repeats are fast.
        bad = split | {
            "success": False,
            "finalized": False,
            "session": "8",
            "error": "shared deadline expired",
        }
        compared = summarize([*runs, bad])["comparisons"]
        row = next(iter(compared.values()))["results"][0]
        self.assertEqual(row["speeds"], [2.1, 2.1, 2.1])
        self.assertEqual(row["failed_sessions"], ["8"])
        self.assertIsNone(row["sustained"])
        self.assertNotIn("faster_than_colocated", row)
        with self.assertRaises(CheckFailed):
            summarize([*runs, runs[0]])


class RecordingAudit(unittest.TestCase):
    def test_handover_records_only_committed_instances(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "index.json"
            recording = {
                "mcap_enabled": False,
                "error": None,
                "complete": True,
                "dropped_samples": 0,
                "dropped_logs": 0,
                "start_ns": 10,
                "join_ns": 20,
                "end_ns": 20 + 40 * STEP_NS,
            }
            old = {
                "id": "h3",
                "instance": "a",
                "joined_tick": 0,
                "retired_tick": 40,
                "recording": recording,
            }
            new = old | {
                "instance": "b",
                "joined_tick": 40,
                "retired_tick": None,
                "recording": recording
                | {
                    "join_ns": 20 + 40 * STEP_NS,
                    "end_ns": 20 + 50 * STEP_NS,
                },
            }
            data = {
                "session": "s",
                "origin_ns": 20,
                "last_acknowledged_tick": 50,
                "players": [
                    old,
                    {"instance": "cancelled", "joined_tick": None},
                    new,
                ],
                "replacements": [
                    {"old": "a", "new": "b", "tick": 40, "id": "h3"}
                ],
            }
            path.write_text(json.dumps(data))
            passed = check_index(path, "s", {"a", "b"}, enabled=False)
            self.assertEqual(len(passed["recordings"]), 2)
            new["recording"]["end_ns"] += STEP_NS
            path.write_text(json.dumps(data))
            check_index(path, "s", {"a", "b"}, enabled=False)
            new["recording"]["end_ns"] += STEP_NS
            path.write_text(json.dumps(data))
            with self.assertRaises(CheckFailed):
                check_index(path, "s", {"a", "b"}, enabled=False)
            new["recording"]["end_ns"] -= 2 * STEP_NS
            old["recording"]["end_ns"] -= 1
            path.write_text(json.dumps(data))
            with self.assertRaises(CheckFailed):
                check_index(path, "s", {"a", "b"}, enabled=False)

    def test_gap_in_receipts(self) -> None:
        publisher = b"x" * 16
        data = b"\0\1\0\0" + RECEIPT.pack(2, publisher, 9, 20)
        message = SimpleNamespace(sequence=9, channel_id=2, log_time=31)
        receipt = SimpleNamespace(
            sequence=9, log_time=31, publish_time=31, data=data
        )
        self.assertEqual(_pair(message, receipt, {publisher: 8}), 20)
        with self.assertRaises(CheckFailed):
            _pair(message, receipt, {publisher: 7})

    def test_trajectory_must_move_and_remain_accurate_throughout(self) -> None:
        truth = {i * 10_000_000: (1, 0, i * 0.0003, 0) for i in range(301)}
        valid = walking_gate(truth, truth)
        self.assertGreater(valid["distance_m"], 0.05)
        for error in [(1, 0, 0.3, 0), (math.cos(0.1), math.sin(0.1), 0, 0)]:
            with self.assertRaises(CheckFailed):
                walking_gate(truth, truth | {10_000_000: error})

    def test_dropped_or_incomplete_capture_disqualifies(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "index.json"
            base = {
                "complete": True,
                "mcap_enabled": False,
                "dropped_samples": 0,
                "dropped_logs": 0,
                "error": None,
                "start_ns": 1,
                "join_ns": 2,
                "end_ns": 2 + STEP_NS,
            }
            for bad in [
                {"complete": False},
                {"dropped_samples": 1},
                {"dropped_logs": 1},
                {"error": "disk"},
                {"join_ns": 0},
            ]:
                row = {
                    "instance": "i",
                    "joined_tick": 0,
                    "retired_tick": None,
                    "recording": base | bad,
                }
                path.write_text(
                    json.dumps(
                        {
                            "session": "s",
                            "origin_ns": 2,
                            "last_acknowledged_tick": 1,
                            "players": [row],
                            "replacements": [],
                        }
                    )
                )
                with self.assertRaises(CheckFailed):
                    check_index(path, "s", {"i"}, enabled=False)
