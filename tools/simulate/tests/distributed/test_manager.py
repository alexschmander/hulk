"""CLI and workspace tests without a lab host."""

import json
import os
import subprocess
import tempfile
import unittest
import unittest.mock
import uuid
from pathlib import Path

from match_client import Client, CommandError, aligned, players, robots

ROOT = Path(__file__).resolve().parents[4]


class ManagerTest(unittest.TestCase):
    def cli(
        self, *args: str, ok: bool = True
    ) -> subprocess.CompletedProcess[str]:
        result = subprocess.run(  # noqa: S603
            [ROOT / "simulator", *args, "--json"],
            cwd=ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(result.returncode == 0, ok, result.stderr)
        return result

    def test_scenario_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            preset = Path(folder) / "free kick.toml"
            args = [
                "--hulks",
                "3",
                "--opponents",
                "1",
                "--profile",
                "filtering",
                "--workspace-player",
                "hulks/3",
                "--pose",
                "hulks/3=-1,0,45",
                "--ball-at",
                "1,2",
                "--place",
                "opponents/1=away",
                "--record",
            ]
            original = json.loads(
                self.cli("plan", *args, "--save", str(preset)).stdout
            )
            loaded = json.loads(
                self.cli("plan", "--scenario", str(preset)).stdout
            )
            self.assertEqual(original, loaded)
            self.assertEqual(loaded["placement"]["away"], ["opponents/1"])
            self.assertEqual(loaded["scene"]["robots"]["hulks/3"], [-1, 0, 45])
            self.assertEqual(loaded["match"]["profile"], "filtering")
            self.assertTrue(loaded["match"]["record_mcap"])
            self.assertEqual(loaded["build"]["hulks/3"], "workspace")

    def test_invalid_plans_fail_before_sync(self) -> None:
        for args in [
            ["--hulks", "0"],
            ["--profile", "missing"],
            ["--pose", "hulks/7=1,2,3"],
            ["--ball-at", "nan,0"],
            ["--speed", "0"],
            ["--threads", "-1"],
        ]:
            with self.subTest(args=args):
                self.cli("plan", *args, ok=False)

    def test_resize_sparse_preset_keeps_one_host_and_prunes_stale_slots(
        self,
    ) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "sparse.toml")
            self.cli(
                "plan",
                "--scenario",
                "local",
                "--pose",
                "hulks/3=-1,1,45",
                "--ball-at=1,0",
                "--save",
                path,
            )
            result = self.cli("plan", "--scenario", path, "--hulks", "2")
        resized = json.loads(result.stdout)
        self.assertEqual(
            resized["placement"],
            {
                "local": [
                    "hulks/1",
                    "hulks/2",
                    "opponents/1",
                ]
            },
        )
        self.assertEqual(resized["build"], {"default": "reference"})
        self.assertEqual(resized["scene"], {"ball": [1, 0]})

    def test_broken_transfer_aborts_just_the_new_run(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            script = Path(folder) / "ssh"
            script.write_text(
                '#!/bin/sh\necho "$*" >> "$TRACE"\ncat >> "$TRACE"\n'
                'echo "$*" | grep -q abort && echo "{}" || '
                'echo \'{"session":"s"}\'\n'
            )
            script.chmod(0o755)
            script = Path(folder) / "rsync"
            script.write_text(
                '#!/bin/sh\ncase "$*" in *--files-from*) exit 42;; esac\n'
            )
            script.chmod(0o755)
            trace = Path(folder) / "trace"
            with unittest.mock.patch.dict(
                os.environ,
                {
                    "PATH": folder + os.pathsep + os.environ["PATH"],
                    "TRACE": str(trace),
                    "REMOTE_WORKSPACE": "sim:server",
                },
            ):
                result = self.cli(
                    "start",
                    "--scenario",
                    "match",
                    "--worker",
                    "compute_b=sim:worker",
                    ok=False,
                )
            self.assertIn("exit 42", result.stderr)
            events = trace.read_text()
            self.assertIn("abort", events)
            token = json.loads(events[events.rfind("{") :])["run"]
            self.assertEqual(events.count(token), 2)

    def test_status_uses_workspace_without_sync(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            for name in ("ssh", "rsync"):
                script = Path(folder) / name
                script.write_text(
                    '#!/bin/sh\necho "$0 $*" >> "$TRACE"\n'
                    'echo \'{"phase":"Stopped"}\'\n'
                )
                script.chmod(0o755)
            trace = Path(folder) / "log"
            with unittest.mock.patch.dict(
                os.environ,
                {
                    "PATH": folder + os.pathsep + os.environ["PATH"],
                    "TRACE": str(trace),
                    "REMOTE_WORKSPACE": "test@fake:work tree",
                },
            ):
                result = self.cli("status")
                for bad in [
                    "",
                    "sim:",
                    "sim:.",
                    "sim:/",
                    "sim:..",
                    "sim:~",
                    "sim::module",
                ]:
                    self.cli("status", "--remote", bad, ok=False)
            self.assertEqual(json.loads(result.stdout)["phase"], "Stopped")
            self.assertNotIn("rsync", trace.read_text())
            self.assertEqual(len(trace.read_text().splitlines()), 1)
            self.assertIn("test@fake", trace.read_text())

    def test_workspace_ignores_shell_cd_and_explains_missing_match(
        self,
    ) -> None:
        """A customized login shell must not redirect a missing workspace."""
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            ssh = root / "ssh"
            ssh.write_text(
                "#!/bin/bash\nset -e\n"
                'cd "$TEST_HOME"\n'
                'cd() { echo "zoxide: no match found" >&2; return 1; }\n'
                'shift 4\neval "$*"\n'
            )
            ssh.chmod(0o755)
            with unittest.mock.patch.dict(
                os.environ,
                {
                    "TEST_HOME": folder,
                    "PATH": folder + os.pathsep + os.environ["PATH"],
                    "REMOTE_WORKSPACE": "remote-compiler:hulk-simulator",
                },
            ):
                failed = self.cli("deploy", ok=False)
                self.assertNotIn("zoxide", failed.stderr)
                self.assertIn("./simulator start", failed.stderr)
                helper = root / "hulk-simulator/tools/simulator/host"
                helper.parent.mkdir(parents=True)
                helper.write_text(
                    "#!/bin/sh\n"
                    'test "$1" = status || exit 1\n'
                    'echo \'{"phase":"Stopped"}\'\n'
                )
                helper.chmod(0o755)
                status = self.cli("status")
                self.assertEqual(json.loads(status.stdout)["phase"], "Stopped")
                failed = self.cli("deploy", ok=False)
                self.assertIn("No running managed match", failed.stderr)
                self.assertIn("./simulator start", failed.stderr)

    @unittest.skipUnless(
        os.environ.get("SIMULATOR_TEST_PACKAGE"),
        "requires packaged simulator roles",
    )
    def test_managed_match(self) -> None:
        """Use real rsync, services and viewer with a local SSH stand-in."""
        package = str(
            Path(os.environ["SIMULATOR_TEST_PACKAGE"]).resolve(strict=True)
        )
        (ROOT / "target").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=ROOT / "target") as folder:
            root = Path(folder)
            script = root / "ssh"
            script.write_text(
                "#!/bin/sh\nset -e\n"
                'if [ "$1" = -T ]; then shift; fi\n'
                'if [ "$1" = -o ]; then shift 2; fi\n'
                'test "$1" = simtest\nshift\n'
                'export SSH_CONNECTION="127.0.0.1 1 127.0.0.1 22"\n'
                'exec sh -ec "$*"\n'
            )
            script.chmod(0o755)
            with unittest.mock.patch.dict(
                os.environ,
                {
                    "PATH": folder + os.pathsep + os.environ["PATH"],
                    "RSYNC_RSH": "ssh",
                    "REMOTE_WORKSPACE": f"simtest:{root}/server",
                },
            ):
                try:
                    self.lifecycle(root, package)
                    if candidate := os.environ.get("SIMULATOR_TEST_CANDIDATE"):
                        self.full_match(root, package, candidate)
                finally:
                    self.cli("stop")

    def full_match(self, root: Path, package: str, candidate: str) -> None:
        """Switch a 5v5 match to another build during a bounded advance."""
        workers = []
        placement = []
        address = os.environ.get("SIMULATOR_TEST_LAN_IP")
        if address:
            workers = ["--worker", f"away=simtest:{root}/worker"]
            for n in range(1, 6):
                placement.extend(["--place", f"opponents/{n}=away"])
        start = self.cli(
            "start",
            "--package",
            package,
            "--listen",
            f"{address or 'auto'}:0",
            "--hulks",
            "5",
            "--opponents",
            "5",
            "--profile",
            "localization",
            "--record",
            "--speed",
            "0.25",
            *placement,
            *workers,
        )
        managed = json.loads(start.stdout)
        with Client(managed["server"]) as viewer:
            before = viewer.ready()
            viewer.send({"Advance": 5000})
            viewer.wait(lambda f: f["tick"] > 0)
            viewer.send("Release")
        deploy = self.cli("deploy", "--package", candidate, *workers)
        report = json.loads(deploy.stdout)["deployment"]
        self.assertEqual(report["ready"], 10)
        self.assertLess(report["tick"], 5000)
        with Client(managed["server"]) as viewer:
            viewer.acquire()
            viewer.send({"SetSpeed": 16})
            after = viewer.wait(aligned, 90)
            self.assertEqual(after["tick"], 5000)
            for slot, old in players(before).items():
                fresh = players(after)[slot]
                self.assertEqual(fresh["host"], old["host"])
                self.assertNotEqual(fresh["instance"], old["instance"])
                new_binary = fresh["build"]["binary"]
                self.assertNotEqual(new_binary, old["build"]["binary"])
                self.assertEqual(new_binary, report["plan"]["binary"])
        self.cli("stop", "--session", managed["session"])
        path = Path(managed["directory"]) / "matches" / managed["session"]
        index = json.loads((path / "index.json").read_text())
        self.assertEqual(len(index["replacements"]), 10)
        self.assertEqual(
            {change["tick"] for change in index["replacements"]},
            {report["tick"]},
        )
        self.assertEqual(len(index["players"]), 20)
        for entry in index["players"]:
            recording = entry["recording"]
            self.assertTrue(recording["complete"])
            self.assertTrue(recording["segments"])
            self.assertIsNone(recording["error"])
            self.assertEqual(recording["dropped_samples"], 0)

    def lifecycle(self, root: Path, package: str) -> None:
        preset = root / "match.toml"
        self.cli(
            "plan",
            "--hulks",
            "1",
            "--opponents",
            "1",
            "--listen",
            "auto:0",
            "--pose",
            "hulks/1=-2,0,45",
            "--ball-at=1,0",
            "--save",
            str(preset),
        )
        start = self.cli(
            "start", "--scenario", str(preset), "--package", package
        )
        managed = json.loads(start.stdout)
        self.assertEqual(managed["phase"], "Paused")
        self.assertEqual(managed["tick"], 0)
        session = managed["session"]
        with Client(managed["server"]) as viewer:
            frame = viewer.ready()
            pose = robots(frame)["hulks/1"]["pose"]
            self.assertEqual(pose["position_m"][:2], [-2, 0])
            self.assertAlmostEqual(
                pose["orientation_xyzw"][2], 0.38268343, places=5
            )
            self.assertEqual(
                frame["scene"]["balls"][0]["pose"]["position_m"][:2], [1, 0]
            )
            viewer.advance(5)
            viewer.send("Release")
        # A concurrent Cargo build can take longer than the viewer idle
        # timeout. Reconnect after CLI operations and verify session identity.
        sentinel = root / "server/sentinel"
        sentinel.write_text("status must not sync")
        status = json.loads(self.cli("status").stdout)
        self.assertEqual(status["tick"], 5)
        self.assertTrue(sentinel.exists())
        bad = root / "bad.toml"
        bad.write_text(
            preset.read_text()
            + "\n[reference]\n"
            + f'binary = "{"0" * 64}"\nmodels = "{"0" * 64}"\n'
        )
        self.cli(
            "restart",
            "--scenario",
            str(bad),
            "--package",
            package,
            ok=False,
        )
        with Client(managed["server"]) as viewer:
            self.assertEqual(viewer.session, session)
            self.assertEqual(viewer.ready()["tick"], 5)
            viewer.advance(1)
            self.cancel_partial_deployment(viewer, package, root)
            if viewer.last["scene"]["referee"]["next"] == "kickoff":
                viewer.send({"Referee": "kickoff"})
            before = viewer.advance(500)
            self.assertEqual(before["scene"]["referee"]["state"], "Ready")
            viewer.send("Release")
        self.deploy_players(managed["server"], package, before)
        options = []
        if address := os.environ.get("SIMULATOR_TEST_LAN_IP"):
            options.extend(
                [
                    "--listen",
                    f"{address}:0",
                    "--place",
                    "opponents/1=away",
                    "--worker",
                    f"away=simtest:{root}/worker",
                ]
            )
        restart = self.cli(
            "restart",
            "--session",
            session,
            "--profile",
            "filtering",
            "--package",
            package,
            *options,
        )
        fresh = json.loads(restart.stdout)
        self.assertNotEqual(fresh["session"], session)
        self.assertEqual(fresh["scenario"]["match"]["profile"], "filtering")
        self.assertEqual(fresh["tick"], 0)
        self.cli("stop", "--session", session, ok=False)
        with Client(fresh["server"]) as viewer:
            before = viewer.ready()
            viewer.send("Release")
        workers = options[-2:] if options else []
        self.cli("deploy", "--package", package, *workers)
        with Client(fresh["server"]) as viewer:
            after = viewer.ready()
            for slot, old in players(before).items():
                new = players(after)[slot]
                self.assertEqual(new["host"], old["host"])
                self.assertNotEqual(new["instance"], old["instance"])
                self.assertEqual(new["status"]["primary"], "Initial")
            viewer.advance(3)
        self.cli("stop", "--session", fresh["session"])
        self.assertEqual(
            json.loads(self.cli("status").stdout)["phase"], "Stopped"
        )

    def cancel_partial_deployment(
        self, viewer: Client, package: str, root: Path
    ) -> None:
        before = viewer.last
        token = uuid.uuid4().hex
        first = players(before)["hulks/1"]
        plan = {
            "token": token,
            "targets": [
                {key: p[key] for key in ("id", "instance", "host")}
                for p in before["players"]
            ],
            "binary": first["build"]["binary"],
            "models": first["build"]["models"],
        }
        viewer.send({"PrepareDeployment": plan})
        command = [
            Path(package) / "robot/bin/simulator-robot",
            "--robot",
            "hulks/1",
            "--server",
            viewer.address,
            "--host",
            first["host"],
            "--replace",
            token,
            "--output",
            root / "candidates",
        ]
        candidate = subprocess.Popen(command)  # noqa: S603
        try:
            partial = viewer.wait(lambda f: f["deployment"]["ready"] == 1)
            self.assertTrue(partial["deployment"]["pending"])
            with self.assertRaises(CommandError):
                viewer.send("CommitReplacement")
            with self.assertRaises(CommandError):
                viewer.send({"CancelDeployment": uuid.uuid4().hex})
            viewer.send({"CancelDeployment": token})
            after = viewer.wait(lambda f: not f["deployment"]["pending"])
            self.assertTrue(after["deployment"]["error"])
            for frame in (partial, after):
                self.assertEqual(frame["tick"], before["tick"])
                for slot, player in players(frame).items():
                    self.assertEqual(
                        player["instance"], players(before)[slot]["instance"]
                    )
            candidate.wait(timeout=10)
        finally:
            if candidate.poll() is None:
                candidate.kill()
                candidate.wait()
        # A mismatched binary must abort the reservation and leave the
        # previous players able to advance without manual intervention.
        token = uuid.uuid4().hex
        plan.update(token=token, binary="0" * 64)
        viewer.send({"PrepareDeployment": plan})
        command[command.index("--replace") + 1] = token
        rejected = subprocess.run(  # noqa: S603
            command, capture_output=True, timeout=10, check=False
        )
        self.assertNotEqual(rejected.returncode, 0)
        failed = viewer.wait(lambda f: not f["deployment"]["pending"], 5)
        self.assertIn(
            "Unexpected deployment build", failed["deployment"]["error"]
        )
        for slot, old in players(before).items():
            self.assertEqual(players(failed)[slot]["instance"], old["instance"])
        viewer.advance(1)

    def deploy_players(self, server: str, package: str, before: dict) -> None:
        deploy = ("deploy", "--package", package)
        self.cli("pin", "opponents")
        self.cli(*deploy, "--team", "opponents", ok=False)
        with Client(server) as viewer:
            snapshot = viewer.ready()
            pinned = players(snapshot)["opponents/1"]
            with self.assertRaises(CommandError):
                viewer.send({"PrepareReplacement": pinned["id"]})
            viewer.send("Release")
        self.cli(*deploy)
        state = json.loads(self.cli("status").stdout)
        self.assertEqual(state["pinned_teams"], ["opponents"])
        self.assertEqual(
            state["roster"]["opponents/1"]["instance"], pinned["instance"]
        )
        with Client(server) as viewer:
            after = viewer.ready()
            self.assertEqual(after["deployment"]["ready"], 1)
            self.assertEqual(after["tick"], before["tick"])
            self.assertEqual(after["origin_ns"], before["origin_ns"])
            # A fresh worker has yet to send its own GameController return.
            for field in ("state", "score", "budgets", "penalties", "next"):
                self.assertEqual(
                    after["scene"]["referee"][field],
                    before["scene"]["referee"][field],
                )
            self.assertEqual(after["scene"]["balls"], before["scene"]["balls"])
            for slot in ("hulks/1", "opponents/1"):
                old = players(before)[slot]
                new = players(after)[slot]
                self.assertEqual(
                    old["instance"] == new["instance"], slot == "opponents/1"
                )
                self.assertEqual(
                    robots(before)[slot]["pose"]["position_m"][:2],
                    robots(after)[slot]["pose"]["position_m"][:2],
                )
            # Admission requires Initial. The first stationary observation
            # can already contain the live referee's Ready packet.
            self.assertEqual(after["deployment"]["tick"], before["tick"])
            self.assertIsNone(after["deployment"]["error"])
            advanced = viewer.advance(500)
            self.assertEqual(
                players(advanced)["hulks/1"]["status"]["primary"], "Ready"
            )
            viewer.send("Release")
        self.cli("unpin", "opponents")
        self.cli(*deploy, "--player", "hulks/1", "--local")
        with Client(server) as viewer:
            local = viewer.ready()
            self.assertEqual(players(local)["hulks/1"]["host"], "laptop")
            viewer.send("Resume")
            viewer.wait(lambda f: f["phase"] == "Running")
            viewer.send("Release")
        self.cli("deploy", "--package", "target/no-package", ok=False)
        with Client(server) as viewer:
            self.assertEqual(viewer.snapshot()["phase"], "Running")
        result = json.loads(self.cli(*deploy).stdout)["deployment"]
        self.assertEqual(result["ready"], 2)
        self.assertGreater(result["tick"], before["tick"])
        with Client(server) as viewer:
            running = viewer.wait(
                lambda f: f["phase"] == "Running" and f["tick"] > result["tick"]
            )
            for slot, old in players(local).items():
                new = players(running)[slot]
                self.assertEqual(new["host"], old["host"])
                self.assertNotEqual(new["instance"], old["instance"])
            viewer.acquire()
            viewer.send("Pause")
            viewer.wait(aligned)
            viewer.send("Release")
        self.cli(*deploy, "--team", "hulks", "--host", "compute_a")
        with Client(server) as viewer:
            moved = viewer.ready()
            self.assertEqual(players(moved)["hulks/1"]["host"], "compute_a")
            viewer.advance(2)
