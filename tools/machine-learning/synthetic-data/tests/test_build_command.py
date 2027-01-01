"""Match offline builder paths to the shipped model inventory."""

import csv
import sys
from pathlib import Path

import pytest
from robocup_synth import PROJECT
from robocup_synth.blender import __main__ as command


def test_all_models_then_landmarks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with (PROJECT / "assets/manifest.tsv").open() as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    paths = []

    def build(
        name: str, record: dict, output: Path, source: Path | None
    ) -> None:
        assert name == record["id"] and source is None
        paths.append(output / record["file"])

    monkeypatch.setattr(command, "build", build)
    monkeypatch.setattr(
        sys, "argv", ["build", "all", "--output", str(tmp_path)]
    )
    command.main()
    assert paths.pop() == tmp_path / "landmarks.npz"
    assert sorted(paths) == sorted(
        tmp_path / row["file"] for row in rows if row["file"].endswith(".blend")
    )
