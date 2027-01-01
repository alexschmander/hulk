"""Rebuild one asset or all model masters in a review directory."""

import argparse
import csv
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

from .. import MODELS, PROJECT
from ..records import ROBOTS
from ..storage import digest
from . import _robot, balls, export, footballs, pack, run, trunks

ASSETS = PROJECT / "assets"
DOWNLOADS = {
    "dleom_football": (
        "e0e2d556cba777f7e6278f9390d399a81512fe35e0e7431e6ec54edac79d9d35"
    ),
    "polyhaven_football": (
        "26f8092363baa2bb00de5fa4fc08d68a086df5349800ad1e543b8861d6dd8b4e"
    ),
}


def merge_landmarks(output: Path, target: Path, expected: int) -> None:
    poses = {}
    for path in sorted((output / "people").glob("person_*.poses.json")):
        for key, pose in json.loads(path.read_text()).items():
            poses[f"{path.stem.removesuffix('.poses')}.{key}"] = pose
    if len(poses) != expected:
        message = "Build all people in the same output directory first"
        raise ValueError(message)
    pack.landmarks(poses, target)


def build(name: str, record: dict, output: Path, source: Path | None) -> None:
    target = output / record["file"]
    kind = record["kind"]
    if source and digest(source) != DOWNLOADS.get(name, record["sha256"]):
        message = f"Unexpected source checksum for {name}"
        raise ValueError(message)
    if kind == "hdri":
        shutil.copyfile(source or ASSETS / record["file"], target)
        return
    if kind == "landmarks":
        merge_landmarks(
            output, target, json.loads(record["measurements"])["poses"]
        )
        return
    with TemporaryDirectory() as tmp:
        folder = Path(tmp)
        if kind == "bib":
            robot = name.split("-")[0]
            export(_robot(robot), folder / f"{robot.lower()}.glb")
            trunks.collider(robot, folder)
            run("robocup_synth.blender.bibs", robot, folder)
        elif kind == "ball":
            if name in footballs.FINISH:
                footballs.build(name, folder / "panels.npz")
            elif source:
                balls.build(source, folder / "unit.glb")
            else:
                export(MODELS / "robocup" / record["file"], folder / "unit.glb")
            run("robocup_synth.blender.ball_master", name, folder)
        else:
            run("robocup_synth.blender.bake", name, folder)
        if kind == "turf":
            pack.maps(name, folder, target)
        else:
            output = target.parent
            output.mkdir(exist_ok=True)
            shutil.copyfile(folder / f"{name}.blend", target)
        for path in folder.glob(f"{name}*.json"):
            shutil.copyfile(path, output / path.name)


def main() -> None:
    with (ASSETS / "manifest.tsv").open() as stream:
        assets = {r["id"]: r for r in csv.DictReader(stream, delimiter="\t")}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asset", choices=["all", *assets, *ROBOTS])
    parser.add_argument(
        "--source", type=Path, help="Original ball archive, glTF or HDR file"
    )
    parser.add_argument("--output", type=Path, default=Path("build/assets"))
    args = parser.parse_args()
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if args.asset == "all":
        for name, record in assets.items():
            if record["file"].endswith(".blend"):
                print(f"Building {name}", flush=True)
                build(name, record, folder, None)
        build("landmarks", assets["landmarks"], folder, None)
    elif args.asset in ROBOTS:
        export(_robot(args.asset), folder / f"{args.asset.lower()}.glb")
    else:
        build(args.asset, assets[args.asset], folder, args.source)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        raise SystemExit(str(error)) from None
