#!/usr/bin/env python3
"""Build a worker with a new topic, leaving reference sources untouched."""

import argparse
import json
import os
import re
import shutil
import subprocess
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
BEHAVIOR = Path("crates/nodes/behavior_node")
SIMULATE = Path("tools/simulate")
TOPIC = "behavior/workspace_command"


def replace_once(text: str, original: str, changed: str) -> str:
    if text.count(original) != 1:
        message = f"Expected exactly one occurrence of {original!r}"
        raise ValueError(message)
    return text.replace(original, changed)


def prepare(directory: Path) -> Path:
    """Only copy the edited node. All other source and assets stay in place."""
    directory.mkdir(parents=True, exist_ok=True)
    workspace = (ROOT / "Cargo.toml").read_text()
    workspace = workspace[workspace.index("[workspace.package]") :]

    # Keep path dependencies in the original workspace except for the
    # behavior under test. Reuse its exact lockfile, patch set and profiles.
    def dependency(match: re.Match[str]) -> str:
        path = Path(json.loads(match[1]))
        if path not in (BEHAVIOR, SIMULATE):
            path = ROOT / path
        return f"path = {json.dumps(str(path))}"

    workspace = re.sub(r'\bpath\s*=\s*("[^"]+")', dependency, workspace)
    root = directory / "Cargo.toml"
    root.write_text(
        "[workspace]\n"
        f'members = ["{SIMULATE}", "{BEHAVIOR}"]\n'
        'resolver = "2"\n\n' + workspace
    )
    shutil.copyfile(ROOT / "Cargo.lock", directory / "Cargo.lock")
    runtime = directory / SIMULATE
    runtime.mkdir(exist_ok=True, parents=True)
    manifest = (ROOT / SIMULATE / "Cargo.toml").read_text()
    (runtime / "Cargo.toml").write_text(
        replace_once(
            manifest, 'name = "simulator-robot"', 'name = "candidate-robot"'
        )
    )
    for path in ("src", "build.rs", "parameters", "assets"):
        if not (runtime / path).exists():
            (runtime / path).symlink_to(ROOT / SIMULATE / path)
    if not (directory / "etc").exists():
        (directory / "etc").symlink_to(ROOT / "etc")
    behavior = directory / BEHAVIOR
    shutil.copytree(ROOT / BEHAVIOR, behavior, dirs_exist_ok=True)
    node = behavior / "src/node.rs"
    source = node.read_text()
    source = replace_once(
        source,
        "    let motion_command_pub = node",
        f'''    let candidate = node.publisher::<MotionCommand>("{TOPIC}")
        .qos(QosProfile {{
            durability: QosDurability::TransientLocal,
            history: QosHistory::KeepLast(NonZeroUsize::MIN),
            ..Default::default()
        }}).build().await?;
    let motion_command_pub = node''',
    )
    source = replace_once(
        source,
        "let motion_command: MotionCommand = "
        "assemble_motion_command(&blackboard, status)?;",
        """let mut motion_command =
            assemble_motion_command(&blackboard, status)?;
        // Limit this instance's path-following speed.
        if let MotionCommand::Walk { speed, .. } = &mut motion_command {
            *speed *= 0.75;
        }
        candidate.publish(node.clock().now(), &motion_command).await?;""",
    )
    node.write_text(source)
    return root


def binary_path(mode: str) -> Path:
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")).resolve()
    return target / mode / "candidate-robot"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", action="store_true")
    args = parser.parse_args()
    directory = ROOT / "target/simulator-candidate"
    manifest = prepare(directory)
    with manifest.open("rb") as file:
        tomllib.load(file)
    binary = binary_path("release" if args.release else "debug")
    # Resolve only the two-member fixture from the existing dependency cache.
    cargo = shutil.which("cargo")
    if cargo is None:
        message = "Cargo not found"
        raise FileNotFoundError(message)
    subprocess.run(  # noqa: S603
        [
            cargo,
            "build",
            "--offline",
            "--manifest-path",
            str(manifest),
            "--target-dir",
            str(binary.parent.parent),
            "-p",
            "simulate",
            "--no-default-features",
            "--features",
            "robot,distributed",
            "--bin",
            "candidate-robot",
            *(["--release"] if args.release else []),
        ],
        check=True,
        cwd=ROOT,
    )
    print(f"--candidate {binary} --diagnostic {TOPIC}")


if __name__ == "__main__":
    main()
