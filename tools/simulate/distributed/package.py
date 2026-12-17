#!/usr/bin/env python3
"""Stage independently movable Linux roles from the three Cargo builds."""

import argparse
import hashlib
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIMULATE = HERE.parent
ROOT = SIMULATE.parents[1]
ROLES = {
    "server": "simulator-server",
    "robot": "simulator-robot",
    "viewer": "twix",
}
ROLE_OPTIONS = {
    "server": {"--manifest", "--advertise"},
    "robot": {"--fingerprint", "--replace"},
    "viewer": {"--connect-simulator"},
}
SYSTEM = re.compile(
    r"lib(c|m|dl|pthread|resolv|rt|util|gcc_s|anl|nss_[^.]*)\.so\."
)


def tool(name: str) -> str:
    location = shutil.which(name)
    if not location:
        message = f"Install {name} before packaging"
        raise SystemExit(message)
    return location


def libraries(binary: Path) -> dict[str, Path]:
    """Only call ldd on our own builds, including transitive native runtimes."""
    output = subprocess.check_output(  # noqa: S603
        [tool("ldd"), str(binary)], text=True
    )
    paths = {}
    for line in output.splitlines():
        if " => " not in line:
            continue
        name, path = line.strip().split(" => ", 1)
        if path.startswith("not found"):
            message = f"Cannot locate {name} for {binary}"
            raise SystemExit(message)
        if not SYSTEM.match(name):
            paths[name] = Path(path.rsplit(" (", 1)[0])
    return paths


def copy_libraries(files: dict[str, Path], dest: Path) -> None:
    for name, origin in files.items():
        library = dest / name
        shutil.copyfile(origin, library)
        # Some development environments give dependencies an absolute RPATH.
        # Keep the executable byte-identical for reference fingerprint checks.
        if subprocess.check_output(  # noqa: S603
            [tool("patchelf"), "--print-rpath", str(library)], text=True
        ).strip():
            subprocess.run(  # noqa: S603
                [tool("patchelf"), "--remove-rpath", str(library)], check=True
            )
        if name.startswith("libmujoco"):
            for notice in ("LICENSE", "THIRD_PARTY_NOTICES"):
                path = origin.parent.parent / notice
                if path.is_file():
                    shutil.copyfile(path, dest / f"MuJoCo-{notice}")


def install_assets(role: str, dest: Path) -> None:
    shutil.copyfile(ROOT / "COPYING", dest / "COPYING")
    if role == "viewer":
        return  # K1 meshes are embedded in Twix.
    for name in ("base", "location"):
        shutil.copytree(
            ROOT / "etc/parameters" / name, dest / "etc/parameters" / name
        )
    shutil.copytree(SIMULATE / "parameters", dest / "simulate/parameters")
    if role == "server":
        shutil.copytree(SIMULATE / "assets", dest / "simulate/assets")
        shutil.copyfile(
            SIMULATE / "src/autoref/LICENSE.upstream", dest / "LICENSE.upstream"
        )
        for path in HERE.glob("*.toml"):
            shutil.copyfile(path, dest / path.name)
    if role == "robot":
        models = dest / "etc/neural_networks"
        models.mkdir()
        sources = list((ROOT / "etc/neural_networks").glob("K1_*.onnx"))
        if not sources or any(path.stat().st_size <= 256 for path in sources):
            message = "Fetch the K1 ONNX model files using Git LFS"
            raise SystemExit(message)
        for path in sources:
            shutil.copyfile(path, models / path.name)


def stage(role: str, binaries: Path, dest: Path, *, bundle: bool) -> None:
    name = ROLES[role]
    source = (binaries / name).resolve(strict=True)
    deps = libraries(source)
    physics = any(n.startswith("libmujoco") for n in deps)
    inference = any(n.startswith("libonnxruntime") for n in deps)
    if (role != "server" and physics) or (role != "robot" and inference):
        message = f"{source} links the wrong runtime for {role}"
        raise SystemExit(message)
    help_text = subprocess.check_output(  # noqa: S603
        [source, "--help"], text=True
    )
    missing = ROLE_OPTIONS[role].difference(help_text.split())
    if missing:
        message = f"{source} does not support {' '.join(sorted(missing))}"
        raise SystemExit(message)
    (dest / "bin").mkdir(parents=True)
    (dest / "libexec").mkdir()
    (dest / "lib").mkdir()
    shutil.copy2(source, dest / "libexec" / name)
    install_assets(role, dest)
    if bundle:
        copy_libraries(deps, dest / "lib")
    wrapper = dest / "bin" / name
    script = """#!/bin/sh
set -eu
binary=$(readlink -f -- "$0")
root=$(dirname -- "$(dirname -- "$binary")")
"""
    if role != "viewer":
        script += """export HULK_SIMULATOR_ROOT="$root/simulate"
export HULK_DATA_ROOT="$root/etc"
"""
    if bundle and deps:
        script += (
            'export LD_LIBRARY_PATH="$root/lib'
            '${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"\n'
        )
    wrapper.write_text(script + f'exec "$root/libexec/{name}" "$@"\n')
    wrapper.chmod(0o755)
    with (dest / "SHA256SUMS").open("w") as checksums:
        for path in sorted(dest.rglob("*")):
            if path.is_file() and path.name != "SHA256SUMS":
                with path.open("rb") as file:
                    digest = hashlib.file_digest(file, "sha256").hexdigest()
                checksums.write(f"{digest}  {path.relative_to(dest)}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bin-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--role", action="append", choices=ROLES)
    parser.add_argument(
        "--system-libraries",
        action="store_true",
        help="Use native libraries already installed on each host",
    )
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists():
        message = f"Choose a new directory. {output} already exists"
        raise SystemExit(message)
    output.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        temp = Path(scratch) / "roles"
        for role in dict.fromkeys(args.role or ROLES):
            stage(
                role,
                args.bin_dir,
                temp / role,
                bundle=not args.system_libraries,
            )
        helper = args.bin_dir / "simulator-host"
        if helper.is_file() and (temp / "robot").is_dir():
            shutil.copy2(helper, temp / "simulator-host")
        os.rename(temp, output)
    print(f"Installed in {output}")


if __name__ == "__main__":
    main()
