"""Fetch the MakeHuman body, rig, targets and CC0 system skins."""

import hashlib
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path
from tempfile import TemporaryFile
from zipfile import ZipFile

REPOSITORY = "https://github.com/makehumancommunity/makehuman"
COMMIT = "a8bc2d54ff0ac92e78ff71431b1023eda42bf482"
PACKAGE = (
    "https://files.makehumancommunity.org/asset_packs/"
    "makehuman_system_assets/makehuman_system_assets_cc0.zip"
)
PACKAGE_SHA256 = (
    "b542127a8e25547c7c29c19f2d1d2adb9a664c80396ecd694095dbc8028a0107"
)


def fetch_body(folder: Path) -> None:
    """Check out only the data folders of the pinned commit."""
    clone = folder / "repository"

    def git(*arguments: str) -> None:
        subprocess.run(  # noqa: S603 - fixed arguments
            ["git", "-C", str(clone), *arguments],  # noqa: S607
            check=True,
        )

    clone.mkdir(parents=True)
    git("init", "--quiet")
    git("remote", "add", "origin", REPOSITORY)
    git(
        "sparse-checkout",
        "set",
        "--no-cone",
        "/makehuman/data/3dobjs/base.obj",
        "/makehuman/data/rigs/",
        "/makehuman/data/targets/",
    )
    git(
        "fetch",
        "--quiet",
        "--depth",
        "1",
        "--filter=blob:none",
        "origin",
        COMMIT,
    )
    git("checkout", "--quiet", "FETCH_HEAD")
    for name in ("3dobjs", "rigs", "targets"):
        (clone / "makehuman/data" / name).rename(folder / name)


def fetch_skins(folder: Path) -> None:
    target = folder / "skins/textures"
    target.mkdir(parents=True)
    with TemporaryFile() as package:
        with urllib.request.urlopen(PACKAGE, timeout=90) as response:
            shutil.copyfileobj(response, package)
        package.seek(0)
        if hashlib.file_digest(package, "sha256").hexdigest() != PACKAGE_SHA256:
            raise ValueError(PACKAGE)
        with ZipFile(package) as archive:
            for name in archive.namelist():
                path = Path(name)
                if path.match("skins/*/*_diffuse*.png"):
                    (target / path.name).write_bytes(archive.read(name))


if __name__ == "__main__":
    destination = Path(sys.argv[1]).resolve()
    destination.mkdir(parents=True)
    fetch_body(destination)
    fetch_skins(destination)
