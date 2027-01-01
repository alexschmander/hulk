"""Package turf texture sets and cast landmarks."""

from pathlib import Path
from zipfile import ZipFile, ZipInfo

import numpy as np
from PIL import Image


def maps(name: str, source: Path, target: Path) -> None:
    with ZipFile(target, "w") as archive:
        for channel in ("Color", "NormalGL", "Roughness"):
            path = source / f"{channel}.jpg"
            with Image.open(path) as image:
                if image.size != (1024, 1024):
                    message = f"Wrong size for {channel}: {image.size}"
                    raise ValueError(message)
            # ZipInfo's fixed timestamp keeps the archive reproducible.
            archive.writestr(ZipInfo(f"{name}_{path.name}"), path.read_bytes())


def landmarks(poses: dict[str, dict], target: Path) -> None:
    """One row per person.pose, with left and right in wearer order."""
    names = sorted(poses)
    rows = [poses[key] for key in names]
    supports = {
        k: np.array([p["supports"][k] for p in rows], float)
        for k in ("head", "hands", "knees", "seat_height")
    }
    np.savez_compressed(
        target,
        names=names,
        head=supports["head"],
        hands=supports["hands"],
        knees=supports["knees"],
        seat_height=supports["seat_height"],
        neck=[p["neck"] for p in rows],
        feet=[[p["shoes"][s]["frame"][:3] for s in "LR"] for p in rows],
        bend=[[p["shoes"][s]["bend"] for s in "LR"] for p in rows],
    )
