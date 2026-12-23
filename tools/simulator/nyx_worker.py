"""One persistent R4 Nyx scene per simulator capture, driven over stdin."""

from __future__ import annotations

import json
import os
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from typing import TYPE_CHECKING, BinaryIO

import cv2
import numpy as np

if TYPE_CHECKING:
    from robocup_synth.camera import Camera
    from robocup_synth.rendering.nyx_direct import LoadedScene, NyxRuntime
    from robocup_synth.scene.splat_calibration import Alignment


def overhead_copy(
    path: Path, alignment: Alignment, width: float, target: Path
) -> None:
    """Make a temporary cutaway in calibrated field coordinates."""
    from robocup_synth.assets.splats import _read_header

    count, properties, offset = _read_header(path)
    rows = np.memmap(path, "<f4", "r", offset, (count, len(properties)))
    axes = [properties.index(axis) for axis in "xyz"]
    inverse = np.linalg.inv(alignment.matrix()).astype(np.float32)
    keep = np.empty(count, dtype=bool)
    for start in range(0, count, 65536):
        xyz = rows[start : start + 65536, axes]
        _, y, z = inverse[:3, :3] @ xyz.T + inverse[:3, 3:4]
        keep[start : start + len(xyz)] = (z <= 2.3) & (
            (y >= 0.1 - width / 2) | (z <= 0.1)
        )
    with path.open("rb") as source, target.open("wb") as out:
        header = source.read(offset).replace(
            f"element vertex {count}".encode(),
            f"element vertex {keep.sum()}".encode(),
        )
        out.write(header)
        for start in range(0, count, 65536):
            chunk = slice(start, start + 65536)
            rows[chunk][keep[chunk]].tofile(out)


def load(
    runtime: NyxRuntime,
    directory: Path,
    path: Path,
    alignment: Alignment,
    camera: Camera,
) -> LoadedScene:
    from robocup_synth.rendering.direct import DirectRenderer, SceneDescription

    description = SceneDescription()
    description.add_box("anchor", (0, 0, -12), (0.01,) * 3, (0, 0, 0), None)
    config = SimpleNamespace(
        splat_path=str(path), **alignment.inverse_settings()
    )
    fields = DirectRenderer._light_fields(
        SimpleNamespace(config=config),
        description,
        SimpleNamespace(selected={"splat": {"path": str(path)}}),
    )
    scene_file = description.export(
        directory,
        camera,
        spp=1,
        denoise=False,
        lights=[],
        environments=[],
        light_fields=fields,
    )
    scene = runtime.load(scene_file, description.references)
    scene.set_poses(np.array([[0, 0, -12]]), np.array([[1, 0, 0, 0]]))
    return scene


def serve(
    out: BinaryIO, directory: Path, path: Path, calibration: dict, gain: float
) -> None:
    from robocup_synth.camera import Camera
    from robocup_synth.rendering.nyx_direct import NyxRuntime, camera_quaternion
    from robocup_synth.scene.splat_calibration import Alignment

    alignment = Alignment.model_validate(calibration["field_to_splat"])
    lut = np.minimum(np.arange(256) * gain, 255).round().astype(np.uint8)
    cutaway = directory / "overhead.ply"
    cv2.setNumThreads(1)
    with NyxRuntime(2560, 720) as runtime:
        scene = None
        current = None
        out.write(b"\x01")
        out.flush()
        for line in sys.stdin:
            width, height, fov, pos, target, up = json.loads(line)
            # Nyx fixes the lens and resolution at scene load. Crop to the
            # current panel aspect so normal window resizes avoid scene reloads.
            aspect = width / height
            span = next((w for w in (1280, 1920) if w >= aspect * 720), 2560)
            crop_height = max(1, min(720, round(span / aspect)))
            crop_width = max(1, min(span, round(crop_height * aspect)))
            lens = np.rad2deg(
                2 * np.arctan(np.tan(np.deg2rad(fov / 2)) * 720 / crop_height)
            )
            overhead = pos[2] > 2.5
            key = (overhead, span, round(lens, 4))
            if key != current:
                # Acknowledge the slow load immediately. The next request
                # will carry the latest camera position from Twix.
                out.write(b"L")
                out.flush()
                if scene is not None:
                    scene.close()
                if overhead and not cutaway.exists():
                    overhead_copy(
                        path,
                        alignment,
                        calibration["dimensions"]["width"],
                        cutaway,
                    )
                camera = Camera(span, 720, lens, pos, target, up)
                scene = load(
                    runtime,
                    directory,
                    cutaway if overhead else path,
                    alignment,
                    camera,
                )
                current = key
                out.write(b"R")
                out.flush()
                continue
            rgb = scene.render(pos, camera_quaternion(pos, target, up))
            x, y = (span - crop_width) // 2, (720 - crop_height) // 2
            rgb = rgb[y : y + crop_height, x : x + crop_width]
            if rgb.shape[:2] != (height, width):
                rgb = cv2.resize(rgb, (width, height))
            rgba = cv2.cvtColor(cv2.LUT(rgb, lut), cv2.COLOR_RGB2RGBA)
            out.write(b"F")
            out.write(memoryview(rgba))
            out.flush()


if __name__ == "__main__":
    # Native SDK output must never be interleaved with the raw frame bytes.
    with (
        os.fdopen(os.dup(1), "wb") as frames,
        tempfile.TemporaryDirectory() as tmp,
    ):
        os.dup2(2, 1)
        serve(
            frames,
            Path(tmp),
            Path(sys.argv[1]).resolve(),
            json.loads(Path(sys.argv[2]).read_text()),
            float(sys.argv[3]),
        )
