"""Measure the raw Nyx Gaussian background on the simulator's flight path."""

import argparse
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image
from robocup_synth.camera import Camera
from robocup_synth.rendering.direct import DirectRenderer, SceneDescription
from robocup_synth.rendering.nyx_direct import NyxRuntime, camera_quaternion


def benchmark(manifest: Path, output: Path) -> None:
    data = json.loads(manifest.read_text())
    selected = data["selected_assets"]
    length = selected["splat_calibration"]["record"]["dimensions"]["length"]

    # Match flight_camera in viewport_benchmark.rs in field coordinates.
    def pose(i: int) -> tuple:
        t = i * np.pi / 120
        return (
            (
                length * (-0.39 + 0.12 * np.sin(t)),
                -length * 0.22 * np.cos(t),
                1.5 + 0.45 * np.sin(t),
            ),
            (1, 0, 0.6),
            (0, 0, 1),
        )

    output.mkdir(parents=True, exist_ok=True)
    camera = Camera(1280, 720, 45, *pose(0))
    with NyxRuntime(camera.width, camera.height) as runtime:
        print(runtime.device_selection)
        description = SceneDescription()
        # Give the bridge one rigid pose slot below the room.
        description.add_box("anchor", (0, 0, -12), (0.01,) * 3, (0, 0, 0), None)
        fields = DirectRenderer._light_fields(
            SimpleNamespace(config=SimpleNamespace(**data["config"])),
            description,
            SimpleNamespace(selected=selected),
        )
        scene_file = description.export(
            output,
            camera,
            spp=1,
            denoise=False,
            lights=[],
            environments=[],
            light_fields=fields,
        )
        scene = runtime.load(scene_file, description.references)
        scene.set_poses(np.array([[0, 0, -12]]), np.array([[1, 0, 0, 0]]))
        times = []
        for i in range(-40, 240):
            start = time.perf_counter()
            pos, target, up = pose(i)
            image = scene.render(pos, camera_quaternion(pos, target, up))
            if i >= 0:
                times.append((time.perf_counter() - start) * 1000)
        times.sort()
        print(
            f"Nyx with CPU readback, mean {np.mean(times):.3f} ms, "
            f"median {times[120]:.3f}, p95 {times[227]:.3f}"
        )
        Image.fromarray(image).save(output / "nyx.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    benchmark(args.manifest, args.output)
