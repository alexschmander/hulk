"""Bake the synth pipeline's actor lighting into Bevy light probes."""

import argparse
import json
from pathlib import Path

import numpy as np
from robocup_synth.rendering.lighting import lab_strip_lights
from robocup_synth.rendering.splat_actor_light import (
    _HOUSING,
    TurfLight,
    _irradiance,
)
from robocup_synth.rendering.splat_reflections import reflections


def specular(light: TurfLight, config: dict) -> bytes:
    # Bake a shared reflection probe at head height. Bevy flips Z before
    # looking up a cubemap, so cube (x,y,z) maps to field (x,z,y).
    v, u = (np.indices((64, 64), dtype=float).reshape(2, -1) + 0.5) / 32 - 1
    one = np.ones_like(u)
    axes = [
        (one, -v, -u),
        (-one, -v, u),
        (u, one, v),
        (u, -one, -v),
        (u, -v, one),
        (-u, -v, -one),
    ]
    direction = np.vstack([np.column_stack((x, z, y)) for x, y, z in axes])
    direction /= np.linalg.norm(direction, axis=1, keepdims=True)
    world = np.broadcast_to([0.0, 0.0, 0.8], direction.shape)
    # Evaluate at normal incidence. Remove the normal-incidence Fresnel term
    # because Bevy applies the material-dependent Fresnel during shading.
    rgb = (
        reflections(
            light.probes,
            world,
            direction,
            world + direction,
            ceiling=config["overhead_height"]
            if config.get("lighting") == "lab-rasmus"
            else None,
            strip_flux=config.get("overhead_flux", 18),
            roughness_gain=1.0,
            spread=np.full(len(world), 0.18),
            turf=light.sample(world[:, :2]),
        )
        / 0.055
    )
    return np.column_stack((rgb, np.ones(len(rgb)))).astype("<f2").tobytes()


def bake(manifest: Path) -> None:
    config = json.loads(manifest.read_text())["config"]
    calibration = json.loads(
        (manifest.parent / config["splat_calibration"]).read_text()
    )
    dimensions = calibration["dimensions"]
    length, width = dimensions["length"], dimensions["width"]
    selected = {
        "splat_calibration": {"record": calibration},
        "splat": {"path": str(manifest.parent / config["splat_path"])},
    }
    fill = ()
    if config.get("lighting") == "lab-rasmus":
        lamps = lab_strip_lights(
            config["overhead_height"], config["overhead_flux"], extended=True
        )
        fill = tuple(lamp for lamp in lamps if not lamp["shadow"])
    light = TurfLight.from_capture(selected, (length, width), fill=fill)

    # World axes are (x, z, -y) in Bevy. Include the sideline spawn positions.
    nx, ny, nz = 48, 8, 36
    z, y, x = np.indices((nz, ny, nx), dtype=float).reshape(3, -1) + 0.5
    world = np.column_stack(
        (
            (x / nx - 0.5) * (length + 2),
            (0.5 - z / nz) * (width + 2),
            y / ny * 2,
        )
    )
    turf = light.sample(world[:, :2])
    finish = np.full(len(world), _HOUSING)
    atlas = np.full((3, nz, 2, ny, nx, 4), 255, dtype=np.uint8)
    # Bevy 0.20 samples the negative half with a +0.5 texture offset.
    for axis, vector in enumerate([(1, 0, 0), (0, 0, 1), (0, -1, 0)]):
        for half, sign in enumerate([1, -1]):
            normal = np.broadcast_to(np.array(vector) * sign, world.shape)
            diffuse = _irradiance(
                turf, light.reference, world, normal, finish, fill=light.fill
            )
            # Preserve headroom for the brighter window side of the room.
            rgb = np.clip(diffuse / 2, 0, 1) * 255
            atlas[axis, :, half, :, :, :3] = np.rint(rgb).reshape(nz, ny, nx, 3)

    output = manifest.with_suffix(".irradiance")
    output.write_bytes(
        bytes.fromhex(calibration["splat_sha256"])
        + atlas.tobytes()
        + specular(light, config)
    )
    print(f"{output}  turf {light.reference:.3f}, gain {light.camera_gain:.2f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, nargs="+")
    for path in parser.parse_args().manifest:
        bake(path)
