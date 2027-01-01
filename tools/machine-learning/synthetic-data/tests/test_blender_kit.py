"""Run from synthetic-data with the tools/models Python environment."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bpy")
import bpy
from robocup_synth.blender import ball_master, bibs


def test_ball_packs_colour_and_linear_maps(tmp_path: Path) -> None:
    np.savez(
        tmp_path / "panels.npz",
        vertices=np.eye(3),
        faces=[[0, 1, 2]],
        uv=[[0, 0], [1, 0], [0, 1]],
        color=np.full((2, 2, 3), 180),
        roughness=np.full((2, 2), 90),
        normal=np.full((2, 2, 3), [128, 128, 255]),
    )
    ball_master.build("classic", tmp_path)
    (tmp_path / "panels.npz").unlink()
    bpy.ops.wm.open_mainfile(filepath=str(tmp_path / "classic.blend"))
    assert bpy.data.objects["classic"]["export_name"] == "geometry_0"
    assert {im.name: im.colorspace_settings.name for im in bpy.data.images} == {
        "classic_color": "sRGB",
        "classic_roughness": "Non-Color",
        "classic_normal": "Non-Color",
    }
    assert all(im.packed_file for im in bpy.data.images)


def test_bib_keeps_folds_under_the_runtime_print(tmp_path: Path) -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = bibs.object_mesh("K1-bib", np.eye(3).tolist(), [(0, 1, 2)])
    obj.data.uv_layers.new(name="Kit")
    bibs.finish("K1", obj, tmp_path)
    bpy.ops.wm.open_mainfile(filepath=str(tmp_path / "K1-bib.blend"))
    material = bpy.data.materials["K1-bib"]
    inputs = material.node_tree.nodes["Principled BSDF"].inputs
    assert inputs["Base Color"].default_value[:] == (1, 1, 1, 1)
    assert inputs["Roughness"].default_value == pytest.approx(0.92)
    assert inputs["Normal"].is_linked
    assert bpy.data.images["K1-bib_normal"].packed_file
