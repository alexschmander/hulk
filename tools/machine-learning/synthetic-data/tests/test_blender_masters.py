"""Run from synthetic-data with the tools/models Python environment."""

import json
from pathlib import Path

import pytest

pytest.importorskip("bpy")
import bpy
from robocup_synth.blender import bake


def test_scenery_keeps_procedural_inputs(tmp_path: Path) -> None:
    bake.bake("hall_wall_panel", tmp_path)
    bpy.ops.wm.open_mainfile(filepath=str(tmp_path / "hall_wall_panel.blend"))
    (obj,) = bpy.context.scene.objects
    assert obj["export_name"] == "geometry_0"
    assert obj["bake_size"] > 0
    assert obj.data.uv_layers[0].name == "UVMap"
    assert any(
        node.type == "TEX_NOISE"
        for mat in obj.data.materials
        for node in mat.node_tree.nodes
    )
    record = json.loads((tmp_path / "hall_wall_panel.json").read_text())
    assert record["triangles"] == len(obj.data.loop_triangles)


def test_shoe_levels_survive_reopening(tmp_path: Path) -> None:
    bake.bake("shoe_runner", tmp_path)
    bpy.ops.wm.open_mainfile(filepath=str(tmp_path / "shoe_runner.blend"))
    assert set(bpy.data.objects.keys()) == {"near", "far"}
    assert {obj.name for obj in bpy.context.visible_objects} == {"near"}
    assert bpy.data.collections["far"].hide_render
