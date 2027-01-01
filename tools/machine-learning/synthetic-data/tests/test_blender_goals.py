"""Run from synthetic-data with the tools/models Python environment."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bpy")
import bpy
from robocup_synth.blender import bake, goals


@pytest.mark.parametrize("name", goals.DESIGNS)
@pytest.mark.parametrize("division", goals.FIELDS)
def test_net_panels_share_seams_but_keep_flat_uvs(
    name: str, division: str
) -> None:
    goal = goals.dimensions(name, division)
    calm = goals.flat_net(goal, loose_ground=False)
    loose = goals.flat_net(goal, loose_ground=True)
    np.testing.assert_array_equal(calm.faces, loose.faces)
    np.testing.assert_array_equal(calm.vertices, loose.vertices)
    assert loose.pins.sum() < calm.pins.sum()
    assert np.all(calm.hems[calm.pins])
    panels = np.rint(calm.uvs[..., 0] / 10).astype(int)
    assert np.all(panels == panels[:, :1])
    rear, left, right = [
        set(calm.faces[panels[:, 0] == panel].ravel()) for panel in range(3)
    ]
    assert len(rear & left) == len(rear & right) > 2
    assert left.isdisjoint(right)


def test_goal_export(tmp_path: Path) -> None:
    record = bake.bake("goal_tube_small", tmp_path)
    assert record["ball"]["radius"] == 0.075
    assert 0.2 < record["ball"]["x"] < record["depth"]
    assert record["drapes"]["loose"]["slack"] == 0.12

    bpy.ops.wm.open_mainfile(filepath=str(tmp_path / "goal_tube_small.blend"))
    assert set(bpy.data.collections.keys()) == {
        "frame",
        "drape_calm",
        "drape_loose",
    }
    assert {obj.name for obj in bpy.context.visible_objects} == {
        "post_neg",
        "post_pos",
        "crossbar",
        "supports",
        "supports_dark",
    }
    assert len(bpy.data.images) == 8
    assert all(image.packed_file for image in bpy.data.images)
    for obj in bpy.context.scene.objects:
        assert obj.data.uv_layers
        assert obj.active_material.name == f"goal_tube_small_{obj.name}"
