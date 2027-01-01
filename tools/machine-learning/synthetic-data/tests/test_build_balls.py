"""Small boundary checks for the asset publication format."""

from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh
from robocup_synth.blender import balls, footballs


def test_unit_ball(tmp_path: Path) -> None:
    source = tmp_path / "ball.glb"
    ball = trimesh.creation.icosphere(subdivisions=1, radius=0.1)
    ball.apply_translation([1, -3, 2])
    ball.export(source)
    target = tmp_path / "unit.glb"
    with ZipFile(tmp_path / "source.zip", "w") as archive:
        archive.write(source, "SoccerBall/FootBall.glb")
        archive.writestr("SoccerBall/Football.obj", b"")
    balls.build(tmp_path / "source.zip", target)
    unit = trimesh.load_mesh(target)
    np.testing.assert_allclose(
        np.linalg.norm(unit.vertices, axis=1), 1, atol=3e-6
    )


def test_seams_join_without_smoothing_away_relief(tmp_path: Path) -> None:
    path = tmp_path / "panels.npz"
    footballs.build("classic", path)
    with np.load(path) as panels:
        ball = trimesh.Trimesh(
            panels["vertices"], panels["faces"], process=False
        )
        assert np.ptp(panels["color"]) > 180
        assert np.ptp(panels["normal"][:, :, 0]) > 50
        assert np.ptp(panels["roughness"]) > 25
        assert panels["uv"].shape == (len(ball.vertices), 2)
    radii = np.linalg.norm(ball.vertices, axis=1)
    np.testing.assert_allclose([radii.min(), radii.max()], [0.99, 1], atol=1e-6)
    ball.merge_vertices(merge_tex=True, merge_norm=True)
    assert ball.is_volume and ball.euler_number == 2
