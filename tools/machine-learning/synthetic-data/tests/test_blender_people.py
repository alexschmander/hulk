"""Rig checks using the same body inputs as the Blender exporter."""

import os
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("bpy")
from robocup_synth.blender.cast import CAST, pose_sets
from robocup_synth.blender.garments import surface
from robocup_synth.blender.makehuman import BODY, Source
from robocup_synth.blender.people import Figure
from robocup_synth.blender.people_poses import POSES, take


@pytest.fixture(scope="module")
def source() -> Source:
    if "MAKEHUMAN_DATA" not in os.environ:
        pytest.skip("Requires the MakeHuman export inputs")
    return Source(Path(os.environ["MAKEHUMAN_DATA"]))


@pytest.mark.parametrize("pose", ["clasped", "folded", "hips"])
def test_forearms_clear_the_body(
    source: Source, pose: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The arm solver only needs the skeleton and skin weights.
    monkeypatch.setattr(Figure, "_shirt", lambda *_: None)
    monkeypatch.setattr(Figure, "_trousers", lambda *_: None)

    def region(*prefixes: str) -> np.ndarray:
        bones = [n.startswith(prefixes) for n in source.order]
        return source.weights[:BODY, bones].sum(axis=1) > 0.5

    hands = region("wrist", "finger", "metacarpal")
    forearms = region("lowerarm") | hands
    arms = region("upperarm") | forearms
    for name, person in CAST.items():
        near, far = pose_sets(name)
        if pose not in near + far:
            continue
        figure = Figure(person, source)
        rig, _ = take(figure, pose)
        points = rig.skin()[:BODY]
        faces = figure.body
        trunk = surface(points, faces[~arms[faces].any(axis=1)])
        lower = surface(points, faces[forearms[faces].all(axis=1)])
        assert not lower.overlap(trunk), name
        if pose == "clasped":
            left = hands & (figure.points[:BODY, 0] < 0)
            right = hands & ~left
            palm = surface(points, faces[right[faces].all(axis=1)])
            assert not palm.overlap(
                surface(points, faces[left[faces].all(axis=1)])
            ), name
            assert min(palm.find_nearest(p)[3] for p in points[left]) < 0.005, (
                name
            )


def test_pose_inventory() -> None:
    near = total = 0
    for name in CAST:
        field, crowd = pose_sets(name)
        poses = set(field + crowd)
        assert poses <= POSES.keys()
        assert len(poses) == len(field) + len(crowd)
        assert all(POSES[p]["posture"] != "sit" for p in field)
        near += len(field)
        total += len(poses)
    assert (len(CAST), near, total) == (26, 121, 199)
