"""Small boundary checks for the asset publication format."""

from pathlib import Path
from zipfile import ZipFile

import pytest
from PIL import Image
from robocup_synth.blender import pack


def test_turf_channels(tmp_path: Path) -> None:
    target = tmp_path / "maps.zip"
    channels = {"Color", "NormalGL", "Roughness"}
    for kind in channels:
        Image.new("RGB", (1024, 1024)).save(tmp_path / f"{kind}.jpg")
    pack.maps("pile", tmp_path, target)
    with ZipFile(target) as maps:
        assert set(maps.namelist()) == {f"pile_{k}.jpg" for k in channels}
    Image.new("RGB", (16, 16)).save(tmp_path / "NormalGL.jpg")
    with pytest.raises(ValueError, match="NormalGL"):
        pack.maps("pile", tmp_path, target)
