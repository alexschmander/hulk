"""Pack unit-radius printed panels or a centred third-party football."""

import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

from ..color import linear
from . import master
from .materials import painted


def panels(name: str, path: Path) -> None:
    with np.load(path) as data:
        mesh = bpy.data.meshes.new(name)
        points = data["vertices"]
        faces = data["faces"]
        mesh.from_pydata(points.tolist(), [], faces.tolist())
        mesh.shade_smooth()
        mesh.normals_split_custom_set_from_vertices(
            (points / np.linalg.norm(points, axis=1, keepdims=True)).tolist()
        )
        layer = mesh.uv_layers.new(name="UVMap")
        layer.data.foreach_set(
            "uv", data["uv"][faces].astype(np.float32).ravel()
        )
        material = painted(
            name,
            linear(data["color"][::-1] / 255),
            data["roughness"][::-1] / 255,
            normal=data["normal"][::-1] / 255,
        )
        mesh.materials.append(material)
        obj = bpy.data.objects.new(name, mesh)
        obj["export_name"] = "geometry_0"
        bpy.context.scene.collection.objects.link(obj)


def imported(path: Path) -> None:
    bpy.ops.import_scene.gltf(filepath=str(path))
    # The normalized source is already Z up. Undo glTF's axis conversion.
    z_up = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))
    for obj in bpy.context.scene.objects:
        obj.data.transform(z_up @ obj.matrix_world)
        obj.matrix_world = Matrix.Identity(4)
        obj.data.shade_smooth()
    for material in bpy.data.materials:
        # Poly Haven supplies a packed ORM with a zero metallic factor.
        tree = material.node_tree
        socket = tree.nodes["Principled BSDF"].inputs["Metallic"]
        if socket.is_linked:
            tree.links.remove(socket.links[0])
        socket.default_value = 0
        for node in tree.nodes:
            if node.type == "NORMAL_MAP":
                node.uv_map = ""


def build(name: str, folder: Path) -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if (folder / "panels.npz").exists():
        panels(name, folder / "panels.npz")
    else:
        imported(folder / "unit.glb")
    master.save(folder / f"{name}.blend")


if __name__ == "__main__":
    build(sys.argv[1], Path(sys.argv[2]))
