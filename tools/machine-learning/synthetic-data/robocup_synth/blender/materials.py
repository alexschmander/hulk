"""Opaque finishes for painted surfaces."""

from pathlib import Path

import bpy
import numpy as np

from ..color import srgb


def _principled(material: bpy.types.Material) -> bpy.types.Node:
    return next(
        node
        for node in material.node_tree.nodes
        if node.type == "BSDF_PRINCIPLED"
    )


def painted(
    name: str,
    color: np.ndarray,
    roughness: np.ndarray,
    metallic: float | np.ndarray = 0.0,
    normal: np.ndarray | None = None,
) -> bpy.types.Material:
    """One opaque finish, with roughness and metallic in glTF channel order."""
    material = bpy.data.materials.new(name)
    nodes, links = material.node_tree.nodes, material.node_tree.links
    shader = _principled(material)
    encoded = srgb(color.clip(0, 1))
    links.new(
        texture(material, "color", encoded, "sRGB"), shader.inputs["Base Color"]
    )
    packed = np.ones_like(color)
    packed[..., 1] = roughness.clip(0, 1)
    packed[..., 2] = metallic
    split = nodes.new("ShaderNodeSeparateColor")
    links.new(
        texture(material, "roughness", packed, "Non-Color"),
        split.inputs["Color"],
    )
    links.new(split.outputs["Green"], shader.inputs["Roughness"])
    links.new(split.outputs["Blue"], shader.inputs["Metallic"])
    if normal is not None:
        normal_map(material, normal)
    return material


def normal_map(material: bpy.types.Material, pixels: np.ndarray) -> None:
    tree = material.node_tree
    bump = tree.nodes.new("ShaderNodeNormalMap")
    tree.links.new(
        texture(material, "normal", pixels, "Non-Color"), bump.inputs["Color"]
    )
    tree.links.new(
        bump.outputs["Normal"], _principled(material).inputs["Normal"]
    )


def texture(
    material: bpy.types.Material, suffix: str, pixels: np.ndarray, space: str
) -> bpy.types.NodeSocket:
    height, width = pixels.shape[:2]
    image = bpy.data.images.new(f"{material.name}_{suffix}", width, height)
    image.colorspace_settings.name = space
    rgba = np.ones((height, width, 4), np.float32)
    rgba[..., :3] = pixels[..., :3]
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()
    node = material.node_tree.nodes.new("ShaderNodeTexImage")
    node.image = image
    return node.outputs["Color"]


def packed(path: Path) -> bpy.types.Image:
    """Embed a rendered texture without storing the build directory."""
    image = bpy.data.images.new(path.name, 1, 1)
    image.source = "FILE"
    image.filepath_raw = "//" + path.name
    data = path.read_bytes()
    image.pack(data=data, data_len=len(data))
    return image
