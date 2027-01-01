"""Artificial-turf piles, modelled blade by blade and rendered from above.

Each asset is one kind of pile: a tileable 2 m square with colour, normals and
roughness at 512 pixels per metre. The colour map holds the blade colours with
the light that reaches them between their neighbours, so deep places are dark.
Generation keeps this structure and gives every carpet its own colour.
"""

from dataclasses import dataclass
from pathlib import Path

import bpy
import numpy as np

SIZE, PIXELS = 2.0, 1024


@dataclass(frozen=True)
class Pile:
    """Lengths in metres, colours as linear RGB."""

    height: float
    tufts: int  # per square metre
    blades: int  # per tuft
    width: float
    lean: float  # common lean of a tuft, as a share of its height
    spread: float  # how far the blades of one tuft part
    colors: tuple[tuple[float, float, float], ...]
    thatch: float  # share of short, curled, pale yarn at the root
    disorder: float  # how much neighbouring clumps differ in direction


PILES = {
    # Long, laid over in clumps: tournament turf that was rolled up often.
    "turf_clumped": Pile(
        0.022,
        4200,
        9,
        0.0017,
        0.75,
        0.35,
        ((0.10, 0.17, 0.02), (0.15, 0.23, 0.025), (0.07, 0.13, 0.02)),
        0.05,
        1.0,
    ),
    # Short and upright, like the 8 mm turf that the league rules describe.
    "turf_short": Pile(
        0.009,
        15000,
        8,
        0.0016,
        0.35,
        0.45,
        ((0.09, 0.12, 0.03), (0.12, 0.15, 0.04), (0.06, 0.09, 0.025)),
        0.0,
        0.35,
    ),
    # Long separate blades over a pale curled layer, as sold for gardens.
    "turf_garden": Pile(
        0.032,
        3200,
        10,
        0.0019,
        0.55,
        0.55,
        ((0.06, 0.14, 0.02), (0.12, 0.20, 0.03), (0.04, 0.10, 0.015)),
        0.3,
        0.6,
    ),
    # Medium pile, flattened and worn thin so that the backing layer shows.
    "turf_worn": Pile(
        0.014,
        6500,
        9,
        0.0018,
        0.95,
        0.5,
        ((0.05, 0.14, 0.05), (0.08, 0.18, 0.07), (0.12, 0.17, 0.08)),
        0.4,
        0.8,
    ),
}


def _periodic(
    rng: np.random.Generator, points: np.ndarray, waves: int
) -> np.ndarray:
    """Smooth noise around zero that repeats with the tile."""
    count = 24
    result = np.zeros(len(points))
    for _ in range(count):
        frequency = rng.integers(-waves, waves + 1, 2)
        phase = points @ (frequency * 2 * np.pi / SIZE)
        result += np.sin(phase + rng.uniform(0, 2 * np.pi))
    return result / np.sqrt(count / 2)


def _blades(
    pile: Pile, rng: np.random.Generator
) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (blades, 4 rows, 2 sides, 3) and one colour per blade."""
    tufts = int(pile.tufts * SIZE**2)
    side = int(np.sqrt(tufts))
    # Machines stitch in rows; the yarn hides most of that regularity.
    grid = (np.stack(np.meshgrid(*[np.arange(side)] * 2), -1) + 0.5) / side
    roots = grid.reshape(-1, 2) * SIZE + rng.normal(
        0, 0.3 * SIZE / side, (side**2, 2)
    )
    common = pile.disorder * (
        0.9 * _periodic(rng, roots, 7) + 0.6 * _periodic(rng, roots, 22)
    )
    flat = 1 + 0.25 * _periodic(rng, roots, 14)
    tone = _periodic(rng, roots, 18)
    owner = np.repeat(np.arange(len(roots)), pile.blades)
    count = len(owner)
    curled = rng.random(count) < pile.thatch
    angle = common[owner] + rng.normal(0, pile.disorder * 0.35, count)
    heading = np.column_stack((np.cos(angle), np.sin(angle)))
    direction = heading * (pile.lean * flat[owner])[:, None]
    direction += rng.normal(0, pile.spread, (count, 2))
    height = pile.height * rng.uniform(0.65, 1.1, count)
    height[curled] *= rng.uniform(0.25, 0.5, curled.sum())
    direction[curled] *= 2.2
    reach = np.linalg.norm(direction, axis=1, keepdims=True)
    direction *= height[:, None] / np.maximum(reach, 1)
    base = roots[owner] + rng.normal(0, 0.0014, (count, 2))
    across = np.column_stack((-direction[:, 1], direction[:, 0]))
    across /= np.maximum(np.linalg.norm(across, axis=1, keepdims=True), 1e-6)
    twist = rng.uniform(-0.6, 0.6, count)
    width = pile.width * rng.uniform(0.75, 1.25, count)
    vertices = np.empty((count, 4, 2, 3), dtype=np.float32)
    tall = np.sqrt(np.maximum(1 - np.minimum(reach[:, 0], 0.95) ** 2, 0.05))
    for row, part in enumerate((0, 0.4, 0.75, 1)):
        center = base + direction * part**1.7
        half = across * (width * (1 - 0.55 * part**3) / 2)[:, None]
        lift = np.sin(twist * part) * width / 2
        for index, sign in enumerate((-1, 1)):
            vertices[:, row, index, :2] = center + sign * half
            vertices[:, row, index, 2] = height * tall * part + sign * lift
    palette = np.asarray(pile.colors)
    color = palette[rng.integers(0, len(palette), count)]
    color = color * (1 + 0.12 * tone[owner] + rng.normal(0, 0.12, count))[
        :, None
    ].clip(0.4, 1.8)
    color[curled] = np.array([0.24, 0.21, 0.10]) * rng.uniform(
        0.6, 1.1, (curled.sum(), 1)
    )
    # Repeat what crosses the border, so that the tile has no seam.
    margin = 2 * pile.height + 0.01
    pieces = [(vertices, color)]
    for shift in np.stack(np.meshgrid((-1, 0, 1), (-1, 0, 1)), -1).reshape(
        -1, 2
    ):
        if not shift.any():
            continue
        moved = base + shift * SIZE
        near = np.all((moved > -margin) & (moved < SIZE + margin), axis=1)
        copy = vertices[near].copy()
        copy[..., :2] += (shift * SIZE).astype(np.float32)
        pieces.append((copy, color[near]))
    return (
        np.concatenate([v for v, _ in pieces]),
        np.concatenate([c for _, c in pieces]),
    )


def _mesh(vertices: np.ndarray, color: np.ndarray) -> bpy.types.Object:
    count = len(vertices)
    quads = np.array([[0, 1, 3, 2], [2, 3, 5, 4], [4, 5, 7, 6]])
    faces = (quads[None] + 8 * np.arange(count)[:, None, None]).reshape(-1)
    mesh = bpy.data.meshes.new("pile")
    mesh.vertices.add(count * 8)
    mesh.vertices.foreach_set("co", vertices.ravel())
    mesh.loops.add(len(faces))
    mesh.loops.foreach_set("vertex_index", faces.astype(np.int32))
    mesh.polygons.add(count * 3)
    mesh.polygons.foreach_set(
        "loop_start", np.arange(0, len(faces), 4, dtype=np.int32)
    )
    mesh.update(calc_edges=True)
    attribute = mesh.color_attributes.new("tint", "FLOAT_COLOR", "POINT")
    rgba = np.ones((count, 8, 4), dtype=np.float32)
    rgba[..., :3] = color[:, None]
    attribute.data.foreach_set("color", rgba.ravel())
    mesh.shade_smooth()
    obj = bpy.data.objects.new("pile", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def _backing() -> bpy.types.Object:
    half = SIZE
    mesh = bpy.data.meshes.new("backing")
    mesh.from_pydata(
        [
            (-half, -half, 0),
            (2 * half, -half, 0),
            (2 * half, 2 * half, 0),
            (-half, 2 * half, 0),
        ],
        [],
        [(0, 1, 2, 3)],
    )
    obj = bpy.data.objects.new("backing", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def _material(name: str) -> tuple[bpy.types.Material, dict]:
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    tree = material.node_tree
    tree.nodes.clear()
    output = tree.nodes.new("ShaderNodeOutputMaterial")
    diffuse = tree.nodes.new("ShaderNodeBsdfDiffuse")
    glow = tree.nodes.new("ShaderNodeEmission")
    geometry = tree.nodes.new("ShaderNodeNewGeometry")
    # Normals point at the camera, as the light sees the upper side.
    split = tree.nodes.new("ShaderNodeVectorMath")
    split.operation = "MULTIPLY_ADD"
    split.inputs[1].default_value = split.inputs[2].default_value = (0.5,) * 3
    tree.links.new(geometry.outputs["Normal"], split.inputs[0])
    tree.links.new(split.outputs[0], glow.inputs["Color"])
    return material, {"tree": tree, "out": output, "lit": diffuse, "glow": glow}


def _render(folder: Path, samples: int) -> np.ndarray:
    scene = bpy.context.scene
    scene.cycles.samples = samples
    scene.render.filepath = str(folder / "pass.exr")
    bpy.ops.render.render(write_still=True)
    image = bpy.data.images.load(scene.render.filepath)
    pixels = np.empty(PIXELS * PIXELS * 4, dtype=np.float32)
    image.pixels.foreach_get(pixels)
    bpy.data.images.remove(image)
    (folder / "pass.exr").unlink()
    # Blender stores the bottom row first.
    return pixels.reshape(PIXELS, PIXELS, 4)[::-1, :, :3]


def _save(folder: Path, name: str, pixels: np.ndarray) -> None:
    rgba = np.ones((PIXELS, PIXELS, 4), dtype=np.float32)
    rgba[..., :3] = pixels[::-1]
    image = bpy.data.images.new(name, PIXELS, PIXELS)
    image.colorspace_settings.name = "Non-Color"
    image.pixels.foreach_set(rgba.ravel())
    image.file_format = "JPEG"
    image.save(filepath=str(folder / f"{name}.jpg"), quality=93)


def build(asset_id: str, folder: Path) -> dict:
    pile = PILES[asset_id]
    rng = np.random.default_rng([0, list(PILES).index(asset_id)])
    blades, backing = _mesh(*_blades(pile, rng)), _backing()
    materials = [_material("pile"), _material("backing")]
    for obj, (material, _) in zip((blades, backing), materials, strict=True):
        obj.data.materials.append(material)
    tree = materials[0][1]["tree"]
    tint = tree.nodes.new("ShaderNodeVertexColor")
    tint.layer_name = "tint"
    tree.links.new(tint.outputs[0], materials[0][1]["lit"].inputs["Color"])
    materials[1][1]["lit"].inputs["Color"].default_value = (
        *(np.asarray(pile.colors[-1]) * 0.2),
        1,
    )

    scene = bpy.context.scene
    camera = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    camera.data.type, camera.data.ortho_scale = "ORTHO", SIZE
    camera.location = (SIZE / 2, SIZE / 2, 1)
    bpy.context.collection.objects.link(camera)
    scene.camera = camera
    scene.render.resolution_x = scene.render.resolution_y = PIXELS
    scene.render.engine, scene.cycles.device = "CYCLES", "CPU"
    scene.cycles.use_denoising = False
    scene.render.image_settings.file_format = "OPEN_EXR"
    scene.render.image_settings.color_depth = "32"
    scene.view_settings.view_transform = "Raw"
    world = scene.world = bpy.data.worlds.new("sky")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (
        1,
        1,
        1,
        1,
    )

    def use(shader: str) -> None:
        for _, nodes in materials:
            nodes["tree"].links.new(
                nodes[shader].outputs[0], nodes["out"].inputs["Surface"]
            )

    use("lit")
    color = _render(folder, 48)
    use("glow")
    normal = _render(folder, 16) * 2 - 1
    normal[..., 2] = np.abs(normal[..., 2]) + 0.15
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    light = color.mean(axis=2)
    encoded = (color / np.percentile(color, 99.7)).clip(0, 1) ** (1 / 2.2)
    _save(folder, "Color", encoded)
    _save(folder, "NormalGL", normal * 0.5 + 0.5)
    # Upright tips scatter light; blades lying flat shine along their length.
    rough = 0.92 - 0.22 * (light / np.percentile(light, 95)).clip(0, 1)
    _save(folder, "Roughness", np.repeat(rough[..., None], 3, axis=2))
    return {
        "tile_meters": SIZE,
        "pile_height": pile.height,
        "blades": len(blades.data.vertices) // 8,
        "triangles": 0,
    }
