"""Tailor a two-sided bib on a rigid fitting form."""

import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

from . import master
from .folds import folds
from .materials import normal_map
from .mesh import quads

# Pattern dimensions in mm: centre, front and rear depth, width at hem,
# width at shoulder, lower edge, collar, strap crown.
patterns = {
    "K1": (4, 70, 68, 68, 89, 5, 196, 242),
    "T1": (61, 79, 83, 77, 103, -26, 221, 284),
    "T2": (60, 77, 77, 79, 97, -36, 176, 229),
}


# Rear cut in grid coordinates (lower row, first open column, upper row)
# and lower lip height in mm. T2's cable exits through the neckline.
cuts = {"K1": (23, 3, 30, 144), "T1": (23, 4, 29, 150), "T2": (23, 5, 32, 117)}


def shape_back(kind: str, points: np.ndarray, u: np.ndarray) -> None:
    """Shape the rear pattern around the hardware before welding the seams."""
    # Keep the edge straight across the back. Sweep the lower
    # corners out around the strap pivots before joining the yoke.
    lip, _, _, height = cuts[kind]
    edge = height / 1000
    side = np.abs(u)
    y = points[:, :, 1].copy()
    z = points[:, :, 2]
    points[: lip + 1, :, 2] += np.linspace(0, 1, lip + 1)[:, None] ** 4 * (
        edge - z[lip]
    )
    if kind == "K1":
        for j in range(lip - 4, 33):
            mix = np.clip((j - lip + 4) / 4, 0, 1)
            t = np.clip((j - lip) / 9, 0, 1)
            half = np.interp(np.abs(u[j]), [0, 0.75, 1], [0, 0.086, 0.101])
            points[j, :, 1] = (1 - mix) * y[j] + mix * np.sign(u[j]) * half
            points[j, :, 0] += mix * 0.016 * side[j] ** 3
            if j > lip:
                points[j, :, 2] = edge + (0.214 - edge) * t
        # Route a narrow yoke between the carry strap and back
        # casing. Rise over the two strap mounts at its ends.
        for j in range(30, 33):
            t = (j - 30) / 2
            points[j, :, 0] = np.interp(
                side[j], [0, 0.5, 0.75, 1], [-0.074, -0.074, -0.064, -0.037]
            )
            points[j, :, 1] = np.sign(u[j]) * np.interp(
                side[j], [0, 0.5, 0.75, 1], [0, 0.058, 0.086, 0.1]
            )
            points[j, :, 2] = (
                0.181
                + t * 0.012
                + np.interp(side[j], [0, 0.42, 0.65, 1], [0, 0, 0.018, 0.018])
            )
    if kind == "T1":
        points[lip + 1 : 30, :, 2] = np.linspace(edge, 0.213, 7)[1:, None]
        points[30:, :, 2] = np.linspace(0.213, 0.241, 4)[1:, None]


def object_mesh(name: str, xyz: list, faces: list) -> bpy.types.Object:
    data = bpy.data.meshes.new(name)
    data.from_pydata(xyz, [], faces)
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    return obj


def drape(
    bib: bpy.types.Object,
    src: np.lib.npyio.NpzFile,
    crown: float,
    cx: float,
    bottom: float,
    binding: list[int],
    collar: float,
) -> None:
    """Gather the waist on a rigid fitting form before adding thickness."""
    # Simulate at human scale so collision margins are comfortably resolved.
    scene = bpy.context.scene
    scene.frame_set(1)
    scale = 4
    form = object_mesh(
        "Cloth collider",
        (scale * src["hull_vertices"]).tolist(),
        src["hull_faces"].tolist(),
    )
    decimate = form.modifiers.new("Simplify", "DECIMATE")
    decimate.ratio = 0.11
    form.modifiers.new("Torso", "COLLISION")
    form.collision.thickness_outer = 0.007
    form.collision.cloth_friction = 4
    data = bib.data
    pins = bib.vertex_groups.new(name="Shoulders, waist tabs and back binding")
    tension = bib.vertex_groups.new(name="Elastic and seams")
    # Hold the shoulder crowns and a small patch at each side of the
    # waistband. Unequal tab lengths break the symmetry of the folds.
    for v in data.vertices:
        if v.co.z > crown - 0.003:
            pins.add([v.index], 1.0, "REPLACE")
        height = (v.co.z - bottom) / (collar - bottom)
        seam = np.clip(1.0 - abs(v.co.x - cx) / 0.065, 0, 1)
        if seam > 0.6 and height < (0.08 if v.co.y < 0 else 0.036):
            pins.add([v.index], 1.0, "REPLACE")
        # Narrow elastic waist tape and stiffer binding at the sides.
        weight = max(0.82 * seam, np.clip((0.2 - height) / 0.135, 0, 1))
        tension.add([v.index], weight, "REPLACE")
        v.co *= scale
    pins.add(binding, 1, "REPLACE")
    data.update()
    sim = bib.modifiers.new("Settle knit", "CLOTH")
    settings = sim.settings
    settings.vertex_group_mass = pins.name
    settings.quality = 7
    settings.mass = 0.045
    settings.air_damping = 3
    settings.tension_stiffness = 25
    settings.compression_stiffness = 22
    settings.shear_stiffness = 6
    settings.bending_stiffness = 0.012
    # Allow extra fabric in the panels. The elastic contracts around
    # the base of the torso and gathers the surplus above it.
    settings.shrink_min = -0.101
    settings.shrink_max = 0.12
    settings.vertex_group_shrink = tension.name
    sim.collision_settings.distance_min = 0.005
    sim.collision_settings.collision_quality = 3
    sim.collision_settings.use_self_collision = True
    sim.collision_settings.self_distance_min = 0.006
    for frame in range(1, 25):
        scene.frame_set(frame)
        # Force the dependency graph to evaluate the cloth at each step.
        bib.evaluated_get(bpy.context.evaluated_depsgraph_get())
    bpy.ops.object.modifier_apply(modifier=sim.name)
    bpy.data.objects.remove(form, do_unlink=True)
    for v in bib.data.vertices:
        v.co /= scale
    bib.data.update()
    scene.frame_set(1)
    relax = bib.modifiers.new("Relax creases", "SMOOTH")
    relax.factor = 0.46
    relax.iterations = 4
    bpy.ops.object.modifier_apply(modifier=relax.name)


def pattern(kind: str) -> tuple[np.ndarray, list, list]:
    cx, front, rear, hem, top, bottom, collar, crown = (
        np.array(patterns[kind]) / 1000
    )
    xyz, faces, uv = [], [], []
    lip, inset, end, _ = cuts[kind]

    def patch(
        points: np.ndarray, tex: np.ndarray, *, flip: bool = False
    ) -> None:
        rows, cols = points.shape[:2]
        start = len(xyz)
        xyz.extend(points.reshape(-1, 3))
        uv.extend(tex.reshape(-1, 2))
        for face in quads(rows, cols):
            indices = [start + i for i in face]
            faces.append(indices[::-1] if flip else indices)

    u, v = np.meshgrid(np.linspace(-1, 1, 25), np.linspace(0, 1, 33))
    panels = []
    for sign, depth in [(1, front), (-1, rear)]:
        side = np.abs(u)
        # Cut away the armhole, curve up to the shoulder and drop the neck.
        y = u * (
            hem + (top - hem) * v - 0.012 * np.exp(-(((v - 0.73) / 0.21) ** 2))
        )
        z = (
            bottom
            + (collar - bottom) * v
            + (0.028 if sign == 1 else 0.018)
            * np.minimum(side / 0.58, 1) ** 2
            * v**5
        )
        z += 0.002 * np.sin(4 * u + sign) * (1 - v) ** 6
        folds = 0.0006 * np.sin(13 * u + 2 * v + sign) * (0.25 + side**2)
        folds += 0.0005 * np.sin(33 * v + 4 * u) * (1 - v) ** 3
        x = cx + sign * (depth * (1 - 0.28 * side**4 - 0.28 * v**7) + folds)
        points = np.stack((x, y, z), axis=-1)
        if sign == -1:
            shape_back(kind, points, u)
        panels.append(points)
        # Sample only within each 512 px print. The panels have different
        # vertical scales, so the shared atlas boundary would bleed.
        tex_u = u * (0.25 - 0.5 / 1024)
        if sign == 1:
            patch(points, np.stack((0.25 + tex_u, v), axis=-1))
            continue
        # The lower back gets the whole print, including the number.
        # Upper bindings and shoulders use plain fabric from the atlas.
        back_uv = np.stack((0.75 - tex_u, v * 32 / lip), axis=-1)
        patch(points[: lip + 1], back_uv[: lip + 1], flip=True)
        plain = np.broadcast_to([0.23, 0.95], (*points.shape[:2], 2))
        for cols in (slice(0, inset + 1), slice(-inset - 1, None)):
            patch(
                points[lip : end + 1, cols],
                plain[lip : end + 1, cols],
                flip=True,
            )
        patch(points[end:], plain[end:], flip=True)
    a, b = panels
    for col in (0, -1):
        t = np.linspace(0, 1, 17)[None, :, None]
        points = a[:16, col, None] * (1 - t) + b[:16, col, None] * t
        points[:, :, 1] += (
            (1 if col else -1) * 0.004 * np.sin(np.pi * t[0, :, 0])
        )
        patch(
            points,
            np.broadcast_to([0.23, 0.95], (*points.shape[:2], 2)),
            flip=col == 0,
        )
    for indices in (slice(0, 6), slice(19, 25)):
        t = np.linspace(0, 1, 21)[:, None, None]
        points = a[-1, indices][None] * (1 - t) + b[-1, indices][None] * t
        points[:, :, 2] += (crown - points[:, :, 2]) * np.sin(
            np.pi * t[:, :, 0]
        ) ** 0.8
        patch(points, np.broadcast_to([0.23, 0.95], (*points.shape[:2], 2)))
    return np.array(xyz), faces, uv


def _binding(kind: str, bib: bpy.types.Object, cx: float) -> list[int]:
    height = cuts[kind][-1]
    # Stabilize the bound lip with short tacks along the rigid rear case.
    binding = []
    for vert in bib.data.vertices:
        x, y, z = vert.co
        # Anchor the outer edges beside the K1 strap pivots so the
        # narrow strips cannot bow out into the shoulder joints.
        if kind == "K1" and x < -0.025 and abs(y) > 0.098 and 0.15 < z < 0.20:
            binding.append(vert.index)
        if x >= cx - 0.045:
            continue
        if abs(z - height / 1000) < 0.003 and abs(y) < 0.068:
            binding.append(vert.index)
        if kind == "K1" and abs(y) < 0.080 and z > 0.176 and x < -0.06:
            binding.append(vert.index)
    return binding


def tailor(kind: str, folder: Path) -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    src = np.load(folder / "trunk.npz")
    positions, faces, uv = pattern(kind)
    cx, _, _, _, _, bottom, collar, crown = np.array(patterns[kind]) / 1000
    # Project onto the outside of the form. Use the same projection at seams.
    normals = src["normals"]

    def fit(vertices: np.ndarray) -> None:
        # Project radially so adjacent vertices stay adjacent even where
        # the closest face changes abruptly around a squared shoulder.
        pivot = np.array([cx, 0, (bottom + collar) / 2])
        limits = src["offsets"] - normals @ pivot + 0.003
        for chunk in np.array_split(vertices, 64):
            rays = chunk - pivot
            scale = np.max((rays @ normals.T) / limits, axis=1)
            chunk[:] = pivot + rays / np.minimum(1, scale[:, None])

    fit(positions)
    bib = object_mesh(kind + " match bib", positions.tolist(), faces)
    data = bib.data
    layer = data.uv_layers.new(name="Kit")
    for loop in data.loops:
        layer.data[loop.index].uv = uv[loop.vertex_index]
    bpy.context.view_layer.objects.active = bib
    bib.select_set(state=True)
    # Weld the sewn edges while retaining UV islands. Give the fabric a
    # turned edge using the solidify modifier and real smoothing at seams.
    weld = bib.modifiers.new("Join seams", "WELD")
    weld.merge_threshold = 0.00001
    smooth = bib.modifiers.new("Relax", "SMOOTH")
    smooth.factor = 0.55
    smooth.iterations = 3
    for mod in list(bib.modifiers):
        bpy.ops.object.modifier_apply(modifier=mod.name)
    binding = _binding(kind, bib, cx)
    drape(bib, src, crown, cx, bottom, binding, collar)
    data = bib.data
    points = np.array([v.co[:] for v in data.vertices])
    fit(points)
    for vertex, point in zip(data.vertices, points, strict=True):
        vertex.co = point
    data.update()
    solid = bib.modifiers.new("Binding", "SOLIDIFY")
    solid.thickness = 0.00085
    solid.offset = 1
    bpy.ops.object.modifier_apply(modifier=solid.name)
    bpy.ops.object.shade_smooth()
    bib.select_set(state=False)
    validate(kind, bib.data, src)
    finish(kind, bib, folder)


def validate(
    kind: str, data: bpy.types.Mesh, src: np.lib.npyio.NpzFile
) -> None:
    data.calc_loop_triangles()
    # Solidify can fold the outer skin back through a tight crease. Test
    # before splitting UVs so adjacent triangles share their vertex IDs.
    triangles = [tuple(tri.vertices) for tri in data.loop_triangles]
    tree = BVHTree.FromPolygons(
        [v.co for v in data.vertices], triangles, all_triangles=True
    )
    if any(
        i < j and set(triangles[i]).isdisjoint(triangles[j])
        for i, j in tree.overlap(tree)
    ):
        message = f"{kind} drape has intersecting triangles"
        raise ValueError(message)
    body = BVHTree.FromPolygons(
        src["vertices"].tolist(), src["faces"].tolist(), all_triangles=True
    )
    if tree.overlap(body):
        message = f"{kind} bib intersects the full robot torso"
        raise ValueError(message)


def finish(kind: str, bib: bpy.types.Object, folder: Path) -> None:
    name = f"{kind}-bib"
    bib["export_name"] = "geometry_0"
    material = bpy.data.materials.new(name)
    shader = material.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (1, 1, 1, 1)
    shader.inputs["Roughness"].default_value = 0.92
    normal_map(material, folds()[::-1] / 255)
    bib.data.materials.append(material)
    master.save(folder / f"{name}.blend")


if __name__ == "__main__":
    tailor(sys.argv[1], Path(sys.argv[2]))
