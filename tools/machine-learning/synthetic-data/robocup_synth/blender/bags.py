"""Bags beside the field: two backpacks and a duffel."""

import math

import bpy
import numpy as np
from mathutils import Vector, noise

# Shell, panels and trim in linear RGB.
COLORS = {
    "bag_0": ((0.030, 0.032, 0.036), (0.075, 0.080, 0.088), (0.55, 0.12, 0.02)),
    "bag_1": ((0.022, 0.045, 0.120), (0.012, 0.014, 0.018), (0.60, 0.60, 0.57)),
    "bag_2": ((0.140, 0.150, 0.150), (0.030, 0.032, 0.036), (0.02, 0.22, 0.26)),
}


def fabric(
    name: str, color: tuple, roughness: float = 0.85, weave: float = 0.25
) -> bpy.types.Material:
    """Woven nylon: thread bumps, wrinkles and slight soiling."""
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes, links = material.node_tree.nodes, material.node_tree.links
    shader = nodes["Principled BSDF"]
    shader.inputs["Roughness"].default_value = roughness
    place = nodes.new("ShaderNodeTexCoord")
    dirt = nodes.new("ShaderNodeTexNoise")
    dirt.inputs["Scale"].default_value = 9
    dirt.inputs["Detail"].default_value = 6
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.3
    ramp.color_ramp.elements[1].position = 0.75
    ramp.color_ramp.elements[0].color = (*(c * 0.72 for c in color), 1)
    ramp.color_ramp.elements[1].color = (*(c * 1.25 for c in color), 1)
    links.new(place.outputs["Object"], dirt.inputs["Vector"])
    links.new(dirt.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], shader.inputs["Base Color"])
    previous = None
    for scale, strength, distance in ((420, weave, 0.0006), (14, 0.5, 0.012)):
        height = nodes.new("ShaderNodeTexNoise")
        height.inputs["Scale"].default_value = scale
        height.inputs["Detail"].default_value = 3
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = strength
        bump.inputs["Distance"].default_value = distance
        links.new(place.outputs["Object"], height.inputs["Vector"])
        links.new(height.outputs["Fac"], bump.inputs["Height"])
        if previous is not None:
            links.new(previous.outputs["Normal"], bump.inputs["Normal"])
        previous = bump
    links.new(previous.outputs["Normal"], shader.inputs["Normal"])
    return material


def pouch(
    size: tuple,
    center: tuple,
    material: bpy.types.Material,
    *,
    seed: int,
    levels: int = 3,
    power: float = 4.0,
    taper: float = 0.0,
    wrinkle: float = 0.012,
) -> bpy.types.Object:
    """A stuffed fabric volume: rounded box that sags and wrinkles."""
    bpy.ops.mesh.primitive_cube_add(size=2)
    obj = bpy.context.object
    subdivide = obj.modifiers.new("Subdivide", "SUBSURF")
    subdivide.subdivision_type = "SIMPLE"
    subdivide.levels = levels + 1
    bpy.ops.object.modifier_apply(modifier=subdivide.name)
    offset = Vector((seed * 7.3, seed * 3.1, center[2] * 5))
    for vertex in obj.data.vertices:
        point = np.array(vertex.co)
        point /= np.sum(np.abs(point) ** power) ** (1 / power)
        up = (point[2] + 1) / 2
        point[:2] *= 1 - taper * up**2
        # Contents settle: fuller low down, flat underneath.
        point[1] *= 1 + 0.10 * (1 - up)
        place = Vector(point * np.array(size) / 2)
        out = place.normalized()
        amount = noise.fractal(place * 9 + offset, 0.8, 2.1, 3)
        place += out * amount * wrinkle * min(1, 3 * up + 0.1)
        vertex.co = place + Vector(center)
    obj.data.materials.append(material)
    for polygon in obj.data.polygons:
        polygon.use_smooth = True
    return obj


def band(
    points: list,
    width: float,
    thickness: float,
    material: bpy.types.Material,
    *,
    tilt: float = 0.0,
) -> bpy.types.Object:
    """Webbing or a zip: a flat strip swept along a smooth curve."""
    curve = bpy.data.curves.new("band", "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 3
    curve.extrude = width / 2
    curve.bevel_depth = thickness / 2
    curve.bevel_resolution = 0
    curve.use_fill_caps = True
    spline = curve.splines.new("BEZIER")
    spline.bezier_points.add(len(points) - 1)
    for target, point in zip(spline.bezier_points, points, strict=True):
        target.co = point
        target.handle_left_type = target.handle_right_type = "AUTO"
        target.tilt = tilt
    obj = bpy.data.objects.new("band", curve)
    bpy.context.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(state=True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.convert(target="MESH")
    obj = bpy.context.object
    obj.data.materials.append(material)
    return obj


def surface(obj: bpy.types.Object, origin: tuple, direction: tuple) -> Vector:
    """Where a ray meets the bag, so trim follows its wrinkled shell."""
    hit, point, normal, _ = obj.ray_cast(Vector(origin), Vector(direction))
    if not hit:
        raise ValueError(origin)
    return point + normal * 0.005


def _fabrics(asset_id: str) -> tuple:
    shell, panel, trim = COLORS[asset_id]
    cloth = fabric("shell", shell)
    dark = fabric("panel", panel, 0.9)
    accent = fabric("trim", trim, 0.6, 0.1)
    return cloth, dark, accent


def backpack(asset_id: str) -> list:
    cloth, dark, accent = _fabrics(asset_id)
    slump = 0.03 if asset_id == "bag_2" else 0
    height = 0.47 - slump
    body = pouch(
        (0.33, 0.20, height),
        (0, -0.02, height / 2),
        cloth,
        seed=1,
        power=3.6,
        taper=0.20,
        wrinkle=0.016 + slump / 3,
    )
    pocket = pouch(
        (0.26, 0.10, height * 0.52),
        (0, 0.085, height * 0.33),
        dark,
        seed=6,
        power=3.4,
        taper=0.08,
    )
    parts = [body, pocket]
    for side in (-1, 1):
        parts.append(
            pouch(
                (0.07, 0.13, height * 0.32),
                (side * 0.158, 0.0, height * 0.21),
                dark,
                seed=10 + side,
                levels=2,
                power=3,
            )
        )
        # Padded shoulder straps on the back, away from the field.
        parts.append(
            band(
                [
                    (side * 0.055, -0.095, height * 0.90),
                    (side * 0.095, -0.140, height * 0.70),
                    (side * 0.110, -0.145, height * 0.40),
                    (side * 0.125, -0.100, height * 0.10),
                ],
                0.055,
                0.014,
                dark,
                tilt=math.pi / 2,
            )
        )
    arch = [
        surface(
            body,
            (0.135 * math.cos(a), 0.5, height * 0.60 + 0.145 * math.sin(a)),
            (0, -1, 0),
        )
        for a in np.linspace(0.05, math.pi - 0.05, 11)
    ]
    parts.append(band(arch, 0.010, 0.005, accent))
    seam = [
        surface(pocket, (x, 0.5, height * 0.50), (0, -1, 0))
        for x in np.linspace(-0.10, 0.10, 7)
    ]
    parts.append(band(seam, 0.009, 0.005, accent))
    parts.append(
        band(
            [
                (-0.045, -0.055, height * 0.965),
                (-0.030, -0.055, height + 0.045),
                (0.030, -0.055, height + 0.045),
                (0.045, -0.055, height * 0.965),
            ],
            0.024,
            0.006,
            dark,
        )
    )
    return parts


def duffel(asset_id: str) -> list:
    cloth, dark, accent = _fabrics(asset_id)
    body = pouch(
        (0.42, 0.25, 0.26),
        (0, 0, 0.13),
        cloth,
        seed=1,
        power=3.0,
        wrinkle=0.016,
    )
    parts = [body]
    for side in (-1, 1):
        parts.append(
            pouch(
                (0.05, 0.20, 0.20),
                (side * 0.195, 0, 0.115),
                dark,
                seed=1 + side,
                levels=2,
                power=3,
            )
        )
        # Carry handles run down both faces and meet above the zip.
        for x in (-0.10, 0.10):
            face = [
                surface(body, (x, side * 0.5, z), (0, -side, 0))
                for z in (0.03, 0.09, 0.15, 0.20)
            ]
            parts.append(band(face, 0.030, 0.004, dark, tilt=math.pi / 2))
        parts.append(
            band(
                [
                    surface(body, (-0.10, side * 0.5, 0.20), (0, -side, 0)),
                    (-0.075, side * 0.075, 0.315),
                    (0.0, side * 0.045, 0.350),
                    (0.075, side * 0.075, 0.315),
                    surface(body, (0.10, side * 0.5, 0.20), (0, -side, 0)),
                ],
                0.028,
                0.006,
                dark,
            )
        )
        stripe = [
            surface(body, (x, side * 0.5, 0.075), (0, -side, 0))
            for x in np.linspace(-0.15, 0.15, 9)
        ]
        parts.append(band(stripe, 0.022, 0.003, accent))
    zipper = [
        surface(body, (x, 0, 0.6), (0, 0, -1))
        for x in np.linspace(-0.16, 0.16, 9)
    ]
    parts.append(band(zipper, 0.012, 0.005, accent, tilt=math.pi / 2))
    return parts


def build(asset_id: str) -> None:
    parts = (duffel if asset_id == "bag_1" else backpack)(asset_id)
    bpy.ops.object.select_all(action="DESELECT")
    for part in parts:
        part.select_set(state=True)
    bpy.context.view_layer.objects.active = parts[0]
    bpy.ops.object.join()
    obj = bpy.context.object
    obj.name = obj.data.name = asset_id
    lowest = min(vertex.co.z for vertex in obj.data.vertices)
    for vertex in obj.data.vertices:
        vertex.co.z -= lowest
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(66), island_margin=0.004)
    bpy.ops.object.mode_set(mode="OBJECT")
    obj["bake_size"] = 1024
