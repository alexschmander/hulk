"""Shared building blocks for hall modules and tournament equipment."""

import math
import tempfile
from collections.abc import Callable, Iterable
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

from .materials import packed
from .mesh import quads


def surface(
    name: str,
    color: tuple,
    roughness: float = 0.6,
    metallic: float = 0.0,
    *,
    dirt: float = 0.12,
    scale: float = 2.0,
    grain: float = 0.0,
    grain_scale: float = 300.0,
    scuffs: float = 0.0,
    image: bpy.types.Image | None = None,
) -> bpy.types.Material:
    """A used surface: uneven colour, uneven gloss and optional scuffs.

    ``color`` is linear RGB. With ``image`` the UV map "art" places it.
    """
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes, links = material.node_tree.nodes, material.node_tree.links
    shader = nodes["Principled BSDF"]
    shader.inputs["Metallic"].default_value = metallic
    place = nodes.new("ShaderNodeTexCoord").outputs["Object"]

    def noise(size: float, detail: float, stretch: tuple | None = None):  # noqa: ANN202
        node = nodes.new("ShaderNodeTexNoise")
        node.inputs["Scale"].default_value = size
        node.inputs["Detail"].default_value = detail
        source = place
        if stretch is not None:
            mapping = nodes.new("ShaderNodeMapping")
            mapping.inputs["Scale"].default_value = stretch
            links.new(place, mapping.inputs["Vector"])
            source = mapping.outputs["Vector"]
        links.new(source, node.inputs["Vector"])
        return node.outputs["Fac"]

    def remap(value, low: float, high: float, start=0.3, end=0.7):  # noqa: ANN001, ANN202
        node = nodes.new("ShaderNodeMapRange")
        node.inputs["From Min"].default_value = start
        node.inputs["From Max"].default_value = end
        node.inputs["To Min"].default_value = low
        node.inputs["To Max"].default_value = high
        links.new(value, node.inputs["Value"])
        return node.outputs["Result"]

    cloud = noise(scale, 6)
    tone = remap(cloud, 1 - dirt, 1 + dirt * 0.5)
    if scuffs:
        lines = noise(9, 4, (1, 0.06, 1))
        node = nodes.new("ShaderNodeMath")
        node.operation = "MULTIPLY"
        links.new(tone, node.inputs[0])
        links.new(remap(lines, 1, 1 - scuffs, 0.6, 0.68), node.inputs[1])
        tone = node.outputs[0]
    mix = nodes.new("ShaderNodeVectorMath")
    mix.operation = "SCALE"
    if image is None:
        mix.inputs[0].default_value = color[:3]
    else:
        uv = nodes.new("ShaderNodeUVMap")
        uv.uv_map = "art"
        texture = nodes.new("ShaderNodeTexImage")
        texture.image = image
        texture.interpolation = "Cubic"
        links.new(uv.outputs["UV"], texture.inputs["Vector"])
        links.new(texture.outputs["Color"], mix.inputs[0])
    links.new(tone, mix.inputs["Scale"])
    links.new(mix.outputs["Vector"], shader.inputs["Base Color"])
    links.new(
        remap(cloud, max(0.04, roughness * 0.8), min(1, roughness * 1.2)),
        shader.inputs["Roughness"],
    )
    if grain:
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = grain
        bump.inputs["Distance"].default_value = 0.002
        links.new(noise(grain_scale, 2), bump.inputs["Height"])
        links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return material


def panel(x: float, bottom: tuple, top: tuple) -> list:
    """Corners at ±x between two (y, z) edges. Negative x faces the back."""
    return [(x, *bottom), (-x, *bottom), (-x, *top), (x, *top)]


def _triangulate(mesh: bpy.types.Mesh) -> None:
    # MikkTSpace rejects n-gons. Keep the shading of curved quads and
    # split only larger polygons along Blender's export tessellation.
    if all(len(p.vertices) <= 4 for p in mesh.polygons):
        return
    vertices = [v.co[:] for v in mesh.vertices]
    faces, slots, smooth, corners = [], [], [], []
    previous = -1
    for tri in mesh.loop_triangles:
        poly = mesh.polygons[tri.polygon_index]
        if len(poly.vertices) == 4:
            if previous == poly.index:
                continue
            faces.append(poly.vertices[:])
            corners.extend(poly.loop_indices)
        else:
            faces.append(tri.vertices[:])
            corners.extend(tri.loops)
        slots.append(poly.material_index)
        smooth.append(poly.use_smooth)
        previous = poly.index
    normals = [mesh.corner_normals[i].vector[:] for i in corners]
    layers = {
        layer.name: [layer.data[i].uv[:] for i in corners]
        for layer in mesh.uv_layers
    }
    mesh.clear_geometry()
    mesh.from_pydata(vertices, [], faces)
    mesh.polygons.foreach_set("material_index", slots)
    mesh.polygons.foreach_set("use_smooth", smooth)
    for name, uv in layers.items():
        layer = mesh.uv_layers.new(name=name)
        layer.data.foreach_set("uv", np.asarray(uv, np.float32).ravel())
    mesh.uv_layers.active_index = 0
    mesh.normals_split_custom_set(normals)


class Builder:
    """Collect simple solids and combine them into one mesh for baking."""

    def __init__(self) -> None:
        self.vertices: list = []
        self.faces: list = []
        self.slots: list[int] = []
        self.smooth: list[bool] = []
        self.art: list = []
        self.materials: list = []

    def _slot(self, material: bpy.types.Material) -> int:
        if material not in self.materials:
            self.materials.append(material)
        return self.materials.index(material)

    def add(
        self,
        vertices: Iterable,
        faces: Iterable,
        material: bpy.types.Material,
        *,
        smooth: bool = False,
        art: Iterable | None = None,
        matrix: Matrix | None = None,
    ) -> None:
        start = len(self.vertices)
        points = [Vector(v) for v in vertices]
        if matrix is not None:
            points = [matrix @ p for p in points]
        self.vertices += points
        faces = [tuple(f) for f in faces]
        uv = [[(0, 0)] * len(f) for f in faces] if art is None else list(art)
        self.faces += [tuple(i + start for i in f) for f in faces]
        self.art += uv
        self.slots += [self._slot(material)] * len(faces)
        self.smooth += [smooth] * len(faces)

    def box(
        self,
        size: tuple,
        center: tuple,
        material: bpy.types.Material,
        turn: tuple = (0, 0, 0),
        *,
        skip: str = "",
    ) -> None:
        """A box, turned about its centre. ``skip`` drops sides."""
        x, y, z = (s / 2 for s in size)
        corners = [
            (i * x, j * y, k * z)
            for k in (-1, 1)
            for j in (-1, 1)
            for i in (-1, 1)
        ]
        sides = {
            "-z": (0, 2, 3, 1),
            "+z": (4, 5, 7, 6),
            "-y": (0, 1, 5, 4),
            "+y": (2, 6, 7, 3),
            "-x": (0, 4, 6, 2),
            "+x": (1, 3, 7, 5),
        }
        dropped = skip.split()
        self.add(
            corners,
            [f for name, f in sides.items() if name not in dropped],
            material,
            matrix=Matrix.Translation(center)
            @ Euler(turn).to_matrix().to_4x4(),
        )

    def tube(
        self,
        points: list,
        radius: float,
        material: bpy.types.Material,
        sides: int = 8,
        *,
        caps: bool = True,
    ) -> None:
        """A pipe along a line of points."""
        path = [Vector(p) for p in points]
        rings: list = []
        normal = None
        for i, point in enumerate(path):
            ahead = path[min(i + 1, len(path) - 1)]
            along = (ahead - path[max(i - 1, 0)]).normalized()
            if normal is None:
                normal = along.orthogonal().normalized()
            normal = (normal - along * normal.dot(along)).normalized()
            across = along.cross(normal)
            rings += [
                point + radius * (math.cos(a) * normal + math.sin(a) * across)
                for a in np.arange(sides) * 2 * math.pi / sides
            ]
        self.add(
            rings,
            quads(len(path), sides, wrap=True),
            material,
            smooth=sides > 4,
        )
        if caps:
            last = len(rings) - sides
            self.add(rings[:sides], [range(sides)[::-1]], material)
            self.add(rings[last:], [range(sides)], material)

    def lathe(
        self,
        profile: list,
        center: tuple,
        material: bpy.types.Material,
        sides: int = 20,
    ) -> None:
        """Turn (radius, height) pairs about the Z axis."""
        rings = [
            (
                r * math.cos(a) + center[0],
                r * math.sin(a) + center[1],
                z + center[2],
            )
            for r, z in profile
            for a in np.arange(sides) * 2 * math.pi / sides
        ]
        self.add(
            rings, quads(len(profile), sides, wrap=True), material, smooth=True
        )

    def picture(
        self,
        corners: list,
        material: bpy.types.Material,
        *,
        grid: tuple = (1, 1),
        shape: Callable | None = None,
    ) -> None:
        """Artwork on a quad given as bottom left, bottom right, top right,
        top left. ``shape`` displaces (u, v) along the quad's normal."""
        a, b, c, d = (Vector(p) for p in corners)
        normal = (b - a).cross(d - a).normalized()
        nu, nv = grid
        vertices, uvs = [], []
        for j in range(nv + 1):
            for i in range(nu + 1):
                u, v = i / nu, j / nv
                point = (a * (1 - u) + b * u) * (1 - v) + (
                    d * (1 - u) + c * u
                ) * v
                if shape is not None:
                    point = point + normal * shape(u, v)
                vertices.append(point)
                uvs.append((u, v))
        faces = quads(nv + 1, nu + 1)
        self.add(
            vertices,
            faces,
            material,
            smooth=shape is not None,
            art=[[uvs[i] for i in f] for f in faces],
        )

    def finish(
        self,
        name: str,
        size: int,
        *,
        scales: Callable | None = None,
        bevel: float = 0.0,
        planar: bool = False,
    ) -> bpy.types.Object:
        """Join the parts and unwrap the combined mesh.

        ``scales`` maps a material name to a factor for its share of the map.
        ``planar`` keeps the UV map of the artwork, so one picture fills it.
        """
        margin = 0.006
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.vertices, [], self.faces)
        for material in self.materials:
            mesh.materials.append(material)
        mesh.polygons.foreach_set("material_index", self.slots)
        mesh.polygons.foreach_set("use_smooth", self.smooth)
        mesh.uv_layers.new(name="UVMap")
        art = mesh.uv_layers.new(name="art")
        art.data.foreach_set(
            "uv", np.array([p for f in self.art for p in f], np.float32).ravel()
        )
        mesh.uv_layers.active_index = 0
        mesh.validate()
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(state=True)
        if bevel:
            modifier = obj.modifiers.new("Bevel", "BEVEL")
            modifier.width = bevel
            modifier.segments = 1
            modifier.limit_method = "ANGLE"
            modifier.angle_limit = math.radians(60)
            bpy.ops.object.modifier_apply(modifier=modifier.name)
        if planar:
            layers = obj.data.uv_layers
            for loop, drawn in zip(
                layers["UVMap"].data, layers["art"].data, strict=True
            ):
                loop.uv = drawn.uv
        else:
            bpy.ops.object.mode_set(mode="EDIT")
            bpy.ops.mesh.select_all(action="SELECT")
            bpy.ops.uv.smart_project(
                angle_limit=math.radians(50), island_margin=margin
            )
            bpy.ops.object.mode_set(mode="OBJECT")
        if scales is not None:
            self._share(obj, scales, margin)
        _triangulate(obj.data)
        obj["bake_size"] = size
        return obj

    @staticmethod
    def _share(obj: bpy.types.Object, scales: Callable, margin: float) -> None:
        """Give pictures more texels than plain metal, then pack again."""
        layer = obj.data.uv_layers["UVMap"].data
        for polygon in obj.data.polygons:
            factor = scales(obj.data.materials[polygon.material_index].name)
            for loop in polygon.loop_indices:
                layer[loop].uv = layer[loop].uv * factor
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.uv.select_all(action="SELECT")
        bpy.ops.uv.pack_islands(margin=margin, rotate=True)
        bpy.ops.object.mode_set(mode="OBJECT")


class Canvas:
    """Flat artwork, drawn in units of its height and rendered to an image."""

    def __init__(self, aspect: float, background: tuple) -> None:
        self.aspect = aspect
        self.scene = bpy.data.scenes.new("canvas")
        self.level = 0.0
        folder = bpy.utils.system_resource("DATAFILES", path="fonts")
        self.font = bpy.data.fonts.load(str(Path(folder) / "Inter.woff2"))
        self.rect(-0.1, -0.1, aspect + 0.1, 1.1, background)

    def _show(self, data: bpy.types.ID, color: tuple) -> bpy.types.Object:
        material = bpy.data.materials.new("ink")
        material.use_nodes = True
        nodes, links = material.node_tree.nodes, material.node_tree.links
        nodes.clear()
        light = nodes.new("ShaderNodeEmission")
        light.inputs["Color"].default_value = (*color[:3], 1)
        links.new(
            light.outputs[0], nodes.new("ShaderNodeOutputMaterial").inputs[0]
        )
        data.materials.append(material)
        obj = bpy.data.objects.new("ink", data)
        self.level += 0.001
        obj.location.z = self.level
        self.scene.collection.objects.link(obj)
        return obj

    def polygon(self, points: Iterable, color: tuple) -> None:
        corners = [(*p, 0) for p in points]
        mesh = bpy.data.meshes.new("ink")
        mesh.from_pydata(corners, [], [range(len(corners))])
        self._show(mesh, color)

    def rect(
        self, x0: float, y0: float, x1: float, y1: float, color: tuple
    ) -> None:
        self.polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], color)

    def disc(
        self,
        center: tuple,
        radius: float,
        color: tuple,
        sides: int = 48,
    ) -> None:
        self.polygon(
            [
                (
                    center[0] + radius * math.cos(a),
                    center[1] + radius * math.sin(a),
                )
                for a in np.arange(sides) * 2 * math.pi / sides
            ],
            color,
        )

    def text(
        self,
        words: str,
        position: tuple,
        size: float,
        color: tuple,
        align: str = "LEFT",
        weight: float = 0.0,
        width: float | None = None,
    ) -> None:
        """``width`` narrows the line to fit."""
        curve = bpy.data.curves.new("ink", "FONT")
        curve.body = words
        curve.size = size
        curve.align_x = align
        curve.align_y = "CENTER"
        curve.offset = weight * size
        curve.font = self.font
        obj = self._show(curve, color)
        obj.location.x, obj.location.y = position
        if width is not None:
            self.scene.view_layers[0].update()
            if obj.dimensions.x > width:
                obj.scale = (width / obj.dimensions.x,) * 3

    def image(self, name: str, height: int) -> bpy.types.Image:
        scene = self.scene
        camera = bpy.data.objects.new("eye", bpy.data.cameras.new("eye"))
        camera.data.type = "ORTHO"
        camera.data.ortho_scale = max(self.aspect, 1)
        camera.location = (self.aspect / 2, 0.5, 5)
        scene.collection.objects.link(camera)
        scene.camera = camera
        scene.render.engine = "CYCLES"
        scene.cycles.device = "CPU"
        scene.cycles.samples = 12
        scene.cycles.use_denoising = False
        scene.render.threads_mode = "FIXED"
        scene.render.threads = 1
        scene.render.resolution_x = round(height * self.aspect)
        scene.render.resolution_y = height
        scene.view_settings.view_transform = "Standard"
        scene.render.image_settings.file_format = "PNG"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / f"{name}.png"
            scene.render.filepath = str(path)
            bpy.ops.render.render(write_still=True, scene=scene.name)
            image = packed(path)
        bpy.data.scenes.remove(scene)
        return image


# Linear colours shared by signage, panels and screens.
INK, PAPER = (0.012, 0.018, 0.03), (0.86, 0.86, 0.84)
NAVY, SKY, TEAL = (0.012, 0.045, 0.17), (0.03, 0.27, 0.70), (0.01, 0.26, 0.27)
RED, ORANGE, LIME = (0.55, 0.02, 0.03), (0.85, 0.20, 0.01), (0.25, 0.50, 0.03)
