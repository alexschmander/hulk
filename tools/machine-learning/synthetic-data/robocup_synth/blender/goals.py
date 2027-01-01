"""Build a Z-up goal with two interchangeable cloth surfaces.

The goal line is X=0, back is +X.
Material names distinguish the posts for labels. The renderer replaces each
drape with cords, using flat metres in UV and a U offset of ten per panel.
"""

import math
from dataclasses import dataclass, field
from itertools import count, pairwise

import bpy
import numpy as np
from mathutils import Vector, geometry
from mathutils.bvhtree import BVHTree

from ..fields import FIELDS
from .materials import painted


@dataclass(frozen=True)
class Design:
    """Frame in metres. Rear height is a fraction of the crossbar height."""

    depth: tuple[float, float, float]
    rear: float | None
    ground: float
    stay: float
    clips: float
    slack: float

    @property
    def square(self) -> bool:
        return self.rear is not None and self.rear < 1

    @property
    def elbows(self) -> bool:
        return self.rear == 1


DESIGNS = {
    "timber": Design((0.55, 0.75, 1), 0.52, 0.08, 0.07, 0.10, 0.015),
    "arena": Design((0.70, 0.85, 1), 0.48, 0.08, 0.08, 0.14, 0.04),
    "slope": Design((0.75, 0.90, 1.1), None, 0.08, 0.05, 0.20, 0.05),
    "tube": Design((0.60, 0.80, 1), None, 0.034, 0.032, 0.22, 0.06),
    "cabinet": Design((0.60, 0.80, 1), 1, 0.045, 0.06, 0.12, 0.025),
    "pipe": Design((0.50, 0.70, 1), 1, 0.09, 0.08, 0.25, 0.07),
}


@dataclass(frozen=True)
class Goal:
    design: Design
    half: float
    top: float
    depth: float
    post: float
    full_net: bool
    shoulder: float

    @property
    def low(self) -> float:
        return self.top * (self.design.rear or 1)


def dimensions(name: str, division: str) -> Goal:
    design = DESIGNS[name]
    field = FIELDS[division]
    # The nominal axes stay fixed for designs with thinner posts.
    half = (field.goal_width + field.post_diameter) / 2
    top = field.goal_height + field.post_diameter / 2
    depth = design.depth[list(FIELDS).index(division)]
    thin = name in ("timber", "tube") and division != "large"
    return Goal(
        design,
        half,
        top,
        depth,
        0.09 if thin else field.post_diameter,
        name != "timber",
        depth * 0.42 if name == "tube" else 0,
    )


def mesh_object(
    name: str, vertices: np.ndarray, faces: np.ndarray, uv: np.ndarray
) -> bpy.types.Object:
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices.tolist(), [], faces.tolist())
    layer = mesh.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", uv.astype(np.float32).ravel())
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def outline(size: float, *, square: bool) -> tuple[np.ndarray, np.ndarray]:
    """Cross-section with outward normals and a duplicate seam vertex."""
    if square:
        corners = np.repeat(np.arange(4), 4)
        angles = (corners + np.tile(np.arange(4) / 3, 4)) * math.pi / 2
        normals = np.column_stack((np.cos(angles), np.sin(angles)))
        centers = np.repeat([(1, 1), (-1, 1), (-1, -1), (1, -1)], 4, axis=0)
        points = centers * (size / 2 - 0.06 * size) + 0.06 * size * normals
    else:
        sides = 28 if size > 0.06 else 14
        angles = np.arange(sides) * math.tau / sides
        normals = np.column_stack((np.cos(angles), np.sin(angles)))
        points = normals * size / 2
    return np.vstack([points, points[0]]), np.vstack([normals, normals[0]])


@dataclass
class Part:
    """Swept solids sharing one material, with separate caps for sharp edges."""

    name: str
    vertices: list = field(default_factory=list)
    normals: list = field(default_factory=list)
    uvs: list = field(default_factory=list)
    faces: list = field(default_factory=list)

    def add(
        self,
        vertices: np.ndarray,
        normals: np.ndarray,
        uvs: np.ndarray,
        faces: np.ndarray,
    ) -> None:
        self.faces.append(faces + sum(map(len, self.vertices)))
        self.vertices.append(vertices)
        self.normals.append(normals)
        self.uvs.append(uvs)

    def sweep(
        self,
        path: list | tuple | np.ndarray,
        size: float,
        *,
        square: bool = False,
        ends: tuple = (None, None),
        seam: float = 0.0,
    ) -> None:
        """Transport the section along the path and mitre the ends."""
        path = np.asarray(path, dtype=float)
        shape, normals = outline(size, square=square)
        steps = np.diff(path, axis=0)
        lengths = np.linalg.norm(steps, axis=1)
        steps /= lengths[:, None]
        extended = np.vstack((steps[0], steps, steps[-1]))
        tangents = extended[:-1] + extended[1:]
        tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)
        up = [0, 0, 1] if abs(steps[0, 2]) < 0.9 else [0, 1, 0]
        rings, directions = [], []
        for point, tangent in zip(path, tangents, strict=True):
            side = np.cross(up, tangent)
            side /= np.linalg.norm(side)
            up = np.cross(tangent, side)
            rings.append(point + shape[:, :1] * side + shape[:, 1:] * up)
            directions.append(normals[:, :1] * side + normals[:, 1:] * up)
        for i, plane in zip((0, -1), ends, strict=True):
            if plane is not None:
                distance = (rings[i] - path[i]) @ plane / (tangents[i] @ plane)
                rings[i] -= distance[:, None] * tangents[i]

        width = len(shape)
        a = np.arange(width - 1) + width * np.arange(len(path) - 1)[:, None]
        first = np.stack((a, a + 1, a + width + 1), axis=-1)
        second = np.stack((a, a + width + 1, a + width), axis=-1)
        faces = np.concatenate((first, second), axis=1).reshape(-1, 3)
        around = np.r_[
            0, np.cumsum(np.linalg.norm(np.diff(shape, axis=0), axis=1))
        ]
        along = np.r_[0, np.cumsum(lengths)] + seam
        uv = np.stack(np.meshgrid(around, along), axis=-1).reshape(-1, 2)
        self.add(np.vstack(rings), np.vstack(directions), uv, faces)

        fan = np.arange(1, width - 2)
        caps = np.column_stack((np.zeros_like(fan), fan, fan + 1))
        for i, sign in ((0, -1), (-1, 1)):
            self.add(
                rings[i][:-1],
                np.tile(sign * steps[i], (width - 1, 1)),
                np.add(shape[:-1], [0.05, seam]),
                caps if sign > 0 else caps[:, ::-1],
            )

    def box(self, center: tuple, size: tuple) -> None:
        x, y, z = np.asarray(size) / 2
        middle = np.asarray(center)
        self.sweep(
            [middle - [0, 0, z], np.add(middle, [0, 0, z])],
            2 * min(x, y),
            square=True,
        )
        scale = np.array([x, y, z]) / [min(x, y), min(x, y), z]
        for block in self.vertices[-3:]:
            block[:] = (block - middle) * scale + middle

    def finish(self, rng: np.random.Generator) -> None:
        faces = np.vstack(self.faces)
        uv = np.vstack(self.uvs)[faces.ravel()].astype(np.float32)
        post = self.name.startswith("post")
        if post:
            uv /= np.array([0.5, 2.2])
        mesh = mesh_object(self.name, np.vstack(self.vertices), faces, uv).data
        mesh.shade_smooth()
        mesh.normals_split_custom_set_from_vertices(
            np.vstack(self.normals).tolist()
        )
        if self.name == "supports_dark":
            material = plain(self.name, (0.02, 0.02, 0.022), 0.7)
        else:
            material = paint(self.name, rng, standing=post)
        mesh.materials.append(material)


def bend(path: list, radius: float) -> np.ndarray:
    """Round the inner corners of a path."""
    path = [np.asarray(p, dtype=float) for p in path]
    result = [path[0]]
    for before, corner, after in zip(path, path[1:], path[2:], strict=False):
        start = corner + (before - corner) * radius / np.linalg.norm(
            before - corner
        )
        end = corner + (after - corner) * radius / np.linalg.norm(
            after - corner
        )
        for t in np.linspace(0, 1, 6):
            result.append(
                (1 - t) ** 2 * start + 2 * t * (1 - t) * corner + t**2 * end
            )
    result.append(path[-1])
    return np.array(result)


def paint(
    name: str, rng: np.random.Generator, *, standing: bool
) -> bpy.types.Material:
    """White paint with rubbed marks; standing members are dirty at the base.

    The texture covers 0.5 m around and 2.2 m along a post, or 1 m by 1 m of
    any other member, and repeats.
    """
    height, width = (1024, 256) if standing else (512, 512)
    along, across = (2.2, 0.5) if standing else (1.0, 1.0)

    def noise(cells_v: int, cells_u: int) -> np.ndarray:
        grid = rng.normal(size=(cells_v, cells_u))
        v = np.arange(height) * cells_v / height
        u = np.arange(width) * cells_u / width
        v0, u0 = v.astype(int), u.astype(int)
        fv, fu = (v - v0)[:, None], (u - u0)[None]
        fv, fu = fv * fv * (3 - 2 * fv), fu * fu * (3 - 2 * fu)
        v1, u1 = (v0 + 1) % cells_v, (u0 + 1) % cells_u
        top = grid[v0][:, u0] * (1 - fu) + grid[v0][:, u1] * fu
        bottom = grid[v1][:, u0] * (1 - fu) + grid[v1][:, u1] * fu
        return top * (1 - fv) + bottom * fv

    v = (np.arange(height)[:, None] + 0.5) / height * along
    shade = 0.80 + 0.012 * noise(24, 6) + 0.010 * noise(128, 48)
    color = np.repeat(shade[..., None], 3, axis=2)
    grime = np.clip(noise(16, 8) * 0.5 + noise(64, 32) * 0.4 - 0.55, 0, 1)
    color *= 1 - grime[..., None] * [0.16, 0.18, 0.24]
    if standing:
        # Turf rubs off on the lowest centimetres.
        rub = np.exp(-v / 0.05) * np.clip(0.55 + 0.5 * noise(96, 24), 0, 1)
        color *= 1 - rub[..., None] * [0.55, 0.42, 0.70]
    mask = np.zeros((height, width))
    count = 46 if standing else 34
    for _ in range(count):
        # Marks of balls, robots and transport: mostly low on the post.
        low = rng.beta(1.2, 2.6) if standing else rng.random()
        center = np.array([low * along, rng.random() * across])
        angle = rng.normal(0, 0.5) + (math.pi / 2 if rng.random() < 0.5 else 0)
        length = rng.uniform(0.01, 0.09)
        thickness = rng.uniform(0.0008, 0.0035)
        strength = rng.uniform(0.2, 0.9)
        steps = np.linspace(-0.5, 0.5, 160)[:, None] * length
        line = center + steps * [math.sin(angle), math.cos(angle)]
        rows = np.rint(line[:, 0] / along * height).astype(int)
        columns = np.rint(line[:, 1] / across * width).astype(int)
        reach_v = math.ceil(thickness / along * height)
        reach_u = math.ceil(thickness / across * width)
        for dv in range(reach_v):
            for du in range(reach_u):
                mask[(rows + dv) % height, (columns + du) % width] = strength
    mask *= np.clip(0.7 + 0.5 * noise(256, 128), 0, 1)
    color *= 1 - mask[..., None] * [0.62, 0.62, 0.60]
    if standing:
        # A blank inventory sticker; its text would not be legible.
        row, column = rng.integers(300, 700), rng.integers(20, 150)
        color[row : row + 19, column : column + 26] = [0.10, 0.20, 0.42]
        color[row + 4 : row + 15, column + 3 : column + 23] = 0.72
    roughness = 0.38 + 0.25 * grime + 0.3 * mask

    return painted(name, color, roughness)


def plain(name: str, color: tuple, roughness: float) -> bpy.types.Material:
    material = bpy.data.materials.new(name)
    shader = material.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*color, 1)
    shader.inputs["Roughness"].default_value = roughness
    return material


POSTS = ((-1, "post_neg"), (1, "post_pos"))


def front_frame(goal: Goal, parts: dict[str, Part]) -> None:
    """Split each mitre at 45 degrees so the labels meet at the joint."""
    d, half, top = goal.design, goal.half, goal.top
    radius = 0.09
    angles = np.linspace(0, math.pi / 2, 13)
    arc = np.column_stack(
        (
            half - radius + radius * np.cos(angles),
            top - radius + radius * np.sin(angles),
        )
    )
    for sign, name in POSTS:
        curve = arc[:7] if d.elbows else [(half, top)]
        path = [(0, sign * half, 0)] + [(0, sign * y, z) for y, z in curve]
        parts[name].sweep(
            path, goal.post, square=d.square, ends=(None, (0, -sign, 1))
        )
        if d.elbows:
            # The sleeve of the elbow is a little wider than the pipe.
            edge = top - radius - 0.05
            parts[name].sweep(
                [(0, sign * half, edge), *path[1:]],
                goal.post + 0.008,
                ends=(None, (0, -sign, 1)),
                seam=edge,
            )
    if d.elbows:
        path = [(0, -y, z) for y, z in arc[6:]]
        path += [(0, y, z) for y, z in arc[:5:-1]]
    else:
        path = [(0, -half, top), (0, half, top)]
    cut = ((0, 1, 1), (0, -1, 1))
    parts["crossbar"].sweep(path, goal.post, square=d.square, ends=cut)
    if d.elbows:
        inner = half - radius - 0.05
        for sign in (-1, 1):
            side = [(0, sign * y, z) for y, z in arc[6:]]
            parts["crossbar"].sweep(
                [*side, (0, sign * inner, top)],
                goal.post + 0.008,
                ends=((0, -sign, 1), None),
            )


def rear_frame(goal: Goal, supports: Part) -> None:
    d, half, top, depth = goal.design, goal.half, goal.top, goal.depth
    ground = d.ground / 2 + 0.002
    rail = goal.low - d.stay / 2 if d.square else top
    front = goal.post / 2 - 0.01
    seam = iter(np.linspace(0.1, 0.9, 40))

    def member(*points: tuple, size: float = d.stay) -> None:
        supports.sweep(points, size, square=d.square, seam=next(seam))

    for y in (-half, half):
        member((front, y, ground), (depth, y, ground), size=d.ground)
        if d.rear is not None:
            member((depth, y, ground), (depth, y, rail))
            member((front, y, rail), (depth, y, rail))
        elif goal.shoulder:
            path = [
                (front, y, top + 0.002),
                (goal.shoulder, y, top + 0.002),
                (depth - 0.03, y, 0.24 * top),
                (depth, y, ground),
            ]
            member(*bend(path, 0.04))
        else:
            member((front, y, top - 0.03), (depth, y, ground))
    bars = [(ground, d.ground)]
    if d.rear is not None:
        bars.append((rail, d.stay))
    for height, diameter in bars:
        end = half + (diameter / 2 if d.square else 0)
        member((depth, -end, height), (depth, end, height), size=diameter)


def build_frame(goal: Goal, rng: np.random.Generator) -> None:
    names = ("post_neg", "post_pos", "crossbar", "supports", "supports_dark")
    parts = {name: Part(name) for name in names}
    front_frame(goal, parts)
    rear_frame(goal, parts["supports"])
    build_details(goal, parts, rng)
    for part in parts.values():
        part.finish(rng)


def add_sandbag(goal: Goal, part: Part, y: float) -> None:
    """A bag over the rear bar, which keeps a light frame down."""
    along = np.linspace(-1, 1, 25)
    part.sweep([(goal.depth, y + 0.21 * t, 0) for t in along], 0.2)
    rows = np.repeat(along, len(part.vertices[-3]) // len(along))
    for block in part.vertices[-3:]:
        # The caps are single rings at either end.
        t = rows if len(block) == len(rows) else np.sign(block[:1, 1] - y)
        # Full in the middle and sewn flat at the ends.
        full = 0.05 + 0.95 * np.sqrt(np.clip(1 - np.abs(t) ** 5, 0, 1))
        across, high = block[:, 0] - goal.depth, block[:, 2]
        crumple = 1 + 0.06 * np.sin(31 * t + 90 * across)
        height = 0.035 + goal.design.ground * 0.4
        height = height + 0.42 * high * full * crumple
        # It droops on both sides of the bar.
        height -= 0.315 * np.abs(across) * (np.abs(across) > 0.05)
        block[:, 0] = goal.depth + across * (0.85 + 0.15 * full)
        block[:, 2] = np.maximum(height, 0.004)


def build_details(
    goal: Goal, parts: dict[str, Part], rng: np.random.Generator
) -> None:
    """Seams, sleeves, brackets, clips and ballast."""
    d, half, top, depth = goal.design, goal.half, goal.top, goal.depth
    dark, supports = parts["supports_dark"], parts["supports"]
    ground = d.ground / 2 + 0.002
    for sign, name in POSTS:
        y = sign * half
        if d.rear is None:
            # Plugged tubes: a sleeve where two lengths meet.
            for share in (0.36, 0.72):
                z = share * top
                parts[name].sweep(
                    [(0, y, z - 0.012), (0, y, z + 0.012)],
                    goal.post + 0.004,
                    seam=z,
                )
            for x in (goal.post / 2 + 0.03, depth - 0.05):
                supports.sweep(
                    [(x - 0.03, y, ground), (x + 0.03, y, ground)],
                    d.ground + 0.007,
                )
        if d.square:
            # Steel brackets hold the timber corners.
            for z in (ground, goal.low - d.stay / 2):
                dark.box(
                    (depth - 0.06, y + sign * d.stay / 2, z),
                    (0.05, 0.005, 0.03),
                )
        # Foot plate under the rear corner.
        dark.box((depth, y, 0.004), (0.12, 0.12, 0.006))
    if goal.shoulder:
        for sign in (-1, 1):
            add_sandbag(goal, dark, sign * half * rng.uniform(0.55, 0.8))
    add_clips(goal, dark if d.square else supports)


def add_clips(goal: Goal, clips: Part) -> None:
    d, half, top = goal.design, goal.half, goal.top
    x = goal.post / 2 - 0.004
    size = (0.014, 0.014, 0.016)
    high = top if goal.full_net else goal.low
    for z in np.arange(0.1, high - 0.03, d.clips):
        if z >= 0.12 or d.square:
            for y in (-half, half):
                clips.box((x, y, z), size)
    if goal.full_net:
        for y in np.arange(-half + d.clips, half - 0.05, d.clips):
            clips.box((x, y, top), size)


def profile(goal: Goal) -> np.ndarray:
    """Side view of the net's rear sheet: X and Z from top to bottom."""
    d = goal.design
    out = d.stay / 2 + 0.004
    base = depth_out = goal.depth + max(d.stay, d.ground) / 2 + 0.004
    if not goal.full_net:
        return np.array([(depth_out, goal.low), (base, 0.015)])
    start = (goal.post / 2 - 0.02, goal.top + goal.post / 2 - 0.02)
    if d.rear is None:
        if not goal.shoulder:
            return np.array([start, (base, d.ground)])
        return np.array(
            [
                start,
                (goal.shoulder, goal.top + out),
                (goal.depth + out, 0.24 * goal.top),
                (base, 0.012),
            ]
        )
    height = goal.low + out if d.rear == 1 else goal.low + 0.004
    return np.array([start, (depth_out, height), (base, 0.015)])


@dataclass
class Sheet:
    """The net before it hangs: positions, flat coordinates and pins."""

    vertices: np.ndarray
    faces: np.ndarray
    uvs: np.ndarray  # One flat coordinate per face corner.
    pins: np.ndarray
    hems: np.ndarray  # Bits of the edges, seams and rails of a vertex.


def flat_net(goal: Goal, *, loose_ground: bool) -> Sheet:
    """Rear sheet and two side panels, sewn together along the profile."""
    d = goal.design
    step = 0.05
    corners = profile(goal)
    lengths = np.linalg.norm(np.diff(corners, axis=0), axis=1)
    sections = [corners[:1]]
    for a, b, length in zip(corners, corners[1:], lengths, strict=False):
        count = max(2, round(length / step))
        sections.append(a + (b - a) * np.arange(1, count + 1)[:, None] / count)
    side = np.vstack(sections)
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(side, axis=0), axis=1))]
    half = goal.half + d.stay / 2 + 0.004
    columns = round(2 * half / step)
    ys = np.linspace(-half, half, columns + 1)
    n = len(side)
    rows, cols = np.indices((n, columns + 1)).reshape(2, -1)
    vertices = [np.column_stack((side[rows, 0], ys[cols], side[rows, 1]))]
    a = (np.arange(n - 1)[:, None] * (columns + 1) + np.arange(columns)).ravel()
    b, c, e = a + 1, a + columns + 1, a + columns + 2
    # Outward is up and back. Diagonals alternate, or all folds lean one way.
    odd = (a // (columns + 1) + a % (columns + 1)) % 2 == 1
    faces = [
        np.where(odd[:, None], np.stack(x, 1), np.stack(y, 1))
        for x, y in (((a, c, e), (a, c, b)), ((a, e, b), (b, c, e)))
    ]
    flat = np.column_stack((ys[cols] + half, along[rows]))
    uvs = [flat[f] for f in faces]
    front, bottom = goal.post / 2, side[-1, 1]
    points, triangles = side_panel(goal, side, step)
    near = np.linalg.norm(points[:, None] - side[None], axis=2)
    shared = near.min(axis=1) < 1e-5
    rim = near.argmin(axis=1)[shared] * (columns + 1)
    offset = len(rows)
    for panel, (sign, column) in enumerate(((-1, 0), (1, columns)), 1):
        # Only the unshared points need new vertices. Keep separate UVs.
        vertices.append(np.insert(points[~shared], 1, sign * half, axis=1))
        index = np.empty(len(points), dtype=int)
        index[shared] = rim + column
        index[~shared] = offset + np.arange(len(vertices[-1]))
        offset += len(vertices[-1])
        ordered = triangles if sign < 0 else triangles[:, ::-1]
        faces.append(index[ordered])
        flat = points - [front, bottom] + [10 * panel, 0]
        uvs.append(flat[ordered])
    positions = np.vstack(vertices)
    pins, hems = pin(goal, positions, loose_ground=loose_ground)
    # Pull the front edge onto the post after locating the pins.
    x, y, _ = positions.T
    edge = (np.abs(x - front) < 1e-6) & (np.abs(y) > half - 1e-6)
    y[edge] = np.sign(y[edge]) * (goal.half + 0.01)
    return Sheet(positions, np.vstack(faces), np.vstack(uvs), pins, hems)


def side_panel(
    goal: Goal, side: np.ndarray, step: float
) -> tuple[np.ndarray, np.ndarray]:
    """Triangulate the XZ outline with jittered interior samples."""
    front, top, bottom = goal.post / 2, side[0, 1], side[-1, 1]
    foot = (front, bottom)
    crown = (front, top)
    height = round((top - bottom) / step)
    width = round((side[-1, 0] - front) / step)
    floor = np.linspace(side[-1], foot, width + 1)[1:-1]
    post = np.linspace(foot, crown, height + 1)[:-1]
    edge = np.vstack([side, floor, post])
    if not goal.full_net:
        lid = max(2, round((side[0, 0] - front) / step))
        edge = np.vstack([np.linspace(crown, side[0], lid + 1)[:-1], edge])
    rng = np.random.default_rng(5)
    gx, gz = np.meshgrid(
        np.arange(front, side[:, 0].max(), step),
        np.arange(bottom, top, step),
    )
    inner = np.stack([gx.ravel(), gz.ravel()], 1)
    inner = inner + rng.uniform(-0.3, 0.3, inner.shape) * step
    distance = np.full(len(inner), np.inf)
    # The panel is convex; the rim runs clockwise in X, Z.
    for p, q in zip(edge, np.roll(edge, -1, axis=0), strict=True):
        length = np.linalg.norm(q - p)
        if length < 1e-6:
            continue
        normal = np.array([q[1] - p[1], p[0] - q[0]]) / length
        distance = np.minimum(distance, (inner - p) @ normal)
    inner = inner[distance > 0.45 * step]
    points = np.vstack([edge, inner])
    loop = [(i, (i + 1) % len(edge)) for i in range(len(edge))]
    solved = geometry.delaunay_2d_cdt(
        [Vector(p) for p in points], loop, [], 1, 1e-6
    )
    # Keep double precision when shifting the side panels to the frame.
    return np.array(solved[0], dtype=float), np.array(solved[2])


def pin(
    goal: Goal, positions: np.ndarray, *, loose_ground: bool
) -> tuple[np.ndarray, np.ndarray]:
    """Vertices held by clips, ties and the rear frame; and all hems."""
    d = goal.design
    x, y, z = positions.T
    corners = profile(goal)
    front, half = goal.post / 2, np.abs(y).max()
    pins = np.zeros(len(positions), dtype=bool)
    hems = np.zeros(len(positions), dtype=int)
    bits = count()
    # The hem is laced to the stays, tighter than the clips on the crossbar.
    lace = min(d.clips, 0.10)

    def hold(line: np.ndarray, position: np.ndarray, spacing: float) -> None:
        """Pin the vertex closest to every clip along a line."""
        index = np.flatnonzero(line)
        if not len(index):
            return
        hems[index] |= 1 << next(bits)
        values = position[index]
        clips = max(1, round((values.max() - values.min()) / spacing))
        for target in np.linspace(values.min(), values.max(), clips + 1):
            pins[index[np.abs(values - target).argmin()]] = True

    edge = np.abs(y) > half - 1e-6
    for sign in (-1, 1):
        side = edge & (y * sign > 0)
        hold(side & (np.abs(x - front) < 1e-6), z, lace)
        # The rear edge lies on the stay or the upright.
        for a, b in pairwise(corners):
            t = (positions[:, [0, 2]] - a) @ (b - a) / ((b - a) @ (b - a))
            foot = a + np.clip(t, 0, 1)[:, None] * (b - a)
            on = np.linalg.norm(positions[:, [0, 2]] - foot, axis=1) < 1e-4
            hold(side & on, t, lace / float(np.linalg.norm(b - a)))
        if not loose_ground:
            hold(side & (z < corners[-1, 1] + 1e-6), x, d.clips * 1.5)
    if goal.full_net:
        hold(np.abs(z - corners[0, 1]) < 1e-6, y, d.clips)
    else:
        for sign in (-1, 1):
            lid = edge & (y * sign > 0) & (np.abs(z - goal.low) < 1e-6)
            hold(lid, x, d.clips)
    if d.rear is not None:
        hold(np.abs(z - corners[-2, 1]) < 1e-6, y, d.clips)
    bottom = np.abs(x - corners[-1, 0]) < 1e-6
    bottom &= z < corners[-1, 1] + 1e-6
    hold(bottom, y, d.clips * (4 if loose_ground else 1.5))
    return pins, hems


def relax(points: np.ndarray, sheet: Sheet) -> np.ndarray:
    """Smooth the folds that a net of cords cannot hold."""
    edges = np.vstack([sheet.faces[:, [i, (i + 1) % 3]] for i in range(3)])
    edges = np.unique(np.sort(edges, axis=1), axis=0)
    a, b = np.vstack([edges, edges[:, ::-1]]).T
    # A hem follows only its own run, or the net would pull it off the frame.
    follows = (sheet.hems[a] == 0) | (sheet.hems[a] & sheet.hems[b] != 0)
    a, b = a[follows], b[follows]
    degree = np.maximum(np.bincount(a, minlength=len(points)), 1)[:, None]
    # Averaging displacements keeps the uneven side meshes from sliding, which
    # would stretch their cells.
    rest = sheet.vertices
    for _ in range(6):
        moved = points - rest
        mean = np.zeros_like(points)
        np.add.at(mean, a, moved[b])
        points = np.where(
            sheet.pins[:, None], points, rest + (moved + mean / degree) / 2
        )
    return points


def simulate(
    name: str,
    goal: Goal,
    sheet: Sheet,
    slack: float,
    seed: int,
) -> None:
    """Let the net hang."""
    rng = np.random.default_rng(seed)
    start = sheet.vertices.copy()
    loose = ~sheet.pins
    # Different creases in every drape.
    phase = rng.uniform(0, math.tau, 3)
    wave = 0.008 * (
        np.sin(start @ [7.0, 5.0, 3.0] + phase[0])
        + np.sin(start @ [-3.0, 9.0, 6.0] + phase[1])
    )
    center = np.array([goal.depth / 2, 0, goal.top / 2])
    outward = start - center
    outward[:, 2] = 0
    outward /= np.linalg.norm(outward, axis=1, keepdims=True) + 1e-9
    start[loose] += (outward * (wave + 0.004)[:, None])[loose]
    obj = mesh_object(name, start, sheet.faces, sheet.uvs)
    mesh = obj.data
    group = obj.vertex_groups.new(name="pins")
    group.add(np.flatnonzero(sheet.pins).tolist(), 1.0, "REPLACE")
    cloth = obj.modifiers.new("Cloth", "CLOTH")
    settings = cloth.settings
    settings.vertex_group_mass = "pins"
    settings.quality = 8
    settings.mass = 0.12
    settings.tension_stiffness = 25
    settings.compression_stiffness = 4
    # Knotted cords shear freely and do not crease like woven cloth.
    settings.shear_stiffness = 0.5
    settings.bending_stiffness = 0.6
    settings.tension_damping = settings.compression_damping = 8
    settings.shear_damping = 5
    settings.air_damping = 4
    # A negative value makes the net larger than its frame.
    settings.shrink_min = settings.shrink_max = -slack
    cloth.collision_settings.use_collision = True
    cloth.collision_settings.distance_min = 0.006
    cloth.collision_settings.collision_quality = 4
    frames = 110
    cloth.point_cache.frame_end = frames
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 1, frames
    bpy.ops.mesh.primitive_plane_add(size=12, location=(0, 0, 0))
    turf = bpy.context.object
    turf.modifiers.new("Collision", "COLLISION")
    turf.collision.thickness_outer = 0.006
    turf.collision.cloth_friction = 12
    for frame in range(1, frames + 1):
        scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    result = np.empty(len(start) * 3, dtype=np.float32)
    evaluated.data.vertices.foreach_get("co", result)
    result = result.reshape(-1, 3).astype(float)
    bpy.data.objects.remove(turf, do_unlink=True)
    obj.modifiers.clear()
    # A simulation that diverged.
    if not np.isfinite(result).all() or np.abs(result).max() > 6:
        raise RuntimeError(name)
    result = relax(result, sheet)
    result[:, 2] = np.maximum(result[:, 2], 0.004)
    mesh.vertices.foreach_set("co", result.astype(np.float32).ravel())
    mesh.materials.append(plain(name, (0.5, 0.5, 0.5), 0.8))
    mesh.update()


def ball_room(goal: Goal, radius: float) -> dict:
    """Where a ball can lie on the turf behind the goal line.

    Its centre may be anywhere within X of 0.2 m to ``x`` and Y of +-``y``
    without touching the frame or any drape. At ``x`` it lies as far back as
    the bars and the slack of the net allow.
    """
    obstacles = []
    for obj in bpy.context.collection.objects:
        # Cords and knots are up to 1 cm wide and the slack ones curve.
        margin = 0.02 if obj.name.startswith("drape") else 0.003
        points = [v.co for v in obj.data.vertices]
        faces = [p.vertices for p in obj.data.polygons]
        obstacles.append((BVHTree.FromPolygons(points, faces), margin))
    side = goal.half - max(goal.design.ground, goal.design.stay) / 2
    width = side - radius - 0.06
    across = np.linspace(-width, width, 81)
    x = goal.depth
    while any(
        tree.find_nearest(Vector((x, y, radius)))[3] < radius + margin
        for tree, margin in obstacles
        for y in across
    ):
        x -= 0.005
    if x < 0.2:
        raise RuntimeError(goal)
    return {"radius": radius, "x": x, "y": width}


def build(asset_id: str) -> dict:
    _, name, division = asset_id.split("_")
    goal = dimensions(name, division)
    build_frame(goal, np.random.default_rng([0, *asset_id.encode()]))
    drapes = {}
    for index, kind in enumerate(("calm", "loose")):
        slack = goal.design.slack * (index + 1)
        sheet = flat_net(goal, loose_ground=kind == "loose")
        simulate(f"drape_{kind}", goal, sheet, slack, index)
        drapes[kind] = {"slack": slack}
    return {
        "post": goal.post,
        "square": goal.design.square,
        "depth": goal.depth,
        "drapes": drapes,
        "ball": ball_room(goal, FIELDS[division].ball_radius),
    }
