"""Opaque hair: a cap grown from the scalp, and hanging parts where needed.

Labels cover full triangles, so hair is a closed surface with strands in its
relief and texture instead of cards with transparent gaps.
"""

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from mathutils import Vector, noise

from .garments import Neighbours, cut, relax, surface
from .mesh import quads, vertex_normals
from .skin import sample, scalp

if TYPE_CHECKING:
    from .people import Figure


@dataclass(frozen=True)
class Style:
    top: float  # Thickness in metres on the crown,
    side: float  # and on the sides.
    rough: float  # Height of the locks.
    scale: float  # Locks per metre.
    hang: float = 0.0  # Length below the ears.
    tail: float = 0.0


STYLES = {
    "short": Style(0.020, 0.008, 0.007, 60),
    "crop": Style(0.010, 0.005, 0.003, 90),
    "mess": Style(0.034, 0.018, 0.016, 42),
    "curls": Style(0.050, 0.038, 0.018, 48),
    "long": Style(0.022, 0.016, 0.008, 45, hang=0.16),
    "loose": Style(0.024, 0.018, 0.008, 45, hang=0.24),
    "bob": Style(0.026, 0.022, 0.006, 45, hang=0.06),
    "tail": Style(0.014, 0.010, 0.004, 70, tail=0.24),
}


def grow(
    figure: "Figure", textures: str
) -> tuple[np.ndarray, list, np.ndarray]:
    """Vertices in the rest pose, faces and UV of the hair, or empty."""
    style = STYLES.get(figure.person.hair)
    if style is None:
        return np.empty((0, 3)), [], np.empty((0, 2))
    source, points = figure.source, figure.points
    mask = source.groups == "body"
    faces, corners = source.faces[mask], source.corners[mask]
    density = np.zeros(len(points))
    density[faces.ravel()] = sample(
        scalp(textures), source.uv[corners].reshape(-1, 2)
    )
    head = figure.joint("head")
    center = np.array([0, head[1] + 0.005, head[2] + 0.075])
    ears = center[2] - 0.055
    # Sideburns end at the ears; the painted neck hair stays paint.
    density *= np.clip((points[:, 2] - ears + 0.035) / 0.02, 0, 1)
    chosen = faces[(density[faces] > 0.35).all(axis=1)]
    cap, cap_faces = cut(points, chosen, [], 2)
    normals = vertex_normals(cap, cap_faces)
    border = _border_distance(cap, cap_faces)
    # Short at the hairline, more so over the forehead and the temples.
    front = np.clip((cap[:, 1] - center[1]) / 0.05, 0, 1)
    edge = np.clip(border / (0.024 + 0.016 * front), 0, 1) ** (
        0.7 + 0.2 * front
    )
    crown = np.clip((cap[:, 2] - center[2] + 0.02) / 0.08, 0, 1)
    thick = style.side + (style.top - style.side) * crown
    seed = Vector((hash_name(figure.person.hair_color), figure.person.age, 0))
    locks = np.array(
        [
            noise.fractal(
                Vector((p[0] * 1.0, p[1] * 0.45, p[2] * 0.5)) * style.scale
                + seed * 9,
                0.9,
                2.0,
                3,
            )
            for p in cap
        ]
    )
    height = 0.0015 + edge * (thick + style.rough * np.clip(locks, -1, 1))
    cap = cap + normals * np.maximum(height, 0.001)[:, None]
    parts = [(cap, cap_faces)]
    if style.hang:
        parts.append(_curtain(figure, center, style, seed))
    if style.tail:
        parts.append(_tail(center, style, seed))
    all_points, all_faces, count = [], [], 0
    for p, f in parts:
        all_points.append(p)
        all_faces += [tuple(i + count for i in face) for face in f]
        count += len(p)
    result = np.concatenate(all_points)
    delta = result - center
    # Strands run down from the crown.
    uv = np.stack(
        (
            np.arctan2(delta[:, 0], -delta[:, 1]) / (2 * np.pi) * 4,
            np.linalg.norm(delta[:, :2], axis=1) * 1.5 - delta[:, 2] * 2.5,
        ),
        axis=1,
    )
    return result, all_faces, uv


def hash_name(name: str) -> float:
    return sum(map(ord, name)) % 17


def _border_distance(points: np.ndarray, faces: list) -> np.ndarray:
    rim = points[np.unique(Neighbours(faces, len(points)).boundary)]
    return np.array([np.linalg.norm(rim - p, axis=1).min() for p in points])


def _curtain(
    figure: "Figure", center: np.ndarray, style: Style, seed: Vector
) -> tuple[np.ndarray, list]:
    """Hair that falls from the crown over ears, neck and shoulders."""
    body = surface(figure.points, figure.body)
    columns, rows = 56, 26
    angles = np.linspace(-1, 1, columns) * np.radians(118)
    top, bottom = center[2] + 0.045, center[2] - 0.085 - style.hang
    outer = np.empty((rows, columns, 3))
    for j, angle in enumerate(angles):
        # Angle 0 is the back of the head.
        way = np.array([np.sin(angle), -np.cos(angle), 0.0])
        radius = 0.0
        for i, t in enumerate(np.linspace(0, 1, rows)):
            z = top + (bottom - top) * t
            start = np.array([center[0], center[1], z]) + way * 0.35
            hit, _, _, _ = body.ray_cast(Vector(start), Vector(-way), 0.35)
            reach = 0.0 if hit is None else float((np.array(hit) - start) @ way)
            here = 0.35 + reach if hit is not None else 0.05
            here = min(here, 0.17)
            lock = noise.fractal(
                Vector((angle * 7, z * 4, 1)) + seed * 5, 0.9, 2.0, 3
            )
            # Below the ears the hair falls straight, behind the shoulders.
            limit = 0.118 - 0.010 * np.clip((center[2] - 0.11 - z) / 0.08, 0, 1)
            radius = min(max(here + 0.016, radius - 0.004), limit)
            outer[i, j] = np.array([center[0], center[1], z]) + way * (
                radius + style.rough * lock * min(1, 3 * t)
            )
    side = np.clip((1 - np.abs(np.linspace(-1, 1, columns))) * 9, 0, 1)
    inner = outer.copy()
    inner[..., :2] -= (
        (outer[..., :2] - center[:2])
        / np.linalg.norm(outer[..., :2] - center[:2], axis=2)[..., None]
        * (0.003 + 0.014 * side)[None, :, None]
    )
    count = rows * columns
    faces = []
    for face in quads(rows, columns):
        faces.append(face)
        faces.append(tuple(count + v for v in reversed(face)))
    for i in range(rows - 1):
        for j in (0, columns - 1):
            a, b = i * columns + j, (i + 1) * columns + j
            quad = (a, b, count + b, count + a)
            faces.append(quad if j == 0 else quad[::-1])
    for i in (0, rows - 1):
        for j in range(columns - 1):
            a = i * columns + j
            quad = (a, count + a, count + a + 1, a + 1)
            faces.append(quad if i == 0 else quad[::-1])
    points = np.concatenate((outer.reshape(-1, 3), inner.reshape(-1, 3)))
    return relax(points, faces, 1), faces


def _tail(
    center: np.ndarray, style: Style, seed: Vector
) -> tuple[np.ndarray, list]:
    rows, columns = 18, 12
    points = []
    for t in np.linspace(0, 1, rows):
        middle = center + np.array(
            [0, -0.085 - 0.055 * np.sin(min(1, t * 3) * np.pi / 2), 0.03]
        )
        middle[2] -= style.tail * max(0, t - 0.08)
        radius = 0.024 * np.interp(
            t, [0, 0.1, 0.35, 0.8, 1], [0.5, 0.6, 1, 0.8, 0.1]
        )
        for angle in np.linspace(0, 2 * np.pi, columns, endpoint=False):
            way = np.array([np.cos(angle), np.sin(angle), 0])
            lock = noise.noise(Vector((angle * 2, t * 5, 3)) + seed)
            points.append(middle + way * radius * (1 + 0.25 * lock))
    faces = [(b, c, d, a) for a, b, c, d in quads(rows, columns, wrap=True)]
    return np.array(points), faces
