"""Inflated polygon panels with inset seams and printed polyurethane skins."""

from itertools import product
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

# White level in sRGB and roughness of the clear coat.
FINISH = {
    "classic": (232, 0.53),
    "orbit": (245, 0.38),
    "bars": (221, 0.48),
    "tiles": (242, 0.44),
    "pulse": (230, 0.34),
    "hoops": (216, 0.56),
}
TILE = 192
EDGE_STEPS = 6


def unit(points: np.ndarray) -> np.ndarray:
    return points / np.linalg.norm(points, axis=-1, keepdims=True)


def centres(design: str) -> np.ndarray:
    """Dual polyhedra. Each vertex defines one panel on the ball."""
    ico = trimesh.creation.icosahedron()
    if design == "classic":
        # Cut each icosahedron edge at its thirds. The new pentagon and
        # original face planes intersect there when their scores agree.
        a, b, _ = ico.triangles[0]
        cut = (2 * a + b) / 3
        weight = (cut @ ico.face_normals[0]) / (cut @ a)
        return np.vstack([weight * ico.vertices, ico.face_normals])
    if design == "orbit":
        return ico.vertices
    if design == "hoops":
        return unit(ico.vertices[ico.edges_unique].sum(axis=1))
    grid = np.array(list(product([-1, 0, 1], repeat=3)))
    axes = np.count_nonzero(grid, axis=1)
    if design == "bars":
        return unit(grid[(axes == 1) | (axes == 3)])
    if design == "pulse":
        return unit(grid[(axes == 1) | (axes == 2)])
    return unit(grid[axes > 0])


def print_panel(
    design: str, index: int, x: np.ndarray, y: np.ndarray
) -> np.ndarray:
    white, _ = FINISH[design]
    color = np.full((*x.shape, 3), white, dtype=float)
    if design == "classic":
        if index < 12:
            color[:] = (25, 27, 32)
    elif design == "orbit":
        radius = np.hypot(x - 0.18, y + 0.12)
        color[radius < 0.56] = (33, 50, 118)
        color[radius < 0.39] = (0, 194, 179)
        color[radius < 0.25] = white
        color[(x < -0.46) & (abs(y) < 0.12)] = (255, 110, 40)
    elif design == "bars":
        distance = np.abs(x + 0.42 * y)
        color[distance < 0.30] = (194, 23, 66) if index % 2 else (44, 17, 89)
        color[(distance > 0.38) & (distance < 0.47)] = (245, 146, 19)
    elif design == "tiles":
        # Stagger the windows so opposite sides have different coverage.
        for i, ink in enumerate([(14, 100, 219), (123, 201, 38), (11, 43, 93)]):
            dx = 0.38 * (i - 1)
            dy = 0.22 * ((i + index) % 3 - 1)
            color[(abs(x - dx) < 0.16) & (abs(y - dy) < 0.29)] = ink
    elif design == "pulse":
        stripe = np.abs(y - 0.21 * np.cos(5 * x))
        color[stripe < 0.24] = (137, 30, 162)
        color[stripe < 0.13] = (250, 59, 105)
        color[(stripe > 0.31) & (stripe < 0.38)] = (57, 27, 98)
    else:
        radius = np.hypot(x, 1.35 * y)
        color[(radius > 0.24) & (radius < 0.49)] = (14, 72, 61)
        color[radius < 0.17] = (252, 104, 35)
        color[(radius > 0.55) & (radius < 0.61)] = (36, 169, 108)
    return color


def paint(
    design: str, index: int, corners: np.ndarray
) -> tuple[np.ndarray, ...]:
    axis = (np.arange(TILE) + 0.5) * 2 / TILE - 1
    x, y = np.meshgrid(axis, -axis)
    # Signed perpendicular distance to the closest cut in panel coordinates.
    distance = np.full_like(x, np.inf)
    for (u, v), (du, dv) in zip(
        corners, np.roll(corners, -1, axis=0) - corners, strict=True
    ):
        edge = (du * (y - v) - dv * (x - u)) / np.hypot(du, dv)
        distance = np.minimum(distance, edge)
    seam = np.exp(-((distance / 0.038) ** 2))
    color = print_panel(design, index, x, y) * (1 - 0.52 * seam[..., None])
    # Small pressed dimples and the rounded lip beside the recessed join.
    grain = np.cos(128 * x) * np.cos(128 * y)
    height = 0.05 * grain - 1.6 * seam
    down, right = np.gradient(height)
    normals = unit(np.stack([-right, down, np.ones_like(x)], axis=-1))
    roughness = FINISH[design][1] + 0.22 * seam + 0.025 * grain
    metal = np.stack([np.ones_like(x), roughness, np.zeros_like(x)], axis=-1)
    return color, 127.5 * (normals + 1), 255 * metal


def panel(
    center: np.ndarray, outline: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project each ring onto the sphere and give the panel a UV chart."""
    # Adjacent polygons share the same spherical sampling along each edge.
    edges = np.linspace(
        outline,
        np.roll(outline, -1, axis=0),
        EDGE_STEPS,
        endpoint=False,
        axis=1,
    )
    border = unit(edges.reshape(-1, 3))
    count = len(border)
    # About 1 mm of relief on a size five ball. Support the narrow bevel
    # with three extra rings so the seam also reads in silhouette.
    rings = np.array([0.17, 0.34, 0.51, 0.68, 0.85, 0.94, 0.97, 0.99, 1])
    points = unit(center + rings[:, None, None] * (border - center))
    points[-3:] *= np.array([0.999, 0.994, 0.99])[:, None, None]
    vertices = np.vstack([center, points.reshape(-1, 3)])
    current = np.arange(1, len(vertices)).reshape(-1, count)
    following = np.roll(current, -1, axis=1)
    fan = np.stack(
        [np.zeros(count, dtype=int), current[0], following[0]], axis=1
    )
    a, b = current[:-1], following[:-1]
    c, d = current[1:], following[1:]
    strip = np.stack([a, c, d, a, d, b], axis=-1).reshape(-1, 3)
    # A small printed margin protects the chart at coarser mip levels.
    right = unit(outline[0] - center * (outline[0] @ center))
    basis = np.stack([right, np.cross(center, right)])
    uv = (vertices @ basis.T) / (vertices @ center)[:, None]
    return vertices, np.vstack([fan, strip]), 0.88 * uv / np.max(np.abs(uv))


def build(design: str, target: Path) -> None:
    centers = centres(design)
    # Facet normals are the junctions where three or more panels meet.
    hull = ConvexHull(centers)
    side = int(np.ceil(np.sqrt(len(centers))))
    maps = [
        np.zeros((side * TILE, side * TILE, 3), dtype=np.uint8)
        for _ in range(3)
    ]
    vertices, triangles, charts = [], [], []
    offset = 0
    for i, center in enumerate(unit(centers)):
        incident = (hull.simplices == i).any(axis=1)
        corners = np.unique(hull.equations[incident, :3].round(12), axis=0)
        right = unit(corners[0] - center * (corners[0] @ center))
        angles = np.arctan2(corners @ np.cross(center, right), corners @ right)
        points, faces, xy = panel(center, corners[angles.argsort()])
        row, col = divmod(i, side)
        charts.append(((xy + 1) / 2 + [col, side - 1 - row]) / side)
        vertices.append(points)
        triangles.append(offset + faces)
        offset += len(points)
        images = paint(design, i, xy[-len(corners) * EDGE_STEPS :: EDGE_STEPS])
        for atlas, tile in zip(maps, images, strict=True):
            atlas[
                row * TILE : (row + 1) * TILE, col * TILE : (col + 1) * TILE
            ] = tile.round()
    np.savez(
        target,
        vertices=np.vstack(vertices),
        faces=np.vstack(triangles),
        uv=np.vstack(charts),
        color=maps[0],
        normal=maps[1],
        roughness=maps[2][..., 1],
    )
