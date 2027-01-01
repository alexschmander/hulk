"""Common topology for the Blender builders."""

import numpy as np


def quads(rows: int, columns: int, *, wrap: bool = False) -> list:
    """Connect successive rows, optionally closing each ring at the seam."""
    faces = []
    for start in range(0, (rows - 1) * columns, columns):
        for i in range(columns if wrap else columns - 1):
            a = start + i
            b = start + (i + 1) % columns
            faces.append((a, b, b + columns, a + columns))
    return faces


def vertex_normals(
    points: np.ndarray, faces: list | np.ndarray, epsilon: float = 1e-9
) -> np.ndarray:
    """Area-weighted normals from face diagonals, including collapsed quads."""
    result = np.zeros_like(points)
    for face in faces:
        indices = list(face)
        p = points[indices]
        result[indices] += np.cross(p[2] - p[0], p[-1] - p[1])
    return result / np.maximum(np.linalg.norm(result, axis=1), epsilon)[:, None]
