"""Normal map for the straps and rolled hem of a team bib."""

import numpy as np


def folds() -> np.ndarray:
    """Differentiate the height in metres from the straps to the rolled hem."""
    v, u = np.mgrid[:256, :256] / 255
    height = 0.0008 * np.exp(-0.5 * ((v - 0.97) / 0.012) ** 2)
    for side in (-1, 1):
        for start, taper in ((0.31, 0.22), (0.41, 0.13)):
            ridge = (side * (u - 0.5) - start + taper * np.sin(1.7 * v)) / (
                0.035 + 0.055 * v
            )
            height += 0.0025 * (1 - v) * np.exp(-0.5 * ridge**2)
    down, right = np.gradient(height, 0.22 / 255, 0.17 / 255)
    normals = np.stack((-right, down, np.ones_like(u)), axis=-1)
    normals /= np.linalg.norm(normals, axis=-1, keepdims=True)
    pixels = np.rint(127.5 * (normals + 1)).astype(np.uint8)
    return np.tile(pixels, (1, 2, 1))
