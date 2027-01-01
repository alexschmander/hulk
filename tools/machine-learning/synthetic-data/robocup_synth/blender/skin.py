"""Skin textures: MakeHuman's CC0 photographs with hair colour painted in."""

from typing import TYPE_CHECKING

import bpy
import numpy as np

if TYPE_CHECKING:
    from .people import Figure

SIZE = 1024
TEXTURES = {
    "light1": "young_lightskinned_{}_diffuse",
    "light2": "young_lightskinned_{}_diffuse2",
    "light3": "young_lightskinned_{}_diffuse3",
    "mid1": "middleage_lightskinned_{}_diffuse",
    "mid2": "middleage_lightskinned_{}_diffuse2",
    "old1": "old_lightskinned_{}_diffuse",
    "tan1": "old_lightskinned_{}_diffuse2",
    "tan2": "middleage_lightskinned_{}_diffuse2",
    "dark1": "middleage_darkskinned_{}_diffuse",
    "dark2": "young_darkskinned_{}_diffuse",
}
HAIR = {  # sRGB
    "black": (0.085, 0.075, 0.07),
    "brown": (0.22, 0.15, 0.10),
    "blond": (0.55, 0.42, 0.26),
    "red": (0.42, 0.20, 0.10),
    "grey": (0.52, 0.50, 0.48),
}


def load(name: str) -> np.ndarray:
    """An sRGB image as rows from the bottom, like UV coordinates."""
    image = bpy.data.images.load(name)
    width, height = image.size
    pixels = np.empty(width * height * 4, np.float32)
    image.pixels.foreach_get(pixels)
    bpy.data.images.remove(image)
    pixels = pixels.reshape(height, width, 4)[..., :3]
    step = width // SIZE
    return pixels.reshape(SIZE, step, SIZE, step, 3).mean(axis=(1, 3))


def scalp(textures: str) -> np.ndarray:
    """Where hair grows, from the dark hair painted on one of the textures."""
    pixels = load(f"{textures}/young_darkskinned_male_diffuse.png")
    light = pixels.sum(axis=2) / 3
    mask = np.clip((0.21 - light) / 0.07, 0, 1)
    # Only the head's own island of the UV map.
    v, u = np.mgrid[0:SIZE, 0:SIZE] / SIZE
    return mask * (u > 0.63) * (v > 0.14)


def sample(image: np.ndarray, uv: np.ndarray) -> np.ndarray:
    x = np.clip((uv[:, 0] * SIZE).astype(int), 0, SIZE - 1)
    y = np.clip((uv[:, 1] * SIZE).astype(int), 0, SIZE - 1)
    return image[y, x]


def _positions(figure: "Figure") -> tuple[np.ndarray, np.ndarray]:
    """Rest position of every texel of the head."""
    source = figure.source
    mask = source.groups == "body"
    faces, corners = source.faces[mask], source.corners[mask]
    chin = float(figure.joint("neck03")[2]) - 0.06
    head = figure.points[faces][:, :, 2].min(axis=1) > chin
    faces, corners = faces[head], corners[head]
    result = np.zeros((SIZE, SIZE, 3), np.float32)
    known = np.zeros((SIZE, SIZE), bool)
    for order in ([0, 1, 2], [0, 2, 3]):
        for face, corner in zip(
            faces[:, order], corners[:, order], strict=True
        ):
            uv = source.uv[corner] * SIZE - 0.5
            lo = np.floor(uv.min(axis=0)).astype(int) - 1
            hi = np.ceil(uv.max(axis=0)).astype(int) + 2
            lo, hi = np.clip(lo, 0, SIZE), np.clip(hi, 0, SIZE)
            y, x = np.mgrid[lo[1] : hi[1], lo[0] : hi[0]]
            basis = np.stack((uv[1] - uv[0], uv[2] - uv[0]), axis=1)
            if abs(np.linalg.det(basis)) < 1e-9:
                continue
            local = np.stack((x - uv[0, 0], y - uv[0, 1])).reshape(2, -1)
            b, c = np.linalg.solve(basis, local)
            inside = (b > -0.15) & (c > -0.15) & (b + c < 1.15)
            p = figure.points[face]
            spot = p[0] + np.outer(b, p[1] - p[0]) + np.outer(c, p[2] - p[0])
            rows, columns = y.ravel()[inside], x.ravel()[inside]
            result[rows, columns] = spot[inside]
            known[rows, columns] = True
    return result, known


def paint(
    figure: "Figure", textures: str, rng: np.random.Generator
) -> np.ndarray:
    """The person's skin with brows, beard and scalp in the hair colour."""
    person = figure.person
    sex = "male" if person.male > 0.5 else "female"
    name = TEXTURES[person.skin].format(sex)
    pixels = load(f"{textures}/{name}.png") * person.tone
    if person.skin.startswith("tan"):
        pixels = pixels * np.array([0.88, 0.89, 0.90])
    color = np.array(HAIR[person.hair_color])
    grain = rng.normal(0, 1, (SIZE, SIZE, 1))
    hair = color * (1 + 0.18 * grain)
    cover = np.zeros((SIZE, SIZE))
    mask = scalp(textures)
    density = {"bald": 0.12, "buzz": 0.80}.get(person.hair, 0.95)
    cover = np.maximum(cover, mask * density)
    # The photographs shade the scalp; even that out where it stays bare.
    place, known = _positions(figure)
    eyes = {s: figure.joint(f"eye.{s}") for s in ("L", "R")}
    for eye in eyes.values():
        across = (place[..., 0] - eye[0]) * np.sign(eye[0])
        middle = eye[2] + 0.016 + 0.006 * np.cos((across - 0.004) / 0.013)
        height = np.abs(place[..., 2] - middle)
        width = 0.0052 * np.clip(1.15 - np.abs(across) / 0.027, 0, 1)
        brow = np.clip((width - height) / 0.0035, 0, 1)
        brow *= known & (place[..., 1] > eye[1] - 0.012)
        cover = np.maximum(cover, brow * 0.8)
    if person.beard:
        mouth = figure.joint("jaw")
        lips = figure.joint("oris05") if "oris05" in figure.rig.index else mouth
        z, y, x = place[..., 2], place[..., 1], np.abs(place[..., 0])
        top = lips[2] - 0.004 + np.clip(x - 0.035, 0, 0.05) * 1.1
        jaw = np.clip((top - z) / 0.018, 0, 1) * np.clip(
            (z - lips[2] + 0.085) / 0.012, 0, 1
        )
        jaw *= np.clip((y - mouth[1] - 0.004) / 0.015, 0, 1)
        moustache = (
            np.clip((lips[2] + 0.024 - z) / 0.008, 0, 1)
            * np.clip((0.036 - x) / 0.014, 0, 1)
            * (y > lips[1] - 0.03)
        )
        lip = np.hypot(x / 0.027, (z - lips[2] - 0.001) / 0.010)
        bare = np.clip((lip - 0.85) / 0.4, 0, 1)
        jaw = np.maximum(jaw, moustache) * bare * known
        cover = np.maximum(cover, jaw * person.beard)
    cover = np.clip(cover * (1 + 0.25 * grain[..., 0] * (cover < 0.95)), 0, 1)
    return np.clip(
        pixels * (1 - cover[..., None]) + hair * cover[..., None], 0, 1
    )
