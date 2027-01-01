"""Footwear for the people of people.py, one style per asset.

Every asset is a right shoe on one last: toes at +Y, the ankle above the
origin, the sole on Z = 0, 0.30 m long. The wardrobe mirrors, bends and
paints it. The meshes are "far" (reduced) and "near". The texture map is an
atlas with these rows (V from the bottom):

0.45-1.00  upper: around from the heel over the outer side, seam to collar
0.28-0.42  side wall of the sole, same direction
0.00-0.25  four cells: laces, tongue, lining, tread
"""

from dataclasses import dataclass

import bpy
import numpy as np

from .mesh import quads

AROUND = 72
RINGS = 14


@dataclass(frozen=True)
class Style:
    heel: float  # Thickness of the sole under heel and ball.
    ball: float
    flare: float  # How far the sole stands out.
    collar: tuple[float, float, float]  # Height at the back, side, front.
    toe: float  # Height of the toe box.
    round: float  # Exponent of the upper's section; small is boxy.
    laces: int = 5
    tongue: float = 0.020  # Height above the collar.
    spring: float = 0.008  # Lift of the toe.
    waist: float = 0.0  # Narrower sole under the arch.
    block: float = 0.0  # Depth of the step in front of a separate heel.
    lugs: float = 0.0
    foot: bool = False  # The shape of a foot, without a shoe.


STYLES = {
    "shoe_runner": Style(
        0.033, 0.024, 0.007, (0.108, 0.082, 0.092), 0.060, 0.75,
        spring=0.016, tongue=0.024, waist=0.003,
    ),
    "shoe_trainer": Style(
        0.027, 0.020, 0.005, (0.102, 0.078, 0.090), 0.058, 0.70,
        spring=0.010,
    ),
    "shoe_court": Style(
        0.027, 0.025, 0.004, (0.098, 0.078, 0.090), 0.062, 0.62,
        laces=6, spring=0.005,
    ),
    "shoe_canvas": Style(
        0.022, 0.021, 0.003, (0.092, 0.072, 0.084), 0.054, 0.66,
        laces=6, spring=0.004, tongue=0.014,
    ),
    "shoe_boot": Style(
        0.032, 0.024, 0.006, (0.148, 0.138, 0.142), 0.066, 0.66,
        laces=7, spring=0.009, tongue=0.018, block=0.008, lugs=0.004,
    ),
    "shoe_leather": Style(
        0.027, 0.012, 0.003, (0.094, 0.074, 0.086), 0.050, 0.72,
        laces=4, spring=0.007, tongue=0.008, waist=0.004, block=0.015,
    ),
    "shoe_knit": Style(
        0.030, 0.022, 0.006, (0.112, 0.096, 0.108), 0.054, 0.78,
        laces=0, spring=0.013, tongue=0.0, waist=0.003,
    ),
    "shoe_sock": Style(
        0.004, 0.004, -0.003, (0.112, 0.108, 0.100), 0.034, 0.95,
        laces=0, spring=0.001, tongue=0.0, waist=0.003, foot=True,
    ),
}  # fmt: skip


# Clockwise from the heel over the outer (+X) side: s, x, y.
OUTLINE = np.array(
    [
        (0.00, 0.000, -0.082), (0.06, 0.024, -0.072), (0.12, 0.033, -0.045),
        (0.22, 0.035, 0.010), (0.32, 0.042, 0.070), (0.40, 0.048, 0.122),
        (0.46, 0.043, 0.168), (0.51, 0.025, 0.203), (0.555, -0.004, 0.217),
        (0.60, -0.030, 0.203), (0.65, -0.044, 0.168), (0.71, -0.047, 0.128),
        (0.78, -0.035, 0.070), (0.86, -0.029, 0.015), (0.93, -0.031, -0.045),
        (0.97, -0.022, -0.073),
    ]
)  # fmt: skip
# Toes end in a slanted front, longest at the big toe, and the heel is round.
FOOT = np.array(
    [
        (0.00, 0.000, -0.074), (0.06, 0.018, -0.068), (0.12, 0.029, -0.044),
        (0.22, 0.030, 0.010), (0.32, 0.038, 0.070), (0.40, 0.045, 0.118),
        (0.46, 0.043, 0.152), (0.51, 0.027, 0.178), (0.555, 0.000, 0.193),
        (0.60, -0.026, 0.193), (0.65, -0.041, 0.168), (0.71, -0.041, 0.124),
        (0.78, -0.030, 0.070), (0.86, -0.025, 0.015), (0.93, -0.028, -0.044),
        (0.97, -0.017, -0.068),
    ]
)  # fmt: skip
# The collar and the throat for the laces: s, x, y, height factor.
OPENING = np.array(
    [
        (0.00, 0.000, -0.066, 0), (0.06, 0.024, -0.056, 0.15),
        (0.12, 0.037, -0.025, 0.8), (0.22, 0.036, 0.010, 1.2),
        (0.32, 0.026, 0.040, 2.0), (0.40, 0.021, 0.066, 2.5),
        (0.46, 0.017, 0.084, 2.8), (0.51, 0.009, 0.096, 3.0),
        (0.555, -0.001, 0.099, 3.0), (0.60, -0.010, 0.096, 3.0),
        (0.65, -0.018, 0.084, 2.8), (0.71, -0.022, 0.066, 2.5),
        (0.78, -0.026, 0.040, 2.0), (0.86, -0.034, 0.010, 1.2),
        (0.93, -0.034, -0.025, 0.8), (0.97, -0.022, -0.056, 0.15),
    ]
)  # fmt: skip
# A sock closes around the ankle.
ANKLE = np.array(
    [
        (0.00, 0.000, -0.061, 0), (0.06, 0.017, -0.056, 0.1),
        (0.12, 0.030, -0.034, 0.5), (0.22, 0.034, -0.008, 1.0),
        (0.32, 0.031, 0.018, 1.3), (0.40, 0.022, 0.036, 1.7),
        (0.46, 0.013, 0.044, 1.9), (0.51, 0.005, 0.047, 2.0),
        (0.555, -0.002, 0.048, 2.0), (0.60, -0.009, 0.046, 2.0),
        (0.65, -0.016, 0.042, 1.9), (0.71, -0.024, 0.034, 1.7),
        (0.78, -0.031, 0.018, 1.3), (0.86, -0.034, -0.008, 1.0),
        (0.93, -0.030, -0.034, 0.5), (0.97, -0.017, -0.056, 0.1),
    ]
)  # fmt: skip


def _periodic(
    s: np.ndarray, keys: np.ndarray, values: np.ndarray
) -> np.ndarray:
    """Smooth closed curve (cubic Hermite with central slopes)."""
    keys = np.r_[keys[-2:] - 1, keys, keys[:2] + 1]
    values = np.r_[values[-2:], values, values[:2]]
    slope = np.gradient(values, keys)
    i = np.clip(np.searchsorted(keys, s, side="right") - 1, 0, len(keys) - 2)
    width = keys[i + 1] - keys[i]
    t = (s - keys[i]) / width
    return (
        (2 * t**3 - 3 * t**2 + 1) * values[i]
        + (t**3 - 2 * t**2 + t) * width * slope[i]
        + (3 * t**2 - 2 * t**3) * values[i + 1]
        + (t**3 - t**2) * width * slope[i + 1]
    )


class Mesh:
    def __init__(self) -> None:
        self.points: list = []
        self.faces: list = []
        self.uv: list = []

    def grid(
        self, points: np.ndarray, uv: np.ndarray, *, flip: bool = False
    ) -> None:
        """A quad grid; its last column repeats the first where it closes."""
        rows, columns = points.shape[:2]
        start = len(self.points)
        self.points += points.reshape(-1, 3).tolist()
        flat = uv.reshape(-1, 2)
        for face in quads(rows, columns):
            if flip:
                face = face[::-1]
            self.faces.append([start + k for k in face])
            self.uv += [flat[k].tolist() for k in face]

    def cell(
        self, points: np.ndarray, cell: int, *, flip: bool = False
    ) -> None:
        rows, columns = points.shape[:2]
        u, v = np.meshgrid(np.linspace(0, 1, columns), np.linspace(0, 1, rows))
        uv = np.stack(((cell + 0.06 + 0.88 * u) / 4, 0.015 + 0.22 * v), axis=2)
        self.grid(points, uv, flip=flip)


def _sole_height(style: Style, y: np.ndarray) -> np.ndarray:
    """Upper side of the sole along the foot, above its lower side."""
    return np.interp(
        y, [-0.06, 0.03, 0.11, 0.22], [style.heel] * 2 + [style.ball] * 2
    )


def _lift(style: Style, y: np.ndarray) -> np.ndarray:
    toe = np.clip((y - 0.125) / 0.09, 0, 1) ** 2 * style.spring
    return toe + np.clip((-0.055 - y) / 0.03, 0, 1) ** 2 * style.spring * 0.3


def _outline(
    style: Style, s: np.ndarray, out: float, waist: float
) -> np.ndarray:
    line = FOOT if style.foot else OUTLINE
    x, y = (_periodic(s, line[:, 0], line[:, k]) for k in (1, 2))
    x = x - np.sign(x) * waist * np.exp(-(((y - 0.03) / 0.04) ** 2))
    middle = np.clip(y, -0.045, 0.165)
    way = np.stack((x, y - middle), axis=1)
    way /= np.linalg.norm(way, axis=1)[:, None]
    return np.stack((x, y), axis=1) + way * out


def _upper(
    style: Style, s: np.ndarray, t: np.ndarray, out: float = 0
) -> np.ndarray:
    """Surface of the upper: s around, t from the sole (0) to the collar (1)."""
    base = _outline(style, s, -0.003, 0)
    # The quarters stand upright around the ankle.
    base[:, 0] += (
        np.sign(base[:, 0])
        * 0.007
        * np.exp(-(((base[:, 1] - 0.008) / 0.035) ** 2))
    )
    opening = ANKLE if style.foot else OPENING
    top_x, top_y, factor = (
        _periodic(s, opening[:, 0], opening[:, k]) for k in (1, 2, 3)
    )
    back, side, front = style.collar
    throat = style.toe + 0.010
    height = np.interp(
        factor, [0, 1, 2, 3], [back, side, (front + side) / 2, throat]
    )
    foot_z = _sole_height(style, base[:, 1]) + _lift(style, base[:, 1]) - 0.004
    toe = np.clip((base[:, 1] - 0.10) / 0.10, 0, 1)
    angle = t * np.pi / 2
    flat = 1 - np.sin(angle) ** (1.9 - 0.5 * toe)
    # The toe box rises steeply, the quarters lean in evenly.
    rise = np.sin(angle) ** (style.round - 0.12 * toe)
    if style.foot:
        # Round toes, then an even slope up the instep.
        way = 1 - flat
        round_toes = np.sqrt(1 - (1 - np.clip(way / 0.13, 0, 1)) ** 2)
        instep = 0.27 * round_toes + 0.73 * way**1.25
        front = np.clip((base[:, 1] - 0.03) / 0.07, 0, 1)
        rise = rise + (instep - rise) * front
    bulge = np.sin(np.pi * np.clip(t, 0, 1)) * (0.006 + 0.004 * toe)
    xy = np.stack((top_x, top_y), axis=1)
    delta = base - xy
    outward = delta / np.maximum(np.linalg.norm(delta, axis=1), 1e-6)[:, None]
    result = np.empty((len(s), 3))
    result[:, :2] = (
        xy + delta * flat[:, None] + outward * (bulge + out)[:, None]
    )
    result[:, 2] = foot_z + (height - foot_z) * rise + out * np.clip(t, 0, 1)
    return result


def _tube(path: np.ndarray, radius: float) -> np.ndarray:
    rows = []
    for i, spot in enumerate(path):
        way = path[min(i + 1, len(path) - 1)] - path[max(i - 1, 0)]
        way /= np.linalg.norm(way)
        up = np.array([0, 0.35, 1.0])
        up -= way * (up @ way)
        up /= np.linalg.norm(up)
        side = np.cross(way, up)
        rows.append(
            [
                spot + radius * (np.cos(a) * side + 0.55 * np.sin(a) * up)
                for a in np.linspace(0, 2 * np.pi, 7)
            ]
        )
    return np.array(rows)


def _model(style: Style) -> Mesh:
    mesh = Mesh()
    s = np.linspace(0, 1, AROUND + 1)
    rows = np.linspace(0, 1, RINGS)
    upper = np.array([_upper(style, s, np.full(len(s), t)) for t in rows])
    upper[:, -1] = upper[:, 0]
    u, v = np.meshgrid(s, 0.46 + 0.53 * rows)
    mesh.grid(upper, np.stack((u, v), axis=2))
    # Padded rim and the lining that disappears around the ankle.
    centre = np.array([0, -0.012])
    rim = []
    for inward, drop in (
        (0.0015, -0.002),
        (0.004, -0.001),
        (0.006, 0.006),
        (0.008, 0.022),
    ):
        ring = upper[-1].copy()
        delta = ring[:, :2] - np.stack(
            (0 * s, np.clip(ring[:, 1], centre[1], 0.07)), axis=1
        )
        delta /= np.maximum(np.linalg.norm(delta, axis=1), 1e-6)[:, None]
        ring[:, :2] -= delta * inward
        ring[:, 2] -= drop
        rim.append(ring)
    mesh.cell(np.array([upper[-1], *rim]), 2)
    _sole(mesh, style, s)
    if style.tongue:
        _tongue(mesh, style)
    if style.laces:
        _laces(mesh, style)
    return mesh


def _sole(mesh: Mesh, style: Style, s: np.ndarray) -> None:
    profile = (  # Share of the height, and of the flare.
        [
            (0.0, 0.35),
            (0.06, 0.75),
            (0.25, 1.0),
            (0.6, 0.9),
            (0.92, 0.75),
            (1.0, 0.4),
        ]
    )
    rings = []
    for share, out in profile:
        ring = _outline(style, s, -0.001 + style.flare * out, style.waist)
        y = ring[:, 1]
        thick = _sole_height(style, y)
        low = _lift(style, y)
        if style.block:
            arch = np.clip((y + 0.022) / 0.006, 0, 1) * np.clip(
                (0.085 - y) / 0.05, 0, 1
            )
            low = low + arch * style.block
            thick = thick - arch * style.block
        z = low + thick * share
        if style.lugs and share < 0.1:
            z = z + style.lugs * (np.arange(len(s)) % 4 < 2) * (share < 0.05)
        rings.append(np.c_[ring, z])
    rings = np.array(rings)
    rings[:, -1] = rings[:, 0]
    u, v = np.meshgrid(s, 0.285 + 0.13 * np.array([p[0] for p in profile]))
    mesh.grid(rings, np.stack((u, v), axis=2))
    # Top edge of the sole up to the upper, and the tread below.
    inner = _outline(style, s, -0.008, style.waist)
    top = np.c_[
        inner,
        _sole_height(style, inner[:, 1]) + _lift(style, inner[:, 1]) - 0.001,
    ]
    top[-1] = top[0]
    strip = np.array([rings[-1], top])
    mesh.grid(strip, np.stack((u[-2:], np.full((2, len(s)), 0.414)), axis=2))
    half = AROUND // 2
    left, right = rings[0][: half + 1], rings[0][::-1][: half + 1]
    span = np.linspace(0, 1, 5)
    tread = np.array([left + (right - left) * k for k in span])
    mesh.cell(tread, 3)


def _tongue(mesh: Mesh, style: Style) -> None:
    front = style.toe + 0.007
    ys = np.linspace(0.106, 0.036, 9)
    top = style.collar[2] + style.tongue
    zs = front + (top - front) * np.linspace(0, 1, 9) ** 1.25
    ys[-3:] -= np.array([0.000, 0.001, 0.003])
    wide = np.interp(
        np.linspace(0, 1, 9), [0, 0.3, 0.9, 1], [0.013, 0.025, 0.031, 0.027]
    )
    across = np.linspace(-1, 1, 9)
    outer = np.array(
        [
            [[w * a, y - 0.010 * a**2, z - 0.007 * a**2] for a in across]
            for y, z, w in zip(ys, zs, wide, strict=True)
        ]
    )
    inner = outer - np.array([0, 0.005, 0.004])
    mesh.cell(np.concatenate((outer, inner[::-1])), 1, flip=True)


def _laces(mesh: Mesh, style: Style) -> None:
    """Bars across the throat, with crossing diagonals between them."""
    tops = np.linspace(0.485, 0.27, style.laces)
    ends = []
    for key in tops:
        sides = []
        for s in (key, 1.11 - key):
            spot = _upper(style, np.array([s]), np.array([0.965]), 0.0035)[0]
            sides.append(spot)
        ends.append(sides)
    arch = np.linspace(0, 1, 9)

    def span(a: np.ndarray, b: np.ndarray, lift: float) -> np.ndarray:
        path = a + (b - a) * arch[:, None]
        path[:, 2] += lift * np.sin(np.pi * arch) ** 0.7
        path[:, 1] += 0.5 * lift * np.sin(np.pi * arch)
        path[[0, -1], 2] -= 0.003
        return path

    for i, (outer, inner) in enumerate(ends):
        mesh.cell(_tube(span(outer, inner, 0.0065), 0.0036), 0, flip=True)
        if i:
            low_outer, low_inner = ends[i - 1]
            mesh.cell(
                _tube(span(low_outer, inner, 0.0085), 0.0030), 0, flip=True
            )
            mesh.cell(
                _tube(span(low_inner, outer, 0.0095), 0.0030), 0, flip=True
            )
    # A bow: two loops and two ends.
    knot = (ends[-1][0] + ends[-1][1]) / 2 + np.array([0, 0.006, 0.010])
    turn = np.linspace(0, 1, 13)
    for sign in (-1, 1):
        loop = knot + np.stack(
            (
                sign * 0.036 * np.sin(np.pi * turn),
                0.030 * turn * (1 - turn) * 4 * 0.6
                + 0.008 * np.sin(2 * np.pi * turn),
                -0.018 * np.sin(np.pi * turn) ** 2,
            ),
            axis=1,
        )
        mesh.cell(_tube(loop, 0.0028), 0, flip=True)
        end = knot + np.stack(
            (sign * 0.024 * turn, 0.040 * turn, 0.002 - 0.028 * turn**1.5),
            axis=1,
        )
        mesh.cell(_tube(end, 0.0028), 0, flip=True)


def build(asset_id: str) -> None:
    mesh = _model(STYLES[asset_id])
    points = np.array(mesh.points)
    points[:, 2] -= points[:, 2].min()
    data = bpy.data.meshes.new("near")
    data.from_pydata(points.tolist(), [], mesh.faces)
    layer = data.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", np.array(mesh.uv, np.float32).ravel())
    material = bpy.data.materials.new("shoe")
    material.use_nodes = True
    material.node_tree.nodes["Principled BSDF"].inputs[
        "Roughness"
    ].default_value = 0.7
    data.materials.append(material)
    obj = bpy.data.objects.new("near", data)
    bpy.context.collection.objects.link(obj)
    weld = obj.modifiers.new("weld", "WELD")
    weld.merge_threshold = 1e-5
    data.shade_smooth()
    far = obj.copy()
    far.data = data.copy()
    far.name = far.data.name = "far"
    bpy.context.collection.objects.link(far)
    fewer = far.modifiers.new("fewer", "DECIMATE")
    fewer.ratio = 420 / sum(len(p.vertices) - 2 for p in data.polygons)
    for each in (obj, far):
        creases = each.modifiers.new("creases", "EDGE_SPLIT")
        creases.split_angle = np.radians(55)
