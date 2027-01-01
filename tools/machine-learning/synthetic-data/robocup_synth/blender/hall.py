"""Hall modules on a 4 m grid.

Walls, windows and gates are 4 m wide and 4 m high, stand on Z=0 and face +Y
with their inner face at Y=0. Roof parts face down and lie at Z=0. Beams and
ducts run 4 m along X.
"""

import math
from itertools import pairwise

import numpy as np

from .mesh import quads
from .solids import INK, NAVY, PAPER, RED, Builder, Canvas, panel, surface

ALU, STEEL = (0.60, 0.61, 0.62), (0.42, 0.43, 0.44)
BLACK, DARK = (0.014, 0.015, 0.017), (0.045, 0.048, 0.052)


def _masonry(b: Builder) -> None:
    # Painted masonry. The joints are drawn: relief is invisible from 8 m.
    canvas = Canvas(1.0, (0.34, 0.325, 0.285))
    rng = np.random.default_rng(3)
    for row in range(16):
        for i in range(9):
            left = i * 0.125 - 0.0625 * (row % 2)
            tone = float(rng.uniform(0.93, 1.05))
            canvas.rect(
                left + 0.0015,
                row * 0.0625 + 0.0015,
                left + 0.1235,
                (row + 1) * 0.0625 - 0.0015,
                (0.55 * tone, 0.53 * tone, 0.47 * tone),
            )
    skin = surface(
        "art",
        PAPER,
        0.8,
        dirt=0.10,
        scale=0.8,
        grain=0.3,
        grain_scale=120,
        image=canvas.image("blocks", 512),
    )
    b.picture(panel(2, (0, 0), (0, 4)), skin)


def _concrete(b: Builder) -> None:
    skin = surface(
        "skin",
        (0.36, 0.34, 0.305),
        0.85,
        dirt=0.28,
        scale=0.7,
        grain=0.5,
        grain_scale=60,
    )
    joint = surface("joint", (0.12, 0.115, 0.105), 0.9)
    b.box((3.97, 0.08, 3.97), (0, -0.04, 2), skin, skip="-y")
    b.box((4.0, 0.02, 4.0), (0, -0.05, 2), joint, skip="-y")
    for x in (-1.5, -0.5, 0.5, 1.5):
        for z in (0.7, 2.0, 3.3):
            b.lathe(
                [(0.03, 0.0), (0.024, -0.02), (0.0, -0.02)],
                (0, 0, 0),
                joint,
                8,
            )
            for i in range(len(b.vertices) - 24, len(b.vertices)):
                p = b.vertices[i]
                b.vertices[i] = type(p)((p.x + x, p.z + 0.002, p.y + z))


def wall(b: Builder, kind: str) -> None:
    """One wall field. Joints at its edges hide the repeat."""
    if kind == "panel":
        skin = surface(
            "skin", (0.50, 0.51, 0.50), 0.55, 0.1, dirt=0.10, scale=0.8
        )
        joint = surface("joint", (0.10, 0.10, 0.10), 0.7)
        for z in (0.0, 1.0, 2.0, 3.0):
            b.box((3.985, 0.06, 0.985), (0, -0.03, z + 0.5), skin, skip="-y")
        b.box((4.0, 0.02, 4.0), (0, -0.05, 2), joint, skip="-y")
        for z in np.arange(0.1, 4, 0.2):
            b.box((3.985, 0.006, 0.02), (0, 0.001, z), skin, skip="-y")
    elif kind == "concrete":
        _concrete(b)
    elif kind == "white":
        skin = surface(
            "skin",
            (0.74, 0.74, 0.72),
            0.7,
            dirt=0.07,
            scale=0.6,
            grain=0.15,
            grain_scale=90,
        )
        joint = surface("joint", (0.50, 0.50, 0.49), 0.8)
        for x in (-1.0, 1.0):
            b.box((1.994, 0.05, 3.99), (x, -0.025, 2), skin, skip="-y")
        b.box((4.0, 0.02, 4.0), (0, -0.04, 2), joint, skip="-y")
    elif kind == "block":
        _masonry(b)
    else:
        # Tent sheet between two aluminium posts, with folds and a hem.
        skin = surface("skin", (0.72, 0.73, 0.74), 0.5, dirt=0.06, scale=0.7)
        fold = lambda u, v: (
            0.016
            * math.sin(u * 25 + 1.5 * math.sin(v * 3))
            * math.sin(math.pi * u)
            - 0.03 * math.sin(math.pi * u) * math.sin(math.pi * v)
        )
        b.picture(
            panel(2, (0, 0), (0, 4)),
            skin,
            grid=(28, 6),
            shape=fold,
        )
        seam = surface("seam", (0.52, 0.53, 0.55), 0.5)
        for x in (-1.0, 1.0):
            b.box((0.03, 0.004, 4.0), (x, 0.008, 2), seam, skip="-y")


def base(b: Builder, kind: str) -> None:
    """What sits on the foot of a wall: skirting, sockets, stains, rails."""
    dark = surface("dark", (0.06, 0.062, 0.065), 0.6, dirt=0.3, scuffs=0.4)
    pale, metal = (
        surface("pale", (0.68, 0.68, 0.66), 0.5),
        surface("metal", STEEL, 0.4, 0.8, dirt=0.3),
    )
    b.box((4.0, 0.02, 0.14), (0, 0.01, 0.07), dark, skip="-y -z")
    if kind == "service":
        b.box((0.60, 0.16, 0.80), (-1.1, 0.08, 1.45), pale)
        b.box((0.03, 0.02, 0.10), (-0.85, 0.17, 1.45), dark)
        b.box((0.30, 0.10, 0.40), (-0.45, 0.05, 1.35), metal)
        b.tube([(-1.1, 0.05, 1.85), (-1.1, 0.05, 4.0)], 0.025, metal, 7)
        b.tube(
            [(-0.45, 0.04, 1.55), (-0.45, 0.04, 3.0), (1.95, 0.04, 3.0)],
            0.018,
            metal,
            6,
        )
        b.box((0.08, 0.05, 0.14), (0.9, 0.025, 1.1), pale)
        b.box((0.16, 0.012, 0.16), (0.9, 0.012, 1.6), surface("red", RED, 0.4))
        b.box((0.28, 0.20, 0.72), (1.5, 0.10, 1.0), surface("red", RED, 0.35))
    else:
        b.box(
            (3.9, 0.03, 0.16),
            (0, 0.03, 0.95),
            surface("rail", (0.30, 0.20, 0.11), 0.5, dirt=0.3, scuffs=0.3),
        )


def door(b: Builder) -> None:
    """Double emergency door with a lit exit sign."""
    leaf = surface("leaf", (0.10, 0.16, 0.24), 0.45, dirt=0.15, scuffs=0.15)
    frame, metal = (
        surface("frame", (0.30, 0.31, 0.32), 0.5),
        surface("metal", ALU, 0.3, 0.9),
    )
    glass = surface("glass", (0.02, 0.025, 0.03), 0.06)
    for x in (-1.05, 1.05):
        b.box((0.10, 0.10, 2.30), (x, 0.05, 1.15), frame)
    b.box((2.20, 0.10, 0.10), (0, 0.05, 2.30), frame)
    for side in (-1, 1):
        x = side * 0.50
        b.box((0.99, 0.05, 2.23), (x, 0.03, 1.12), leaf, skip="-y")
        b.box((0.20, 0.012, 0.72), (x + side * 0.18, 0.056, 1.62), glass)
        b.box((0.72, 0.05, 0.05), (x, 0.10, 1.04), metal)
        for e in (-0.33, 0.33):
            b.box((0.05, 0.06, 0.09), (x + e, 0.07, 1.04), metal)
        b.box((0.80, 0.006, 0.20), (x, 0.058, 0.16), metal)
    canvas = Canvas(2.0, (0.0, 0.30, 0.10))
    canvas.polygon(
        [
            (1.10, 0.38),
            (1.45, 0.38),
            (1.45, 0.22),
            (1.80, 0.5),
            (1.45, 0.78),
            (1.45, 0.62),
            (1.10, 0.62),
        ],
        PAPER,
    )
    canvas.rect(0.25, 0.15, 0.62, 0.85, PAPER)
    canvas.disc((0.90, 0.74), 0.09, PAPER)
    canvas.polygon(
        [
            (0.80, 0.62),
            (0.98, 0.60),
            (0.94, 0.40),
            (1.02, 0.15),
            (0.93, 0.15),
            (0.86, 0.36),
            (0.74, 0.16),
            (0.66, 0.20),
            (0.80, 0.44),
        ],
        PAPER,
    )
    sign = surface("art", PAPER, 0.3, dirt=0.0, image=canvas.image("exit", 96))
    b.box((0.42, 0.05, 0.22), (0, 0.05, 2.56), frame, skip="+y")
    b.picture(
        panel(0.2, (0.076, 2.46), (0.076, 2.66)),
        sign,
    )


def gate(b: Builder, closed: bool) -> None:  # noqa: FBT001
    """Roller gate, 3.6 x 3.8 m. The open one is only a frame."""
    frame, slat = (
        surface("frame", (0.09, 0.095, 0.10), 0.5, 0.4, dirt=0.3),
        surface("slat", (0.38, 0.40, 0.42), 0.45, 0.5, dirt=0.2, scuffs=0.2),
    )
    hazard = surface("hazard", (0.70, 0.42, 0.01), 0.5, scuffs=0.3)
    for x in (-1.9, 1.9):
        b.box((0.20, 0.16, 4.0), (x, 0.02, 2.0), frame)
        b.box((0.21, 0.17, 1.1), (x, 0.021, 0.55), hazard)
    b.box((4.0, 0.34, 0.36), (0, 0.10, 3.82), frame)
    if closed:
        for z in np.arange(0.06, 3.64, 0.12):
            b.box((3.62, 0.03, 0.112), (0, 0, z), slat, skip="-y")
        # Behind the joints, or daylight falls through them.
        b.box((3.62, 0.008, 3.64), (0, -0.01, 1.82), slat, skip="-y")
        b.box((3.62, 0.05, 0.10), (0, 0.005, 0.05), frame)
    else:
        for z in np.arange(3.30, 3.64, 0.12):
            b.box((3.62, 0.03, 0.112), (0, 0, z), slat)
        b.box((3.62, 0.05, 0.08), (0, 0, 3.22), hazard)


def window(b: Builder, kind: str) -> None:
    """Glazing with real openings; the daylight behind is another mesh."""
    color = (0.11, 0.115, 0.12) if kind != "band" else (0.62, 0.62, 0.61)
    frame = surface("frame", color, 0.45, 0.3, dirt=0.15)
    if kind == "band":
        fill = surface("fill", (0.62, 0.62, 0.60), 0.7, dirt=0.08, scale=0.7)
        low, high, columns, rows = 1.2, 3.4, 4, 1
        b.box((4.0, 0.06, low), (0, -0.03, low / 2), fill, skip="-y")
        b.box(
            (4.0, 0.06, 4 - high), (0, -0.03, (4 + high) / 2), fill, skip="-y"
        )
        b.box((4.0, 0.22, 0.03), (0, 0.07, low), frame)
    else:
        low, high, columns, rows = 0.0, 4.0, 2, 2
    for x in np.linspace(-2, 2, columns + 1):
        b.box(
            (0.07, 0.14, high - low),
            (x * 0.9825, -0.02, (low + high) / 2),
            frame,
        )
    for z in np.linspace(low, high, rows + 1):
        b.box(
            (4.0, 0.12, 0.06),
            (0, -0.02, low + 0.03 + (z - low) * (1 - 0.06 / (high - low))),
            frame,
        )


def roof(b: Builder, kind: str) -> None:
    """The underside of one roof field, 4 x 4 m."""
    if kind in ("dark", "white"):
        tone = (0.055, 0.058, 0.062) if kind == "dark" else (0.62, 0.62, 0.60)
        sheet = surface("sheet", tone, 0.55, 0.2, dirt=0.2, scale=0.8)
        steel = surface(
            "steel",
            (0.10, 0.105, 0.11) if kind == "dark" else (0.55, 0.55, 0.54),
            0.5,
            0.3,
            dirt=0.2,
        )
        for i in range(16):
            y = -2 + i * 0.25
            profile = [
                (y, 0.0),
                (y + 0.10, 0.0),
                (y + 0.14, 0.09),
                (y + 0.21, 0.09),
                (y + 0.25, 0.0),
            ]
            for (y0, z0), (y1, z1) in pairwise(profile):
                b.add(
                    panel(-2, (y0, z0), (y1, z1)),
                    [(3, 2, 1, 0)],
                    sheet,
                )
        for x in (-1.0, 1.0):
            b.box((0.09, 4.0, 0.16), (x, 0, -0.08), steel, skip="+z")
    elif kind == "grid":
        tile = surface(
            "tile",
            (0.76, 0.76, 0.74),
            0.9,
            dirt=0.08,
            scale=1.2,
            grain=0.12,
            grain_scale=80,
        )
        rail = surface("rail", (0.74, 0.74, 0.73), 0.5)
        b.add(
            panel(-2, (-2, 0.012), (2, 0.012)),
            [(3, 2, 1, 0)],
            tile,
        )
        for i in range(5):
            b.box((0.03, 4.0, 0.012), (-2 + i, 0, 0.006), rail, skip="+z")
            b.box((4.0, 0.03, 0.012), (0, -2 + i, 0.006), rail, skip="+z")
    else:
        # Tent membrane: it sags between the beams at X = -2 and X = 2.
        sheet = surface("sheet", (0.74, 0.75, 0.76), 0.45, dirt=0.06, scale=0.8)
        sag = lambda u, v: (
            0.05 * math.sin(math.pi * u)
            + 0.006 * math.sin(v * 21 + 3 * u) * math.sin(math.pi * u)
        )
        b.picture(
            panel(-2, (2, 0), (-2, 0)),
            sheet,
            grid=(12, 12),
            shape=sag,
        )


def truss(b: Builder, kind: str) -> None:
    """4 m of lattice girder. Z=0 is its upper edge."""
    if kind == "event":
        metal = surface("metal", ALU, 0.3, 0.9, dirt=0.2, scale=5)
        half, sides = 0.13, 7
        corners = [(-half, 0), (half, 0), (half, -2 * half), (-half, -2 * half)]
        for y, z in corners:
            b.tube([(-2, y, z), (2, y, z)], 0.024, metal, sides, caps=False)
        for (y0, z0), (y1, z1) in zip(
            corners, corners[1:] + corners[:1], strict=True
        ):
            for i in range(10):
                x = -2 + 0.4 * i
                a, c = ((y0, z0), (y1, z1)) if i % 2 else ((y1, z1), (y0, z0))
                b.tube([(x, *a), (x + 0.4, *c)], 0.009, metal, 4, caps=False)
        for x in (-1.99, 0, 1.99):
            for (y0, z0), (y1, z1) in zip(
                corners, corners[1:] + corners[:1], strict=True
            ):
                b.tube([(x, y0, z0), (x, y1, z1)], 0.012, metal, 4, caps=False)
        return
    tone = {
        "dark": (0.09, 0.095, 0.10),
        "white": (0.66, 0.66, 0.64),
        "grey": (0.30, 0.31, 0.32),
    }[kind]
    metal = surface("metal", tone, 0.5, 0.3, dirt=0.2)
    b.box((4.0, 0.16, 0.10), (0, 0, -0.05), metal, skip="-x +x")
    b.box((4.0, 0.14, 0.09), (0, 0, -1.05), metal, skip="-x +x")
    for i in range(4):
        x = -2 + i
        ends = [(x, -0.10), (x + 0.5, -1.0), (x + 1.0, -0.10)]
        for (x0, z0), (x1, z1) in pairwise(ends):
            for y in (-0.045, 0.045):
                b.tube([(x0, y, z0), (x1, y, z1)], 0.026, metal, 4, caps=False)


def beam(b: Builder, kind: str) -> None:
    """Solid beams: tent profiles, steel I-beams and concrete."""
    if kind == "tent":
        metal = surface("metal", ALU, 0.35, 0.85, dirt=0.2, scale=4)
        b.box((4.0, 0.12, 0.24), (0, 0, -0.12), metal, skip="-x +x")
        for z in (-0.05, -0.12, -0.19):
            b.box((4.0, 0.128, 0.018), (0, 0, z), metal, skip="-x +x")
    elif kind == "steel":
        metal = surface("metal", (0.34, 0.35, 0.36), 0.5, 0.4, dirt=0.2)
        b.box((4.0, 0.20, 0.02), (0, 0, -0.01), metal)
        b.box((4.0, 0.20, 0.02), (0, 0, -0.41), metal)
        b.box((4.0, 0.012, 0.38), (0, 0, -0.21), metal)
    else:
        mass = surface(
            "mass",
            (0.50, 0.49, 0.46),
            0.85,
            dirt=0.18,
            scale=0.9,
            grain=0.3,
            grain_scale=60,
        )
        b.box((4.0, 0.36, 0.70), (0, 0, -0.35), mass, skip="-x +x +z")


def column(b: Builder, kind: str) -> None:
    """4 m of column, stackable. Its base sits on the first one."""
    if kind == "steel":
        metal = surface(
            "metal", (0.16, 0.17, 0.18), 0.5, 0.3, dirt=0.25, scuffs=0.2
        )
        for y in (-0.13, 0.13):
            b.box((0.26, 0.02, 4.0), (0, y, 2), metal, skip="-z +z")
        b.box((0.014, 0.24, 4.0), (0, 0, 2), metal, skip="-z +z")
    elif kind == "tent":
        metal = surface("metal", ALU, 0.35, 0.85, dirt=0.2, scale=4)
        b.box((0.13, 0.26, 4.0), (0, 0, 2), metal, skip="-z +z")
        for y in (-0.07, 0.07):
            b.box((0.138, 0.02, 4.0), (0, y, 2), metal, skip="-z +z")
    else:
        tone = {"round": (0.60, 0.59, 0.56), "dark": (0.035, 0.037, 0.042)}[
            kind
        ]
        mass = surface("mass", tone, 0.6, dirt=0.15, scale=1.0, scuffs=0.12)
        if kind == "round":
            b.lathe([(0.29, 0.0), (0.29, 4.0)], (0, 0, 0), mass, 28)
        else:
            b.box((0.62, 0.62, 4.0), (0, 0, 2), mass, skip="-z +z")


def duct(b: Builder) -> None:
    """4 m of spiral duct, hung with its top at Z=0."""
    metal = surface("metal", (0.52, 0.53, 0.54), 0.38, 0.85, dirt=0.25, scale=2)
    rings = []
    for x in np.arange(-2, 2.01, 0.5):
        rings += [(x, 0.30), (x, 0.312), (x + 0.02, 0.312), (x + 0.02, 0.30)]
    rings = [r for r in rings if r[0] <= 2]
    sides = 12
    points = [
        (x, r * math.cos(a), -0.40 + r * math.sin(a))
        for x, r in rings
        for a in np.arange(sides) * 2 * math.pi / sides
    ]
    faces = quads(len(rings), sides, wrap=True)
    b.add(points, faces, metal, smooth=True)
    for x in (-1.0, 1.0):
        b.tube([(x, 0.312, -0.4), (x, 0.312, 0.3)], 0.006, metal, 4)
        b.tube([(x, -0.312, -0.4), (x, -0.312, 0.3)], 0.006, metal, 4)
    b.box((0.50, 0.03, 0.14), (0.5, 0.300, -0.50), surface("vent", DARK, 0.6))


def tray(b: Builder) -> None:
    """Cable tray with a bundle, 4 m."""
    metal, dark = (
        surface("metal", STEEL, 0.45, 0.8, dirt=0.3),
        surface("dark", BLACK, 0.6),
    )
    b.box((4.0, 0.30, 0.004), (0, 0, -0.10), metal)
    for y in (-0.15, 0.15):
        b.box((4.0, 0.004, 0.07), (0, y, -0.065), metal)
    for y in (-0.08, -0.03, 0.02, 0.08):
        b.tube(
            [(-2, y, -0.08), (0, y + 0.02, -0.075), (2, y, -0.08)],
            0.02,
            dark,
            5,
            caps=False,
        )
    for x in (-1.2, 1.2):
        b.tube([(x, 0, -0.10), (x, 0, 0.2)], 0.006, metal, 4)


def lamp(b: Builder, kind: str) -> dict:
    """Fixture housings. The record says where the glowing part is."""
    dark, pale = (
        surface("dark", DARK, 0.5),
        surface("pale", (0.72, 0.72, 0.70), 0.4),
    )
    if kind == "linear":
        b.box((1.50, 0.17, 0.07), (0, 0, -0.035), pale)
        for y in (-0.085, 0.085):
            b.box(
                (1.50, 0.004, 0.05), (0, y * 1.15, -0.085), pale, (y * 4, 0, 0)
            )
        for x in (-0.6, 0.6):
            b.tube([(x, 0, 0), (x, 0, 0.4)], 0.004, dark, 4)
        return {"emitter": {"kind": "lamp", "size": [1.44, 0.13], "z": -0.075}}
    if kind == "panel":
        b.box((1.22, 0.62, 0.05), (0, 0, -0.025), pale)
        return {"emitter": {"kind": "lamp", "size": [1.16, 0.56], "z": -0.053}}
    if kind == "highbay":
        b.lathe(
            [
                (0.0, 0.0),
                (0.10, 0.0),
                (0.12, -0.12),
                (0.22, -0.20),
                (0.23, -0.27),
                (0.21, -0.27),
                (0.20, -0.22),
                (0.0, -0.22),
            ][::-1],
            (0, 0, 0),
            dark,
            20,
        )
        b.tube([(0, 0, 0), (0, 0, 0.6)], 0.006, dark, 4)
        return {
            "emitter": {
                "kind": "lamp",
                "size": [0.39, 0.39],
                "z": -0.235,
                "round": True,
            }
        }
    # Floodlight, tilted by its bracket; it faces -Z before the kit turns it.
    b.box((0.46, 0.34, 0.07), (0, 0, -0.035), dark)
    for x in np.linspace(-0.2, 0.2, 9):
        b.box((0.012, 0.32, 0.05), (x, 0, 0.02), dark)
    b.box((0.50, 0.03, 0.012), (0, 0, 0.12), dark)
    for x in (-0.245, 0.245):
        b.box((0.012, 0.03, 0.16), (x, 0, 0.04), dark)
    return {"emitter": {"kind": "lamp", "size": [0.42, 0.30], "z": -0.073}}


def floor(  # noqa: C901 - one branch per kind
    b: Builder, kind: str
) -> None:
    """One floor field, 4 x 4 m. Its joints lie on the edges."""
    tones = {
        "dark": ((0.055, 0.058, 0.063), 0.24, 0.35, 0.25),
        "concrete": ((0.40, 0.385, 0.355), 0.42, 0.22, 0.20),
        "grey": ((0.21, 0.215, 0.22), 0.30, 0.20, 0.25),
        "wood": ((0.38, 0.19, 0.075), 0.38, 0.25, 0.2),
        "carpet": ((0.045, 0.055, 0.080), 0.95, 0.15, 0.0),
    }
    tone, rough, dirt, scuffs = tones[kind]
    rng = np.random.default_rng(len(kind))
    canvas = Canvas(1.0, tone)
    seam = tuple(c * 0.35 for c in tone)
    if kind == "wood":
        for i in range(4):
            for j in range(2):
                shade = float(rng.uniform(0.84, 1.08))
                canvas.rect(
                    j / 2,
                    i / 4,
                    (j + 1) / 2,
                    (i + 1) / 4,
                    tuple(c * shade for c in tone),
                )
        for i in range(5):
            canvas.rect(0, i / 4 - 0.0008, 1, i / 4 + 0.0008, seam)
        for j in range(3):
            canvas.rect(j / 2 - 0.0008, 0, j / 2 + 0.0008, 1, seam)
    elif kind == "carpet":
        for j in range(3):
            canvas.rect(j / 2 - 0.0006, 0, j / 2 + 0.0006, 1, seam)
    else:
        for i in (0, 1):
            canvas.rect(0, i - 0.0010, 1, i + 0.0010, seam)
            canvas.rect(i - 0.0010, 0, i + 0.0010, 1, seam)
        for i in range(40):
            x, y = rng.uniform(0.06, 0.94, 2)
            k = (
                float(rng.uniform(1.15, 1.7))
                if i % 3
                else float(rng.uniform(0.6, 0.85))
            )
            shade = tuple(min(1.0, c * k + 0.004) for c in tone)
            if i % 5:
                a, r, w = (
                    rng.uniform(0, math.pi),
                    rng.uniform(0.01, 0.07),
                    rng.uniform(0.0004, 0.0012),
                )
                dx, dy = r * math.cos(a), r * math.sin(a)
                nx, ny = -w * math.sin(a), w * math.cos(a)
                canvas.polygon(
                    [
                        (x - dx - nx, y - dy - ny),
                        (x + dx - nx, y + dy - ny),
                        (x + dx + nx, y + dy + ny),
                        (x - dx + nx, y - dy + ny),
                    ],
                    shade,
                )
            else:
                canvas.disc((x, y), rng.uniform(0.004, 0.018), shade, 14)
    slab = surface(
        "art",
        tone,
        rough,
        dirt=dirt,
        scale=1.1,
        scuffs=scuffs,
        grain=0.6 if kind == "carpet" else 0.05,
        grain_scale=350,
        image=canvas.image("floor", 1024),
    )
    b.picture(panel(-2, (-2, 0), (2, 0)), slab)


def screens(b: Builder) -> dict:
    """Four screen pictures side by side, each 16:9."""
    aspect = 16 / 9 * 4
    canvas = Canvas(aspect, (0.6, 0.62, 0.66))
    w = 16 / 9
    canvas.rect(0, 0, w, 1, (0.90, 0.91, 0.93))
    canvas.rect(0, 0.86, w, 1, NAVY)
    canvas.text("QUARTER FINALS", (0.08, 0.93), 0.08, PAPER, weight=0.01)
    for i in range(4):
        for j in range(2):
            canvas.rect(
                0.08 + j * 0.85,
                0.66 - i * 0.17,
                0.80 + j * 0.85,
                0.79 - i * 0.17,
                (0.62, 0.68, 0.78),
            )
            canvas.text(
                f"{'ABCDEFGH'[i * 2 + j]}{i + 1}   "
                f"{(i * 3 + j) % 5} : {(i + j * 2) % 4}",
                (0.13 + j * 0.85, 0.725 - i * 0.17),
                0.07,
                INK,
            )
    canvas.rect(w, 0, 2 * w, 1, (0.02, 0.03, 0.06))
    canvas.text(
        "2 : 1", (w * 1.5, 0.56), 0.42, PAPER, align="CENTER", weight=0.015
    )
    canvas.text(
        "07:42",
        (w * 1.5, 0.22),
        0.16,
        (0.9, 0.35, 0.02),
        align="CENTER",
        weight=0.01,
    )
    canvas.rect(2 * w, 0, 3 * w, 1, (0.10, 0.36, 0.10))
    canvas.rect(2 * w, 0.62, 3 * w, 1, (0.55, 0.58, 0.62))
    canvas.polygon(
        [
            (2 * w + 0.2, 0.60),
            (3 * w - 0.2, 0.60),
            (3 * w - 0.19, 0.585),
            (2 * w + 0.19, 0.585),
        ],
        PAPER,
    )
    canvas.polygon(
        [
            (2.5 * w - 0.01, 0.6),
            (2.5 * w + 0.01, 0.6),
            (2.5 * w + 0.03, 0),
            (2.5 * w - 0.03, 0),
        ],
        PAPER,
    )
    canvas.disc((2.5 * w, 0.30), 0.16, PAPER, 40)
    canvas.disc((2.5 * w, 0.30), 0.145, (0.10, 0.36, 0.10), 40)
    canvas.rect(2 * w + 0.06, 0.88, 2 * w + 0.6, 0.96, INK)
    canvas.text("LIVE  FIELD 2", (2 * w + 0.09, 0.92), 0.055, PAPER)
    canvas.rect(3 * w, 0, 4 * w, 1, (0.93, 0.94, 0.95))
    for i in range(12):
        canvas.rect(
            3 * w + 0.10,
            0.88 - i * 0.07,
            3 * w + 0.4 + (i * 37 % 11) * 0.09,
            0.905 - i * 0.07,
            (0.35, 0.40, 0.48),
        )
    art = surface("art", PAPER, 0.3, dirt=0.0, image=canvas.image("art", 288))
    b.picture(
        panel(aspect / 2, (0, 0), (0, 1)),
        art,
    )
    return {"emitter": {"kind": "screens", "count": 4}}


# name: (builder, kind, map size)
MODELS: dict[str, tuple] = {
    **{
        f"hall_wall_{k}": (wall, k, 512)
        for k in ("panel", "concrete", "white", "block", "tent")
    },
    **{f"hall_base_{k}": (base, k, 256) for k in ("service", "rail")},
    "hall_door": (door, None, 512),
    "hall_gate_closed": (gate, True, 512),
    "hall_gate_open": (gate, False, 256),
    **{f"hall_window_{k}": (window, k, 256) for k in ("band", "glass")},
    **{
        f"hall_roof_{k}": (roof, k, 512)
        for k in ("dark", "white", "grid", "tent")
    },
    **{
        f"hall_truss_{k}": (truss, k, 128)
        for k in ("dark", "white", "grey", "event")
    },
    **{f"hall_beam_{k}": (beam, k, 128) for k in ("tent", "steel", "concrete")},
    **{
        f"hall_column_{k}": (column, k, 256)
        for k in ("steel", "tent", "round", "dark")
    },
    "hall_duct": (duct, None, 256),
    "hall_tray": (tray, None, 128),
    **{
        f"hall_lamp_{k}": (lamp, k, 128)
        for k in ("linear", "panel", "highbay", "flood")
    },
    **{
        f"hall_floor_{k}": (floor, k, 1024)
        for k in ("dark", "concrete", "grey", "wood", "carpet")
    },
    "hall_screens": (screens, None, 1024),
}


def build(asset_id: str) -> dict | None:
    model, kind, size = MODELS[asset_id]
    builder = Builder()
    extra = model(builder) if kind is None else model(builder, kind)
    flat = model in (floor, screens) or kind == "block"
    builder.finish(asset_id, size, planar=flat)
    return extra
