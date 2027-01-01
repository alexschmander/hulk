"""Tournament furniture, equipment and freestanding signage."""

import math
from itertools import pairwise

import bpy
import numpy as np

from .solids import (
    INK,
    LIME,
    NAVY,
    ORANGE,
    PAPER,
    RED,
    SKY,
    TEAL,
    Builder,
    Canvas,
    panel,
    surface,
)

METAL = (0.55, 0.56, 0.57)
BLACK = (0.016, 0.017, 0.019)
GREY = (0.16, 0.165, 0.17)
WHITE = (0.80, 0.80, 0.78)


def _steel(name: str = "steel", tone: float = 1.0) -> bpy.types.Material:
    return surface(
        name, tuple(c * tone for c in METAL), 0.34, 0.9, dirt=0.25, scale=6
    )


def _plastic(
    name: str, color: tuple, roughness: float = 0.45, **more: float
) -> bpy.types.Material:
    return surface(name, color, roughness, dirt=0.18, scale=5, **more)


def board(b: Builder, number: int) -> None:
    """Triangular foam or tarpaulin A-board: 0-3 regular, 4-7 for short ends."""
    width = 1.5 if number % 2 == 0 or number >= 4 else 1.8
    height = 0.495 if number % 2 == 0 else 0.594
    # Event dressing supplies the print. Keep matching coloured edges.
    color = (PAPER, SKY, PAPER, PAPER, PAPER, NAVY, RED, PAPER)[number]
    art = surface("front", color, 0.42, dirt=0.05)
    paper = _plastic("panel", color, 0.5)
    edge = _plastic("edge", GREY, 0.5)
    front, back, x = 0.185, -0.235, width / 2
    top = height - 0.004
    ridge = -0.02
    for side, foot in ((1, front), (-1, back)):
        corners = panel(side * x, (foot, 0.008), (ridge + side * 0.012, top))
        rng = np.random.default_rng([number, foot > 0])
        sag, phase = float(rng.uniform(0.003, 0.010)), float(rng.uniform(0, 6))
        b.picture(
            corners,
            art,
            grid=(10, 4),
            shape=lambda u, v, s=sag, r=phase: (
                -s * math.sin(math.pi * v) * (1 + 0.6 * math.sin(u * 9 + r))
            ),
        )
    b.box((width, 0.028, 0.012), (0, ridge, top), edge)
    for side in (-1, 1):
        b.add(
            [
                (side * (x - 0.004), front, 0.008),
                (side * (x - 0.004), back, 0.008),
                (side * (x - 0.004), ridge, top),
            ],
            [(0, 1, 2) if side < 0 else (0, 2, 1)],
            paper,
        )
    for y in (front, back):
        b.box((width, 0.02, 0.014), (0, y * 0.97, 0.007), edge)


def fence(b: Builder, number: int) -> None:
    """Crowd barrier with round infill; number 1 is powder-coated black."""
    height = 1.05 + 0.10 * number
    metal = (
        _steel()
        if number == 0
        else surface(
            "steel", (0.05, 0.052, 0.055), 0.42, 0.6, dirt=0.3, scale=8
        )
    )
    r = 0.10
    left = [
        (-0.92, 0, 0.03),
        (-0.92, 0, height - r),
        (-0.92 + r * 0.3, 0, height - r * 0.3),
        (-0.92 + r, 0, height),
    ]
    b.tube([*left, *[(-x, y, z) for x, y, z in left[::-1]]], 0.021, metal, 8)
    b.tube([(-0.92, 0, 0.17), (0.92, 0, 0.17)], 0.016, metal, 6)
    for x in np.linspace(-0.79, 0.79, 14):
        b.tube([(x, 0, 0.17), (x, 0, height)], 0.0075, metal, 5, caps=False)
    for x in (-0.80, 0.80):
        b.tube(
            [
                (x, -0.27, 0.012),
                (x, -0.20, 0.03),
                (x, 0, 0.05),
                (x, 0.20, 0.03),
                (x, 0.27, 0.012),
            ],
            0.012,
            metal,
            6,
        )
        b.box((0.02, 0.02, 0.14), (x, 0, 0.11), metal)
    for z in (0.30, height - 0.22):
        b.box((0.03, 0.055, 0.02), (0.926, 0.0, z), metal)


def _laptop(
    b: Builder,
    at: tuple,
    turn: float,
    screen: bpy.types.Material,
    body: bpy.types.Material,
) -> None:
    x, y, z = at
    c, s = math.cos(turn), math.sin(turn)

    def place(px: float, py: float, pz: float) -> tuple:
        return (x + c * px - s * py, y + s * px + c * py, z + pz)

    b.box((0.33, 0.23, 0.014), place(0, 0, 0.008), body, (0, 0, turn))
    # The user sits behind the table, so the lid stands on the field side.
    lid = [place(*p) for p in panel(-0.165, (0.115, 0.015), (0.175, 0.215))]
    back = [place(*p) for p in panel(-0.165, (0.123, 0.014), (0.183, 0.214))]
    b.add(
        lid + back,
        [(7, 6, 5, 4), (2, 6, 7, 3), (4, 7, 3, 0), (2, 6, 5, 1)],
        body,
    )
    b.picture(lid, screen)


def _desktop(name: str) -> bpy.types.Material:
    canvas = Canvas(1.6, (0.02, 0.03, 0.05))
    canvas.rect(0, 0.93, 1.6, 1, (0.10, 0.11, 0.13))
    canvas.rect(0.03, 0.35, 0.95, 0.90, (0.6, 0.62, 0.65))
    canvas.rect(0.05, 0.38, 0.93, 0.84, (0.03, 0.16, 0.06))
    canvas.disc((0.49, 0.61), 0.09, (0.5, 0.5, 0.5))
    canvas.disc((0.49, 0.61), 0.08, (0.03, 0.16, 0.06))
    rng = np.random.default_rng(4)
    for i in range(14):
        canvas.rect(
            1.0,
            0.86 - i * 0.055,
            1.0 + rng.uniform(0.15, 0.55),
            0.88 - i * 0.055,
            (0.15, 0.45, 0.30),
        )
    canvas.rect(0.03, 0.06, 0.95, 0.30, (0.01, 0.01, 0.012))
    return surface(name, WHITE, 0.25, dirt=0.02, image=canvas.image(name, 192))


def _skirt(b: Builder) -> None:
    # The skirt hides the legs.
    canvas = Canvas(1.46 / 0.62, SKY)
    canvas.text("HULKs", (1.17, 0.5), 0.65, PAPER, "CENTER", 0.012, 2)
    cloth = surface(
        "skirt", PAPER, 0.42, dirt=0.05, image=canvas.image("skirt", 384)
    )
    b.picture(
        panel(0.73, (0.33, 0.09), (0.33, 0.735)),
        cloth,
        grid=(24, 3),
        shape=lambda u, v: 0.008 * (1 - v) * math.sin(u * 40),
    )


def table(b: Builder, number: int) -> None:
    """Folding table with working clutter; the footprint stays 1.5 x 0.68 m."""
    top = [
        surface("top", (0.33, 0.19, 0.09), 0.5, dirt=0.25, scale=3, scuffs=0.2),
        surface(
            "top", (0.72, 0.72, 0.70), 0.45, dirt=0.15, scale=3, scuffs=0.15
        ),
        surface("top", (0.045, 0.047, 0.05), 0.55, dirt=0.3, scale=3),
    ][number]
    frame = surface("frame", (0.11, 0.115, 0.12), 0.45, 0.7, dirt=0.2, scale=6)
    dark, pale = _plastic("dark", BLACK, 0.5), _plastic("pale", WHITE, 0.5)
    screen = _desktop("screen")
    tone = _plastic("tone", (SKY, RED, ORANGE)[number], 0.45)
    b.box((1.5, 0.68, 0.028), (0, 0, 0.746), top)
    b.box((1.40, 0.02, 0.05), (0, 0.30, 0.71), frame)
    b.box((1.40, 0.02, 0.05), (0, -0.30, 0.71), frame)
    for x in (-0.62, 0.62):
        for y in (-0.27, 0.27):
            b.tube([(x, y, 0.012), (x * 0.97, y, 0.72)], 0.014, frame, 8)
        b.tube([(x, -0.27, 0.16), (x, 0.27, 0.16)], 0.011, frame, 6)
        b.tube([(x * 0.985, 0, 0.16), (x * 0.45, 0, 0.71)], 0.009, frame, 6)
    if number == 2:
        _skirt(b)
    laptops = (
        [(-0.42, 0.02, 0.15), (0.20, -0.02, -0.12)]
        if number != 1
        else [(-0.05, 0.0, 0.05)]
    )
    for x, y, turn in laptops:
        _laptop(b, (x, y, 0.76), turn, screen, (pale if number == 1 else dark))
    b.lathe(
        [
            (0.0, 0.0),
            (0.032, 0.0),
            (0.034, 0.13),
            (0.014, 0.165),
            (0.014, 0.19),
            (0.0, 0.19),
        ],
        (0.62, 0.20, 0.76),
        tone,
        12,
    )
    b.box((0.22, 0.30, 0.004), (0.55, -0.08, 0.764), pale, (0, 0, 0.3))
    b.box((0.21, 0.29, 0.003), (0.57, -0.06, 0.768), pale, (0, 0, 0.12))
    b.box(
        (0.20, 0.09, 0.055),
        (-0.66 if number != 1 else 0.40, 0.18, 0.788),
        tone,
        (0, 0, 0.4),
    )
    b.box((0.05, 0.38, 0.045), (-0.18, -0.12, 0.78), pale, (0, 0, 1.3))
    if number == 1:
        # Tool roll, screwdriver and a spare battery.
        b.box((0.24, 0.17, 0.10), (-0.52, 0.05, 0.81), dark, (0, 0, 0.2))
        b.box((0.20, 0.05, 0.02), (-0.52, 0.05, 0.87), tone, (0, 0, 0.2))
        for i in range(4):
            b.tube(
                [
                    (-0.30 + i * 0.03, -0.22, 0.77),
                    (-0.27 + i * 0.03, -0.08, 0.77),
                ],
                0.008,
                tone if i % 2 else dark,
                6,
            )
    cable = [
        (-0.18, -0.22, 0.775),
        (-0.10, -0.31, 0.775),
        (0.02, -0.352, 0.74),
        (0.05, -0.336, 0.45),
        (0.12, -0.25, 0.10),
        (0.25, -0.12, 0.012),
        (0.52, 0.02, 0.010),
    ]
    b.tube(cable, 0.0045, dark, 5)
    b.tube([(p[0] * 0.8 - 0.35, p[1], p[2]) for p in cable], 0.004, pale, 5)


def chair(b: Builder) -> None:
    """Black folding chair with a padded seat 0.4525 m above the floor."""
    frame = surface("frame", (0.045, 0.047, 0.05), 0.38, 0.6, dirt=0.2, scale=8)
    pad = surface(
        "pad",
        (0.022, 0.023, 0.026),
        0.75,
        dirt=0.3,
        scale=10,
        grain=0.4,
        grain_scale=500,
    )
    b.box((0.40, 0.39, 0.030), (0, 0.01, 0.4375), pad)
    b.box((0.39, 0.38, 0.012), (0, 0.01, 0.418), frame)
    steps = 6
    for i in range(steps):
        a0, a1 = (i / steps - 0.5) * 1.1, ((i + 1) / steps - 0.5) * 1.1
        x0, x1 = 0.36 * math.sin(a0), 0.36 * math.sin(a1)
        y0, y1 = (
            -0.195 - 0.36 * (math.cos(a0) - 0.85) * 0.5,
            -0.195 - 0.36 * (math.cos(a1) - 0.85) * 0.5,
        )
        for shift, flip in ((0.012, False), (-0.012, True)):
            quad = [
                (x0, y0 + shift, 0.58),
                (x1, y1 + shift, 0.58),
                (x1, y1 + shift - 0.02, 0.79),
                (x0, y0 + shift - 0.02, 0.79),
            ]
            b.add(
                quad,
                [(3, 2, 1, 0) if flip is False else (0, 1, 2, 3)],
                pad,
                smooth=True,
            )
        b.add(
            [
                (x0, y0 - 0.032, 0.79),
                (x1, y1 - 0.032, 0.79),
                (x1, y1 - 0.008, 0.79),
                (x0, y0 - 0.008, 0.79),
            ],
            [(0, 1, 2, 3)],
            pad,
        )
    for x in (-0.205, 0.205):
        b.tube(
            [
                (x, 0.255, 0.012),
                (x, 0.02, 0.42),
                (x, -0.205, 0.80),
                (x * 0.9, -0.215, 0.815),
            ],
            0.0115,
            frame,
            8,
        )
        b.tube(
            [(x * 0.93, -0.255, 0.012), (x * 0.93, 0.13, 0.42)],
            0.0115,
            frame,
            8,
        )
        for y in (0.255, -0.255):
            b.lathe(
                [(0.0, 0.005), (0.016, 0.005), (0.014, 0.03), (0.0, 0.03)],
                (x if y > 0 else x * 0.93, y, 0),
                pad,
                8,
            )
    b.tube([(-0.205, 0.17, 0.155), (0.205, 0.17, 0.155)], 0.008, frame, 6)
    b.tube([(-0.19, -0.18, 0.09), (0.19, -0.18, 0.09)], 0.008, frame, 6)


def case(b: Builder, number: int) -> None:
    """Hard-shell tool cases of the size of a carry-on."""
    shell = _plastic(
        "shell",
        (BLACK, (0.55, 0.30, 0.02), (0.10, 0.11, 0.115))[number],
        0.5,
        grain=0.3,
    )
    trim = _plastic("trim", (GREY, BLACK, RED)[number], 0.4)
    metal = _steel()
    b.box((0.47, 0.31, 0.19), (0, 0, 0.115), shell)
    b.box((0.47, 0.31, 0.09), (0, 0, 0.263), shell)
    b.box((0.484, 0.326, 0.018), (0, 0, 0.213), trim)
    for x in np.linspace(-0.17, 0.17, 5):
        b.box((0.022, 0.322, 0.16), (x, 0, 0.11), shell)
        b.box((0.022, 0.318, 0.07), (x, 0, 0.268), shell)
    for x in (-0.13, 0.13):
        b.box((0.05, 0.016, 0.06), (x, 0.162, 0.215), trim)
        b.box((0.03, 0.006, 0.02), (x, 0.170, 0.205), metal)
    b.tube(
        [
            (-0.07, 0.0, 0.308),
            (-0.06, 0, 0.338),
            (0.06, 0, 0.338),
            (0.07, 0.0, 0.308),
        ],
        0.010,
        trim,
        8,
    )
    for x in (-0.19, 0.19):
        for y in (-0.12, 0.12):
            b.box((0.05, 0.05, 0.022), (x, y, 0.011), trim)


def monitor(b: Builder) -> None:
    """Desktop display on a low stand, about as tall as a robot."""
    dark, metal = _plastic("dark", BLACK, 0.35), _steel()
    canvas = Canvas(1.72, (0.02, 0.05, 0.13))
    canvas.text("HALL SCHEDULE", (0.08, 0.86), 0.13, PAPER, weight=0.01)
    for i in range(6):
        y = 0.70 - i * 0.115
        canvas.rect(
            0.08,
            y - 0.045,
            1.64,
            y + 0.045,
            (0.05, 0.11, 0.24) if i % 2 else (0.03, 0.08, 0.18),
        )
        canvas.text(
            f"{9 + i}:{'00' if i % 2 else '30'}", (0.11, y), 0.07, PAPER
        )
        canvas.text(
            f"Team {'ABCDEF'[i]}  -  Team {'GHJKLM'[i]}", (0.42, y), 0.07, PAPER
        )
        canvas.text(f"Field {i % 3 + 1}", (1.40, y), 0.06, ORANGE)
    art = surface(
        "screen", WHITE, 0.2, dirt=0.02, image=canvas.image("screen", 256)
    )
    b.box((0.40, 0.36, 0.016), (0, 0, 0.008), dark)
    b.box((0.05, 0.03, 0.60), (0, -0.03, 0.31), metal)
    b.box((0.56, 0.035, 0.34), (0, 0, 0.76), dark)
    b.box((0.30, 0.03, 0.20), (0, -0.03, 0.76), dark)
    b.picture(
        panel(0.268, (0.0185, 0.612), (0.0185, 0.922)),
        art,
    )
    b.tube(
        [
            (0.02, -0.05, 0.7),
            (0.05, -0.07, 0.4),
            (0.03, -0.06, 0.12),
            (0.10, -0.17, 0.02),
        ],
        0.005,
        dark,
        5,
    )


def tripod(b: Builder) -> None:
    dark, grey, tone = (
        _plastic("dark", BLACK, 0.45),
        _steel("grey", 0.35),
        _plastic("tone", RED),
    )
    for angle in np.linspace(0, 2 * np.pi, 3, endpoint=False):
        c, s = math.cos(angle), math.sin(angle)
        b.tube(
            [(0.36 * c, 0.36 * s, 0.028), (0.20 * c, 0.20 * s, 0.34)],
            0.011,
            grey,
            7,
        )
        b.tube(
            [(0.21 * c, 0.21 * s, 0.31), (0.035 * c, 0.035 * s, 0.70)],
            0.017,
            dark,
            7,
        )
        b.lathe(
            [(0.0, 0.0), (0.018, 0.0), (0.016, 0.035), (0.0, 0.035)],
            (0.36 * c, 0.36 * s, 0),
            dark,
            8,
        )
        b.box(
            (0.035, 0.035, 0.05),
            (0.205 * c, 0.205 * s, 0.325),
            tone,
            (0, 0, angle),
        )
    b.lathe(
        [
            (0.0, 0.66),
            (0.05, 0.66),
            (0.055, 0.72),
            (0.022, 0.74),
            (0.018, 0.86),
            (0.035, 0.865),
            (0.035, 0.885),
            (0.0, 0.885),
        ],
        (0, 0, 0),
        dark,
        10,
    )
    b.box((0.085, 0.13, 0.085), (0, -0.01, 0.93), dark)
    b.lathe(
        [
            (0.0, 0.0),
            (0.036, 0.0),
            (0.036, 0.07),
            (0.031, 0.07),
            (0.028, 0.055),
            (0.0, 0.055),
        ],
        (0, 0, 0),
        dark,
        12,
    )
    lens = len(b.vertices) - 6 * 12
    for i in range(lens, len(b.vertices)):
        x, y, z = b.vertices[i]
        b.vertices[i] = type(b.vertices[i])((x, 0.055 + z, 0.935 + y))
    b.box((0.05, 0.05, 0.012), (0, -0.02, 0.979), dark)
    b.tube([(0.04, -0.03, 0.865), (0.17, -0.25, 0.80)], 0.008, dark, 6)


def barrier(b: Builder) -> None:
    """Two belt posts with a printed retractable band."""
    dark, tone = _plastic("dark", BLACK, 0.35), _plastic("tone", RED, 0.6)
    for x in (-0.50, 0.50):
        b.lathe(
            [
                (0.0, 0.0),
                (0.138, 0.0),
                (0.138, 0.012),
                (0.10, 0.03),
                (0.032, 0.042),
                (0.028, 0.06),
                (0.028, 0.77),
                (0.036, 0.775),
                (0.036, 0.825),
                (0.0, 0.83),
            ],
            (x, 0, 0),
            dark,
            16,
        )
    b.box((0.94, 0.003, 0.048), (0, 0, 0.795), tone)


def rollup(b: Builder, number: int) -> None:
    """Pull-up banner, 0.85 x 2.0 m."""
    first = [1, 5, 4][number]
    canvas = Canvas(0.425, [PAPER, PAPER, NAVY][number])
    if number == 0:
        canvas.polygon([(0, 0), (0.425, 0), (0.425, 0.18), (0, 0.32)], SKY)
    if number == 1:
        canvas.rect(0, 0.72, 0.425, 1, TEAL)
    ink = PAPER if number == 2 else INK
    canvas.text(
        f"0{number + 1}",
        (0.21, 0.84),
        0.15,
        [SKY, PAPER, LIME][number],
        "CENTER",
        0.018,
    )
    for i, word in enumerate(
        (
            ["WALK", "SEE", "PLAY"],
            ["SMALL", "FAST", "OPEN"],
            ["CHARGE", "SWAP", "RUN"],
        )[number]
    ):
        canvas.text(
            word, (0.04, 0.62 - i * 0.085), 0.075, ink, weight=0.012, width=0.35
        )
    rng = np.random.default_rng(first)
    for i in range(5):
        canvas.rect(
            0.04,
            0.36 - i * 0.022,
            0.04 + rng.uniform(0.2, 0.34),
            0.368 - i * 0.022,
            tuple(0.5 * c + 0.2 for c in ink),
        )
    art = surface("art", PAPER, 0.4, dirt=0.03, image=canvas.image("art", 768))
    metal = _steel()
    b.box((0.88, 0.16, 0.07), (0, 0, 0.045), metal)
    b.box((0.05, 0.30, 0.012), (-0.30, 0.04, 0.006), metal)
    b.box((0.05, 0.30, 0.012), (0.30, 0.04, 0.006), metal)
    bend = lambda u, v: 0.004 * math.sin(3 * u) - 0.018 * math.sin(math.pi * v)
    b.picture(
        panel(0.425, (0.0, 0.08), (-0.01, 2.0)),
        art,
        grid=(4, 8),
        shape=bend,
    )
    back = surface("back", (0.45, 0.45, 0.45), 0.6)
    b.picture(
        panel(-0.425, (-0.004, 0.08), (-0.014, 2.0)),
        back,
        grid=(4, 8),
        shape=lambda u, v: -bend(1 - u, v),
    )
    b.box((0.87, 0.022, 0.025), (0, -0.007, 2.005), metal)
    b.tube([(0, -0.05, 0.08), (0, -0.03, 2.0)], 0.010, metal, 6)


def sponsor_wall(b: Builder, number: int) -> None:
    """Back wall for event prints, with a frame and weighted feet."""
    art = surface("art", (PAPER, PAPER, NAVY, TEAL)[number], 0.5, dirt=0.05)
    metal, dark = _steel(), surface("back", (0.30, 0.30, 0.30), 0.8)
    phase = number * 1.7
    fold = lambda u, v: 0.007 * math.sin(u * 14 + phase + 2 * v) * (1 - v)
    b.picture(
        panel(1.5, (0.02, 0.05), (0.02, 2.2)),
        art,
        grid=(20, 4),
        shape=fold,
    )
    b.add(
        panel(-1.5, (-0.012, 0.05), (-0.012, 2.2)),
        [(0, 1, 2, 3)],
        dark,
    )
    for x in (-1.47, 0, 1.47):
        b.tube([(x, -0.03, 0.02), (x, -0.03, 2.2)], 0.018, metal, 6)
        b.box((0.10, 0.62, 0.012), (x, -0.10, 0.006), metal)
        b.tube([(x, -0.38, 0.02), (x, -0.03, 1.2)], 0.012, metal, 6)
    b.tube([(-1.5, -0.03, 2.2), (1.5, -0.03, 2.2)], 0.018, metal, 6)


def screen(b: Builder) -> dict:
    """Large display on a wheeled stand; the picture itself emits light."""
    dark, metal = _plastic("dark", BLACK, 0.3), _steel("metal", 0.4)
    for x in (-0.36, 0.36):
        b.box((0.06, 0.70, 0.05), (x, 0, 0.09), metal)
        b.box((0.06, 0.05, 1.75), (x, -0.05, 0.98), metal)
        for y in (-0.31, 0.31):
            b.lathe(
                [
                    (0.0, 0.0),
                    (0.03, 0.005),
                    (0.035, 0.03),
                    (0.03, 0.06),
                    (0.0, 0.065),
                ],
                (x, y, 0),
                dark,
                10,
            )
    b.box((0.70, 0.04, 0.05), (0, -0.05, 0.62), metal)
    b.box((0.70, 0.36, 0.02), (0, 0.08, 0.85), dark)
    b.box((1.46, 0.055, 0.84), (0, 0.01, 1.52), dark)
    b.box((0.30, 0.20, 0.06), (0.08, 0.10, 0.89), dark)
    b.tube(
        [
            (0.30, -0.08, 1.3),
            (0.33, -0.10, 0.7),
            (0.30, -0.16, 0.2),
            (0.2, -0.30, 0.02),
        ],
        0.006,
        dark,
        5,
    )
    return {
        "emitter": {
            "kind": "screen",
            "corners": [
                [0.71, 0.039, 1.12],
                [-0.71, 0.039, 1.12],
                [-0.71, 0.039, 1.92],
                [0.71, 0.039, 1.92],
            ],
        }
    }


def road_barrier(b: Builder, number: int) -> None:
    """Water-filled plastic barrier, 1.2 m wide."""
    body = _plastic(
        "body", (0.62, 0.05, 0.02) if number == 0 else WHITE, 0.45, scuffs=0.25
    )
    profile = [
        (0.0, 0.225),
        (0.05, 0.225),
        (0.16, 0.20),
        (0.36, 0.10),
        (0.78, 0.07),
        (0.80, 0.05),
    ]
    for (z0, y0), (z1, y1) in pairwise(profile):
        for side in (-1, 1):
            quad = panel(-0.6, (side * y0, z0), (side * y1, z1))
            b.add(quad, [(3, 2, 1, 0) if side > 0 else (0, 1, 2, 3)], body)
    ring = [(y, z) for z, y in profile] + [(-y, z) for z, y in profile[::-1]]
    for x in (-0.6, 0.6):
        b.add(
            [(x, y, z) for y, z in ring],
            [range(len(ring)) if x > 0 else range(len(ring))[::-1]],
            body,
        )
    b.add(
        panel(-0.6, (-0.05, 0.8), (0.05, 0.8)),
        [(0, 1, 2, 3)],
        body,
    )
    recess = _plastic(
        "recess",
        (0.30, 0.02, 0.012) if number == 0 else (0.45, 0.45, 0.45),
        0.6,
    )
    for x in (-0.32, 0.32):
        for side in (-1, 1):
            b.box(
                (0.24, 0.012, 0.18),
                (x, side * 0.092, 0.55),
                recess,
                (side * 0.07, 0, 0),
            )
            b.box((0.16, 0.05, 0.07), (x, side * 0.215, 0.045), recess)


def cable_cover(b: Builder) -> None:
    """Rubber cable bridge, 1 x 0.5 m, black with a yellow lid."""
    rubber = _plastic("rubber", BLACK, 0.75, scuffs=0.3)
    lid = _plastic("lid", (0.70, 0.38, 0.01), 0.55, scuffs=0.4)
    for side in (-1, 1):
        quad = panel(-0.5, (side * 0.25, 0.004), (side * 0.11, 0.05))
        b.add(quad, [(3, 2, 1, 0) if side > 0 else (0, 1, 2, 3)], rubber)
        for x in np.linspace(-0.42, 0.42, 8):
            b.box(
                (0.045, 0.10, 0.006),
                (x, side * 0.18, 0.028),
                rubber,
                (-side * 0.318, 0, 0),
            )
        b.add(
            [
                (side * 0.5, -0.25, 0.0),
                (side * 0.5, 0.25, 0.0),
                (side * 0.5, 0.11, 0.05),
                (side * 0.5, -0.11, 0.05),
            ],
            [(0, 1, 2, 3) if side > 0 else (3, 2, 1, 0)],
            rubber,
        )
    b.box((1.0, 0.22, 0.008), (0, 0, 0.052), lid)
    for x in np.linspace(-0.45, 0.45, 13):
        b.box((0.02, 0.20, 0.003), (x, 0, 0.057), lid)


def cables(b: Builder, number: int) -> None:
    """Loose cables on the floor: coils, a run, or a multiway socket."""
    rng = np.random.default_rng(70 + number)
    dark, tone = (
        _plastic("dark", BLACK, 0.55),
        _plastic("tone", (WHITE, ORANGE, SKY)[number], 0.5),
    )

    def coil(
        cx: float,
        cy: float,
        radius: float,
        turns: int,
        width: float,
        material: bpy.types.Material,
    ) -> None:
        points = []
        for i in range(turns * 14):
            a = i / 14 * 2 * math.pi
            r = radius * (
                1 + 0.09 * math.sin(a * 0.37 + cx) + 0.05 * math.sin(a * 1.31)
            )
            points.append(
                (
                    cx + r * math.cos(a) + 0.02 * math.sin(a * 0.21),
                    cy + 0.85 * r * math.sin(a),
                    width + (i // 14) * width * 1.1,
                )
            )
        b.tube(points, width, material, 5)

    def run(
        start: tuple,
        end: tuple,
        width: float,
        material: bpy.types.Material,
        wave: float,
    ) -> None:
        phase = rng.uniform(0, 6)
        points = []
        for t in np.linspace(0, 1, 26):
            points.append(
                (
                    start[0]
                    + (end[0] - start[0]) * t
                    + wave * math.sin(phase + 9 * t),
                    start[1]
                    + (end[1] - start[1]) * t
                    + wave * math.sin(phase * 2 + 7 * t),
                    width,
                )
            )
        b.tube(points, width, material, 5)

    if number == 0:
        coil(-0.35, 0.05, 0.19, 5, 0.005, tone)
        coil(0.25, -0.10, 0.15, 4, 0.005, dark)
        run((-0.55, 0.1), (0.75, 0.2), 0.0045, dark, 0.08)
    elif number == 1:
        run((-1.0, 0.0), (1.0, 0.1), 0.008, dark, 0.05)
        run((-1.0, 0.1), (1.0, -0.05), 0.006, tone, 0.06)
        run((-1.0, -0.12), (0.9, 0.18), 0.006, dark, 0.09)
        run((-0.9, 0.2), (1.0, 0.0), 0.005, dark, 0.05)
    else:
        coil(0.10, 0.10, 0.17, 4, 0.004, tone)
        run((-0.7, -0.2), (0.4, 0.1), 0.005, dark, 0.06)
    if number != 1:
        b.box(
            (0.36, 0.055, 0.04),
            (0.42, -0.02, 0.02),
            _plastic("strip", WHITE),
            (0, 0, 0.5),
        )
        for i in range(3):
            x = 0.42 + (i - 1) * 0.10 * math.cos(0.5)
            b.box(
                (0.045, 0.045, 0.035),
                (x, -0.02 + (i - 1) * 0.10 * math.sin(0.5), 0.055),
                dark,
                (0, 0, 0.5),
            )


def speaker(b: Builder) -> None:
    dark, grille = (
        _plastic("dark", BLACK, 0.55),
        surface(
            "grille", (0.03, 0.031, 0.033), 0.5, 0.5, grain=1.0, grain_scale=250
        ),
    )
    for angle in (0.5, 2.6, 4.7):
        b.tube(
            [
                (0.48 * math.cos(angle), 0.48 * math.sin(angle), 0.012),
                (0.03 * math.cos(angle), 0.03 * math.sin(angle), 0.62),
            ],
            0.013,
            dark,
            6,
        )
    b.tube([(0, 0, 0.35), (0, 0, 1.62)], 0.019, dark, 8)
    b.box((0.36, 0.30, 0.62), (0, -0.01, 1.90), dark)
    b.box((0.32, 0.02, 0.57), (0, 0.145, 1.90), grille)
    b.lathe([(0.0, 0.0), (0.02, 0.0), (0.0, 0.004)], (0, 0, 2.21), dark, 6)


def bin_(b: Builder) -> None:
    body, bag = (
        _plastic("body", GREY, 0.5),
        _plastic("bag", (0.02, 0.10, 0.32), 0.3),
    )
    b.lathe(
        [
            (0.0, 0.0),
            (0.17, 0.0),
            (0.21, 0.66),
            (0.225, 0.67),
            (0.225, 0.69),
            (0.20, 0.69),
            (0.19, 0.55),
            (0.0, 0.50),
        ],
        (0, 0, 0),
        body,
        20,
    )
    b.lathe(
        [
            (0.212, 0.60),
            (0.236, 0.63),
            (0.232, 0.705),
            (0.195, 0.70),
            (0.17, 0.60),
        ],
        (0, 0, 0),
        bag,
        20,
    )


def flight_case(b: Builder, number: int) -> None:
    """Road cases with aluminium edges and castors."""
    x, y, z = ((1.20, 0.60, 0.74), (0.62, 0.60, 0.95), (0.80, 0.55, 0.42))[
        number
    ]
    ply = surface(
        "ply",
        (BLACK, (0.02, 0.05, 0.14), (0.05, 0.05, 0.055))[number],
        0.5,
        dirt=0.3,
        scale=4,
        scuffs=0.4,
    )
    alu, dark = _steel("alu", 1.1), _plastic("dark", BLACK, 0.6)
    base = 0.13
    middle = base + z / 2
    b.box((x, y, z), (0, 0, middle), ply)
    e = 0.028
    dx, dy, dz = (length / 2 - e / 2 + 0.004 for length in (x, y, z))
    for i in (-1, 1):
        for j in (-1, 1):
            level = middle + j * dz
            b.box((x + 0.008, e, e), (0, i * dy, level), alu)
            b.box((e, y + 0.008, e), (i * dx, 0, level), alu)
            b.box((e, e, z + 0.008), (i * dx, j * dy, middle), alu)
            corner = (i * (x / 2 - 0.022), j * (y / 2 - 0.022))
            for k in (-1, 1):
                at = (*corner, middle + k * (z / 2 - 0.022))
                b.box((0.055,) * 3, at, alu)
            b.lathe(
                [
                    (0.0, 0.0),
                    (0.045, 0.01),
                    (0.05, 0.05),
                    (0.045, 0.09),
                    (0.02, 0.10),
                    (0.02, 0.13),
                ],
                (i * (x / 2 - 0.10), j * (y / 2 - 0.10), 0),
                dark,
                10,
            )
    lid = base + z * 0.72
    for side in (-1, 1):
        b.box((x + 0.006, 0.01, 0.03), (0, side * (y / 2), lid), alu)
        for px in (-x * 0.28, x * 0.28):
            b.box((0.11, 0.010, 0.11), (px, side * (y / 2 + 0.002), lid), alu)
            b.box((0.05, 0.02, 0.05), (px, side * (y / 2 + 0.006), lid), dark)
        b.box(
            (0.012, 0.16, 0.10),
            (side * (x / 2 + 0.001), 0, base + z * 0.45),
            dark,
        )
    label = _plastic("label", WHITE, 0.7)
    b.box(
        (0.24, 0.004, 0.10), (-x * 0.05, y / 2 + 0.002, base + z * 0.38), label
    )


def chair_stack(b: Builder) -> None:
    frame, seat = (
        _steel("frame", 0.6),
        _plastic("seat", (0.03, 0.10, 0.28), 0.45),
    )
    for i in range(6):
        z, y = 0.45 + i * 0.075, i * 0.022
        b.box((0.44, 0.42, 0.022), (0, y, z), seat)
        b.box((0.42, 0.022, 0.24), (0, y - 0.22, z + 0.34), seat, (0.12, 0, 0))
        for x in (-0.23, 0.23):
            b.tube(
                [
                    (x, y + 0.19, z - 0.44),
                    (x, y + 0.17, z - 0.01),
                    (x, y - 0.18, z - 0.01),
                    (x, y - 0.25, z + 0.44),
                ],
                0.010,
                frame,
                6,
            )
            b.tube(
                [(x, y - 0.22, z - 0.44), (x, y - 0.17, z - 0.01)],
                0.010,
                frame,
                6,
            )


def bench(b: Builder) -> None:
    """Players' bench, 2.4 m wide."""
    wood = surface(
        "wood", (0.36, 0.20, 0.09), 0.5, dirt=0.3, scale=2, scuffs=0.3
    )
    frame = _steel("frame", 0.5)
    for y in (-0.12, 0.0, 0.12):
        b.box((2.4, 0.105, 0.032), (0, y, 0.44), wood)
    for x in (-0.95, 0.0, 0.95):
        b.box((0.04, 0.34, 0.03), (x, 0, 0.41), frame)
        for y in (-0.15, 0.15):
            b.box((0.04, 0.035, 0.40), (x, y, 0.20), frame)
        b.box((0.04, 0.34, 0.03), (x, 0, 0.09), frame)


def bleacher(b: Builder) -> None:
    """Three-row stand, 4 m wide; the seats are free for people."""
    deck = surface(
        "deck", (0.30, 0.31, 0.32), 0.45, 0.4, dirt=0.25, scale=3, scuffs=0.3
    )
    frame, seat = (
        _steel("frame", 0.45),
        surface("seat", (0.34, 0.20, 0.10), 0.5, dirt=0.25, scuffs=0.2),
    )
    for row in range(3):
        y, z = 0.55 - row * 0.75, 0.42 + row * 0.36
        b.box((4.0, 0.30, 0.035), (0, y, z), seat)
        b.box((4.0, 0.46, 0.03), (0, y - 0.38, z - 0.10), deck)
        b.box((4.0, 0.02, 0.20), (0, y - 0.14, z - 0.13), deck)
        for x in np.linspace(-1.9, 1.9, 5):
            b.tube([(x, y, 0.01), (x, y, z)], 0.017, frame, 6)
            b.tube(
                [(x, y - 0.55, 0.01), (x, y - 0.55, z - 0.10)], 0.017, frame, 6
            )
            b.tube([(x, y - 0.55, 0.05), (x, y, z - 0.05)], 0.012, frame, 5)
    for x in np.linspace(-1.96, 1.96, 14):
        b.tube([(x, -1.52, 0.9), (x, -1.52, 2.05)], 0.009, frame, 5)
    for z in (0.95, 2.05):
        b.tube([(-1.98, -1.52, z), (1.98, -1.52, z)], 0.02, frame, 7)
    for x in (-1.98, 1.98):
        b.tube(
            [
                (x, -1.52, 0.01),
                (x, -1.52, 2.05),
                (x, -0.2, 1.65),
                (x, 0.55, 1.10),
                (x, 0.55, 0.3),
            ],
            0.02,
            frame,
            7,
        )
        for y in (-1.2, -0.85, -0.5, -0.15, 0.2):
            b.tube([(x, y, 0.40), (x, y, 1.45 - y * 0.42)], 0.008, frame, 5)


def extinguisher(b: Builder) -> None:
    red, dark, metal = (
        _plastic("red", (0.50, 0.012, 0.012), 0.25),
        _plastic("dark", BLACK),
        _steel(),
    )
    b.lathe(
        [
            (0.0, 0.0),
            (0.085, 0.005),
            (0.085, 0.42),
            (0.07, 0.47),
            (0.03, 0.50),
            (0.022, 0.53),
            (0.0, 0.53),
        ],
        (0, 0, 0),
        red,
        16,
    )
    b.box((0.03, 0.12, 0.035), (0, 0.02, 0.555), dark)
    b.box((0.018, 0.14, 0.012), (0, 0.05, 0.595), metal, (0.2, 0, 0))
    b.tube(
        [
            (0.02, 0.02, 0.55),
            (0.09, 0.05, 0.50),
            (0.11, 0.05, 0.30),
            (0.098, 0.04, 0.10),
        ],
        0.011,
        dark,
        7,
    )
    b.box((0.09, 0.002, 0.14), (0, 0.086, 0.28), _plastic("label", WHITE))
    b.box((0.24, 0.24, 0.01), (0, 0, 0.005), dark)


def gantry(b: Builder) -> None:
    """Wheeled lifting frame that teams hang their robots from."""
    tone = surface("tone", (0.02, 0.09, 0.30), 0.4, 0.1, dirt=0.2, scuffs=0.3)
    dark, metal = _plastic("dark", BLACK), _steel()
    for x in (-0.60, 0.60):
        b.box((0.06, 1.10, 0.05), (x, 0, 0.12), tone)
        b.box((0.05, 0.05, 1.62), (x, 0, 0.95), tone)
        b.tube([(x, 0.42, 0.14), (x, 0.02, 0.75)], 0.014, tone, 6)
        b.tube([(x, -0.42, 0.14), (x, -0.02, 0.75)], 0.014, tone, 6)
        for y in (-0.50, 0.50):
            b.lathe(
                [
                    (0.0, 0.0),
                    (0.04, 0.008),
                    (0.045, 0.045),
                    (0.04, 0.085),
                    (0.0, 0.095),
                ],
                (x, y, 0),
                dark,
                10,
            )
    b.box((1.32, 0.07, 0.07), (0, 0, 1.78), tone)
    b.box((0.09, 0.09, 0.12), (0.05, 0, 1.69), metal)
    b.tube([(0.05, 0, 1.64), (0.05, 0, 1.22)], 0.006, metal, 5)
    b.tube([(-0.12, 0, 1.12), (0.05, 0, 1.22), (0.22, 0, 1.12)], 0.010, dark, 6)
    for x in (-0.12, 0.22):
        b.box((0.03, 0.004, 0.30), (x, 0, 0.98), dark)


def boxes(b: Builder, number: int) -> None:
    """Cardboard boxes, some open."""
    rng = np.random.default_rng(40 + number)
    card = surface("card", (0.36, 0.22, 0.11), 0.85, dirt=0.2, scale=3)
    tape, ink = (
        surface("tape", (0.45, 0.33, 0.17), 0.3),
        surface("ink", INK, 0.8),
    )
    z = 0.0
    sizes = (
        [(0.60, 0.42, 0.40), (0.45, 0.35, 0.30)]
        if number == 0
        else [(0.78, 0.55, 0.52), (0.60, 0.40, 0.38), (0.38, 0.30, 0.24)]
    )
    for i, (x, y, h) in enumerate(sizes):
        turn = float(rng.uniform(-0.2, 0.2))
        shift = float(rng.uniform(-0.04, 0.04))
        c, s = math.cos(turn), math.sin(turn)
        b.box((x, y, h), (shift, 0, z + h / 2), card, (0, 0, turn))
        b.box(
            (x + 0.003, 0.06, h * 0.25),
            (shift, 0, z + h * 0.876),
            tape,
            (0, 0, turn),
        )
        for px in (-0.25, 0.1):
            b.box(
                (x * 0.14, 0.002, h * 0.12),
                (
                    shift + c * px * x - s * (y / 2),
                    s * px * x + c * (y / 2),
                    z + h * 0.25,
                ),
                ink,
                (0, 0, turn),
            )
        z += h + 0.001
        if i == len(sizes) - 1 and number == 0:
            for side in (-1, 1):
                b.box(
                    (x, y * 0.45, 0.004),
                    (
                        shift - s * side * y * 0.68,
                        c * side * y * 0.68,
                        z + 0.07,
                    ),
                    card,
                    (side * 0.6, 0, turn),
                )


def water(b: Builder) -> None:
    """Shrink-wrapped bottles and two singles."""
    clear = _plastic("bottle", (0.30, 0.42, 0.52), 0.12)
    cap = _plastic("cap", SKY)
    shape = [
        (0.0, 0.0),
        (0.031, 0.0),
        (0.032, 0.17),
        (0.013, 0.215),
        (0.013, 0.225),
    ]
    top = [(0.015, 0.222), (0.015, 0.24), (0.0, 0.24)]
    spots = [
        (i * 0.066 - 0.165, j * 0.066 - 0.066)
        for i in range(6)
        for j in range(3)
    ] + [(0.30, 0.05), (0.36, -0.08)]
    for x, y in spots:
        b.lathe(shape, (x, y, 0), clear, 7)
        b.lathe(top, (x, y, 0), cap, 6)


def crates(b: Builder) -> None:
    """Stacked euro containers with spare parts."""
    grey, blue, dark = (
        _plastic("grey", GREY, 0.6),
        _plastic("blue", NAVY, 0.55),
        _plastic("dark", BLACK),
    )
    for i, material in enumerate((grey, blue, grey)):
        z = i * 0.225
        b.box((0.60, 0.40, 0.21), (0, 0, z + 0.105), material, skip="+z")
        b.box((0.615, 0.415, 0.022), (0, 0, z + 0.205), material)
        for x in (-0.2, 0, 0.2):
            b.box((0.012, 0.408, 0.17), (x, 0, z + 0.10), material)
        b.box((0.12, 0.012, 0.03), (0, 0.202, z + 0.16), dark)
    b.box((0.30, 0.18, 0.06), (-0.08, 0.04, 0.70), dark, (0, 0, 0.3))
    b.tube([(0.05, -0.12, 0.69), (0.22, 0.10, 0.70)], 0.02, _steel(), 7)


def workbench(b: Builder) -> None:
    """Team table with an opened robot, chargers and tools."""
    top = surface("top", (0.70, 0.70, 0.68), 0.5, dirt=0.2, scale=3, scuffs=0.2)
    frame, dark, pale = (
        _steel("frame", 0.3),
        _plastic("dark", BLACK, 0.4),
        _plastic("pale", WHITE),
    )
    tone, screen_ = _plastic("tone", ORANGE), _desktop("screen")
    b.box((1.8, 0.8, 0.03), (0, 0, 0.745), top)
    for x in (-0.78, 0.78):
        for y in (-0.34, 0.34):
            b.tube([(x, y, 0.01), (x, y, 0.735)], 0.018, frame, 8)
        b.box((0.03, 0.70, 0.03), (x, 0, 0.70), frame)
    _laptop(b, (0.55, 0.05, 0.76), -0.2, screen_, dark)
    _laptop(b, (-0.62, -0.05, 0.76), 0.25, screen_, pale)
    # A leg and a torso shell under repair.
    b.box((0.20, 0.13, 0.26), (-0.12, 0.10, 0.89), dark, (0, 0, 0.4))
    b.tube(
        [(0.02, 0.12, 0.80), (0.20, 0.22, 0.80), (0.32, 0.12, 0.80)],
        0.036,
        dark,
        10,
    )
    b.box((0.18, 0.09, 0.05), (0.30, 0.10, 0.79), pale, (0, 0, 0.8))
    b.box((0.17, 0.10, 0.07), (-0.02, -0.25, 0.795), tone, (0, 0, 0.1))
    b.box((0.17, 0.10, 0.07), (-0.02, -0.25, 0.870), dark, (0, 0, 0.16))
    b.box((0.30, 0.20, 0.12), (0.78, 0.22, 0.82), tone, (0, 0, 0.05))
    for i in range(5):
        b.tube(
            [(0.10 + i * 0.03, -0.32, 0.768), (0.13 + i * 0.028, -0.18, 0.768)],
            0.007,
            tone if i % 2 else dark,
            6,
        )
    b.box((0.60, 0.40, 0.26), (-0.35, 0.05, 0.13), _plastic("crate", NAVY, 0.6))
    b.box((0.42, 0.30, 0.20), (0.35, 0.10, 0.10), dark)
    b.tube(
        [
            (-0.5, -0.38, 0.77),
            (-0.48, -0.42, 0.72),
            (-0.46, -0.41, 0.3),
            (-0.2, -0.38, 0.012),
            (0.5, -0.35, 0.012),
        ],
        0.005,
        dark,
        5,
    )


def counter(b: Builder) -> None:
    """Registration counter with a printed front."""
    canvas = Canvas(1.6 / 1.0, TEAL)
    canvas.text("INFO", (0.8, 0.62), 0.34, PAPER, align="CENTER", weight=0.015)
    canvas.text(
        "schedule  -  results  -  lost robots",
        (0.8, 0.30),
        0.075,
        PAPER,
        align="CENTER",
    )
    art = surface("art", PAPER, 0.45, image=canvas.image("art", 384))
    side, top = _plastic("side", WHITE), surface("top", (0.30, 0.17, 0.08), 0.4)
    b.box((1.6, 0.45, 1.0), (0, 0, 0.5), side, skip="+y")
    b.picture(
        panel(0.8, (0.225, 0), (0.225, 1.0)),
        art,
    )
    b.box((1.7, 0.55, 0.035), (0, 0, 1.017), top)
    b.box((0.22, 0.30, 0.02), (0.4, 0, 1.045), side, (0, 0, 0.2))


def plant(b: Builder) -> None:
    pot, leaf = (
        _plastic("pot", (0.10, 0.10, 0.11)),
        surface("leaf", (0.025, 0.10, 0.02), 0.45, dirt=0.4, scale=8),
    )
    b.lathe(
        [
            (0.0, 0.0),
            (0.15, 0.0),
            (0.19, 0.42),
            (0.17, 0.42),
            (0.16, 0.36),
            (0.0, 0.36),
        ],
        (0, 0, 0),
        pot,
        16,
    )
    rng = np.random.default_rng(8)
    for _ in range(46):
        a, lean, high = (
            rng.uniform(0, 6.28),
            rng.uniform(0.1, 0.42),
            rng.uniform(0.35, 1.15),
        )
        c, s = math.cos(a), math.sin(a)
        w = rng.uniform(0.03, 0.055)
        spine = [
            (0.03, 0.36, 0.3),
            (lean * 0.45, 0.36 + high * 0.6, 1.0),
            (lean * 0.85, 0.36 + high, 0.9),
            (lean * 1.25, 0.36 + high * 0.92, 0.05),
        ]
        points = []
        for r, z, k in spine:
            points += [
                (c * r - s * w * k, s * r + c * w * k, z),
                (c * r + s * w * k, s * r - c * w * k, z),
            ]
        quads = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(3)]
        b.add(points, [*quads, *[q[::-1] for q in quads]], leaf, smooth=False)


def floor_tape(b: Builder, number: int) -> None:
    """Marking tape on the hall floor: a corner, or a crossed-out spot."""
    tone = surface(
        "tape",
        ((0.75, 0.50, 0.01), (0.62, 0.62, 0.60))[number],
        0.45,
        dirt=0.3,
        scale=6,
        scuffs=0.5,
    )
    z = 0.0015

    def strip(x0: float, y0: float, x1: float, y1: float) -> None:
        d = np.array([x1 - x0, y1 - y0])
        n = np.array([-d[1], d[0]]) / np.linalg.norm(d) * 0.025
        b.add(
            [
                (x0 - n[0], y0 - n[1], z),
                (x1 - n[0], y1 - n[1], z),
                (x1 + n[0], y1 + n[1], z),
                (x0 + n[0], y0 + n[1], z),
            ],
            [(0, 1, 2, 3)],
            tone,
        )

    if number == 0:
        strip(-1.5, 0, 1.5, 0)
        strip(-1.475, 0.0, -1.475, 0.9)
        strip(0.4, 0.05, 1.0, 0.65)
    else:
        for i in range(4):
            strip(-1.45 + i * 0.78, 0, -0.95 + i * 0.78, 0)


# name: (builder, number, map size, texel share of pictures)
MODELS: dict[str, tuple] = {
    **{f"board_{i}": (board, i, 1024, 1.0) for i in range(8)},
    **{f"fence_{i}": (fence, i, 256, 1.0) for i in range(2)},
    **{f"table_{i}": (table, i, 512, 1.0) for i in range(3)},
    "chair": (chair, None, 512, 1.0),
    **{f"case_{i}": (case, i, 512, 1.0) for i in range(3)},
    "monitor_0": (monitor, None, 512, 1.6),
    "tripod_0": (tripod, None, 256, 1.0),
    "barrier_0": (barrier, None, 256, 1.0),
    **{f"rollup_{i}": (rollup, i, 1024, 2.2) for i in range(3)},
    **{f"sponsor_wall_{i}": (sponsor_wall, i, 1024, 3.0) for i in range(4)},
    "screen_stand": (screen, None, 256, 1.0),
    **{f"road_barrier_{i}": (road_barrier, i, 512, 1.0) for i in range(2)},
    "cable_cover": (cable_cover, None, 512, 1.0),
    **{f"cables_{i}": (cables, i, 256, 1.0) for i in range(3)},
    "speaker": (speaker, None, 256, 1.0),
    "bin": (bin_, None, 256, 1.0),
    **{f"flight_case_{i}": (flight_case, i, 512, 1.0) for i in range(3)},
    "chair_stack": (chair_stack, None, 256, 1.0),
    "bench": (bench, None, 512, 1.0),
    "bleacher": (bleacher, None, 512, 1.0),
    "extinguisher": (extinguisher, None, 256, 1.0),
    "gantry": (gantry, None, 256, 1.0),
    **{f"boxes_{i}": (boxes, i, 512, 1.0) for i in range(2)},
    "water": (water, None, 256, 1.0),
    "crates": (crates, None, 512, 1.0),
    "workbench": (workbench, None, 512, 1.0),
    "counter": (counter, None, 512, 1.5),
    "plant": (plant, None, 256, 1.0),
    **{f"floor_tape_{i}": (floor_tape, i, 256, 1.0) for i in range(2)},
}
PICTURES = ("front", "art", "screen", "skirt")


def build(asset_id: str) -> dict | None:
    model, number, size, share = MODELS[asset_id]
    builder = Builder()
    extra = model(builder) if number is None else model(builder, number)
    builder.finish(
        asset_id,
        size,
        bevel=0.004 if model in (case, flight_case, screen) else 0.0,
        scales=(lambda name: share if name.split(".")[0] in PICTURES else 1.0)
        if share != 1.0
        else None,
    )
    return extra
