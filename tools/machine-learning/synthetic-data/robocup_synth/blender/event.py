"""Event graphics and wall modules. The print sheet also fits the A-frames."""

import math

import bpy

from .solids import (
    INK,
    NAVY,
    PAPER,
    RED,
    TEAL,
    Builder,
    Canvas,
    panel,
    surface,
)

# Reading across from the bottom. Each row has a mix of light and dark signs.
NAMES = [
    f"{word} {number:02}"
    for number in range(1, 6)
    for word in (
        "Field",
        "Pool",
        "Hall",
        "Round",
        "Team",
        "Stage",
        "Match",
        "Zone",
    )
]
LINES = (
    "ROBOT SOCCER",
    "SKILLS CHALLENGE",
    "Team practice",
    "QUALIFYING",
    "ROUND ROBIN",
    "Exhibition",
    "Open tournament",
    "Warm up",
)
OCHRE = (0.87, 0.46, 0.035)
PLUM = (0.20, 0.025, 0.17)
MINT = (0.36, 0.76, 0.56)
COLORS = [
    (PAPER, NAVY, RED),
    (PLUM, PAPER, MINT),
    (TEAL, PAPER, OCHRE),
    (OCHRE, INK, INK),
    (INK, PAPER, MINT),
    (PAPER, TEAL, TEAL),
    (RED, PAPER, PAPER),
    (NAVY, PAPER, OCHRE),
    (MINT, INK, NAVY),
    (PAPER, INK, PLUM),
    ((0.39, 0.41, 0.41), INK, PAPER),
]


def _sheet() -> bpy.types.Image:
    sheet = Canvas(2.4, INK)
    sheet.scene.render.dither_intensity = 0
    for i, name in enumerate(NAMES):
        x, y = 0.3 * (i % 4), 0.1 * (i // 4)
        bg, ink, accent = COLORS[i % len(COLORS)]
        sheet.rect(x, y, x + 0.30, y + 0.10, bg)
        line = LINES[i * 3 % len(LINES)]
        style = i % 6
        if style in (0, 3):
            sheet.text(
                name.upper(),
                (x + 0.15, y + 0.059),
                0.055,
                ink,
                "CENTER",
                0.018,
                0.254,
            )
            sheet.text(line, (x + 0.15, y + 0.024), 0.017, ink, "CENTER")
            if style == 3:
                sheet.polygon([(x, y), (x + 0.043, y), (x, y + 0.10)], accent)
        elif style == 1:
            sheet.rect(x + 0.009, y + 0.016, x + 0.071, y + 0.084, accent)
            sheet.text(
                name[0], (x + 0.04, y + 0.05), 0.061, bg, "CENTER", 0.022
            )
            sheet.text(
                name.lower(), (x + 0.091, y + 0.05), 0.052, ink, width=0.19
            )
        elif style == 2:
            sheet.text(
                name,
                (x + 0.024, y + 0.05),
                0.065,
                ink,
                weight=0.014,
                width=0.22,
            )
            sheet.rect(x + 0.024, y + 0.011, x + 0.161, y + 0.017, accent)
        else:
            # Small type blocks and offset rules. No standalone pictograms.
            sheet.text(
                f"{i + 10}",
                (x + 0.048, y + 0.052),
                0.052,
                accent,
                "CENTER",
                0.018,
                0.06,
            )
            sheet.rect(x + 0.014, y + 0.016, x + 0.073, y + 0.023, accent)
            sheet.text(
                name if style == 4 else name.upper(),
                (x + 0.094, y + 0.06),
                0.049,
                ink,
                weight=0.012,
                width=0.184,
            )
            sheet.text(line, (x + 0.095, y + 0.029), 0.016, ink, width=0.184)
        # The right half is for tall backdrops. Keep all four margins dark
        # and break up the type so no glyph spans a post's height.
        left, bottom = 1.2 + 0.15 * (i % 8), 0.20 * (i // 8)
        cloth = (NAVY, INK, PLUM, TEAL)[i % 4]
        sheet.rect(left, bottom, left + 0.15, bottom + 0.2, cloth)
        for row in range(3):
            y = bottom + 0.055 + row * 0.046
            x = left + (0.068 if row == 1 else 0.082)
            sheet.rect(x - 0.056, y - 0.020, x + 0.056, y + 0.020, bg)
            sheet.text(name, (x, y), 0.031, ink, "CENTER", 0.015, 0.096)
    return sheet.image("event", 960)


def prints() -> dict:
    # Flat artwork needs exact UVs and no auxiliary maps.
    image = _sheet()
    mat = bpy.data.materials.new("paper")
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    texture = nodes.new("ShaderNodeTexImage")
    texture.image = image
    mat.node_tree.links.new(
        texture.outputs["Color"], nodes["Principled BSDF"].inputs["Base Color"]
    )
    mesh = bpy.data.meshes.new("sheet")
    mesh.from_pydata(
        panel(0.6, (0, 0), (0, 1)),
        [],
        [(0, 1, 2, 3)],
    )
    mesh.uv_layers.new().data.foreach_set("uv", [0, 0, 1, 0, 1, 1, 0, 1])
    mesh.materials.append(mat)
    bpy.context.scene.collection.objects.link(
        bpy.data.objects.new("event", mesh)
    )
    return {"count": len(NAMES), "columns": 4, "wall_columns": 8}


def drape(b: Builder) -> None:
    fabric = surface(
        "velour", (0.054, 0.042, 0.078), 0.94, dirt=0.36, grain=0.5
    )
    b.picture(
        panel(1.99, (0.16, 0.09), (0.16, 3.8)),
        fabric,
        grid=(76, 5),
        shape=lambda u, v: (
            0.055 * math.sin(99 * u + 2 * v) + 0.031 * math.sin(34 * u - 3 * v)
        ),
    )
    b.tube([(-2, 0.16, 3.83), (2, 0.16, 3.83)], 0.04, surface("rail", INK), 6)


def workshop(b: Builder) -> None:
    steel = surface("galvanized", (0.4, 0.4, 0.37), 0.48, 0.65, dirt=0.35)
    paint = surface(
        "enamel", (0.061, 0.097, 0.115), 0.69, scuffs=0.55, dirt=0.4
    )
    b.box((3.997, 0.035, 1.56), (0, 0.023, 0.78), paint)
    b.box((4, 0.08, 0.14), (0, 0.055, 1.52), steel)
    for z in (2.84, 3.02):
        b.tube([(-2, 0.112, z), (2, 0.112, z)], 0.061, steel, 8)
    for x in (-1.36, 1.36):
        b.box((0.055, 0.16, 0.44), (x, 0.08, 2.93), paint)
    b.tube(
        [
            (-0.9, 0.13, 2.84),
            (-0.9, 0.13, 2.34),
            (-0.76, 0.13, 2.2),
            (0.18, 0.13, 2.2),
            (0.18, 0.13, 1.56),
        ],
        0.026,
        surface("feed", RED),
        6,
    )


def stall(b: Builder) -> None:
    frame = surface("anodised", (0.066, 0.072, 0.078), 0.58, 0.45)
    panel = surface("felt", (0.22, 0.19, 0.16), 0.92, dirt=0.28)
    for i in range(4):
        b.box((0.99, 0.054, 2.46), (i - 1.5, 0.15, 1.23), panel)
        b.box((0.028, 0.08, 2.5), (i - 1.98, 0.15, 1.25), frame)
    b.box((4, 0.082, 0.08), (0, 0.15, 2.45), frame)
    paper = Canvas(0.72, PAPER)
    paper.rect(0, 0.68, 0.72, 1, TEAL)
    paper.text("FORUM", (0.05, 0.84), 0.16, PAPER)
    for i, title in enumerate(("Talks", "Exhibits", "Workshops")):
        paper.text(title, (0.055, 0.56 - i * 0.18), 0.103, INK)
        paper.text(str(i + 2), (0.61, 0.56 - i * 0.18), 0.1, RED)
    art = surface("notice", PAPER, image=paper.image("poster", 256))
    b.picture(
        [
            (0.91, 0.18, 1.11),
            (0.37, 0.18, 1.11),
            (0.37, 0.18, 1.86),
            (0.91, 0.18, 1.86),
        ],
        art,
    )
    carton = surface("card", (0.36, 0.185, 0.083), 0.92, dirt=0.32)
    for i in range(3):
        b.box(
            (0.68, 0.46, 0.39),
            (-1.28, 0.45, 0.2 + i * 0.4),
            carton,
            (0, 0, 0.07 * i),
        )
        b.box(
            (0.09, 0.47, 0.02),
            (-1.28, 0.45, 0.392 + i * 0.4),
            frame,
            (0, 0, 0.07 * i),
        )


def build(asset_id: str) -> dict:
    if asset_id == "event_prints":
        return prints()
    b = Builder()
    {"hall_drape": drape, "hall_workshop": workshop, "hall_stall": stall}[
        asset_id
    ](b)
    b.finish(asset_id, 256)
    return {}
