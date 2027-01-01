"""Dress the field and crowd poses of a single adult."""

import os
from dataclasses import dataclass
from itertools import chain, pairwise
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector
from mathutils.kdtree import KDTree

from .cast import CAST, Person, pose_sets
from .garments import (
    Cloth,
    Fabric,
    cut,
    drape,
    lip,
    press_hems,
    push_out,
    relax,
    soften,
    surface,
    transfer,
)
from .hair import grow
from .makehuman import BODY, SIDES, Rig, Source
from .materials import packed
from .mesh import quads, vertex_normals
from .people_poses import POSES, take
from .skin import paint

# Minimum half-width of the pattern at cuff, knee and crotch, in metres.
LEGS = {
    "straight": (0.058, 0.066, 0.094),
    "slim": (0.049, 0.058, 0.087),
    "jogger": (0.046, 0.071, 0.098),
    "wide": (0.075, 0.083, 0.103),
    "shorts": (0.0, 0.092, 0.111),
}
FABRICS = {
    "straight": Fabric(0.32, 14, 0.9),
    "slim": Fabric(0.40, 18, 1.4),
    "jogger": Fabric(0.25, 9, 0.35),
    "wide": Fabric(0.25, 9, 0.30),
    "shorts": Fabric(0.25, 10, 0.5),
    "tee": Fabric(0.18, 8, 0.12),
    "polo": Fabric(0.22, 9, 0.25),
    "sleeves": Fabric(0.20, 8, 0.15),
    "hoodie": Fabric(0.40, 12, 1.2),
}
# Share of the arm that the sleeve covers, and the hem below the hip joint.
TOPS = {
    "tee": (0.36, 0.03, 0.016),
    "polo": (0.38, 0.02, 0.014),
    "sleeves": (0.97, 0.03, 0.013),
    "hoodie": (0.98, 0.01, 0.022),
}
NEAR = {"skin": 5200, "hair": 1500, "top": 5000, "bottom": 5600, "gear": 900}
FAR = {
    "skin": 2100,
    "hair": 420,
    "top": 1750,
    "bottom": 1650,
    "gear": 160,
    "sock": 200,
}
# What covers a part.
LAYERS = {"skin": ("top", "bottom"), "sock": ("bottom",), "bottom": ("top",)}


class Figure:
    """One person's body and garments in the rest pose."""

    def __init__(self, person: Person, source: Source) -> None:
        self.person, self.source = person, source
        origin = {
            "mixed": {"caucasian": 0.4, "african": 0.35, "asian": 0.25}
        }.get(person.origin, {person.origin: 1.0})
        self.points = source.shape(
            male=person.male,
            age=person.age,
            muscle=person.muscle,
            weight=person.weight,
            height=person.height,
            origin=origin,
            details=person.details,
        )
        self.rig = Rig(source, self.points)
        self.body = source.faces[source.groups == "body"]
        self.tights = source.faces[source.groups == "helper-tights"]
        self.sole = float(self.points[:BODY, 2].min())
        self.bottoms = {n: self._trousers(n) for n in (1, 2)}
        self.tops = {n: self._shirt(n) for n in (1, 2)}
        self.shoes = {side: self._shoe(side) for side in SIDES}
        self.hair: tuple[np.ndarray, list, np.ndarray]

    def joint(self, name: str) -> np.ndarray:
        return self.rig.heads[self.rig.index[name]]

    def _trousers(self, levels: int) -> Cloth:
        style = self.person.bottom
        cuff, knee_radius, thigh = LEGS[style]
        hip, knee, ankle = (
            self.joint(f"{n}.L") for n in ("upperleg01", "lowerleg01", "foot")
        )
        waist = float(self.joint("root")[2]) + 0.075
        end = knee[2] + 0.065 if style == "shorts" else ankle[2] + 0.005
        points, faces = cut(
            self.points,
            self.tights,
            [((0, 0, waist), (0, 0, 1)), ((0, 0, end), (0, 0, -1))],
            levels,
        )
        weights = transfer(
            points, self.points, self.tights, self.source.weights
        )
        crotch = float(hip[2]) - 0.09
        loose = points.copy()
        for side, sign in SIDES.items():
            mask = points[:, 0] * sign > 0
            z = points[mask, 2]
            joints = [
                self.joint(f"{n}.{side}")
                for n in ("foot", "lowerleg01", "upperleg01")
            ]
            heights = [j[2] for j in joints]
            centre = np.stack(
                [
                    np.interp(z, heights, [j[axis] for j in joints])
                    for axis in (0, 1)
                ],
                axis=1,
            )
            delta = points[mask, :2] - centre
            radius = np.linalg.norm(delta, axis=1)
            wanted = np.interp(
                z, [heights[0], heights[1], crotch], [cuff, knee_radius, thigh]
            )
            leg = np.clip((crotch + 0.09 - z) / 0.2, 0, 1)
            # Leave more room front to back for the knee and calf. A
            # circular minimum section inflates the sides of each leg.
            direction = delta / np.maximum(radius, 1e-6)[:, None]
            depth = 1 + 0.12 * np.clip((z - end) / 0.22, 0, 1)
            section = np.hypot(direction[:, 0], direction[:, 1] / depth)
            ease = 0.012 - 0.005 * leg
            new = np.maximum(
                radius + ease, wanted * leg / np.maximum(section, 1e-6)
            )
            loose[mask, :2] = centre + direction * new[:, None]
            x = loose[mask, 0] * sign
            loose[mask, 0] = np.maximum(x, 0.004 * leg) * sign
        # Both legs meet in a smooth front and seat.
        middle = np.exp(-((points[:, 0] / 0.035) ** 2)) * (
            points[:, 2] > crotch + 0.02
        )
        loose = soften(loose, faces, middle, 12 * levels)
        if style != "shorts":
            # Surplus length piles up on the shoe.
            extra = {"straight": 0.030, "slim": 0.022, "wide": 0.036}
            low = np.clip((knee[2] - points[:, 2]) / (knee[2] - end), 0, 1)
            loose[:, 2] -= low * extra.get(style, 0.02)
        pinned = np.clip((points[:, 2] - waist + 0.045) / 0.02, 0, 1)
        return Cloth(loose, faces, weights, pinned)

    def _arm_joints(self, side: str) -> list[np.ndarray]:
        return [
            self.joint(f"{name}.{side}")
            for name in ("upperarm01", "lowerarm01", "wrist")
        ]

    def _arm(self, points: np.ndarray, side: str) -> np.ndarray:
        """Fraction along the arm, from shoulder (0) to wrist (1)."""
        chain = self._arm_joints(side)
        lengths = [np.linalg.norm(b - a) for a, b in pairwise(chain)]
        best = np.full(len(points), np.inf)
        value = np.zeros(len(points))
        start = 0.0
        for a, b, length in zip(chain, chain[1:], lengths, strict=False):
            raw = (points - a) @ (b - a) / length**2
            t = np.clip(raw, 0, 1)
            distance = np.linalg.norm(points - a - t[:, None] * (b - a), axis=1)
            closer = distance < best
            best = np.where(closer, distance, best)
            # Let the ends run past 0 and 1.
            value = np.where(
                closer, (start + raw * length) / sum(lengths), value
            )
            start += length
        return value

    def _arm_mask(self, weights: np.ndarray, side: str) -> np.ndarray:
        columns = [
            i
            for name, i in self.rig.index.items()
            if name.endswith(side)
            and name.startswith(
                ("upperarm", "lowerarm", "wrist", "finger", "metacarpal")
            )
        ]
        return weights[:, columns].sum(axis=1)

    def _sleeve_planes(self, sleeve: float) -> dict:
        planes = {}
        for side in SIDES:
            chain = self._arm_joints(side)
            first = np.linalg.norm(chain[1] - chain[0])
            second = np.linalg.norm(chain[2] - chain[1])
            along = sleeve * (first + second)
            if along < first:
                a, b, t = chain[0], chain[1], along / first
            else:
                a, b, t = chain[1], chain[2], (along - first) / second
            planes[side] = (a + (b - a) * t, (b - a) / np.linalg.norm(b - a))
        return planes

    def _shirt(self, levels: int) -> Cloth:
        style = self.person.top
        sleeve, below, ease = TOPS[style]
        hem = float(self.joint("upperleg01.L")[2]) - below
        neck = self.joint("neck01")
        planes = self._sleeve_planes(sleeve)
        collar = neck + np.array([0, 0.0, 0.012])
        points, faces = cut(
            self.points,
            self.tights,
            [((0, 0, hem), (0, 0, -1)), (collar, (0, 0.42, 0.91))],
            levels,
            parts=[
                (self._arm_mask(self.source.weights, side) > 0.5, *planes[side])
                for side in SIDES
            ],
        )
        weights = transfer(
            points, self.points, self.tights, self.source.weights
        )
        loose = points.copy()
        # Sleeves: push away from the arm axis.
        arm = np.zeros(len(points))
        for side in SIDES:
            mask = self._arm_mask(weights, side)
            arm = np.maximum(arm, mask)
            chain = self._arm_joints(side)
            best, foot = np.full(len(points), np.inf), points.copy()
            for a, b in pairwise(chain):
                t = np.clip((points - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
                spot = a + t[:, None] * (b - a)
                distance = np.linalg.norm(points - spot, axis=1)
                closer = distance < best
                best = np.where(closer, distance, best)
                foot[closer] = spot[closer]
            t = self._arm(points, side)
            wide = np.interp(
                t,
                [0, 0.4, 1],
                {
                    "tee": (0.050, 0.066, 0.070),
                    "polo": (0.050, 0.062, 0.066),
                    "sleeves": (0.050, 0.054, 0.040),
                    "hoodie": (0.058, 0.066, 0.047),
                }[style],
            )
            new = np.maximum(best + ease * 0.7, wide)
            out = foot + (points - foot) / best[:, None] * new[:, None]
            blend = np.clip((mask - 0.35) / 0.5, 0, 1)[:, None]
            loose = loose * (1 - blend) + out * blend
        # Torso: cloth hangs straight down from the widest part above.
        torso = 1 - np.clip((arm - 0.15) / 0.5, 0, 1)
        axis = np.array([0, float(self.joint("spine03")[1]) + 0.045])
        delta = points[:, :2] - axis
        radius = np.linalg.norm(delta, axis=1)
        angle = np.arctan2(delta[:, 1], delta[:, 0])
        bins = ((angle + np.pi) / (2 * np.pi) * 24).astype(int) % 24
        hang = radius.copy()
        chest = float(self.joint("spine01")[2])
        for index in range(24):
            mask = np.flatnonzero((bins == index) & (arm < 0.3))
            order = mask[np.argsort(-points[mask, 2])]
            high = order[points[order, 2] < chest + 0.04]
            if len(high):
                hang[high] = np.maximum.accumulate(radius[high])
        new = np.maximum(radius + ease, hang * 0.97 + ease * 0.6)
        spread = axis + delta / np.maximum(radius, 1e-6)[:, None] * new[:, None]
        upper = np.clip((chest + 0.12 - points[:, 2]) / 0.12, 0, 1)
        share = (torso * upper)[:, None]
        loose[:, :2] = loose[:, :2] * (1 - share) + spread * share
        loose = soften(loose, faces, torso * upper, 30 * levels)
        # Around neck and shoulders only a thin gap.
        near = push_out(
            loose, surface(self.points, self.body), 0.007, reach=0.08
        )
        pinned = np.clip(
            1 - ((points - collar) @ np.array([0, -0.42, -0.91])) / 0.02, 0, 1
        ) * (arm < 0.2)
        return Cloth(near, faces, weights, pinned)

    def _shoe(self, side: str) -> np.ndarray:
        """Shoe frame of the rest pose: ankle above the origin, toes at +Y."""
        ankle = self.joint(f"foot.{side}")
        toe = (self.joint(f"toe2-1.{side}") + self.joint(f"toe3-1.{side}")) / 2
        forward = toe[:2] - ankle[:2]
        forward /= np.linalg.norm(forward)
        mask = self._foot_mask(side)
        foot = self.points[:BODY][mask]
        along = (foot[:, :2] - ankle[:2]) @ forward
        length = float(np.ptp(along))
        frame = np.eye(4)
        scale = (length + 0.030) / 0.30
        frame[:2, 0] = np.array([forward[1], -forward[0]]) * scale
        frame[:2, 1] = forward * scale
        frame[2, 2] = scale
        # The last has its ankle 0.082 m in front of the heel's end.
        heel = along.min() - 0.012
        frame[:2, 3] = ankle[:2] + forward * (heel + 0.082 * scale)
        frame[2, 3] = self.sole - 0.024 * scale
        return frame

    def _foot_mask(self, side: str) -> np.ndarray:
        columns = [
            i
            for name, i in self.rig.index.items()
            if name.endswith(side) and name.startswith(("foot", "toe"))
        ]
        return self.source.weights[:BODY, columns].sum(axis=1) > 0.6

    def shod(self) -> np.ndarray:
        """Body vertices inside the shoes."""
        inside = np.zeros(BODY, bool)
        for side, sign in SIDES.items():
            frame = np.linalg.inv(self.shoes[side])
            local = self.points[:BODY] @ frame[:3, :3].T + frame[:3, 3]
            inside |= (self.points[:BODY, 0] * sign > 0) & (local[:, 2] < 0.06)
        return inside

    def covered(self) -> np.ndarray:
        """Body vertices that clothes and shoes always hide."""
        points = self.points[:BODY]
        weights = self.source.weights[:BODY]
        sleeve = TOPS[self.person.top][0]
        hidden = np.zeros(BODY, bool)
        for side in SIDES:
            mask = self._arm_mask(weights, side) > 0.5
            hidden |= mask & (self._arm(points, side) < sleeve - 0.10)
        legs = weights[
            :,
            [
                i
                for n, i in self.rig.index.items()
                if n.startswith(
                    ("upperleg", "lowerleg", "foot", "toe", "pelvis")
                )
            ],
        ].sum(axis=1)
        arm = np.maximum(*(self._arm_mask(weights, side) for side in SIDES))
        collar = float(self.joint("neck01")[2])
        hidden |= (points[:, 2] < collar - 0.065) & (arm < 0.5) & (legs < 0.5)
        if self.person.bottom == "shorts":
            knee = float(self.joint("lowerleg01.L")[2])
            hidden |= (legs >= 0.5) & (points[:, 2] > knee + 0.125)
        else:
            hidden |= legs >= 0.5
        return hidden


def shoe_shell(frame: np.ndarray) -> tuple[np.ndarray, list]:
    """A plain hull that keeps cuffs off every shoe style."""
    rings = np.array(
        # along, half width, top
        [
            [-0.085, 0.020, 0.095],
            [-0.070, 0.040, 0.100],
            [0.000, 0.045, 0.100],
            [0.050, 0.046, 0.090],
            [0.110, 0.053, 0.066],
            [0.170, 0.050, 0.052],
            [0.215, 0.020, 0.035],
        ]
    )
    angles = np.linspace(0, np.pi, 9)
    points = [
        [width * np.cos(a), along, max(0.0, top * np.sin(a) ** 0.6)]
        for along, width, top in rings
        for a in angles
    ]
    faces = [f[::-1] for f in quads(len(rings), len(angles))]
    homogeneous = np.c_[np.array(points), np.ones(len(points))]
    return (homogeneous @ frame.T)[:, :3], faces


@dataclass
class Part:
    points: np.ndarray
    faces: list
    uv: np.ndarray  # One pair per face corner.
    hems: np.ndarray | None = None  # Vertices whose line must stay smooth.

    def fixed(self) -> np.ndarray:
        """Hems, and vertices where the texture map is cut."""
        flat = np.array([i for face in self.faces for i in face])
        low = np.full((len(self.points), 2), np.inf)
        high = -low
        np.minimum.at(low, flat, self.uv)
        np.maximum.at(high, flat, self.uv)
        result = (high - low).max(axis=1) > 1e-3
        if self.hems is not None:
            result[self.hems] = True
        return result


def _corners(faces: list, uv: np.ndarray, period: float = 1.0) -> np.ndarray:
    """Per-corner UV; faces across the seam continue past the period."""
    result = []
    for face in faces:
        corner = uv[list(face)].copy()
        if np.ptp(corner[:, 0]) > period / 2:
            corner[corner[:, 0] < corner[:, 0].max() - period / 2, 0] += period
        result.append(corner)
    return np.concatenate(result)


def _join(parts: list[Part]) -> Part:
    points, faces, hems, count = [], [], [], 0
    for part in parts:
        points.append(part.points)
        if part.hems is not None:
            hems.append(part.hems + count)
        faces += [tuple(int(i) + count for i in f) for f in part.faces]
        count += len(part.points)
    return Part(
        np.concatenate(points),
        faces,
        np.concatenate([p.uv for p in parts]),
        np.concatenate(hems) if hems else None,
    )


def _bottom_uv(figure: Figure, cloth: Cloth) -> np.ndarray:
    """Around the leg, with the front at 0.5 and the outer seam at 0.75."""
    points = cloth.points
    sign = np.where(points[:, 0] > 0, 1.0, -1.0)
    joints = [
        figure.joint(f"{n}.R") for n in ("foot", "lowerleg01", "upperleg01")
    ]
    z = points[:, 2]
    x, y = (
        np.interp(z, [j[2] for j in joints], [j[axis] for j in joints])
        for axis in (0, 1)
    )
    angle = np.arctan2(points[:, 0] * sign - x, points[:, 1] - y)
    v = (z - z.min()) / np.ptp(z)
    return np.stack((angle / (2 * np.pi) + 0.5, v), axis=1)


def _unwrap(uv: np.ndarray) -> np.ndarray:
    """Continue the texture past U=1 on faces that cross the seam."""
    if np.ptp(uv[:, 0]) > 0.5:
        uv[uv[:, 0] < 0.5, 0] += 1
    return uv


def _top_uv(figure: Figure, cloth: Cloth) -> np.ndarray:
    """Torso in the upper 60 % of the map, sleeves in the lower third."""
    points = cloth.points
    axis = float(figure.joint("spine03")[1]) + 0.045
    around = np.arctan2(points[:, 0], points[:, 1] - axis) / (2 * np.pi) + 0.5
    height = (points[:, 2] - points[:, 2].min()) / np.ptp(points[:, 2])
    torso = np.stack((around, 0.4 + 0.6 * height), axis=1)
    sleeve = np.zeros_like(torso)
    arm = np.zeros(len(points), bool)
    for side in SIDES:
        chain = figure._arm_joints(side)
        along = figure._arm(points, side)
        first = np.linalg.norm(chain[1] - chain[0])
        total = first + np.linalg.norm(chain[2] - chain[1])
        t = np.clip(along * total, 0, None)[:, None]
        way = (chain[1] - chain[0]) / first
        after = (chain[2] - chain[1]) / (total - first)
        spot = np.where(
            t < first, chain[0] + way * t, chain[1] + after * (t - first)
        )
        delta = points - spot
        front = np.array([0, 1.0, 0])
        up = np.cross(way, front)
        angle = np.arctan2(delta @ up, delta @ front) / (2 * np.pi) + 0.5
        weight = figure._arm_mask(cloth.weights, side)
        mask = weight > 0.1
        sleeve[mask] = np.stack((angle, along), axis=1)[mask]
        # Cut straight across the shoulder instead of along the weights.
        arm |= (along > 0.06) & (weight > 0.2)
    corner = []
    for face in cloth.faces:
        index = list(face)
        on_arm = arm[index].mean() > 0.5
        uv = _unwrap((sleeve if on_arm else torso)[index])
        if on_arm:
            uv = np.stack(
                (np.clip(uv[:, 1], 0, 1.05) * 0.95, 0.01 + uv[:, 0] * 0.33),
                axis=1,
            )
        corner.append(uv)
    return np.concatenate(corner)


def _hemmed(points: np.ndarray, faces: list, uv: np.ndarray) -> Part:
    """Add the folded-in rims; they repeat the texture of the hem."""
    vertex_uv = np.zeros((len(points), 2))
    for vertex, texel in zip(chain.from_iterable(faces), uv, strict=True):
        vertex_uv[vertex] = texel
    count = len(points)
    points, all_faces, origin = lip(points, faces)
    extra = [
        _unwrap(vertex_uv[origin[list(face)]])
        for face in all_faces[len(faces) :]
    ]
    # The hem itself and the first fold; the rest is hidden inside.
    rim = origin[count:]
    hems = np.concatenate((rim, np.arange(count, count + len(rim) // 2)))
    return Part(
        points, all_faces, np.concatenate([uv, *extra]), np.unique(hems)
    )


def _box_part(size: tuple, frame: np.ndarray, cell: int) -> Part:
    """Each gear cell gets one colour from the wardrobe."""
    corners = (
        np.array(
            [[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)],
            float,
        )
        * np.array(size)
        / 2
    )
    points = corners @ frame[:3, :3].T + frame[:3, 3]
    faces = [
        (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
        (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3),
    ]  # fmt: skip
    return Part(points, faces, _cell(faces, cell))


def _cell(faces: list, cell: int) -> np.ndarray:
    count = sum(len(f) for f in faces)
    return np.tile([(cell + 0.5) / 4, 0.5], (count, 1))


def _tube(path: np.ndarray, radius: float, cell: int) -> Part:
    points = []
    sides = 4
    for i, spot in enumerate(path):
        way = path[min(i + 1, len(path) - 1)] - path[max(i - 1, 0)]
        way /= np.linalg.norm(way)
        a = np.cross(way, [0.13, 0.2, 0.97])
        a /= np.linalg.norm(a)
        b = np.cross(way, a)
        for angle in np.linspace(0, 2 * np.pi, sides, endpoint=False):
            points.append(
                spot + radius * (np.cos(angle) * a + np.sin(angle) * b)
            )
    faces = quads(len(path), sides, wrap=True)
    return Part(np.array(points), faces, _cell(faces, cell))


def _glasses(figure: Figure, rig: Rig) -> list[Part]:
    parts = []
    turns, heads = rig.world()
    i = rig.index["head"]

    def on_head(points: np.ndarray) -> np.ndarray:
        return (points - figure.rig.heads[i]) @ turns[i].T + heads[i]

    for side in SIDES:
        eye = figure.joint(f"eye.{side}") + np.array([0, 0.030, -0.002])
        angles = np.linspace(0, 2 * np.pi, 17)
        ring = eye + np.stack(
            (0.024 * np.cos(angles), 0 * angles, 0.019 * np.sin(angles)), 1
        )
        parts.append(_tube(on_head(ring), 0.0017, 2))
        out = SIDES[side]
        bow = np.array(
            [
                eye + np.array([0.024 * out, 0, 0.006]),
                eye + np.array([0.036 * out, -0.10, 0.006]),
            ]
        )
        parts.append(_tube(on_head(bow), 0.0016, 2))
    inner = [
        figure.joint(f"eye.{s}") + np.array([-0.024 * SIDES[s], 0.031, 0.002])
        for s in SIDES
    ]
    parts.append(_tube(on_head(np.array(inner)), 0.0016, 2))
    return parts


def _gear(figure: Figure, rig: Rig, pose: dict, top: Part) -> Part | None:
    """Glasses, lanyard and phone. Cells: 0 strap, 1 card, 2 dark, 3 metal."""
    parts = []
    if figure.person.glasses:
        parts.extend(_glasses(figure, rig))
    if figure.person.lanyard and pose.get("lean", 0) < 0.2:
        front = surface(top.points, top.faces)
        turns, _ = rig.world()
        spine = rig.index["spine01"]
        neck = rig.head("neck01")
        low = neck + turns[spine] @ np.array([0, 0.10, -0.33])
        paths = []
        for sign in (-1, 1):
            path = []
            for t in np.linspace(0, 1, 14):
                spot = np.array([neck[0] + sign * 0.062 * (1 - t) ** 0.8, 0, 0])
                spot[0] += (low[0] - neck[0]) * t
                spot[2] = neck[2] + 0.02 + (low[2] - neck[2]) * t
                hit = front.ray_cast(
                    (spot[0], neck[1] + 0.6, spot[2]), (0, -1, 0)
                )
                y = hit[0][1] if hit[0] is not None else neck[1] + 0.03
                path.append([spot[0], y + 0.004, spot[2]])
            # Nothing pulls the strap into a fold.
            path = np.array(path)
            for _ in range(3):
                path[1:-1, 1] = np.maximum(
                    path[1:-1, 1], (path[:-2, 1] + path[2:, 1]) / 2
                )
            paths.append(path)
            around = np.linspace(np.pi / 2, 0.15, 6)[:, None]
            nape = neck + np.array([0, -0.035, 0.028])
            back = nape + np.concatenate(
                (0 * around, -0.052 * np.sin(around), 0 * around), axis=1
            )
            back[:, 0] += sign * 0.060 * np.cos(around[:, 0])
            parts.append(_tube(np.concatenate((back, path)), 0.0042, 0))
        end = (paths[0][-1] + paths[1][-1]) / 2
        frame = np.eye(4)
        chest = top.points[
            (np.abs(top.points[:, 0] - end[0]) < 0.05)
            & (np.abs(top.points[:, 2] - end[2] + 0.06) < 0.06)
            & (np.abs(top.points[:, 1] - end[1]) < 0.12)
        ]
        depth = max(end[1], chest[:, 1].max()) if len(chest) else end[1]
        frame[:3, 3] = [end[0], depth + 0.004, end[2] - 0.062]
        parts.append(_box_part((0.085, 0.003, 0.115), frame, 1))
    if pose.get("prop") == "phone":
        hand = np.mean([rig.head(f"finger2-1.{s}") for s in SIDES], axis=0)
        eyes = rig.head("eye.L") * 0.5 + rig.head("eye.R") * 0.5
        look = hand - eyes
        look /= np.linalg.norm(look)
        frame = np.eye(4)
        right = np.cross(look, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        frame[:3, 0], frame[:3, 1] = right, look
        frame[:3, 2] = np.cross(right, look)
        frame[:3, 3] = hand + frame[:3, 2] * 0.03 + look * 0.012
        parts.append(_box_part((0.075, 0.009, 0.155), frame, 2))
    return _join(parts) if parts else None


def _hood(figure: Figure, rig: Rig) -> Part:
    """A hood that lies folded on the shoulders."""
    neck = figure.joint("neck01")
    rows, sides = 21, 9
    points = []
    for angle in np.linspace(-2.35, 2.35, rows):
        back = (1 + np.cos(angle)) / 2
        middle = neck + np.array(
            [
                0.088 * np.sin(angle),
                -0.020 - 0.075 * np.cos(angle) - 0.030 * back,
                0.012 - 0.030 * (1 - back) + 0.008 * back,
            ]
        )
        way = np.array([np.sin(angle), -np.cos(angle), 0])
        thick, tall = 0.016 + 0.026 * back, 0.014 + 0.036 * back
        for a in np.linspace(0, 2 * np.pi, sides, endpoint=False):
            points.append(
                middle + way * thick * np.cos(a) + [0, 0, tall * np.sin(a)]
            )
    faces = [(a, d, c, b) for a, b, c, d in quads(rows, sides, wrap=True)]
    points = np.array(points)
    weights = np.zeros((len(points), len(figure.source.order)), np.float32)
    weights[:, rig.index["spine01"]] = 1
    uv = np.stack((points[:, 0] * 1.5 + 0.4, points[:, 2] - neck[2] + 0.17), 1)
    posed = rig.skin(points, weights)
    return Part(posed, faces, _corners(faces, uv, 9))


def _seat(height: float, hips: np.ndarray, ground: float) -> tuple:
    """The top of a chair, or the floor, as a surface facing up."""
    x, y = hips[0], hips[1]
    half, back, front = 0.23, 0.26, 0.24
    if height == 0:
        half, back, front = 0.8, 0.6, 1.2
    grid = 9
    xs = np.linspace(x - half, x + half, grid)
    ys = np.linspace(y - back, y + front, grid)
    points = np.array([[a, b, ground + height] for b in ys for a in xs])
    return points, quads(grid, grid)


def _padded(figure: Figure, body: np.ndarray) -> np.ndarray:
    """The trunk with a slope above the waistband.

    Its edge would otherwise catch the shirt and fold it over.
    """
    waist = float(figure.joint("root")[2]) + 0.075
    rest = figure.points[:BODY]
    arm = np.maximum(
        *(figure._arm_mask(figure.source.weights[:BODY], s) for s in SIDES)
    )
    share = np.clip((waist + 0.12 - rest[:, 2]) / 0.12, 0, 1) * (arm < 0.2)
    share *= rest[:, 2] > waist - 0.10
    normals = vertex_normals(body, figure.body)
    return body + normals * (0.016 * share)[:, None]


def _tuck(figure: Figure, posed: np.ndarray, shoes: dict) -> np.ndarray:
    """Draw the ankles in, so that they pass through the shoes' collars."""
    result = posed.copy()
    center, half = np.array([0.0, -0.014]), np.array([0.029, 0.047])
    for side, sign in SIDES.items():
        frame = shoes[side]["frame"]
        inverse = np.linalg.inv(frame)
        rest = figure.points[:BODY]
        leg = np.flatnonzero(
            (rest[:, 0] * sign > 0) & (rest[:, 2] < figure.sole + 0.25)
        )
        local = posed[leg] @ inverse[:3, :3].T + inverse[:3, 3]
        delta = local[:, :2] - center
        reach = np.maximum(np.linalg.norm(delta / half, axis=1), 1)
        share = np.clip((0.150 - local[:, 2]) / 0.045, 0, 1)
        local[:, :2] = center + delta * (1 - share + share / reach)[:, None]
        result[leg] = local @ frame[:3, :3].T + frame[:3, 3]
    return result


def _exposed(figure: Figure, posed: np.ndarray) -> Part:
    """Visible skin and the eyes, with MakeHuman's texture map."""
    source = figure.source
    hidden = np.zeros(len(posed), bool)
    hidden[:BODY] = figure.covered()
    eyes = np.isin(source.groups, ("helper-l-eye", "helper-r-eye"))
    shod = np.zeros(len(posed), bool)
    shod[:BODY] = figure.shod()
    skin = (source.groups == "body") & ~hidden[source.faces].all(axis=1)
    skin &= ~shod[source.faces].any(axis=1)
    faces, corners = source.faces[skin], source.corners[skin]
    parts = [
        Part(
            posed, [tuple(f) for f in faces], source.uv[corners].reshape(-1, 2)
        )
    ]
    # Eyes use a small patch that skin.py leaves free: white and dark iris.
    ball = source.faces[eyes]
    middle = min(float(figure.joint(f"eye.{side}")[1]) for side in SIDES)
    ball = ball[(figure.points[ball][:, :, 1] > middle).all(axis=1)]
    uv = np.empty((len(ball), 4, 2))
    for side in SIDES:
        eye = figure.joint(f"eye.{side}")
        near = np.linalg.norm(figure.points[ball[:, 0]] - eye, axis=1) < 0.03
        flat = figure.points[ball[near]][:, :, [0, 2]] - eye[[0, 2]]
        front = figure.points[ball[near]][:, :, 1] > eye[1]
        reach = np.linalg.norm(flat, axis=2)
        reach = np.where(front, reach, 0.02)
        uv[near, :, 0] = EYE[0] + np.clip(reach / 0.016, 0, 1) * EYE[2]
        uv[near, :, 1] = EYE[1]
    parts.append(
        Part(
            posed,
            [tuple(f) for f in ball],
            uv.reshape(-1, 2),
            hems=np.unique(ball),
        )
    )
    return _compact(_join(parts))


EYE = (0.01, 0.985, 0.05)  # Start and length of the eye's strip in the map.


def _compact(part: Part) -> Part:
    flat = np.array([i for f in part.faces for i in f])
    used, inverse = np.unique(flat, return_inverse=True)
    faces, start = [], 0
    for face in part.faces:
        faces.append(tuple(map(int, inverse[start : start + len(face)])))
        start += len(face)
    hems = None
    if part.hems is not None:
        hems = np.flatnonzero(np.isin(used, part.hems))
    return Part(part.points[used], faces, part.uv, hems)


def _socks(figure: Figure, posed: np.ndarray) -> Part:
    """Knitted tubes from inside the shoe up the shin."""
    points = figure.points[:BODY]
    ankle, knee = (
        float(figure.joint(f"{n}.L")[2]) for n in ("foot", "lowerleg01")
    )
    high = 0.17
    if figure.person.bottom == "shorts":
        high = 0.055 if figure.person.weight < 0.55 else 0.12
    inside = np.zeros(BODY, bool)
    for side in SIDES:
        joint = figure.joint(f"foot.{side}")
        near = np.linalg.norm(points[:, :2] - joint[:2], axis=1) < 0.075
        inside |= near & (points[:, 0] * SIDES[side] > 0)
    inside &= (points[:, 2] < ankle + high) & (points[:, 2] > ankle - 0.05)
    keep = inside[figure.body].all(axis=1)
    keep &= ~figure.shod()[figure.body].any(axis=1)
    faces = [tuple(f) for f in figure.body[keep]]
    normals = vertex_normals(posed[:BODY], faces)
    uv = np.stack(
        (points[:, 1] * 4, (points[:, 2] - ankle + 0.05) / (knee - ankle) * 2),
        1,
    )
    part = Part(posed[:BODY] + normals * 0.002, faces, _corners(faces, uv, 9))
    return _compact(part)


def _sunk(
    part: Part, covers: list[Part], depth: float, *, inside: bool = False
) -> Part:
    """Move what lies under a garment inwards, more so away from its hems.

    Reduced meshes cut corners, and the layer below would show through. What
    belongs `inside`, like a sock in a trouser leg, also leaves the hems.
    """
    points = part.points.copy()
    for cover in covers:
        tree = surface(cover.points, cover.faces)
        if cover.hems is None:
            continue
        hems = KDTree(len(cover.hems))
        for i, hem in enumerate(cover.points[cover.hems]):
            hems.insert(hem, i)
        hems.balance()
        for i, point in enumerate(points):
            near, normal, _, distance = tree.find_nearest(Vector(point), 0.05)
            if near is None or distance < 1e-6:
                continue
            above = (Vector(point) - near).dot(normal)
            if inside and above > 0.5 * distance and distance < 0.03:
                points[i] = np.array(near) - np.array(normal) * depth
                continue
            if above > -0.5 * distance:
                continue
            share = min(hems.find(near)[2] / 0.03, 1.0)
            if inside:
                share = 1.0
            points[i] = point - np.array(normal) * depth * share
    return Part(points, part.faces, part.uv, part.hems)


def _object(
    name: str, part: Part, material: bpy.types.Material
) -> bpy.types.Object:
    mesh = bpy.data.meshes.new(name)
    # MakeHuman's few triangles repeat their first corner.
    faces, keep, start = [], [], 0
    for face in part.faces:
        first: list[int] = []
        for k, vertex in enumerate(face):
            if vertex not in [face[i] for i in first]:
                first.append(k)
        if len(first) > 2:
            faces.append([int(face[k]) for k in first])
            keep += [start + k for k in first]
        start += len(face)
    mesh.from_pydata([tuple(map(float, p)) for p in part.points], [], faces)
    layer = mesh.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", part.uv[keep].astype(np.float32).ravel())
    mesh.materials.append(material)
    mesh.shade_smooth()
    if material.name.startswith("gear"):
        mesh.set_sharp_from_angle(angle=1.0)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def _reduced(
    obj: bpy.types.Object, name: str, triangles: int, fixed: np.ndarray
) -> None:
    """A decimated copy that keeps the shading of the full mesh.

    Edges between two fixed vertices never collapse.
    """
    copy = obj.copy()
    copy.data = obj.data.copy()
    copy.name = copy.data.name = name
    bpy.context.collection.objects.link(copy)
    count = sum(len(p.vertices) - 2 for p in copy.data.polygons)
    triangulate = copy.modifiers.new("triangles", "TRIANGULATE")
    triangulate.keep_custom_normals = True
    if count > triangles:
        modifier = copy.modifiers.new("fewer", "DECIMATE")
        modifier.ratio = triangles / count
        free = copy.vertex_groups.new(name="free")
        free.add(np.flatnonzero(~fixed).tolist(), 1.0, "REPLACE")
        modifier.vertex_group = "free"
        modifier.vertex_group_factor = 100
        if not name.endswith(".gear"):  # Small boxes keep flat sides.
            transfer = copy.modifiers.new("shading", "DATA_TRANSFER")
            transfer.object = obj
            transfer.use_loop_data = True
            transfer.data_types_loops = {"CUSTOM_NORMAL"}
            transfer.loop_mapping = "POLYINTERP_NEAREST"
    graph = bpy.context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(copy.evaluated_get(graph))
    copy.modifiers.clear()
    copy.data = mesh
    mesh.name = name
    _repair_normals(mesh)


def _repair_normals(mesh: bpy.types.Mesh) -> None:
    """Drop shading that was picked up from the back of a nearby layer."""
    normals = np.empty(len(mesh.loops) * 3, np.float32)
    mesh.corner_normals.foreach_get("vector", normals)
    normals = normals.reshape(-1, 3)
    faces = np.empty(len(mesh.polygons) * 3, np.float32)
    mesh.polygon_normals.foreach_get("vector", faces)
    owner = np.repeat(faces.reshape(-1, 3), 3, axis=0)
    wrong = (normals * owner).sum(axis=1) < 0.25
    if wrong.any():
        normals[wrong] = owner[wrong]
        mesh.normals_split_custom_set(normals.tolist())


def _material(name: str, image: np.ndarray | None = None) -> bpy.types.Material:
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    shader = material.node_tree.nodes["Principled BSDF"]
    shader.inputs["Roughness"].default_value = 0.8
    if image is not None:
        size = image.shape[0]
        picture = bpy.data.images.new(name, size, size)
        pixels = np.ones((size, size, 4), np.float32)
        pixels[..., :3] = image
        picture.pixels.foreach_set(pixels.ravel())
        folder = Path(bpy.app.tempdir) / f"{name}.jpg"
        picture.file_format = "JPEG"
        picture.save(filepath=str(folder), quality=90)
        picture = packed(folder)
        node = material.node_tree.nodes.new("ShaderNodeTexImage")
        node.image = picture
        material.node_tree.links.new(
            node.outputs["Color"], shader.inputs["Base Color"]
        )
    return material


def dress(
    figure: Figure, name: str, levels: int
) -> tuple[dict[str, Part], dict]:
    """All parts of one pose, and its record."""
    pose = POSES[name]
    rig, shoes = take(figure, name)
    ground = float(figure.shoes["L"][2, 3])
    hips = (figure.joint("upperleg01.L") + figure.joint("upperleg01.R")) / 2
    posed = rig.skin()
    body = posed[:BODY]
    shells = [shoe_shell(shoe["frame"]) for shoe in shoes.values()]
    seats = [_seat(pose["seat"], hips, ground)] if "seat" in pose else []
    style = figure.person.bottom
    lower = figure.bottoms[levels]
    cloth = drape(
        lower, rig, [(body, figure.body), *shells, *seats], FABRICS[style]
    )
    cloth = press_hems(relax(cloth, lower.faces), lower.faces)
    # The waistband is under the shirt; cuffs must stay clear of the shoes.
    for points, faces in shells:
        cloth = push_out(cloth, surface(points, faces), 0.004)
    trunk = surface(body, figure.body)
    cloth = push_out(cloth, trunk, 0.008 if style == "shorts" else 0.004)
    upper = figure.tops[levels]
    # The shirt hangs over the waistband.
    shirt = drape(
        upper,
        rig,
        [(_padded(figure, body), figure.body), (cloth, lower.faces), *seats],
        FABRICS[figure.person.top],
    )
    shirt = press_hems(relax(shirt, upper.faces), upper.faces)
    shirt = push_out(shirt, trunk, 0.006, reach=0.03)
    shirt = push_out(shirt, surface(cloth, lower.faces), 0.004, reach=0.03)
    tucked = _tuck(figure, posed, shoes)
    parts = {
        "bottom": _hemmed(
            cloth, lower.faces, _corners(lower.faces, _bottom_uv(figure, lower))
        ),
        "top": _hemmed(shirt, upper.faces, _top_uv(figure, upper)),
        "skin": _exposed(figure, tucked),
        "sock": _socks(figure, tucked),
    }
    if figure.person.top == "hoodie":
        parts["top"] = _join([parts["top"], _hood(figure, rig)])
    points, faces, uv = figure.hair
    if len(points):
        i = rig.index["head"]
        turns, heads = rig.world()
        moved = (points - figure.rig.heads[i]) @ turns[i].T + heads[i]
        parts["hair"] = Part(moved, faces, _corners(faces, uv, 4))
    if gear := _gear(figure, rig, pose, parts["top"]):
        parts["gear"] = gear
    origin = np.array([hips[0], hips[1], ground])
    for part in parts.values():
        part.points = part.points - origin
        # Low poses press cloth into the ground.
        part.points[:, 2] = np.maximum(part.points[:, 2], -0.002)

    def point(bone: str) -> list[float]:
        return (rig.head(bone) - origin).round(4).tolist()

    frames = {}
    for side, shoe in shoes.items():
        frame = shoe["frame"].copy()
        frame[:3, 3] -= origin
        frames[side] = {"frame": frame.round(5).tolist(), "bend": shoe["bend"]}
    seat = None
    if "seat" in pose:
        p = parts["bottom"].points
        near = (np.abs(p[:, 0]) < 0.17) & (p[:, 1] > -0.16) & (p[:, 1] < 0.08)
        seat = float(np.percentile(p[near][:, 2], 0.5))
    return parts, {
        "shoes": frames,
        "neck": [point("neck02"), point("head")],
        "supports": {
            "seat_height": seat,
            "head": point("head"),
            "hands": [point("wrist.L"), point("wrist.R")],
            "knees": [point("lowerleg01.L"), point("lowerleg01.R")],
        },
    }


def _emit(
    parts: dict[str, Part],
    materials: dict,
    pose: str,
    detail: str,
    *,
    shorts: bool,
) -> None:
    near = detail == "near"
    limits = (NEAR if near else FAR).copy()
    if shorts:
        # Put the missing trouser legs' triangles into exposed skin.
        extra = 1200 if near else 500
        limits["skin"] += extra
        limits["bottom"] -= extra
    for kind, part in parts.items():
        shown = _sunk(
            part,
            [parts[k] for k in LAYERS.get(kind, ())],
            0.004 if near else 0.008,
            inside=kind == "sock",
        )
        full = _object("full", shown, materials[kind])
        if near and kind in ("top", "bottom"):
            fixed = part.fixed()
        else:
            # At crowd resolution even the hems can exceed the budget.
            fixed = np.zeros(len(part.points), bool)
            if part.hems is not None and (near or kind == "skin"):
                fixed[part.hems] = True
        _reduced(full, f"{pose}.{detail}.{kind}", limits.get(kind, 600), fixed)
        bpy.data.objects.remove(full)


def build(asset_id: str) -> dict:
    data = Path(os.environ["MAKEHUMAN_DATA"])
    person = CAST[asset_id]
    index = list(CAST).index(asset_id)
    rng = np.random.default_rng([0, index])
    figure = Figure(person, Source(data))
    textures = str(data / "skins/textures")
    figure.hair = grow(figure, textures)
    skin = paint(figure, textures, rng)
    column = np.linspace(0, 1, int(EYE[2] * len(skin)))
    dark = np.array([0.17, 0.10, 0.06])
    if person.origin == "caucasian" and index % 2 == 0:
        dark = np.array([0.28, 0.36, 0.42])
    strip = np.where(
        (column < 0.17)[:, None],
        0.02,
        np.where((column < 0.40)[:, None], dark, np.array([0.80, 0.77, 0.74])),
    )
    start = int(EYE[0] * len(skin))
    skin[-28:, start : start + len(strip)] = strip
    skin[-28:, start + len(strip) : start + len(strip) + 8] = strip[-1]
    materials = {
        name: _material(name)
        for name in ("hair", "top", "bottom", "sock", "gear")
    }
    materials["skin"] = _material("skin", skin)
    near, far = pose_sets(asset_id)
    records = {}
    for pose in (*near, *far):
        crowd, record = dress(figure, pose, 1)
        if pose in near:
            fine, record = dress(figure, pose, 2)
            _emit(
                fine, materials, pose, "near", shorts=person.bottom == "shorts"
            )
            # Accessories anchor to the fitted pose even at a distance.
            for kind in ("gear", "hair"):
                if kind in fine:
                    crowd[kind] = fine[kind]
        _emit(crowd, materials, pose, "far", shorts=person.bottom == "shorts")
        records[pose] = record
    return records
