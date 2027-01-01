"""MakeHuman bodies: shape, skeleton and skinning with numpy.

Reads the CC0 base mesh, targets and rig of the MakeHuman project. Its
program code is AGPL and is not used. Results are metres, Z up, front
towards +Y, so the person's left side has negative X.
"""

import json
from itertools import product
from pathlib import Path

import numpy as np

BODY = 13380  # Vertices after these belong to helper geometry.
SIDES = {"L": -1.0, "R": 1.0}


def _axes(points: np.ndarray) -> np.ndarray:
    """MakeHuman decimetres, Y up and facing +Z, in our frame."""
    return np.stack((-points[:, 0], points[:, 2], points[:, 1]), axis=1) / 10


def rotation(axis: np.ndarray | tuple, angle: float) -> np.ndarray:
    axis = np.array(axis, float) / np.linalg.norm(axis)
    k = np.array(
        [
            [0, -axis[2], axis[1]],
            [axis[2], 0, -axis[0]],
            [-axis[1], axis[0], 0],
        ]
    )
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Shortest rotation that takes direction a to direction b."""
    a, b = a / np.linalg.norm(a), np.asarray(b, float) / np.linalg.norm(b)
    axis = np.cross(a, b)
    if np.linalg.norm(axis) < 1e-9:
        return np.eye(3)
    return rotation(axis, float(np.arccos(np.clip(a @ b, -1, 1))))


class Source:
    """The base mesh with its UV map, targets and skin weights."""

    def __init__(self, folder: Path) -> None:  # noqa: C901 - one OBJ reader
        self.folder = folder
        points, uv, faces, corners, groups = [], [], [], [], []
        group = ""
        for line in (folder / "3dobjs/base.obj").read_text().splitlines():
            kind, *values = line.split() or [""]
            if kind == "v":
                points.append([float(v) for v in values])
            elif kind == "vt":
                uv.append([float(v) for v in values[:2]])
            elif kind == "g":
                group = values[0]
            elif kind == "f":
                pairs = [v.split("/") for v in values]
                faces.append([int(p[0]) - 1 for p in pairs])
                corners.append([int(p[1]) - 1 for p in pairs])
                groups.append(group)
        self.points = np.array(points)
        self.uv = np.array(uv)
        self.faces = np.array([f if len(f) == 4 else [*f, f[0]] for f in faces])
        self.corners = np.array(
            [f if len(f) == 4 else [*f, f[0]] for f in corners]
        )
        self.groups = np.array(groups)
        rig = json.loads((folder / "rigs/default.mhskel").read_text())
        self.bones = rig["bones"]
        self.joints = rig["joints"]
        order: list[str] = []

        def visit(name: str) -> None:
            if name not in order:
                if parent := self.bones[name]["parent"]:
                    visit(parent)
                order.append(name)

        for name in self.bones:
            visit(name)
        self.order = order
        self.parents = [
            order.index(self.bones[n]["parent"])
            if self.bones[n]["parent"]
            else -1
            for n in order
        ]
        weights = json.loads((folder / "rigs/default_weights.mhw").read_text())[
            "weights"
        ]
        dense = np.zeros((len(points), len(order)), np.float32)
        for name, pairs in weights.items():
            index, value = np.array(pairs).T
            dense[index.astype(int), order.index(name)] = value
        dense[dense.sum(axis=1) == 0, 0] = 1
        self.weights = dense / dense.sum(axis=1, keepdims=True)

    def target(self, name: str) -> np.ndarray:
        """Vertex offsets of one shape target."""
        offset = np.zeros_like(self.points)
        for line in (
            (self.folder / f"targets/{name}.target").read_text().splitlines()
        ):
            if line and line[0] != "#":
                index, *values = line.split()
                offset[int(index)] = [float(v) for v in values]
        return offset

    def shape(
        self,
        *,
        male: float,
        age: float,
        muscle: float,
        weight: float,
        height: float,
        origin: dict[str, float],
        details: dict[str, float],
    ) -> np.ndarray:
        """Blend the macro targets like MakeHuman; all values are 0 to 1.

        Age 0.5 is 25 years and 1 is 90 years. Returns metres in our frame.
        """

        def spread(value: float, low: str, middle: str, high: str) -> dict:
            return {
                low: max(0.0, 1 - 2 * value),
                middle: 1 - abs(2 * value - 1),
                high: max(0.0, 2 * value - 1),
            }

        gender = {"male": male, "female": 1 - male}
        years = {"young": 2 - 2 * age, "old": 2 * age - 1}
        mass = spread(weight, "minweight", "averageweight", "maxweight")
        tone = spread(muscle, "minmuscle", "averagemuscle", "maxmuscle")
        tall = spread(height, "minheight", "", "maxheight")
        points = self.points.copy()
        for (g, a), (y, b) in product(gender.items(), years.items()):
            if a * b < 1e-6:
                continue
            for name, value in origin.items():
                points += (
                    a * b * value * self.target(f"macrodetails/{name}-{g}-{y}")
                )
            for (m, c), (w, d) in product(tone.items(), mass.items()):
                if c * d < 1e-6:
                    continue
                base = f"{g}-{y}-{m}-{w}"
                scale = a * b * c * d
                points += scale * self.target(f"macrodetails/universal-{base}")
                for h, e in tall.items():
                    if h and e > 1e-6:
                        points += (
                            scale
                            * e
                            * self.target(f"macrodetails/height/{base}-{h}")
                        )
        for name, value in details.items():
            points += value * self.target(name)
        return _axes(points)


class Rig:
    """Pose one shaped body by aiming and rotating its bones."""

    def __init__(self, source: Source, points: np.ndarray) -> None:
        self.source, self.rest = source, points
        self.index = {name: i for i, name in enumerate(source.order)}

        def joint(name: str) -> np.ndarray:
            return points[source.joints[name]].mean(axis=0)

        self.heads = np.array(
            [joint(source.bones[n]["head"]) for n in source.order]
        )
        self.turns = np.tile(np.eye(3), (len(self.heads), 1, 1))
        self.root = np.zeros(3)

    def copy(self) -> "Rig":
        other = object.__new__(Rig)
        other.__dict__.update(self.__dict__)
        other.turns, other.root = self.turns.copy(), self.root.copy()
        return other

    def world(self) -> tuple[np.ndarray, np.ndarray]:
        """World rotation and head position of every bone."""
        turns = np.empty_like(self.turns)
        heads = np.empty_like(self.heads)
        for i, parent in enumerate(self.source.parents):
            if parent < 0:
                turns[i], heads[i] = self.turns[i], self.heads[i] + self.root
            else:
                turns[i] = turns[parent] @ self.turns[i]
                heads[i] = heads[parent] + turns[parent] @ (
                    self.heads[i] - self.heads[parent]
                )
        return turns, heads

    def head(self, name: str) -> np.ndarray:
        return self.world()[1][self.index[name]]

    def turn(self, name: str, matrix: np.ndarray) -> None:
        """Rotate a bone and all it carries by a world rotation."""
        i = self.index[name]
        turns, _ = self.world()
        parent = self.source.parents[i]
        above = np.eye(3) if parent < 0 else turns[parent]
        self.turns[i] = above.T @ matrix @ turns[i]

    def aim(self, name: str, child: str, direction: np.ndarray) -> None:
        self.turn(name, between(self.head(child) - self.head(name), direction))

    def reach(self, chain: tuple, target: np.ndarray, pole: np.ndarray) -> None:
        """Two-bone IK; the middle joint bends towards the pole direction."""
        upper, lower, end = chain
        a, b, c = (self.head(n) for n in chain)
        first, second = np.linalg.norm(b - a), np.linalg.norm(c - b)
        delta = np.asarray(target, float) - a
        distance = np.clip(
            np.linalg.norm(delta),
            abs(first - second) + 1e-3,
            (first + second) * 0.9995,
        )
        along = delta / np.linalg.norm(delta)
        reach = (first**2 - second**2 + distance**2) / (2 * distance)
        side = np.asarray(pole, float) - along * (along @ np.asarray(pole))
        side /= np.linalg.norm(side)
        middle = a + along * reach + side * np.sqrt(max(0, first**2 - reach**2))
        self.aim(upper, lower, middle - a)
        self.aim(lower, end, a + along * distance - self.head(lower))

    def skin(
        self,
        points: np.ndarray | None = None,
        weights: np.ndarray | None = None,
    ) -> np.ndarray:
        points = self.rest if points is None else points
        weights = self.source.weights if weights is None else weights
        turns, heads = self.world()
        offsets = heads - np.einsum("bij,bj->bi", turns, self.heads)
        return (
            np.einsum("vb,bij,vj->vi", weights, turns, points, optimize=True)
            + weights @ offsets
        )
