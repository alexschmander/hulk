"""Poses seen at tournaments, as targets for hands and feet.

Lengths are fractions of the person's leg or arm unless a key says metres.
X points to the person's right, Y forward, Z up.
"""

from itertools import pairwise
from typing import TYPE_CHECKING

import numpy as np

from ..clothing.cast import POSES as ROLES
from ..clothing.cast import SEAT
from .makehuman import BODY, SIDES, Rig, rotation

if TYPE_CHECKING:
    from .people import Figure


def _hang(swing: float = 0.0, out: float = 0.17, bend: float = 0.2) -> tuple:
    return ("hang", swing, out, bend)


def _to(
    target: tuple, pole: tuple = (0.5, -0.5, -0.7), palm: tuple = ()
) -> tuple:
    """Hand at a point relative to the middle of the shoulders."""
    return ("to", target, pole, palm)


def _at(
    target: tuple, pole: tuple = (0.6, -0.3, -0.5), palm: tuple = ()
) -> tuple:
    """Hand at a point in metres on the ground plan of the hips."""
    return ("at", target, pole, palm)


# foot: across and forward from the hip centre, yaw outward, heel pitch, lift
def _feet(left: tuple, right: tuple) -> dict:
    return {"L": left, "R": right}


def _both(arm: tuple) -> dict:
    return {"L": arm, "R": arm}


EVEN = _feet((0.13, 0.02, 0.16, 0, 0), (0.13, 0.0, 0.20, 0, 0))
POSES: dict[str, dict] = {
    "relaxed": {
        "feet": _feet((0.14, 0.03, 0.22, 0, 0), (0.12, -0.04, 0.15, 0, 0)),
        "arms": {"L": _hang(0.03), "R": _hang(-0.04, 0.19, 0.3)},
        "sway": 0.02,
    },
    "folded": {
        "feet": _feet((0.17, 0.0, 0.25, 0, 0), (0.17, 0.05, 0.25, 0, 0)),
        "arms": {
            "L": _to((0.19, 0.46, -0.50), (1, 0.4, -0.6)),
            "R": _to((0.17, 0.45, -0.30), (1, 0.4, -0.6)),
        },
        "lean": -0.03,
    },
    "phone": {
        "feet": EVEN,
        "arms": {
            "L": _to((-0.10, 0.52, -0.42), (0.4, -0.4, -0.8), (0, -0.4, 1)),
            "R": _to((-0.02, 0.55, -0.40), (0.4, -0.4, -0.8), (0, -0.4, 1)),
        },
        "nod": 0.38,
        "prop": "phone",
        "curl": 0.7,
    },
    "clasped": {
        "feet": _feet((0.10, 0.0, 0.18, 0, 0), (0.10, 0.02, 0.18, 0, 0)),
        "arms": {
            "L": _to((-0.135, 0.365, -0.725), (1, 0.15, -0.6), (-0.2, 1, 0.45)),
            "R": _to(
                (-0.135, 0.535, -0.635), (1, 0.15, -0.6), (-0.2, -1, -0.45)
            ),
        },
    },
    "behind": {
        "feet": _feet((0.16, 0.0, 0.22, 0, 0), (0.16, 0.0, 0.22, 0, 0)),
        "arms": {
            "L": _to((-0.02, -0.33, -0.76), (0.7, -0.2, -0.5)),
            "R": _to((0.02, -0.36, -0.72), (0.7, -0.2, -0.5)),
        },
        "lean": 0.03,
    },
    "hips": {
        "feet": _feet((0.20, 0.03, 0.28, 0, 0), (0.17, -0.03, 0.22, 0, 0)),
        "arms": _both(_to((-0.54, 0.09, -0.75), (0.9, -0.45, 0.1), (-1, 0, 0))),
        "curl": 0.9,
    },
    "point": {
        "feet": _feet((0.15, 0.05, 0.1, 0, 0), (0.15, -0.08, 0.3, 0, 0)),
        "arms": {"L": _hang(0.05), "R": _to((-0.55, 0.75, 0.02), (0.6, 0, -1))},
        "curl": 0.8,
    },
    "film": {
        "feet": EVEN,
        "arms": _both(_to((-0.02, 0.62, 0.05), (0.5, 0.1, -1), (0, -1, 0))),
        "prop": "phone",
        "curl": 0.7,
    },
    "clap": {
        "feet": EVEN,
        "arms": _both(_to((-0.05, 0.52, -0.22), (0.7, -0.2, -0.7), (-1, 0, 0))),
        "curl": 0.15,
        "lean": 0.05,
    },
    "walk_contact": {
        "gait": True,
        "feet": _feet(
            (0.06, 0.40, 0.08, -0.30, 0), (0.06, -0.36, 0.1, 0.62, 0)
        ),
        "arms": {"L": _hang(-0.38, 0.15, 0.25), "R": _hang(0.36, 0.15, 0.45)},
        "lean": 0.05,
        "twist": 0.10,
    },
    "walk_pass": {
        "gait": True,
        "feet": _feet(
            (0.05, 0.02, 0.08, 0.0, 0), (0.07, -0.16, 0.1, 0.55, 0.12)
        ),
        "arms": {"L": _hang(-0.05, 0.15, 0.25), "R": _hang(0.12, 0.15, 0.4)},
        "lean": 0.05,
    },
    "walk_push": {
        "gait": True,
        "feet": _feet(
            (0.07, -0.30, 0.1, 0.50, 0), (0.06, 0.30, 0.1, -0.12, 0.03)
        ),
        "arms": {"L": _hang(0.30, 0.15, 0.5), "R": _hang(-0.28, 0.15, 0.2)},
        "lean": 0.07,
        "twist": -0.08,
    },
    "kick": {
        "gait": True,
        "feet": _feet(
            (0.08, -0.06, 0.15, 0, 0), (0.05, 0.44, 0.05, -0.25, 0.10)
        ),
        "arms": {"L": _hang(0.35, 0.35, 0.4), "R": _hang(-0.35, 0.3, 0.3)},
        "lean": -0.04,
    },
    "crouch": {
        "drop": 0.62,
        "back": 0.10,
        "feet": _feet((0.20, 0.10, 0.35, 0.10, 0), (0.18, -0.12, 0.3, 0.85, 0)),
        "arms": _both(_at((-0.14, 0.52, 0.42), palm=(-1, 0, 0))),
        "lean": 0.42,
        "nod": -0.15,
        "curl": 0.35,
    },
    "kneel": {
        "drop": 0.47,
        "feet": _feet((0.14, 0.32, 0.15, 0, 0), (0.10, -0.42, 0.05, 1.15, 0)),
        "arms": {
            "L": _at((-0.16, 0.58, 0.50), palm=(-1, 0, 0)),
            "R": _at((-0.12, 0.60, 0.34), palm=(-1, 0, 0)),
        },
        "lean": 0.30,
        "nod": 0.1,
        "curl": 0.35,
    },
    "reach": {
        "drop": 0.10,
        "back": 0.24,
        "feet": _feet((0.17, 0.10, 0.2, 0, 0), (0.17, -0.10, 0.25, 0, 0)),
        "arms": _both(_at((-0.15, 0.50, 0.58), palm=(-1, 0, 0))),
        "lean": 1.12,
        "nod": -0.45,
        "curl": 0.35,
    },
    "seated": {
        "seat": SEAT,
        "feet": _feet((0.14, 0.50, 0.15, 0, 0), (0.13, 0.55, 0.12, 0, 0)),
        "arms": _both(_at((-0.13, 0.34, 0.63), (0.8, -0.4, -0.3), (0, 0, -1))),
        "lean": -0.05,
    },
    "seated_forward": {
        "seat": SEAT,
        "feet": _feet((0.22, 0.42, 0.25, 0, 0), (0.20, 0.46, 0.25, 0, 0)),
        "arms": _both(_at((0.02, 0.52, 0.60), (0.9, -0.2, -0.3), (-1, 0, 0))),
        "lean": 0.42,
        "nod": -0.3,
        "curl": 0.8,
    },
    "seated_table": {
        "seat": SEAT,
        "feet": _feet((0.13, 0.42, 0.12, 0, 0), (0.13, 0.46, 0.12, 0, 0)),
        "arms": _both(_at((-0.11, 0.37, 0.80), (0.8, -0.3, -0.5), (0, 0, -1))),
        "lean": 0.12,
        "nod": 0.15,
    },
    "floor": {
        "seat": 0.0,
        "feet": _feet((0.13, 0.62, 0.12, 0, 0), (0.12, 0.70, 0.12, 0, 0)),
        "arms": {
            "L": _at((0.02, 0.44, 0.40), (0.9, -0.2, -0.2)),
            "R": _at((-0.02, 0.48, 0.38), (0.9, -0.2, -0.2)),
        },
        "lean": 0.32,
        "nod": -0.25,
        "curl": 0.6,
    },
}


def _mirrored(pose: dict) -> dict:
    """The other half of a stride."""
    swapped = {
        key: {"L": pose[key]["R"], "R": pose[key]["L"]}
        for key in ("feet", "arms")
    }
    return {**pose, **swapped, "twist": -pose.get("twist", 0.0)}


# Three phases of a step with either foot in front.
POSES |= {
    f"{name}_left": _mirrored(POSES[name])
    for name in ("walk_contact", "walk_pass", "walk_push")
}

for name, pose in POSES.items():
    pose.update(ROLES[name])

BALL, HEEL = 0.128, -0.070  # On the shoe, metres in front of the ankle.


def _shoe_frame(
    figure: "Figure", side: str, spec: tuple, leg: float, hips: np.ndarray
) -> tuple[np.ndarray, float]:
    """Shoe pose on the ground, and how far its toes bend up."""
    across, forward, yaw, pitch, lift = spec
    sign = SIDES[side]
    rest = figure.shoes[side]
    scale = float(np.linalg.norm(rest[:3, 2]))
    turn = rotation((0, 0, 1), -sign * yaw)
    pivot = np.array([0, BALL if pitch > 0 else HEEL, 0]) * scale
    tilt = rotation((1, 0, 0), -pitch)
    frame = np.eye(4)
    frame[:3, :3] = turn @ tilt * scale
    ground = float(rest[2, 3])
    place = np.array(
        [hips[0] + sign * across * leg, hips[1] + forward * leg, ground]
    )
    place[2] += lift * leg
    frame[:3, 3] = place + turn @ (pivot - tilt @ pivot)
    return frame, max(0.0, pitch) * 0.85


def _place_legs(
    figure: "Figure", rig: Rig, pose: dict, leg: float, hips: np.ndarray
) -> dict:
    shoes = {}
    for side, sign in SIDES.items():
        frame, bend = _shoe_frame(figure, side, pose["feet"][side], leg, hips)
        rest = figure.shoes[side]
        ankle = figure.joint(f"foot.{side}")
        local = np.linalg.solve(rest, np.append(ankle, 1))
        target = (frame @ local)[:3]
        knee_out = 0.9 if pose["posture"] == "low" else 0.12
        yaw = pose["feet"][side][2]
        pole = np.array([sign * (np.sin(yaw) + knee_out * 0.3), 1, 0.4])
        rig.reach(
            (f"upperleg01.{side}", f"lowerleg01.{side}", f"foot.{side}"),
            target,
            pole,
        )
        i = rig.index[f"foot.{side}"]
        turns, _ = rig.world()
        scale = np.linalg.norm(rest[:3, 2])
        wanted = frame[:3, :3] @ rest[:3, :3].T / scale**2
        rig.turn(f"foot.{side}", wanted @ turns[i].T)
        # Follow the solved ankle when the leg was too short.
        frame[:3, 3] += rig.head(f"foot.{side}") - target
        shoes[side] = {"frame": frame, "bend": bend}
    return shoes


def _palm(rig: Rig, side: str, wanted: np.ndarray) -> None:
    """Twist the forearm so that the palm faces a direction."""
    wrist = rig.head(f"wrist.{side}")
    knuckle = rig.head(f"finger3-1.{side}")
    index, small = rig.head(f"finger2-1.{side}"), rig.head(f"finger5-1.{side}")
    along = knuckle - wrist
    along /= np.linalg.norm(along)
    normal = np.cross(index - small, along) * SIDES[side]
    # The thumb lies on the palm's side of the hand.
    thumb = rig.head(f"finger1-3.{side}") - wrist
    if normal @ thumb < 0:
        normal = -normal
    axis = wrist - rig.head(f"lowerarm01.{side}")
    axis /= np.linalg.norm(axis)

    def flat(vector: np.ndarray) -> np.ndarray:
        vector = vector - axis * (axis @ vector)
        return vector / max(np.linalg.norm(vector), 1e-6)

    a, b = flat(normal), flat(np.asarray(wanted, float))
    angle = float(np.arctan2(axis @ np.cross(a, b), a @ b))
    angle = float(np.clip(angle, -1.5, 1.5))
    rig.turn(f"lowerarm02.{side}", rotation(axis, angle * 0.6))
    rig.turn(f"wrist.{side}", rotation(axis, angle * 0.4))


def _curl(rig: Rig, side: str, amount: float) -> None:
    """Close the fingers, the outer ones more, as resting hands do."""
    index, small = rig.head(f"finger2-1.{side}"), rig.head(f"finger5-1.{side}")
    wrist = rig.head(f"wrist.{side}")
    axis = (index - small) / np.linalg.norm(index - small)
    along = (index + small) / 2 - wrist
    thumb = rig.head(f"finger1-3.{side}") - wrist
    normal = np.cross(axis, along)
    normal /= np.linalg.norm(normal)
    sign = np.sign(normal @ thumb) or 1.0

    def heading(finger: int) -> float:
        way = rig.head(f"finger{finger}-2.{side}") - rig.head(
            f"finger{finger}-1.{side}"
        )
        return float(np.arctan2(way @ axis, way @ np.cross(normal, axis)))

    middle = heading(3)
    for finger in (2, 4, 5):
        # The body is modelled with spread fingers.
        apart = (heading(finger) - middle + np.pi) % (2 * np.pi) - np.pi
        rig.turn(
            f"finger{finger}-1.{side}", rotation(normal, 0.75 * float(apart))
        )
    for finger, share in ((2, 0.8), (3, 1.0), (4, 1.12), (5, 1.2)):
        for joint, bend in ((1, 0.6), (2, 0.85), (3, 0.45)):
            rig.turn(
                f"finger{finger}-{joint}.{side}",
                rotation(axis, sign * share * bend * amount),
            )
    # The thumb rests beside the index finger.
    tip = rig.head(f"finger1-3.{side}") - rig.head(f"finger1-2.{side}")
    beside = rig.head(f"finger2-2.{side}") - rig.head(f"finger1-2.{side}")
    turn = np.cross(tip, beside)
    size = float(np.linalg.norm(turn))
    if size > 1e-9:
        angle = float(np.arctan2(size, tip @ beside))
        for joint, share in ((2, 0.35), (3, 0.25)):
            rig.turn(
                f"finger1-{joint}.{side}",
                rotation(turn / size, share * min(angle, 1.0)),
            )


def _arms(rig: Rig, pose: dict, hips: np.ndarray, ground: float) -> None:
    for side, sign in SIDES.items():
        spec = pose["arms"][side]
        chain = tuple(
            f"{n}.{side}" for n in ("upperarm01", "lowerarm01", "wrist")
        )
        if spec[0] == "hang":
            _, swing, out, bend = spec
            rig.aim(
                chain[0], chain[1], np.array([sign * out, np.sin(swing), -1.0])
            )
            rig.aim(
                chain[1],
                chain[2],
                np.array([sign * out * 0.4, np.sin(swing + bend), -1.0]),
            )
            _palm(rig, side, np.array([-sign, -0.35, 0]))
        else:
            kind, target, pole, palm = spec
            size = sum(
                np.linalg.norm(rig.head(b) - rig.head(a))
                for a, b in pairwise(chain)
            )
            if kind == "to":
                middle = (
                    rig.head("upperarm01.L") + rig.head("upperarm01.R")
                ) / 2
                # Positive X crosses the body's middle, negative stays outside.
                point = middle + size * np.array(
                    [-sign * target[0], target[1], target[2]]
                )
            else:
                point = np.array(
                    [
                        hips[0] - sign * target[0],
                        hips[1] + target[1],
                        ground + target[2],
                    ]
                )
            rig.reach(
                chain, point, np.array([sign * pole[0], pole[1], pole[2]])
            )
            if palm:
                _palm(rig, side, np.array([sign * palm[0], palm[1], palm[2]]))
        _curl(rig, side, pose.get("curl", 0.55))


def take(figure: "Figure", name: str) -> tuple[Rig, dict]:
    """The posed rig, with shoe frames and contact points."""
    pose = POSES[name]
    rest = figure.rig
    hips = (figure.joint("upperleg01.L") + figure.joint("upperleg01.R")) / 2
    foot = figure.joint("foot.L")
    leg = float(np.linalg.norm(figure.joint("upperleg01.L") - foot))
    ground = float(figure.shoes["L"][2, 3])
    body = figure.points[:BODY]
    legs = [
        i for n, i in rest.index.items() if n.startswith(("upperleg", "pelvis"))
    ]
    seat = (
        (figure.source.weights[:BODY, legs].sum(axis=1) > 0.4)
        & (body[:, 1] < hips[1] + 0.04)
        & (body[:, 2] < hips[2] + 0.02)
        & (body[:, 2] > hips[2] - 0.22)
    )

    def attempt(drop: float) -> tuple[Rig, dict]:
        rig = rest.copy()
        lean = pose.get("lean", 0.0)
        rig.root = np.array(
            [pose.get("sway", 0) * leg, -pose.get("back", 0) * leg, -drop]
        )
        tilt = lean * (0.55 if pose["posture"] == "low" else 0.25)
        if "seat" in pose:
            tilt = -0.18
        rig.turn("root", rotation((1, 0, 0), -tilt))
        rest_lean = lean - tilt
        for bone in ("spine04", "spine03", "spine02", "spine01"):
            rig.turn(
                bone,
                rotation((0, 0, 1), pose.get("twist", 0) / 4)
                @ rotation((1, 0, 0), -rest_lean / 4),
            )
        nod = pose.get("nod", 0.0) - lean * 0.4
        for bone, share in (("neck01", 0.3), ("neck03", 0.3), ("head", 0.4)):
            rig.turn(bone, rotation((1, 0, 0), -nod * share))
        shoes = _place_legs(figure, rig, pose, leg, hips)
        return rig, shoes

    if "seat" in pose:
        # Lower the hips until the thighs rest on the seat, cloth included.
        low, high = 0.0, leg * 1.2
        wanted = ground + pose["seat"] + 0.012
        for _ in range(18):
            drop = (low + high) / 2
            rig, shoes = attempt(drop)
            under = rig.skin(body[seat], figure.source.weights[:BODY][seat])
            if under[:, 2].min() > wanted:
                low = drop
            else:
                high = drop
    else:
        gait = 0.030 if pose.get("gait") else 0.006
        rig, shoes = attempt(leg * (pose.get("drop", 0) + gait) - 0.004)
    _arms(rig, pose, hips, ground)
    return rig, shoes
