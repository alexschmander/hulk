"""Body proportions, clothing cuts and the available pose sets."""

from dataclasses import dataclass, field

import numpy as np

from ..clothing.cast import CAST as OUTFITS


@dataclass(frozen=True)
class Person:
    male: float
    age: float  # MakeHuman scale: 0.5 is 25 years, 1 is 90.
    muscle: float
    weight: float
    height: float
    origin: str
    skin: str
    hair: str
    hair_color: str
    top: str  # tee, polo, sleeves, hoodie
    bottom: str  # straight, slim, jogger, wide, shorts
    beard: float = 0.0
    glasses: bool = False
    lanyard: bool = False
    tone: float = 1.0
    details: dict = field(default_factory=dict)


def _cast() -> dict[str, Person]:
    rows = """
    m .54 .52 .48 .55 caucasian light1 short 0 - L
    m .56 .45 .70 .57 caucasian light2 crop .6 - L
    m .52 .50 .40 .60 caucasian light3 mess 0 - -
    m .58 .48 .55 .45 asian light2 short 0 G L
    m .52 .42 .35 .40 asian light1 mess 0 G -
    m .55 .55 .50 .55 asian light2 crop 0 - L
    m .54 .60 .50 .60 african dark1 buzz .3 - -
    m .62 .50 .60 .50 african dark2 buzz .4 - L
    m .66 .45 .85 .50 caucasian mid1 bald .5 G L
    m .74 .40 .62 .45 caucasian old1 short .2 G -
    m .53 .55 .45 .62 caucasian light1 long .5 - -
    m .60 .50 .75 .58 caucasian mid2 crop .8 - L
    m .57 .50 .50 .35 caucasian light3 short .7 - L
    m .55 .62 .52 .55 caucasian light2 mess .2 G -
    m .60 .48 .66 .55 asian mid1 short 0 - L
    m .56 .46 .42 .50 mixed tan1 short .3 - -
    m .64 .52 .58 .60 mixed tan2 crop .6 - L
    m .52 .44 .55 .52 caucasian light1 curls 0 G -
    f .54 .45 .45 .50 caucasian light1 tail 0 - L
    f .56 .45 .50 .40 asian light2 bob 0 G -
    f .53 .50 .42 .55 caucasian light3 loose 0 - -
    f .60 .45 .60 .45 african dark1 curls 0 - L
    f .64 .42 .66 .40 caucasian mid1 bob 0 G L
    f .54 .48 .45 .50 mixed tan1 tail 0 - L
    f .57 .46 .55 .60 asian light1 loose 0 - -
    f .72 .40 .58 .35 caucasian old1 crop 0 G -
    """
    cast = {}
    rng = np.random.default_rng(5)
    shapes = (
        "head/head-fat",
        "head/head-scale-horiz",
        "head/head-scale-vert",
        "nose/nose-scale-horiz",
        "nose/nose-scale-vert",
        "chin/chin-width",
        "mouth/mouth-scale-horiz",
        "torso/torso-scale-horiz",
    )
    for i, row in enumerate(rows.strip().splitlines()):
        sex, *numbers = row.split()[:5]
        words = row.split()[5:]
        male, (age, muscle, weight, height) = sex == "m", map(float, numbers)
        origin, skin, hair, beard, glasses, lanyard = words
        name = f"person_{i:02d}"
        details = {}
        for shape in shapes:
            value = float(rng.uniform(-0.7, 0.7))
            details[shape + ("-incr" if value > 0 else "-decr")] = abs(value)
        cast[name] = Person(
            male=float(male),
            age=age,
            muscle=muscle,
            weight=weight,
            height=height,
            origin=origin,
            skin=skin,
            hair=hair,
            **OUTFITS[name],
            beard=float(beard),
            glasses=glasses == "G",
            lanyard=lanyard == "L",
            tone=float(rng.uniform(0.9, 1.08)),
            details=details,
        )
    return cast


CAST = _cast()
# Every person gets poses for the field and others for the crowd.
FIELD_SETS = (
    ("relaxed", "phone", "walk_contact", "walk_pass_left", "crouch"),
    ("folded", "hips", "walk_push", "walk_contact_left", "reach"),
    ("clasped", "walk_pass", "walk_push_left", "kick"),
    ("hips", "walk_contact_left", "walk_pass", "kneel", "point"),
    ("behind", "relaxed", "walk_push_left", "walk_contact"),
    ("phone", "walk_pass_left", "walk_push", "reach", "kick"),
    ("relaxed", "folded", "walk_push", "walk_contact_left", "kneel"),
    ("folded", "walk_contact", "walk_push_left", "crouch"),
)
CROWD_SETS = (
    ("seated", "film", "seated_table"),
    ("seated_forward", "clap", "floor"),
    ("seated", "clap", "seated_table"),
    ("seated_forward", "film", "seated"),
)


def pose_sets(asset_id: str) -> tuple[tuple, tuple]:
    index = list(CAST).index(asset_id)
    field = FIELD_SETS[index % len(FIELD_SETS)]
    if CAST[asset_id].bottom == "shorts":
        # Deeply bent knees would tear through the front of the shorts.
        field = tuple("kneel" if pose == "crouch" else pose for pose in field)
    return field, CROWD_SETS[index % len(CROWD_SETS)]
