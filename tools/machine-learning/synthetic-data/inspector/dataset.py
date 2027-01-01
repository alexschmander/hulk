"""Read paired captures or their schema-2 export, without indexing pixels."""

import json
import re
from collections.abc import Iterator
from dataclasses import dataclass
from functools import lru_cache
from itertools import islice
from pathlib import Path
from threading import Lock

import cv2
import msgspec
import numpy as np
from robocup_synth.records import VIEWS, Frame, Part, Scene
from scipy.spatial.transform import Rotation

SIZES = tuple(f"{w}x{h}" for w, h, _ in VIEWS)


def inside(root: Path, name: str) -> Path:
    path = (root / name).resolve()
    if not path.is_relative_to(root):
        message = f"Path outside dataset: {name}"
        raise ValueError(message)
    return path


def require(ok: object, message: str) -> None:
    if not ok:
        raise ValueError(message)


# Skip meshes, poses and segment tables when building the timeline. Retain
# byte offsets, so opening a view only has to decode a single record.
class Box(msgspec.Struct):
    class_name: str
    bbox: tuple[float, float, float, float]


class Goal(msgspec.Struct):
    supervision: str
    bbox: tuple[float, float, float, float]


class Manifest(msgspec.Struct):
    id: str
    split: str
    family: str
    field: str
    conditions: dict
    boxes: list[Box]
    image: str
    goals: list[Goal] = []


class Draw(msgspec.Struct):
    frame: Frame


class Record(msgspec.Struct):
    scene: Draw
    annotations: list[Box]
    goals: list[Goal] = []


Mark = tuple[str, int, int, int, int]


def outlines(boxes: list[Box], goals: list[Goal]) -> list[Mark]:
    """List the positive boxes of a view in whole pixels."""
    found = [(b.class_name, b.bbox) for b in boxes]
    found += [("Goal", g.bbox) for g in goals if g.supervision == "positive"]
    return [
        (name, round(x), round(y), round(x1), round(y1))
        for name, (x, y, x1, y1) in found
    ]


def names(marks: list[Mark]) -> list[str]:
    return sorted({mark[0] for mark in marks})


@dataclass(frozen=True)
class Entry:
    name: str
    split: str
    field: str
    play: str
    venue: str
    paint: str
    light: str
    classes: list[list[str]]
    marks: list[Mark]  # In the small view, for the thumbnails
    offsets: tuple[int, ...] = ()
    image: str = "rgb.png"


def releases(root: Path) -> Iterator[Entry]:
    files = [inside(root, f"{size}/manifest.jsonl") for size in SIZES]
    meta = [
        json.loads(inside(root, f"{size}/release.json").read_bytes())
        for size in SIZES
    ]
    require(all(m["schema_version"] == 2 for m in meta), "Expected schema 2")
    require(meta[0]["frames"] == meta[1]["frames"], "Unequal release sizes")
    decoder = msgspec.json.Decoder(Manifest)
    with files[0].open("rb") as low, files[1].open("rb") as high:
        for i in range(meta[0]["frames"]):
            offsets = low.tell(), high.tell()
            a, b = (
                decoder.decode(low.readline()),
                decoder.decode(high.readline()),
            )
            require((a.id, a.split) == (b.id, b.split), f"Pair mismatch at {i}")
            require(re.fullmatch(r"[a-zA-Z0-9_-]+", a.id), "Invalid frame ID")
            require(a.image == b.image, f"Image mismatch at {i}")
            c = a.conditions
            marks = [outlines(m.boxes, m.goals) for m in (a, b)]
            yield Entry(
                a.id,
                a.split,
                a.field,
                a.family,
                c["venue"],
                c["paint"],
                c["severity"],
                [names(m) for m in marks],
                marks[0],
                offsets,
                a.image,
            )
        require(
            not low.read(1) and not high.read(1), "Unexpected manifest rows"
        )


def runs(root: Path, known: set[str]) -> Iterator[Entry]:
    decoder = msgspec.json.Decoder(Record)
    frames = inside(root, "frames")
    if not frames.is_dir():
        return
    for folder in sorted(frames.iterdir()):
        if folder.name in known:
            continue
        require(
            re.fullmatch(r"[a-zA-Z0-9_-]+", folder.name), "Invalid frame ID"
        )
        records = [
            decoder.decode(
                inside(
                    root, f"frames/{folder.name}/{size}/record.json"
                ).read_bytes()
            )
            for size in SIZES
        ]
        f = records[0].scene.frame
        require(
            f.name == folder.name and f == records[1].scene.frame,
            f"Pair mismatch for {folder.name}",
        )
        c = f.condition
        marks = [outlines(r.annotations, r.goals) for r in records]
        yield Entry(
            f.name,
            f.split,
            f.division,
            f.mode,
            c.venue,
            c.paint,
            c.severity,
            [names(m) for m in marks],
            marks[0],
        )


class Dataset:
    def __init__(self, path: Path) -> None:
        self.root = path.resolve(strict=True)
        self.run = (
            inside(self.root, "frames").is_dir()
            or inside(self.root, "plan.json").is_file()
        )
        # Releases carry their own class tables. Only runs need the generator.
        path = inside(self.root, f"{SIZES[0]}/targets/data.json")
        if self.run or not path.is_file():
            from robocup_synth.labels import targets, training

            self.semantic = targets.SEMANTIC
            self.classes = list(training.CLASSES)
        else:
            schema = json.loads(path.read_bytes())
            self.semantic = schema["semantic_classes"]
            self.classes = schema["object_classes"]
        self.goal_class = len(self.classes)
        if self.run or inside(self.root, f"{SIZES[0]}/yolo/goal_pose").is_dir():
            self.classes.append("Goal")
        self.source = (
            runs(self.root, set()) if self.run else releases(self.root)
        )
        self.entries: list[Entry] = []
        self.lock = Lock()
        self.failure = ""
        self.complete = False

    def page(self, start: int) -> dict:
        # Keep a first page interactive while the browser requests the rest.
        count = 32 if start == 0 else 512
        with self.lock:
            require(0 <= start <= len(self.entries), "Bad page offset")
            if self.run and start == 0 and self.complete:
                self.source = runs(self.root, {e.name for e in self.entries})
                self.complete = False
                self.failure = ""
            missing = start + count - len(self.entries)
            if missing > 0 and not self.failure:
                try:
                    self.entries.extend(islice(self.source, missing))
                except (ValueError, KeyError, TypeError, OSError) as exc:
                    self.failure = f"Pair {len(self.entries) + 1}: {exc}"
            self.complete = len(self.entries) < start + count
            page = self.entries[start : start + count]
            return {
                "name": self.root.name,
                "run": self.run,
                "classes": self.classes,
                "semantic": self.semantic,
                "sizes": SIZES,
                "entries": page,
                "more": len(page) == count,
                "error": self.failure,
            }

    def view(self, index: int, size: int) -> "Capture":
        return Capture(self.root, self.entries[index], size, self.goal_class)


def pixels(path: Path, size: int, *, semantic: bool = False) -> np.ndarray:
    w, h, _ = VIEWS[size]
    if not path.is_file():
        message = f"Missing {path.name}"
        raise FileNotFoundError(message)
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    dtype = np.uint8 if semantic else np.uint16
    if image is None or image.shape != (h, w) or image.dtype != dtype:
        message = f"Invalid {path.name}, expected {w}x{h} {np.dtype(dtype)}"
        raise ValueError(message)
    return image


@dataclass
class Capture:
    root: Path
    entry: Entry
    size: int
    goal_class: int

    def path(self, file: str) -> Path:
        prefix = (
            SIZES[self.size]
            if self.entry.offsets
            else (f"frames/{self.entry.name}/{SIZES[self.size]}")
        )
        require(not Path(file).is_absolute(), "Absolute dataset path")
        return inside(self.root, f"{prefix}/{file}")

    def record(self) -> dict:
        if not self.entry.offsets:
            return json.loads(self.path("record.json").read_bytes())
        with self.path("manifest.jsonl").open("rb") as stream:
            stream.seek(self.entry.offsets[self.size])
            frame = json.loads(stream.readline())
        require(frame["id"] == self.entry.name, "Changed manifest")
        return frame

    @property
    def image(self) -> Path:
        return self.path(self.entry.image)

    @property
    def stem(self) -> str:
        return f"{self.entry.split}/{self.entry.name}"

    def raster(self, kind: str) -> np.ndarray:
        if self.entry.offsets:
            frame = self.record()
            file = (
                frame[kind]
                if kind in ("segments", "depth")
                else frame["targets"][kind]
            )
            return pixels(
                self.path(file), self.size, semantic=kind == "semantic"
            )
        if kind in ("segments", "depth"):
            return pixels(self.path(kind + ".png"), self.size)
        return self.derived().masks[kind]

    def derived(self) -> "Derived":
        return derive(self.root, self.entry.name, self.size)

    def labels(self) -> dict:
        if self.entry.offsets:
            frame = self.record()
            path = self.path(frame["targets"]["objects"])
            data = json.loads(path.read_bytes())
            require(data["id"] == frame["id"], "Wrong object sidecar")
        else:
            derived = self.derived()
            frame, data = derived.frame, derived.data
        poses = {r["id"]: r["pose_id"] for r in frame["objects"]["robots"]}
        raw = Rotation.from_quat(
            frame["camera_pose"]["rotation"], scalar_first=True
        ).as_matrix()
        projection = frame["camera"]
        rectified = np.asarray(projection["field_from_camera"])[:3, :3]
        objects = [{**o, "pose": poses.get(o["id"])} for o in data["objects"]]
        boxes = list(frame["boxes"])
        for goal in frame.get("goals", []):
            # Recorded background posts also have a GoalPost ignore of the
            # same name. Keep the two tasks independently selectable.
            name = goal["id"]
            if goal.get("reason") == "recorded":
                name = f"goal_pose/{name}"
            objects.append(
                {
                    "id": name,
                    "class": "Goal",
                    "class_id": self.goal_class,
                    "bbox": goal["bbox"],
                    "supervision": goal["supervision"],
                    "reason": goal.get("reason"),
                }
            )
            if goal["supervision"] == "positive":
                boxes.append(
                    {**goal, "class_name": "Goal", "task": "goal_pose"}
                )
        return {
            "camera": {
                **projection,
                "raw_from_camera": (raw.T @ rectified).tolist(),
            },
            "objects": objects,
            "instances": data["instances"],
            "segments": frame["segment_table"],
            "boxes": boxes,
            "landmarks": frame["field_features"]["decisions"],
        }

    def strokes(self) -> dict:
        if self.entry.offsets:
            path = self.path(f"yolo/field_lines/polylines/{self.stem}.json")
            data = json.loads(path.read_bytes())
            require(data["id"] == self.entry.name, "Wrong line sidecar")
        else:
            data = self.derived().strokes
        return {
            "lines": [
                {"id": s["line_id"], "points": [p["uv"] for p in s["points"]]}
                for s in data["polylines"]
            ],
            "regions": data["ignore_regions"],
        }


@dataclass
class Derived:
    frame: dict
    data: dict
    masks: dict[str, np.ndarray]
    strokes: dict


@lru_cache(maxsize=4)
def derive(root: Path, name: str, size: int) -> Derived:
    """Reproduce release targets from a published run directory in memory."""

    from pydantic import TypeAdapter
    from robocup_synth.camera import Camera
    from robocup_synth.labels import View, lines, targets
    from robocup_synth.labels.release import _manifest

    def file(filename: str) -> Path:
        return inside(root, f"frames/{name}/{SIZES[size]}/{filename}")

    record = json.loads(file("record.json").read_bytes())
    record.setdefault("goals", [])
    scene = TypeAdapter(Scene).validate_python(record["scene"])
    w, h, scale = VIEWS[size]
    frame = _manifest(record, scene, scale)
    ids = pixels(file("segments.png"), size)
    depth = pixels(file("depth.png"), size)
    rgb = cv2.imread(str(file("rgb.png")), cv2.IMREAD_COLOR_RGB)
    luma = cv2.imread(str(file("rgb.png")), cv2.IMREAD_GRAYSCALE)
    if rgb is None or luma is None or rgb.shape != (h, w, 3):
        message = "Damaged rgb.png"
        raise ValueError(message)
    # Use the recorded calibration, which may differ from the installed one.
    projection = frame["camera"]
    intrinsics = np.array(projection["K"], float)
    intrinsics[:2, 2] += 0.5  # OpenCV centres to image edges
    view = View(
        Camera(
            w,
            h,
            projection["near"],
            projection["far"],
            np.linalg.inv(projection["field_from_camera"]),
            intrinsics,
        ),
        rgb,
        depth * 0.001,
        ids,
        {int(i): Part(**p) for i, p in record["parts"].items()},
    )
    semantic, instance, info, torso = targets.masks(ids, frame["segment_table"])
    data = {
        "instances": info,
        "objects": targets.objects(view, scene, record, info, torso),
    }
    try:
        strokes = lines.target(frame, view, semantic, luma)
    except KeyError as exc:
        message = (
            f"Cannot derive field lines (missing {exc}). "
            "Open the paired release or use the generator that wrote this run."
        )
        raise ValueError(message) from exc
    return Derived(
        frame,
        data,
        {"semantic": semantic, "instance": instance},
        strokes,
    )
