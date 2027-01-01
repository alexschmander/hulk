"""Small captures exercise the same HTTP boundary as the viewer."""

import json
from base64 import b64decode
from collections.abc import Generator
from contextlib import contextmanager
from dataclasses import asdict
from http.client import HTTPConnection
from pathlib import Path
from threading import Thread

import cv2
import numpy as np
import pytest
from robocup_synth.labels.write import camera_data
from robocup_synth.records import (
    VIEWS,
    CameraPose,
    Condition,
    Frame,
    Part,
    Scene,
)
from robocup_synth.scene.observer import camera

# The generator CPU environment omits the viewer's JSON reader.
pytest.importorskip("msgspec")
SIZES = tuple(f"{w}x{h}" for w, h, _ in VIEWS)


@contextmanager
def viewer(root: Path) -> Generator[HTTPConnection]:
    from inspector.dataset import Dataset
    from inspector.serve import server

    with server(Dataset(root), 0) as http:
        assert http.server_address[0] == "127.0.0.1"
        thread = Thread(target=http.serve_forever, args=(0.01,))
        thread.start()
        connection = HTTPConnection("127.0.0.1", http.server_port, timeout=5)
        try:
            yield connection
        finally:
            connection.close()
            http.shutdown()
            thread.join()


def read(client: HTTPConnection, path: str, status: int = 200) -> bytes:
    client.request("GET", path)
    response = client.getresponse()
    content = response.read()
    assert response.status == status, content[:120]
    return content


def release(root: Path) -> None:
    for size in SIZES:
        folder = root / size
        folder.mkdir(parents=True)
        meta = {"schema_version": 2, "frames": 2}
        (folder / "release.json").write_text(json.dumps(meta))
        with (folder / "manifest.jsonl").open("w") as stream:
            for name in ("first", "second"):
                record = {
                    "id": name,
                    "split": "val",
                    "field": "large",
                    "family": "positive",
                    "conditions": {
                        "paint": "tape",
                        "severity": "harsh",
                        "venue": "stadium",
                    },
                    "boxes": [{"class_name": "Ball", "bbox": [1.2, 2, 6.7, 9]}]
                    if size == SIZES[0]
                    else [],
                    "image": "image.png",
                    "depth": "depth.png",
                    "segments": "bad.png",
                    "targets": {"objects": "objects.json"},
                    "objects": {
                        "robots": [{"id": "player", "pose_id": "kick"}]
                    },
                    "camera": {"field_from_camera": np.eye(4).tolist()},
                    "camera_pose": {"rotation": [1, 0, 0, 0]},
                    "segment_table": {},
                    "field_features": {"decisions": []},
                }
                stream.write(json.dumps(record) + "\n")
        objects = {
            "id": "second",
            "instances": [],
            "objects": [
                {
                    "id": "player",
                    "supervision": "ignore",
                    "reason": "fragment",
                    "bbox": [1, 2, 6, 9],
                }
            ],
        }
        (folder / "objects.json").write_text(json.dumps(objects))


def test_release_offsets_pair_and_reasons(tmp_path: Path) -> None:
    release(tmp_path)
    with viewer(tmp_path) as client:
        page = json.loads(read(client, "/api/catalog/0"))
        assert [e["name"] for e in page["entries"]] == ["first", "second"]
        assert page["entries"][0]["classes"] == [["Ball"], []]
        assert page["entries"][0]["marks"] == [["Ball", 1, 2, 7, 9]]
        assert not page["run"] and not page["more"]
        obj = json.loads(read(client, "/api/1/1/labels"))["objects"][0]
        assert (obj["id"], obj["pose"], obj["reason"]) == (
            "player",
            "kick",
            "fragment",
        )
        assert obj["bbox"] == [1, 2, 6, 9]
        assert b"Wrong object" in read(client, "/api/0/0/labels", 422)


def test_refuse_traversal_links_and_corruption(tmp_path: Path) -> None:
    root = tmp_path / "release"
    release(root)
    folder = root / SIZES[0]
    outside = tmp_path / "outside.png"
    outside.write_bytes(b"private")
    (folder / "image.png").symlink_to(outside)
    (folder / "bad.png").write_bytes(b"broken")
    (folder / "objects.json").write_text("{")
    manifest = folder / "manifest.jsonl"
    manifest.write_text(
        manifest.read_text().replace("depth.png", "../../outside.png")
    )
    with viewer(root) as client:
        read(client, "/api/catalog/0")
        for kind in ("image", "depth"):
            error = read(client, "/api/0/0/" + kind, 422)
            assert b"outside dataset" in error and b"private" not in error
        assert json.loads(read(client, "/api/thumbs/0")) == [None]
        for path in (
            "/assets/../../outside.png",
            "/api/0/0/../../outside.png",
            "/api/-1/0/record",
        ):
            read(client, path, 404)
        assert b"bad.png" in read(client, "/api/1/0/segments", 422)
        assert b"Expecting" in read(client, "/api/1/0/labels", 422)
        client.request("POST", "/api/1/0/record")
        assert client.getresponse().status == 501
    manifest.write_text("{")
    with viewer(root) as client:
        assert json.loads(read(client, "/api/catalog/0"))["error"]


def publish(root: Path) -> None:
    condition = Condition("stadium", 1, "ordinary", "dark", "sky", "tape", 1, 0)
    frame = Frame(
        "match",
        "small",
        4,
        10,
        "train",
        condition,
        "no_ball",
        "pass",
        2,
        1,
        "K1",
        None,
        None,
    )
    pose = CameraPose((0, 0, 1), (0, 1, 0, 0), 3, -1)
    scene = Scene(frame, pose, (), (), (), None, None)
    for w, h, _ in VIEWS:
        folder = root / "frames" / frame.name / f"{w}x{h}"
        folder.mkdir(parents=True)
        record = {
            "scene": asdict(scene),
            "camera": camera_data(camera(pose, w, h)),
            "parts": {"513": asdict(Part("ground", "", "turf", "field", None))},
            "ideal_field_landmarks": [],
            "actor_ignores": [],
            "annotations": [],
            "rejected": [],
            "ball_coverage": {},
            "exposure": {},
            "field_model": {"dimensions": {}, "line_width": 0.05, "lines": []},
        }
        (folder / "record.json").write_text(json.dumps(record))
        cv2.imwrite(str(folder / "rgb.png"), np.zeros((h, w, 3), np.uint8))
        for kind, value in (("segments", 513), ("depth", 12345)):
            cv2.imwrite(
                str(folder / f"{kind}.png"), np.full((h, w), value, np.uint16)
            )


def test_run_refresh_derivation_and_precision(tmp_path: Path) -> None:
    (tmp_path / "plan.json").write_text("{}")
    with viewer(tmp_path) as client:
        assert not json.loads(read(client, "/api/catalog/0"))["entries"]
        publish(tmp_path)
        before = set(tmp_path.rglob("*"))
        page = json.loads(read(client, "/api/catalog/0"))
        assert (
            page["run"] and page["entries"][0]["name"] == "match--small_000004"
        )
        for i, (w, h, _) in enumerate(VIEWS):
            base = f"/api/0/{i}/"
            assert read(client, base + "image").startswith(b"\x89PNG")
            projection = json.loads(read(client, base + "labels"))["camera"]
            assert projection["width"] == w
            # This pose rotates the raw camera half a turn around X.
            np.testing.assert_allclose(
                projection["raw_from_camera"],
                np.diag([1, -1, -1])
                @ np.array(projection["field_from_camera"])[:3, :3],
                atol=1e-10,
            )
            assert not json.loads(read(client, base + "lines"))["lines"]
            for kind, value in (
                ("segments", 513),
                ("depth", 12345),
                ("semantic", 2),
                ("instance", 0),
            ):
                data = np.frombuffer(read(client, base + kind), "<u2")
                assert len(data) == w * h and np.all(data == value)
        assert before == set(tmp_path.rglob("*"))


def test_missing_map_is_distinct_from_corruption(tmp_path: Path) -> None:
    release(tmp_path)
    with viewer(tmp_path) as client:
        read(client, "/api/catalog/0")
        assert b"Missing depth.png" in read(client, "/api/1/1/depth", 404)
        read(client, "/api/1/1/labels")


def test_thumbnails_share_a_request_and_survive_a_bad_image(
    tmp_path: Path,
) -> None:
    release(tmp_path)
    image = np.full((448, 544, 3), (20, 90, 200), np.uint8)
    cv2.imwrite(str(tmp_path / SIZES[0] / "image.png"), image)
    path = tmp_path / SIZES[0] / "manifest.jsonl"
    first, second = path.read_text().splitlines()
    second = second.replace("image.png", "bad.png")
    path.write_text(f"{first}\n{second}\n")
    other = tmp_path / SIZES[1] / "manifest.jsonl"
    other.write_text(path.read_text())
    (tmp_path / SIZES[0] / "bad.png").write_bytes(b"broken")
    with viewer(tmp_path) as client:
        read(client, "/api/catalog/0")
        bad, good = json.loads(read(client, "/api/thumbs/1,0"))
        assert bad is None
        kind, _, data = good.partition(",")
        assert kind == "data:image/jpeg;base64"
        raw = np.frombuffer(b64decode(data), np.uint8)
        small = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        assert small is not None and small.shape == (211, 256, 3)
        assert np.abs(small.astype(int) - image[0, 0]).max() < 6
        read(client, "/api/thumbs/7", 422)
        read(client, "/api/thumbs/0," + ",".join(["1"] * 40), 404)


def test_unknown_run_geometry_explains_how_to_open_it(tmp_path: Path) -> None:
    publish(tmp_path)
    path = next((tmp_path / "frames").glob(f"*/{SIZES[0]}/record.json"))
    record = json.loads(path.read_bytes())
    record["field_model"]["lines"] = [{"id": "test", "kind": "unknown"}]
    path.write_text(json.dumps(record))
    with viewer(tmp_path) as client:
        read(client, "/api/catalog/0")
        assert b"paired release" in read(client, "/api/0/0/labels", 422)
        read(client, "/api/0/1/labels")


def test_run_uses_recorded_projection_for_anchors(tmp_path: Path) -> None:
    publish(tmp_path)
    path = next((tmp_path / "frames").glob(f"*/{SIZES[0]}/record.json"))
    record = json.loads(path.read_bytes())
    # A different rectification from the installed calibration.
    record["camera"]["field_from_camera"] = [
        [0, 1, 0, 0],
        [1, 0, 0, 0],
        [0, 0, -1, 1],
        [0, 0, 0, 1],
    ]
    mark = {"id": "corner", "class_name": "LSpot"}
    record["ideal_field_landmarks"] = [{**mark, "position": [2, 3, 0]}]
    record["rejected"] = [{**mark, "reason": "outside"}]
    path.write_text(json.dumps(record))
    with viewer(tmp_path) as client:
        read(client, "/api/catalog/0")
        labels = json.loads(read(client, "/api/0/0/labels"))
        assert labels["objects"][0]["camera_xyz_m"] == [3, 2, 1]


def test_goal_pose_and_ignores_are_per_view(tmp_path: Path) -> None:
    release(tmp_path)
    corners = [[8, 24, 2], [8, 4, 1], [30, 4, 2], [0, 0, 0]]
    goal = {"id": "goal_1", "bbox": [6, 2, 32, 25]}
    for i, size in enumerate(SIZES):
        folder = tmp_path / size
        (folder / "yolo/goal_pose").mkdir(parents=True)
        path = folder / "manifest.jsonl"
        first, second = map(json.loads, path.read_text().splitlines())
        second["goals"] = [
            {**goal, "supervision": "positive", "keypoints": corners}
            if i
            else {**goal, "supervision": "ignore", "reason": "unrecognizable"}
        ]
        path.write_text(json.dumps(first) + "\n" + json.dumps(second) + "\n")

    with viewer(tmp_path) as client:
        page = json.loads(read(client, "/api/catalog/0"))
        assert page["entries"][1]["classes"] == [["Ball"], ["Goal"]]
        low, high = [
            json.loads(read(client, f"/api/1/{i}/labels")) for i in range(2)
        ]
        ignored = low["objects"][-1]
        assert page["classes"][ignored["class_id"]] == "Goal"
        assert ignored["bbox"] == goal["bbox"]
        assert ignored["supervision"] == "ignore"
        assert ignored["reason"] == "unrecognizable"
        assert all(b["class_name"] != "Goal" for b in low["boxes"])
        assert high["objects"][-1]["supervision"] == "positive"
        assert high["boxes"][-1]["keypoints"] == corners


def test_run_preserves_post_and_recorded_goal_ignores(tmp_path: Path) -> None:
    publish(tmp_path)
    path = next((tmp_path / "frames").glob(f"*/{SIZES[0]}/record.json"))
    record = json.loads(path.read_bytes())
    box = {"id": "post", "bbox": [6, 2, 10, 25]}
    record["actor_ignores"] = [{**box, "class": "GoalPost"}]
    record["rejected"] = [
        {
            "id": "post",
            "class_name": "GoalPost",
            "reason": "unrecognizable_post",
        }
    ]
    record["goals"] = [{**box, "supervision": "ignore", "reason": "recorded"}]
    path.write_text(json.dumps(record))
    with viewer(tmp_path) as client:
        read(client, "/api/catalog/0")
        post, goal = json.loads(read(client, "/api/0/0/labels"))["objects"]
        assert post["id"] != goal["id"]
        assert post["reason"] == "unrecognizable_post"
        assert goal["reason"] == "recorded"
        assert post["supervision"] == goal["supervision"] == "ignore"
        assert not json.loads(read(client, "/api/0/1/labels"))["objects"]
