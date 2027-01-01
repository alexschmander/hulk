"""Fit bibs in trunk coordinates, independent of the saved robot pose."""

import json
from pathlib import Path
from typing import cast

import numpy as np
import trimesh

# The visual master exporter uses glTF's standard Y-up coordinates.
Z_UP = np.array(
    [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float
)


def trunk(kind: str, folder: Path) -> trimesh.Trimesh:
    path = folder / f"{kind.lower()}.glb"
    scene = trimesh.load_scene(path, process=False)
    joints = json.loads(path.with_suffix(".json").read_text())["joints"]
    links = {kind, *(node for node, _ in joints.values())}
    parts = []
    seen = set()
    for node in scene.graph.nodes_geometry:
        parent = node
        while parent not in links:
            parent = scene.graph.transforms.parents[parent]
        seen.add(parent)
        if parent == kind:
            matrix, key = scene.graph.get(node, kind)
            part = scene.geometry[key]
            parts.append(
                trimesh.Trimesh(
                    part.vertices, part.faces, process=False
                ).apply_transform(Z_UP @ matrix)
            )
    if missing := links - seen:
        message = f"Missing visuals for {sorted(missing)}"
        raise ValueError(message)
    return cast(trimesh.Trimesh, trimesh.util.concatenate(parts))


def fitting_hull(torso: trimesh.Trimesh, kind: str) -> trimesh.Trimesh:
    """Exclude protruding parts from the convex form, never the final check."""
    # The K1 strap, lugs and pivots, T1 ports and stop switch, and T2
    # camera cable pass through the opening. Select entire connected
    # components by their rear extent in the link's local frame.
    limit, expected = {
        "K1": (-0.067, 7),
        "T1": (-0.0335, 8),
        "T2": (-0.05, 1),
    }[kind]
    welded = trimesh.Trimesh(torso.vertices, torso.faces)
    pieces = welded.split(only_watertight=False, repair=False)
    body = [part for part in pieces if part.bounds[0, 0] > limit]
    if len(pieces) - len(body) != expected:
        message = f"{kind} rear hardware geometry changed"
        raise ValueError(message)
    if kind == "K1":
        # Two loose hip cables below the hem are wider than the waist.
        # Including them in the convex hull flares both side seams.
        body = [part for part in body if part.bounds[1, 2] >= -0.010]
    return cast(trimesh.Trimesh, trimesh.util.concatenate(body)).convex_hull


def collider(kind: str, folder: Path) -> None:
    torso = trunk(kind, folder)
    hull = fitting_hull(torso, kind)
    np.savez(
        folder / "trunk.npz",
        vertices=torso.vertices,
        faces=torso.faces,
        hull_vertices=hull.vertices,
        hull_faces=hull.faces,
        normals=hull.face_normals,
        offsets=(hull.face_normals * hull.triangles_center).sum(axis=1),
    )
