"""Pack a self-contained, editable Z-up scene in metres."""

import json
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

from .cast import pose_sets


def _variants(name: str) -> None:
    if name.startswith("person_"):
        visible = pose_sets(name)[0][0] + ".near"
    elif name.startswith("shoe_"):
        visible = "near"
    elif name.startswith("goal_"):
        visible = "frame"
    else:
        return
    scene = bpy.context.scene
    for obj in list(scene.objects):
        group = obj.name.rpartition(".")[0] or obj.name
        if visible == "frame" and not group.startswith("drape"):
            group = visible
        collection = scene.collection.children.get(group)
        if collection is None:
            collection = bpy.data.collections.new(group)
            scene.collection.children.link(collection)
            collection.hide_render = collection.hide_viewport = group != visible
        for parent in obj.users_collection:
            parent.objects.unlink(obj)
        collection.objects.link(obj)


def _layout(material: bpy.types.Material) -> None:
    # Builders create nodes at the same location. Lay out inputs by depth.
    depths = {}

    def visit(node: bpy.types.Node, depth: int) -> None:
        if depths.get(node, -1) >= depth:
            return
        depths[node] = depth
        for socket in node.inputs:
            for link in socket.links:
                visit(link.from_node, depth + 1)

    visit(material.node_tree.get_output_node("CYCLES"), 0)
    rows = {}
    for node, depth in depths.items():
        row = rows.get(depth, 0)
        node.location = (500 - 345 * depth, 420 - 610 * row)
        rows[depth] = row + 1


def _measure() -> dict:
    # Evaluate shoe modifiers before hiding the alternate levels of detail.
    graph = bpy.context.evaluated_depsgraph_get()
    meshes = [
        obj.evaluated_get(graph).data for obj in bpy.context.scene.objects
    ]
    bounds = np.array([v.co[:] for mesh in meshes for v in mesh.vertices])
    return {
        "triangles": sum(len(mesh.loop_triangles) for mesh in meshes),
        "bounds": [bounds.min(axis=0).tolist(), bounds.max(axis=0).tolist()],
    }


def save(path: Path, facts: dict | None = None) -> None:
    measurements = _measure()
    if facts:
        measurements.update(facts)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.render.filepath = "//"
    bpy.ops.object.select_all(action="DESELECT")
    _variants(path.stem)
    bpy.data.orphans_purge(do_recursive=True)
    for material in bpy.data.materials:
        _layout(material)
    for image in bpy.data.images:
        if image.source != "VIEWER":
            if not image.packed_file:
                image.pack()
            image.filepath_raw = "//" + image.name
    bpy.context.view_layer.update()
    corners = np.array(
        [
            obj.matrix_world @ Vector(p)
            for obj in bpy.context.visible_objects
            for p in obj.bound_box
        ]
    )
    center = (corners.max(axis=0) + corners.min(axis=0)) / 2
    distance = 1.8 * np.ptp(corners, axis=0).max()
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "FILE_BROWSER" and area.spaces.active.params:
                # Blender serializes the entire fixed-length directory buffer.
                params = area.spaces.active.params
                params.directory = b"/" * len(params.directory)
                params.directory = b"//"
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.shading.color_type = "MATERIAL"
                space.overlay.show_overlays = False
                view = space.region_3d
                view.view_location = center
                view.view_distance = distance
                view.view_rotation = Vector((0.42, -1, -0.3)).to_track_quat(
                    "-Z", "Y"
                )
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(path.resolve()), compress=True)
    path.with_suffix(".json").write_text(
        json.dumps(measurements, indent=2) + "\n"
    )
