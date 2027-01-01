"""One bpy process per asset so simulations never share scene state."""

import json
import sys
from pathlib import Path

import bpy

from . import bags, equipment, event, hall, master, shoes, turf


def bake(name: str, folder: Path) -> dict:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    render = bpy.context.scene.render
    render.threads_mode = "FIXED"
    render.threads = 1
    if name.startswith("turf_"):
        record = turf.build(name, folder)
        (folder / f"{name}.json").write_text(json.dumps(record))
        return record
    if name.startswith("person_"):
        from . import people

        poses = people.build(name)
        (folder / f"{name}.poses.json").write_text(json.dumps(poses))
        record = {}
    elif name.startswith("goal_"):
        from . import goals

        record = goals.build(name)
    elif name.startswith("shoe_"):
        shoes.build(name)
        record = {}
    elif name.startswith("bag_"):
        bags.build(name)
        record = {}
    elif name in equipment.MODELS:
        record = equipment.build(name) or {}
    elif name in hall.MODELS:
        record = hall.build(name) or {}
    else:
        record = event.build(name)
    _name_parts(name)
    master.save(folder / f"{name}.blend", record)
    return record


def _name_parts(name: str) -> None:
    if len(bpy.context.scene.objects) == 1:
        obj = bpy.context.scene.objects[0]
        obj.name = obj.data.name = name
        obj["export_name"] = "geometry_0"
    if not any(o.get("bake_size") for o in bpy.context.scene.objects):
        for material in list(bpy.data.materials):
            material.name = f"{name}_{material.name}"


if __name__ == "__main__":
    bake(sys.argv[1], Path(sys.argv[2]))
