"""Reopen both Blender assets, exercise real parent transforms and render the reference overlay."""

import itertools
import json
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

root = Path(__file__).resolve().parents[2]
report = json.loads((root / "tests/validation/headlights.json").read_text())
assert not any(report[k] for k in ("non_manifold", "degenerate", "self_intersections"))
for key in ("source_uv", "baked_uv"):
    assert report[key] == {
        "triangles": report["triangles"],
        "out_of_bounds": 0,
        "collapsed": 0,
    }


def tree(objects):
    vertices, faces = [], []
    for obj in objects:
        if obj.type != "MESH":
            continue
        base = len(vertices)
        vertices.extend([obj.matrix_world @ v.co for v in obj.data.vertices])
        faces.extend([tuple(base + i for i in p.vertices) for p in obj.data.polygons])
    return BVHTree.FromPolygons(vertices, faces)


for library in ("master/STRATOS_HEADLIGHTS_SOURCE", "production/STRATOS_HEADLIGHTS"):
    bpy.ops.wm.open_mainfile(filepath=str(root / f"blender/{library}.blend"))
    scene = bpy.context.scene
    production = library.startswith("production")
    if production:
        meshes = [o for o in scene.objects if o.type == "MESH"]
        assert {o.name: len(o.data.polygons) for o in meshes} == report["meshes"]
        assert len(bpy.data.meshes) == len(meshes) == 16
        for ob in meshes:
            bm = bmesh.new()
            bm.from_mesh(ob.data)
            assert all(e.is_manifold for e in bm.edges), ob.name
            assert all(len(f.verts) == 3 and f.calc_area() > 1e-12 for f in bm.faces), (
                ob.name
            )
            bm.free()
    for side, metrics in report["sides"].items():
        assert not any(
            metrics[k]
            for k in (
                "cover_contacts",
                "body_contacts",
                "lower_array_contacts",
                "baked_receiver_hits",
            )
        )
        assert set(metrics["socket_context_contacts"]) <= {"stratos_eyebrow_F" + side}
        assert metrics["poses"] == 234
        assert all(
            not part["hits"] and part["min_vertex_mm"] > 0
            for part in metrics["front_tire"].values()
        )
        handle = scene.objects["REMOVE_" + side]
        moving = list(handle.children)
        assert len(moving) == (6 if production else 93)
        fixed = [o for o in scene.objects if o not in moving and o.type == "MESH"]
        stationary = tree(fixed)
        start = moving[0].matrix_world.translation.copy()
        for d, overlap in metrics["withdrawal_mm"].items():
            handle.location.y = -float(d) / 1000
            bpy.context.view_layer.update()
            assert not overlap and not tree(moving).overlap(stationary), (
                library,
                side,
                d,
            )
        assert abs(moving[0].matrix_world.translation.y - start.y + 0.22) < 1e-6
        handle.location.zero()
        bpy.context.view_layer.update()
        assert (moving[0].matrix_world.translation - start).length < 1e-6
        print("PASS", library, side, len(moving), flush=True)


def overlay():
    # Coordinates read on the 1100 px-wide front reference, scaled by nominal 2.45 m width.
    folder = root / "renders/headlights"
    image = bpy.data.images.load(str(folder / "orthographic.png"))
    width, height = image.size
    data = np.empty(width * height * 4, dtype=np.float32)
    image.pixels.foreach_get(data)
    rgba = data.reshape(height, width, 4)
    line = [
        (750, 369),
        (959, 320),
        (930, 441),
        (810, 459),
        (859, 430),
        (835, 395),
        (794, 397),
        (750, 369),
    ]
    for sign in (-1, 1):
        for (u, v), (x, y) in itertools.pairwise(line):
            for t in np.linspace(0, 1, 500):
                scale = width / 2.46 / 427
                a = round(width / 2 + sign * ((x - u) * t + u - 548) * scale)
                b = round(
                    height / 2 + ((864 - v - (y - v) * t) / 427 - 1.085) * width / 2.46
                )
                rgba[b - 1 : b + 2, a - 1 : a + 2, :3] = [0.015, 0.87, 0.72]
    image.pixels.foreach_set(data)
    image.filepath_raw = str(folder / "reference_overlay.png")
    image.file_format = "PNG"
    image.save()


overlay()
