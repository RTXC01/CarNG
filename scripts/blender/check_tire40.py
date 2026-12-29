"""Read the evaluated Blender study, report the envelope and tread clearances."""
import itertools
import json
import math
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree

root = Path(__file__).resolve().parents[2]
target = json.loads((root / "engineering/vehicle_spec.json").read_text())["tire_study_40"]
deps = bpy.context.evaluated_depsgraph_get()
group = bpy.data.collections["01   /   40 x 12.50 R17"]
pts = []
blocks = {}
base = []
errors = 0
for ob in group.objects:
    if ob.type != "MESH":
        continue
    bm = bmesh.new()
    bm.from_object(ob, deps)
    bm.transform(ob.matrix_world)
    errors += sum(not e.is_manifold for e in bm.edges)
    vertices = [v.co.copy() for v in bm.verts]
    pts.extend(vertices)
    if ob.name.startswith("Casing"):
        base = vertices
    if "paired_repeats" in ob or "shoulder  /" in ob.name:
        bvh = BVHTree.FromBMesh(bm)
        kd = KDTree(len(vertices))
        for i,v in enumerate(vertices):
            kd.insert(v,i)
        kd.balance()
        blocks[ob.name] = bvh,kd,vertices
    bm.free()

intersections = {}
gap = math.inf
for a,b in itertools.combinations(blocks,2):
    tree,kd,_ = blocks[a]
    other,_,verts = blocks[b]
    crosses = tree.overlap(other)
    if crosses:
        intersections[a+" + "+b] = len(crosses)
    gap = min(gap,min(kd.find(v)[2] for v in verts))

def radius(v):
    return math.hypot(v.y,v.z)


actual = dict(diameter=2*max(map(radius,pts)),section=max(v.x for v in pts)-min(v.x for v in pts),
              bead=2*min(map(radius,base)))
result = dict(blender=bpy.app.version_string,study=target,measured_m=actual,
              non_manifold_edges=errors,block_family_intersections=intersections,
              nearest_vertex_between_block_families_m=gap,
              paired_repeats=bpy.context.scene["pairs"])
report = Path(sys.argv[sys.argv.index("--")+1])
report.write_text(json.dumps(result,indent=2)+"\n")
print(result)
assert errors == 0 and not intersections
assert len(blocks) == 8
for key,value in actual.items():
    assert abs(value-target[key]) < .00025, key
