"""blender -b <study.blend> -P render_tire40.py -- 123456 1600 14 renders/tire40"""
import sys
import bpy
from pathlib import Path

views, pixels, samples, folder = sys.argv[sys.argv.index("--")+1:]
folder = Path(folder)
folder.mkdir(parents=True,exist_ok=True)
s = bpy.context.scene
s.render.resolution_x = s.render.resolution_y = int(pixels)
s.cycles.samples = int(samples)
s.render.threads_mode = "FIXED"
s.render.threads = 10
for v in views:
    cam = next(o for o in s.objects if o.type=="CAMERA" and o.name.startswith("0"+v))
    s.camera = cam
    s.render.resolution_x = int(pixels) if v!="2" else int(pixels)//2
    s.render.resolution_y = int(pixels) if v not in "46" else int(pixels)*4//5
    bpy.data.collections["02   /   Removable display wheel"].hide_render = v in "256"
    bpy.data.objects["Shadow floor"].hide_render = v in "23"
    s.world.node_tree.nodes["Background"].inputs[1].default_value = .65 if v in "23" else .38
    for o in s.objects:
        if o.type=="LIGHT":
            o.hide_render = v=="6" and o.name in ("Key","Front","Bounce")
    s.render.filepath = str(folder / (cam.name.lower().replace("  ","_")+".png"))
    bpy.ops.render.render(write_still=True)
