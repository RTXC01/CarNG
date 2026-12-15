"""Blender -b <file> -t 10 -P render.py -- <folder> <percent> <samples> [camera...]"""
from pathlib import Path
import bpy,sys,traceback,time
args=sys.argv[sys.argv.index('--')+1:]
root=Path(__file__).resolve().parents[2]
out=root/args[0]
out.mkdir(parents=True,exist_ok=True)
sc=bpy.context.scene
sc.render.resolution_percentage=int(args[1])
sc.cycles.samples=int(args[2])
with (out/'render.log').open('w') as log:
    try:
        for name in args[3:] or ['hero','side','front','rear','top','chase']:
            now=time.time()
            sc.camera=cam=bpy.data.objects[name]
            sc.render.resolution_x=cam['width']
            sc.render.resolution_y=cam['height']
            sc.render.filepath=str(out/(name+'.png'))
            bpy.ops.render.render(write_still=True)
            print(name,round(time.time()-now,2),file=log,flush=True)
    except Exception:
        traceback.print_exc(file=log)
        raise
