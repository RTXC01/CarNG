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
        for mode in args[3:] or ['hero','side','front','rear','top','chase']:
            now=time.time()
            name={'packaging':'hero','raking':'chase','layout':'side'}.get(mode,mode)
            for c in bpy.data.collections:
                if c.name[:2] in {'10','11','20','21','30','31','32','33','34','35'}:
                    c.hide_render=(mode=='packaging' and int(c.name[:2])>=30) or (mode=='layout' and c.name[:2]!='11')
            bpy.data.objects['Silk'].data.energy=140 if mode=='raking' else 595
            bpy.data.objects['Rim'].data.energy=1200 if mode=='raking' else 580
            bpy.data.objects['Strip'].data.size_y=.24 if mode=='raking' else 1.1
            for o in sc.objects:
                if o.name.startswith(('Axle housing','Final drive','Cover fastener')): o.hide_render=False
            if mode=='layout':
                for o in bpy.data.objects:
                    if o.name.startswith(('Axle housing','Final drive','Cover fastener')) and len(o.users_collection)==1:
                        bpy.data.collections['22   /   Powertrain envelopes'].objects.link(o)
            if mode=='packaging':
                for o in sc.objects:
                    if o.parent and o.parent.name in ['FL','RL']: o.hide_render=True
                    if o.name.startswith(('FL  ','RL  ')): o.hide_render=True
            sc.camera=cam=bpy.data.objects[name]
            sc.render.resolution_x=cam['width']
            sc.render.resolution_y=cam['height']
            bpy.data.objects['Cyclorama'].hide_render=cam.data.type=='ORTHO' and name!='top'
            if out.name=='masks':
                sc.render.film_transparent=True
                sc.render.image_settings.color_mode='RGBA'
                bpy.data.objects['Cyclorama'].hide_render=True
            sc.render.filepath=str(out/(mode+'.png'))
            bpy.ops.render.render(write_still=True)
            if mode=='packaging':
                for o in sc.objects:
                    if o.name.startswith(('FL  ','RL  ')): o.hide_render=False
            print(mode,round(time.time()-now,2),file=log,flush=True)
    except Exception:
        traceback.print_exc(file=log)
        raise
