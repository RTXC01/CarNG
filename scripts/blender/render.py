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
import hashlib,json
def digest(file):
    return hashlib.sha256(Path(file).read_bytes()).hexdigest()
manifest=dict(master_sha256=digest(bpy.data.filepath),blender=bpy.app.version_string,
              percent=int(args[1]),samples=int(args[2]),renders={})
if '--refresh' in args:
    args.remove('--refresh')
    previous=json.loads((out/'render_manifest.json').read_text())
    for k in ('master_sha256','blender','percent','samples'): assert previous[k]==manifest[k]
    manifest=previous
initial={o:o.hide_render for o in sc.objects}
with (out/'render.log').open('w') as log:
    try:
        for token in args[3:] or ['hero','side','front','rear','top','chase']:
            now=time.time()
            mode=token.split('-')[0]
            name={'packaging':'hero','raking':'chase','layout':'side'}.get(mode,mode)
            # Render modes never change collection membership. Resolve visibility
            # from the saved scene on every pass, including after a cutaway.
            for o,hidden in initial.items():
                group=o.users_collection[0].name[:2]
                shell=group in {'30','31','32','33','34','35'}
                hide=hidden
                if mode=='layout':
                    hide |= shell or group in {'10','20'} or (group=='21' and not o.name.startswith(('Axle housing','Final drive','Cover fastener')))
                    hide |= o.name.startswith(('Pickup bridge','Pivot sleeve','Tower foot','Tower rear foot','Link tower','Trailing pickup','Cassette bracket','Engine bearer'))
                if mode=='packaging':
                    hide |= shell or o.name.startswith(('FL  ','RL  ')) or bool(o.parent and o.parent.name in ['FL','RL'])
                o.hide_render=hide
            bpy.data.objects['Silk'].data.energy=140 if mode=='raking' else 595
            bpy.data.objects['Rim'].data.energy=1200 if mode=='raking' else 580
            bpy.data.objects['Strip'].data.size_y=.24 if mode=='raking' else 1.1
            sc.camera=cam=bpy.data.objects[name]
            sc.render.resolution_x=cam['width']
            sc.render.resolution_y=cam['height']
            bpy.data.objects['Cyclorama'].hide_render=cam.data.type=='ORTHO' and name!='top'
            if out.name=='masks':
                sc.render.film_transparent=True
                sc.render.image_settings.color_mode='RGBA'
                bpy.data.objects['Cyclorama'].hide_render=True
            file=out/(token+'.png')
            sc.render.filepath=str(file)
            bpy.ops.render.render(write_still=True)
            manifest['renders'][file.name]=digest(file)
            print(token,round(time.time()-now,2),file=log,flush=True)
        (out/'render_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    except Exception:
        traceback.print_exc(file=log)
        raise
