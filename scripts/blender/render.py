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
            name={'packaging':'hero','raking':'chase','layout':'side','fit':'side','gears':'hero','cell':'hero','systems':'hero','frame':'hero'}.get(mode,mode)
            layer=token.partition('-')[2]
            for collection in sc.collection.children:
                if collection.name[:2] in ('91','92'):
                    collection.hide_render=not ((mode=='fit' and collection.name.startswith('92')) or (mode=='gears' and collection.name.startswith('91')))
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
                if mode=='fit':
                    hide = group not in ('20','23','80','81','92') and o.name!='Composite roof'
                    hide |= o.name.startswith(('Rock slider','Occupant cell.001','Wing','Harness','Sill','Rear stay','Rear hoop','Cross brace'))
                if mode=='cell':
                    hide=group not in ('25','80','81')
                if mode=='systems':
                    hide=group not in ('22','24','25','26','80','81') or o.name.startswith(('Tower','Trailing','Pickup','Pivot','Link tower','Roof V','Tail post'))
                if mode=='frame':
                    hide=group not in ('20','24','80','81') and not o.name.startswith(('Tower','Trailing','Pickup','Pivot','Link tower','Shock tower','Cassette','Engine bearer'))
                    hide |= o.name.startswith(('Belly pan','Rear bulkhead','Cockpit floor','Driveline tunnel'))
                if mode=='gears':
                    hide=group not in ('80','81','91')
                if layer in ('body','guards') and o.type in ('MESH','CURVE'):
                    guard=(group=='35' and not o.name.startswith(('Tail bezel','Light guide','Reverse optic','Rear cap','Tail cut','Side lens','Wrap light','Spare','Tie buckle','Shock reservoir','Cradle','Rear rising'))) or o.name.startswith(('Rock slider','Tail skid'))
                    hide |= not (guard if layer=='guards' else shell and not guard)
                o.hide_render=hide
            bpy.data.objects['Silk'].data.energy=140 if mode=='raking' else 595
            bpy.data.objects['Rim'].data.energy=1200 if mode=='raking' else 580
            bpy.data.objects['Strip'].data.size_y=.24 if mode=='raking' else 1.1
            sc.camera=cam=bpy.data.objects[name]
            if mode in ('fit','gears','cell','systems','frame'):
                from mathutils import Vector
                original=cam
                cam=original.copy()
                cam.data=original.data.copy()
                sc.collection.objects.link(cam)
                sc.camera=cam
                if mode=='fit':
                    cam.data.ortho_scale=2.22
                    cam.location.y=1.315
                    cam.location.z=1.282
                    cam['height']=655
                elif mode in ('cell','systems','frame'):
                    t,offset={'cell':((0,.47,1.005),(.88,-1.34,.83)),
                        'systems':((0,1.27,.854),(6.1,-2.61,3.8)),
                        'frame':((0,1.65,1.01),(7.7,-3.84,5.14))}[mode]
                    t=Vector(t)
                    cam.location=t+Vector(offset)
                    cam.rotation_euler=(t-cam.location).to_track_quat('-Z','Y').to_euler()
                else:
                    t=Vector((.008,2.117,.79))
                    cam.location=t+Vector((1.21,-1.47,.66))
                    cam.rotation_euler=(t-cam.location).to_track_quat('-Z','Y').to_euler()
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
            if mode in ('fit','gears','cell','systems','frame'):
                sc.camera=original
                bpy.data.objects.remove(cam,do_unlink=True)
            manifest['renders'][file.name]=digest(file)
            print(token,round(time.time()-now,2),file=log,flush=True)
        (out/'render_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    except Exception:
        traceback.print_exc(file=log)
        raise
