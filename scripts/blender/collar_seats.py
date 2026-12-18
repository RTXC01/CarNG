"""Sample both registered sets, preserving the 2-D intersection for joint replay."""
import bpy,sys,json,base64,zlib
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(Path(__file__).parent))
from flange_service import triangles,footprint,STATIONS,SIDES,Z,HALF,F,np,sha,product,WORK

assert __debug__ and bpy.app.background and '--collar' in sys.argv
result={}
for key,lib in [('small',root/'blender/production/STRATOS_FLANGE.blend'),('collar',product)]:
    bpy.ops.wm.open_mainfile(filepath=str(lib),load_ui=False)
    g=bpy.context.evaluated_depsgraph_get()
    parts={o.name:triangles(o,g) for o in bpy.context.scene.objects}
    seats=[]
    for row,s in reversed(list(SIDES.items())):
        for i,x in enumerate(STATIONS):
            pair=[]
            for d,tag,kind in [(-1,'fore','clamp'),(1,'aft','lock')]:
                mask=footprint(parts[f'stratos_{kind}_{row}_{i}'],parts[f'stratos_rail_{row}_{tag}'],
                               x,Z+s*(HALF+F['rise']),d,s,.000025,pixels=True)
                pair.append(mask)
            common=pair[0]&pair[1]
            assert common.shape==(640,640)
            seats.append(dict(site=f'{row}_{i}',both=int(common.sum()),faces=[int(m.sum()) for m in pair],
                              pixels=base64.b64encode(zlib.compress(np.packbits(common).tobytes())).decode()))
    result[key]=dict(product=sha(lib),seats=seats)
(WORK/'seats.json').write_text(json.dumps(result,indent=2)+'\n')
