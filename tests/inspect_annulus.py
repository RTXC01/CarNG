"""Read-only Blender check of the idealized annular support centerlines."""
import bpy, sys
from pathlib import Path
from math import cos, sin, tau
from mathutils import Vector
from mathutils.bvhtree import BVHTree

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts/automation'))
import traceback, hashlib, json
log=root/'builds/annulus.log'
log.write_text('PENDING')
try:
    from joints import AXES,CENTER,DEPTH
    RADIUS=.060
    def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    def load(path): return json.loads((root/path).read_bytes())
    assert __debug__ and bpy.app.background
    info=load('tests/validation/transfer.json')
    assert sha(bpy.data.filepath)==info['master']
    product=root/'blender/production/STRATOS_TRANSFER.blend'
    assert sha(product)==info['product']
    graph=bpy.context.evaluated_depsgraph_get()
    with bpy.data.libraries.load(str(product)) as (data,target):
        target.objects=['stratos_shell_fore','stratos_shell_aft']
    lines=[]
    for sign,name,shell in zip((-1,1),('primary','gearbox'),target.objects):
        direction=Vector((0,sign,0))
        mate=bpy.data.objects[name].evaluated_get(graph)
        for part,d in ((mate,direction),(shell,-direction)):
            mesh=part.data
            # Unlinked append has no evaluated transform. Reconstruct the translation.
            if part==shell:
                assert tuple(shell.scale)==(1,1,1) and not any(shell.rotation_euler)
                coords=[shell.location+v.co for v in mesh.vertices]
            else:
                coords=[mate.matrix_world@v.co for v in mesh.vertices]
            tree=BVHTree.FromPolygons(coords,[tuple(f.vertices) for f in mesh.polygons])
            errors=[]
            for i in range(360):
                a=tau*i/360
                p=Vector((AXES[0,0]+RADIUS*cos(a),CENTER[1]+sign*DEPTH,AXES[0,1]+RADIUS*sin(a)))
                hit,normal,_,_=tree.ray_cast(p-d*.002,d,.004)
                assert hit and normal.dot(d)<-.9999,(name,i,hit,normal)
                errors.append((hit-p).length)
            assert max(errors)<1e-6
            lines.append(f'{part.name} 360 hits max error {max(errors)*1e6:.4f} um')
    (root/'builds/annulus.log').write_text('\n'.join(lines+['OK'])+'\n')
except Exception:
    log.write_text(traceback.format_exc())
    raise
