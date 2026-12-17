"""Blender checks of the mating centerlines and rigid radial clearances."""
import bpy, sys
from pathlib import Path
from math import cos, sin, tau, hypot
from mathutils import Vector
from mathutils.bvhtree import BVHTree

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts/automation'))
import traceback, hashlib, json
log=root/'builds/annulus.log'
log.write_text('PENDING')
try:
    from joints import AXES,CENTER,DEPTH
    from joints import REINFORCEMENT
    RADIUS=REINFORCEMENT['restraint_radius']
    def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    def load(path): return json.loads((root/path).read_bytes())
    assert __debug__ and bpy.app.background
    stage='--stage' in sys.argv
    info=load('builds/transfer/checked.json' if stage else 'tests/validation/transfer.json')
    assert sha(bpy.data.filepath)==info['master']
    product=root/('builds/transfer' if stage else 'blender/production')/'STRATOS_TRANSFER.blend'
    assert sha(product)==info['product']
    graph=bpy.context.evaluated_depsgraph_get()
    with bpy.data.libraries.load(str(product)) as (data,target):
        target.objects=['stratos_shell_fore','stratos_shell_aft']
    record=dict(master=info['master'],product=info['product'],source=info['source'],
                radius_mm=1000*RADIUS,faces={})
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
            radii=[]
            for i in range(360):
                a=tau*i/360
                p=Vector((AXES[0,0]+RADIUS*cos(a),CENTER[1]+sign*DEPTH,AXES[0,1]+RADIUS*sin(a)))
                hit,normal,_,_=tree.ray_cast(p-d*.002,d,.004)
                assert hit and normal.dot(d)<-.9999,(name,i,hit,normal)
                radii.append(1000*((hit.x-AXES[0,0])**2+(hit.z-AXES[0,1])**2)**.5)
                errors.append((hit-p).length)
            assert max(errors)<1e-6
            record['faces'][part.name]=dict(hits=len(errors),max_error_um=round(max(errors)*1e6,5),
                measured_radius_mm=[round(float(v),6) for v in (min(radii),max(radii))])
            lines.append(f'{part.name} 360 hits max error {max(errors)*1e6:.4f} um')
    # Independent angular and axial bound. All vertices of a film triangle
    # must lie beyond a common X or Z plane enclosing the idler disk.
    # Convexity extends the half-space test to the full triangle.
    names={f'{name}_flare_{tag}':f'stratos_{name}_carrier_{tag}'
           for name in ('output','return') for tag in ('fore','aft')}
    with bpy.data.libraries.load(str(product)) as (data,target):
        target.objects=['stratos_idler_rotor','stratos_bond',*names.values()]
    rotor,film,*feet=target.objects
    def disk(o):
        assert tuple(o.scale)==(1,1,1) and o.rotation_euler.x==o.rotation_euler.z==0
        return max(hypot(v.co.x,v.co.z) for v in o.data.vertices)
    radius=disk(rotor)
    assert not any(film.rotation_euler) and tuple(film.scale)==(1,1,1)
    points=[film.location+v.co-rotor.location for v in film.data.vertices]
    distance=min(max(min(sign*points[i][axis] for i in f.vertices)
                     for sign in (-1,1) for axis in (0,2)) for f in film.data.polygons)
    bounds={'film':distance-radius}
    for key,foot in zip(names,feet,strict=True):
        delta=foot.location-rotor.location
        bounds[key]=hypot(delta.x,delta.z)-radius-disk(foot)
    # Reserve one micrometre for float transforms and report rounding.
    record['radial_lower_mm']={k:round(1000*v-.001,5) for k,v in bounds.items()}
    for k,v in record['radial_lower_mm'].items():
        assert 0<v<=min(case['min_sampled_mm'][k] for case in info['sweep']['travel'].values())
        lines.append(f'{k} conservative radial gap {v} mm')
    if stage: (root/'builds/transfer/annulus.json').write_text(json.dumps(record,indent=2)+'\n')
    else: assert load('tests/validation/annulus.json')==record
    (root/'builds/annulus.log').write_text('\n'.join(lines+['OK'])+'\n')
except Exception:
    log.write_text(traceback.format_exc())
    raise
