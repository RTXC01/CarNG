"""Reopen both files, drive the three original rotors and sweep baked triangles."""
import bpy, bmesh, json, traceback, sys, hashlib
from pathlib import Path
from math import tau,pi
from mathutils import Matrix,Vector
from mathutils.bvhtree import BVHTree
sys.path.insert(0,str(Path(__file__).parent))
from transfer_insert import work,root,rows,product,editable,sha,AXES,Y,N,D,S,H,np,tip,half,relief,calculate

def rotors():
    return [bpy.data.objects['stratos_'+a['name']+'_rotor'] for a in rows]


def raw(obj):
    m=obj.data
    return dict(pos=[tuple(v.co) for v in m.vertices],tri=[tuple(f.vertices) for f in m.polygons],
        uv=[tuple(c.uv) for c in m.uv_layers.active.data],
        mat=[f.material_index for f in m.polygons],slots=[s.name for s in m.materials],
        world=[tuple(r) for r in obj.matrix_world])


def open_file(path):
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
    bpy.context.view_layer.update()
    assert len(bpy.data.objects)==21
    return {o.name:raw(o) for o in bpy.data.objects}


def check_drive():
    sc=bpy.context.scene
    axes=rotors()
    assert len(bpy.data.texts)==3
    for theta in (0,.153,-.3,1.3,2*pi):
        sc['turn_radians']=theta
        sc.update_tag()
        bpy.context.view_layer.update()
        for i,o in enumerate(axes):
            target=-rows[i]['phase']+theta*(1 if i!=1 else -1)
            assert abs(o.rotation_euler.y-target)<1e-6,(o.name,o.rotation_euler.y,target)
    return 5


def check_uv(coords):
    """Independent triangle separating-axis check across all 21 objects."""
    uv=np.asarray(coords).reshape(-1,3,2)
    assert np.isfinite(uv).all() and uv.min()>0 and uv.max()<1
    u,v=(uv[:,1:]-uv[:,:1]).transpose(1,0,2)
    areas=abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/2
    assert min(areas)>1e-12
    lo,hi=uv.min(axis=1),uv.max(axis=1)
    order=np.argsort(lo[:,0])
    right=np.searchsorted(lo[order,0],hi[order,0])
    pairs=[]
    for k,i in enumerate(order):
        indices=order[k+1:right[k]]
        mask=(lo[indices,1]<hi[i,1]) & (hi[indices,1]>lo[i,1])
        pairs.extend((i,j) for j in indices[mask])
    for start in range(0,len(pairs),4096):
        i,j=np.array(pairs[start:start+4096]).T
        a,b=uv[i],uv[j]
        edges=np.concatenate((a-np.roll(a,1,1),b-np.roll(b,1,1)),axis=1)
        axes=edges[:,:,[1,0]]*[1,-1]
        A=a@axes.transpose(0,2,1)
        B=b@axes.transpose(0,2,1)
        span=np.minimum(A.max(axis=1),B.max(axis=1))-np.maximum(A.min(axis=1),B.min(axis=1))
        assert np.all(span.min(axis=1)<=1e-12),'UV overlap'
    return dict(area=round(float(areas.sum()),6),minimum=float(areas.min()),overlaps=0)


def inspect(objects):
    total_vol={}
    count=0
    coords=[]
    for o in bpy.data.objects:
        k=o.name
        a=rows[o['station']]
        assert o['support']==a['key']
        assert (o.location-Vector((AXES[a['index'],0],Y,AXES[a['index'],1]))).length<1e-6
        m=o.data
        assert m.has_custom_normals and len(m.uv_layers)==1 and not o.animation_data
        assert all(len(f.vertices)==3 for f in m.polygons)
        assert all(c.vector.length>.99 for c in m.corner_normals)
        bm=bmesh.new()
        bm.from_mesh(m)
        assert all(e.is_contiguous and e.is_manifold for e in bm.edges)
        assert min(f.calc_area() for f in bm.faces)>1e-12
        vol=bm.calc_volume(signed=True)
        assert vol>0
        bm.free()
        role=o['role'].split('_')[0]
        total_vol[role]=total_vol.get(role,0)+vol
        data=objects[k]
        count+=len(data['tri'])
        coords+=data['uv']
        p=np.array(data['pos'])
        y=p[:,1]
        r=np.linalg.norm(p[:,[0,2]],axis=1)
        if role=='rotor':
            # Verify relief, web and pocket dimensions on the actual mesh.
            assert np.isclose(r.max(),tip) and np.isclose(abs(y[np.isclose(r,tip)]).max(),relief)
            assert np.isclose(r[np.isclose(abs(y),half)].max(),tip-S['tip_relief_radial'])
            assert np.isclose(abs(y[np.isclose(r,a['pocket'])]).min(),a['web'])
            assert np.allclose([y.min(),y.max()],[a['start'],a['end']])
            assert all(f.normal.y*side>.999 for side in (-1,1) for f in m.polygons
                       if all(abs(y[i]-side*half)<1e-6 for i in f.vertices)),k
        else:
            t=S['outer_station']
            bounds=dict(bearing=[a['seat'],a['od'],a['shoulder'],t],
                        carrier=[a['seal'],a['boss'],a['shoulder'],a['wall']],
                        seal=[a['seat'],a['seal'],t,t+D['seal_width']])
            assert np.allclose([r.min(),r.max(),min(abs(y)),max(abs(y))],bounds[role],atol=1e-7)
            assert np.all(y*(1 if k.endswith('aft') else -1)>0)
    print(total_vol,count,file=log,flush=True)
    steel=total_vol['rotor']*S['steel_kg_m3']
    carrier=total_vol['carrier']*S['housing_kg_m3']
    bearings=calculate()['six_bearings_kg']
    budget=json.loads((root/'engineering/chassis/budget.json').read_text())['kg_and_point']['splitter and housing'][0]
    return dict(objects=len(objects),vertices=sum(len(v['pos']) for v in objects.values()),triangles=count,
        uv=check_uv(coords),rotors_kg=round(steel,3),carriers_kg=round(carrier,3),bearings_kg=bearings,
        subtotal_kg=round(steel+carrier+bearings,3),remaining_kg=round(budget-steel-carrier-bearings,3))


def sweep(objects):
    # Reuse actual triangulation. Drive one pitch in both mesh pairs, then
    # deliberately invert the idler timing and check the collision detector.
    data=[objects[o.name] for o in rotors()]
    def tree(i,theta):
        obj=data[i]
        M=Matrix(obj['world'])@Matrix.Rotation(theta,4,'Y')
        return BVHTree.FromPolygons([M@Vector(p) for p in obj['pos']],obj['tri'],all_triangles=True)
    def hits(theta,slip=0):
        idler=tree(1,-theta+slip)
        return [bool(tree(i,theta).overlap(idler)) for i in (0,2)]
    steps=96
    for j in range(steps):
        theta=j*tau/N/steps
        assert not any(hits(theta)),('mesh clash',j)
    assert all(hits(0,pi/N))
    # Backlash must be finite in both directions. Equal pitch radian conversion.
    from transfer import R
    for offset in (-1,1):
        assert not any(hits(0,offset*S['backlash']*.3/R))
        assert all(hits(0,offset*S['backlash']*.8/R))
    return dict(pairs=2,steps_per_pitch=steps,surface_clashes=0,half_pitch_fault_detected=True,
                both_flanks_engage_at_ride=True)


def verify():
    info=json.loads((work/'build.json').read_text())
    assert info['source']==sha(editable) and info['product']==sha(product)
    source=open_file(editable)
    info['driver_cases']=check_drive()
    actual=open_file(product)
    assert source==actual
    assert all(o['source_sha256']==sha(editable) for o in bpy.data.objects)
    info['mesh']=inspect(actual)
    info['sweep']=sweep(actual)
    info['geometry_sha256']=hashlib.sha256(json.dumps(actual,sort_keys=True).encode()).hexdigest()
    (work/'checked.json').write_text(json.dumps(info,indent=2)+'\n')

with (work/'check.log').open('w') as log:
    try:
        verify()
        print('OK',file=log)
    except Exception:
        traceback.print_exc(file=log)
        raise
