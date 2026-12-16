"""Evaluate the saved scene. Nominal tire cylinders vs. triangulated skin, no camber or link migration."""
import bpy,numpy as np,json,math,sys
from pathlib import Path
from mathutils.bvhtree import BVHTree
root=Path(__file__).resolve().parents[2]
import traceback
log=(root/'builds/check.log').open('w')
try:
    v=json.loads((root/'engineering/vehicle_spec.json').read_text())
    h=json.loads((root/'engineering'/v['layout']).read_text())
    sc=bpy.context.scene
    dg=bpy.context.evaluated_depsgraph_get()
    B=v['wheel']['section']/2
    R=v['wheel']['diameter']/2
    W=v['width']/2-B
    L=v['wheelbase']
    import hashlib
    def digest(file):
        return hashlib.sha256(Path(file).read_bytes()).hexdigest()
    report={'master_sha256':digest(bpy.data.filepath),'blender':bpy.app.version_string}
    assert sc['spec_sha256']==digest(root/'engineering/vehicle_spec.json')
    assert sc['layout_sha256']==digest(root/'engineering'/v['layout'])
    for key in ('engine','gearbox','transfer','primary','converter','radiator','supercharger','front_diff'):
        assert np.allclose(bpy.data.objects[key]['nominal_center_m'],h[key]['center'])
    geometry={}
    ntri=0
    def bounds(arr):
        return [f.round(6).tolist() for f in (arr.min(axis=0),arr.max(axis=0),np.ptp(arr,axis=0))]
    def getmesh(o):
        ob=o.evaluated_get(dg)
        data=ob.to_mesh()
        arr=np.zeros(len(data.vertices)*3,dtype=np.float32)
        data.vertices.foreach_get('co',arr)
        mat=np.array(ob.matrix_world)
        arr=arr.reshape((-1,3))@mat[:3,:3].T+mat[:3,3]
        assert np.isfinite(arr).all(),o.name
        return ob,data,arr
    for o in sc.objects:
        key=o.users_collection[0].name[:2]
        if o.type not in ('MESH','CURVE') or int(key)>=80: continue
        ob,data,arr=getmesh(o)
        ntri+=len(data.loop_triangles)
        tree=None
        if key in ['20','21','22','23','24','25','26','30','31','32','33','34','35'] or o.name.startswith(('Rock slider','Main longeron','Rear stay','Rear hoop','Cradle')):
            tree=BVHTree.FromPolygons(arr.tolist(),[tuple(t.vertices) for t in data.loop_triangles],all_triangles=True)
        geometry[o.name]=(arr,tree)
        ob.to_mesh_clear()
    report['evaluated_triangles']=ntri
    report['objects']=len(sc.objects)
    report['bounds_m']=bounds(np.concatenate([a for a,t in geometry.values()]))
    report['extrema_objects']=[[fn(geometry,key=lambda k:op(geometry[k][0][:,i])) for fn,op in [(min,np.min),(max,np.max)]] for i in range(3)]
    report['flare_width_m']=round(2*max(float(a[:,0].max()) for n,(a,t) in geometry.items() if n.startswith('Basalt')),5)
    report['wheel_bounds']={}
    for key in ['FL','FR','RL','RR','ReserveL','ReserveR']:
        obs=[o for o in sc.objects if o.parent and o.parent.name==key]
        arr=np.concatenate([geometry[o.name][0] for o in obs])
        cen=np.array(bpy.data.objects[key].location,dtype=float)
        r=np.linalg.norm(arr[:,1:]-cen[1:],axis=1).max()
        report['wheel_bounds'][key]=dict(center=cen.round(6).tolist(),diameter=round(2*r,6),width=round(float(np.ptp(arr[:,0])),6))
    report['package_contacts']={}
    for name in ['engine','gearbox','transfer','front_diff','Rear sump','supercharger','converter','radiator','primary']:
        tree=geometry[name][1]
        report['package_contacts'][name]=[n for n,(a,t) in geometry.items() if t and n!=name and tree.overlap(t)]
    interfaces={'engine':{'Rear torque stay','Cooling run','Fuel feed','Rear sump','converter','supercharger','Cam cover','Head rib','Engine bearer'},
        'Rear sump':{'engine'},'supercharger':{'engine','Blower rib','Cam cover','Head rib'},
        'gearbox':{'primary','transfer'},'transfer':{'CV register','Service shoe','Front prop','Propeller shaft','primary','gearbox','converter'},
        'front_diff':{'Diff foot','Inner stub','Half shaft','Front prop'},'radiator':{'Cooling run','Cooling fan'},
        'primary':{'gearbox','transfer','converter'},'converter':{'engine','primary','transfer'}}
    report['interference']={n:[k for k in hits if k.split('.')[0] not in interfaces[n]] for n,hits in report['package_contacts'].items()}
    report['packed']=[im.name for im in bpy.data.images if im.packed_file]
    report['belly_m']=float(geometry['Belly pan'][0][:,2].min())
    report['travel']={}
    def cylinder(x,y,z,steer):
        a=math.radians(steer)
        pts=[(x+u*math.cos(a)-R*math.cos(t)*math.sin(a),y+u*math.sin(a)+R*math.cos(t)*math.cos(a),z+R*math.sin(t)) for u in (-B,B) for t in np.arange(96)*math.tau/96]
        return BVHTree.FromPolygons(pts,[list(range(96)),list(range(96,192))]+[(i,(i+1)%96,(i+1)%96+96,i+96) for i in range(96)])
    for end,y in [('front',0),('rear',L)]:
        sus=v['suspension'][end]
        report['travel'][end]={}
        for dz in [-sus['droop'],0,sus['bump']*.5,sus['bump']]:
            for ang in ([sus['lock_deg']*a for a in [-1,-.5,0,.5,1]] if end=='front' else [0]):
                for sign in (-1,1):
                    test=cylinder(sign*W,y,R+dz,ang)
                    hits=[name for name,(arr,tree) in geometry.items() if tree and not name.startswith(('cv_outer','Half shaft','Knuckle','Axle housing','lower A','upper A','Wishbone web')) and test.overlap(tree)]
                    report['travel'][end][f'{sign}/{dz}/{ang}']=hits
    sp=h['spare']
    report['spare_hits']=[]
    for sign,label in [(-1,'ReserveR'),(1,'ReserveL')]:
        center=[sign*sp['x'],L+sp['dy'],sp['z']]
        assert np.allclose(report['wheel_bounds'][label]['center'],center)
        test=cylinder(*center,0)
        report['spare_hits'] += [name for name,(arr,tree) in geometry.items() if tree and test.overlap(tree)]
    # Rear axle translated vertically through bump. Check both spare cylinders,
    # frame, engine and gearbox. Arm rotations and pinion pitch belong to Phase 04.
    report['axle_sweep']={}
    for dz in [-v['suspension']['rear']['droop'],0,.15,v['suspension']['rear']['bump']]:
        hits=[]
        for name in ['Axle housing','Final drive','Final drive cover']:
            ob,data,a=getmesh(bpy.data.objects[name])
            shape=BVHTree.FromPolygons((a+[0,0,dz]).tolist(),[tuple(t.vertices) for t in data.loop_triangles],all_triangles=True)
            ob.to_mesh_clear()
            for sign in [-1,1]:
                if shape.overlap(cylinder(sign*sp['x'],L+sp['dy'],sp['z'],0)): hits.append(name+' / spare')
            for n,(arr,t) in geometry.items():
                if t and n.startswith(('Main longeron','Rear hoop','Cradle','Bulkhead','Rear sump','engine','gearbox','Tail skid','Skid stay','Rear stay','Engine bearer')) and shape.overlap(t):
                    hits.append(name+' / '+n)
        # Rigid circular prop envelope between output and translated pinion.
        q=np.array(h['rear_output'])
        q=q+[0,h['joint_study']['face_to_center'],0]
        p=np.array(h['pinion'])+[0,-h['joint_study']['face_to_center'],dz]
        axis=(p-q)/np.linalg.norm(p-q)
        u=np.cross(axis,[0,0,1])
        u/=np.linalg.norm(u)
        b=np.cross(axis,u)
        ring=[h['shaft_radius']*(u*math.cos(t)+b*math.sin(t)) for t in np.arange(32)*math.tau/32]
        prop=BVHTree.FromPolygons([tuple(c+r) for c in (q,p) for r in ring],[(k,(k+1)%32,32+(k+1)%32,32+k) for k in range(32)])
        for n,(arr,t) in geometry.items():
            if t and n.startswith(('gearbox','Rear sump','engine','Engine bearer','Upper link','Main longeron','Rear bulkhead','Belly pan','primary')) and prop.overlap(t):
                hits.append('Prop / '+n)
        report['axle_sweep'][dz]=hits
    report['spare_pair_gap']=2*(sp['x']-B)
    report['crown_gap_at_bump']={}
    for end,y in [('front',0),('rear',L)]:
        rays=[tree.ray_cast((x,y,R),(0,0,1))[3] for name,(a,tree) in geometry.items() if tree and name.startswith(('Basalt','Wheel tub')) for x in np.linspace(W-B,W+B,41)]
        report['crown_gap_at_bump'][end]=round(min(d for d in rays if d is not None)-R-v['suspension'][end]['bump'],5)
    import runpy
    sys.path.insert(0,str(root/'scripts/automation'))
    sweep=runpy.run_path(str(root/'scripts/blender/sweep.py'))
    report['architecture']=runpy.run_path(str(root/'scripts/blender/architecture.py'))['verify'](geometry,sc,h)
    report['motion']=sweep['swept'](geometry)
    report['occupants']=runpy.run_path(str(root/'scripts/blender/occupants.py'))['check_fit'](sc,geometry,getmesh,h)
    report['service']=runpy.run_path(str(root/'scripts/blender/service.py'))['extract'](geometry,h)
    report['guides']={}
    for o in sc.objects:
        if 'hub_m' not in o: continue
        _,data,arr=getmesh(o)
        c=np.array(o['hub_m'])
        axis=np.array(o['axis'])
        assert np.allclose((arr.max(0)+arr.min(0))/2,c,atol=.00001)
        assert abs(np.ptp(arr@axis)-2*B)<.00001
        report['guides'][o.name]=dict(hub_m=c.tolist(),axis=axis.tolist())
    out=root/'builds/check.json'
    out.write_text(json.dumps(report,indent=2,default=float))
    assert len(report['guides'])==20
    assert not report['service']['collisions']
    for m in report['occupants'].values():
        assert not m['horizontal_blocker']
        assert min(m[k][0] for k in ['helmet_to_tube_mm','helmet_to_roof_mm','helmet_to_headrest_mm'])>0
        assert min(l['knee_gap_mm'] for l in m['Leg'])>0
    assert not report['motion']['surface_overlaps']
    assert min(c['mm'] for c in report['motion']['sampled_clearances'].values())>0
    assert report['motion']['max_constraint_error_mm']<1e-5
    assert not any(report['axle_sweep'].values())
    assert not any(report['interference'].values())
    assert all(n.startswith(('Spare restraint','Tie buckle')) for n in report['spare_hits'])
    assert len(report['packed'])==4
    assert not any(hits for cases in report['travel'].values() for hits in cases.values())
    assert min(report['crown_gap_at_bump'].values())>.02
    assert all(abs(q-z)<.001 for q,z in zip(report['bounds_m'][2],[v['width'],v['length'],v['height']]))
    for key in ['FL','FR','RL','RR']:
        target=[W if key[-1]=='L' else -W,L if key[0]=='R' else 0,R]
        assert np.allclose(target,report['wheel_bounds'][key]['center'])
    assert all(abs(i['diameter']-2*R)<.0002 and abs(i['width']-2*B)<.0002 for i in report['wheel_bounds'].values())
    assert abs(report['belly_m']-v['belly_clearance'])<.0001

except Exception:
    traceback.print_exc(file=log)
    log.close()
    raise
log.write('OK')
log.close()
