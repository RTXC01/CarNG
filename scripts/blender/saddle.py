"""Build, reopen and inspect a bolt-on output saddle. Run only in background."""
import bpy, bmesh, sys, json, traceback, hashlib
from pathlib import Path
from math import radians
from mathutils import Vector
from mathutils.bvhtree import BVHTree
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root/'scripts/automation'),str(Path(__file__).parent)]
from saddle_layout import (P,X,Y,Z,OUT,CENTER,ARMS,SCREWS,BASE,LOW,TOP,
                           PAD,CONTACT,WIDTH,H,np,profile,DEPTH)
from transfer_check import check_uv,raw
work=root/'builds/saddle'
work.mkdir(exist_ok=True)
source=work/'STRATOS_SADDLE_SOURCE.blend'
product=work/'STRATOS_SADDLE.blend'
master=root/'blender/master/STRATOS_MASTER.blend'
insert=root/'blender/production/STRATOS_TRANSFER.blend'
if '--stage' in sys.argv:
    master=root/'builds/STRATOS_MASTER.blend'
    insert=root/'builds/transfer/STRATOS_TRANSFER.blend'
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()


def material(name,rgb,metal,rough):
    m=bpy.data.materials.new(name)
    m.diffuse_color=(*rgb,1)
    m.use_nodes=True
    node=m.node_tree.nodes.get('Principled BSDF')
    node.inputs['Base Color'].default_value=m.diffuse_color
    node.inputs['Metallic'].default_value=metal
    node.inputs['Roughness'].default_value=rough
    return m


def select(o):
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active=o
    o.select_set(True)


def block(p,size):
    bpy.ops.mesh.primitive_cube_add(size=1,location=p)
    o=bpy.context.object
    o.dimensions=size
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    return o


def pin(x,r,z0,z1,n=24):
    bpy.ops.mesh.primitive_cylinder_add(vertices=n,radius=r,depth=z1-z0,location=(x,Y,(z0+z1)/2))
    return bpy.context.object


def cut(o,tool,op='DIFFERENCE'):
    select(o)
    mod=o.modifiers.new(op,'BOOLEAN')
    mod.operation=op
    mod.solver='EXACT'
    mod.object=tool
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool,do_unlink=True)


def finish(o,name,mat,width):
    bm=bmesh.new()
    bm.from_mesh(o.data)
    bm.normal_update()
    bmesh.ops.dissolve_limit(bm,angle_limit=.0005,verts=list(bm.verts),edges=list(bm.edges))
    bm.to_mesh(o.data)
    bm.free()
    o.data.update()
    o.name='stratos_'+name
    o.data.name=o.name
    o.data.materials.clear()
    o.data.materials.append(mat)
    for f in o.data.polygons: f.material_index=0
    bev=o.modifiers.new('Machined edges','BEVEL')
    bev.segments=2
    bev.width=width
    bev.angle_limit=radians(28)
    bev.harden_normals=True
    for f in o.data.polygons: f.use_smooth=True
    m=o.modifiers.new('Area weighted lands','WEIGHTED_NORMAL')
    m.keep_sharp=True
    t=o.modifiers.new('Game triangles','TRIANGULATE')
    t.keep_custom_normals=True


def arm(x):
    path=profile()
    n=len(path)
    verts=[(d,y-CENTER[1],z-BASE) for d in (-WIDTH/2,WIDTH/2) for y,z in path]
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces.extend((i,j,j+n,i+n) for i in range(n) for j in [(i+1)%n])
    mesh=bpy.data.meshes.new('Profile')
    mesh.from_pydata(verts,[],faces)
    mesh.update()
    o=bpy.data.objects.new('Arm',mesh)
    o.location=(x,CENTER[1],BASE)
    bpy.context.scene.collection.objects.link(o)
    return o


def save(path):
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
    bpy.context.view_layer.update()


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc=bpy.context.scene
    sc.unit_settings.system='METRIC'
    alloy=material('Saddle • anodized amber',(.67,.147,.024),.78,.29)
    dark=material('Support • graphite',(.07,.105,.134),.63,.37)
    steel=material('Drive • bright steel',(.37,.45,.51),.89,.23)
    # Terminate the raised bridge just inside each arm, below the tube end.
    fork=block((OUT,Y,(BASE+LOW)/2),(P['arm_offset']*2-.010,P['bridge_span_y'],BASE-LOW))
    for x in ARMS: cut(fork,arm(x),'UNION')
    shoe=block((X,Y,Z),P['shoe_size'])
    # Match the end plane of the angled cassette tube, leaving its center fixed.
    for v in shoe.data.vertices:
        if v.co.x<0: v.co.x=-.271-X-v.co.z*.009/.074
    shoe.data.update()
    for i,x in enumerate(SCREWS):
        cut(fork,pin(x,P['clear_radius'],LOW-.003,BASE+.003))
        cut(shoe,pin(x,P['tap_radius'],BASE-.003,BASE+P['tap_depth']))
        washer=pin(x,.012,LOW-.002,LOW)
        cut(washer,pin(x,.00655,LOW-.005,LOW+.003))
        finish(washer,'ring_'+str(i),dark,.00022)
        screw=pin(x,.0108,LOW-.012,LOW-.002,6)
        cut(screw,pin(x,P['bolt_radius'],LOW-.004,LOW-.002+P['bolt_grip']),'UNION')
        cut(screw,pin(x,.00465,LOW-.014,LOW-.005,6))
        finish(screw,'anchor_'+str(i),steel,.00038)
    finish(shoe,'shoe',dark,.0022)
    finish(fork,'fork',alloy,.00115)
    for k in ('saddle.json','hardpoints.json'):
        bpy.data.texts.new(k).write((root/'engineering'/('powertrain' if k=='saddle.json' else '')/k).read_text())
    select(fork)
    return bake(source,product,'Saddle',lambda name:
        P['shoe_density' if name.endswith(('fork','shoe')) else 'fastener_density'])


def bake(source,product,atlas,density_of):
    """Compare reopened production data with evaluated editable meshes."""
    save(source)
    g=bpy.context.evaluated_depsgraph_get()
    ref={}
    for o in list(bpy.context.scene.objects):
        assert len(o.modifiers)==3
        mesh=bpy.data.meshes.new_from_object(o.evaluated_get(g),depsgraph=g)
        ref[o.name]=([tuple(v.co) for v in mesh.vertices],
                     [tuple(f.vertices) for f in mesh.polygons],
                     [tuple(c.vector) for c in mesh.corner_normals])
        o.modifiers.clear()
        o.data=mesh
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=radians(12),island_margin=.002,scale_to_bounds=True)
    bpy.ops.object.mode_set(mode='OBJECT')
    for o in bpy.context.scene.objects:
        u=o.data.uv_layers.active
        u.name=atlas
        for l in u.data: l.uv=(.006+.988*l.uv.x,.006+.988*l.uv.y)
    for t in list(bpy.data.texts): bpy.data.texts.remove(t)
    save(product)
    uv=[]
    record={}
    for o in sorted(bpy.context.scene.objects,key=lambda o:o.name):
        data=raw(o)
        pos,faces,normals=ref[o.name]
        assert not o.modifiers and data['pos']==pos and len(o.data.uv_layers)==1
        assert faces==data['tri'] and abs(np.array(data['normal'])-normals).max()<.0003
        assert all(len(f)==3 for f in data['tri'])
        tree=BVHTree.FromPolygons(data['pos'],data['tri'],all_triangles=True)
        for i,j in tree.overlap(tree):
            assert set(data['tri'][i]) & set(data['tri'][j]),(o.name,i,j)
        assert min(np.linalg.norm(data['normal'],axis=1))>.999
        uv+=data['uv']
        bm=bmesh.new()
        bm.from_mesh(o.data)
        assert all(e.is_contiguous for e in bm.edges),o.name
        assert min(f.calc_area() for f in bm.faces)>1e-12
        vol=bm.calc_volume(signed=True)
        assert vol>0
        bm.free()
        density=density_of(o.name)
        record[o.name]=dict(kg=round(vol*density,6),triangles=len(data['tri']),
                            digest=hashlib.sha256(json.dumps(data).encode()).hexdigest())
    return dict(parts=record,uv=check_uv(uv),source=sha(source),product=sha(product),
                master=sha(master),transfer=sha(insert),blender=bpy.app.version_string)


def geometry(o,g):
    a=o.evaluated_get(g)
    mesh=a.to_mesh()
    points=np.empty(len(mesh.vertices)*3,dtype=np.float32)
    mesh.vertices.foreach_get('co',points)
    transform=np.array(a.matrix_world)
    points=points.reshape(-1,3)@transform[:3,:3].T+transform[:3,3]
    tree=BVHTree.FromPolygons(points,[tuple(t.vertices) for t in mesh.loop_triangles],all_triangles=True)
    a.to_mesh_clear()
    return points,tree


def prove_cover(triangles,boxes):
    """Subtract closed boxes from each triangle by convex half-space clipping."""
    def subtract(poly,lo,hi):
        if np.any(np.max(poly,0)<lo) or np.any(np.min(poly,0)>hi):
            yield poly
            return
        for sign,bound in ((1,lo),(-1,hi)):
            for axis,limit in enumerate(bound):
                signed=[sign*(p[axis]-limit) for p in poly]
                if min(signed)>=0: continue
                if max(signed)<=0:
                    yield poly
                    return
                inside=[]
                outside=[]
                for i,p in enumerate(poly):
                    a,b=signed[i-1],signed[i]
                    if a*b<0:
                        q=p+(poly[i-1]-p)*b/(b-a)
                        inside.append(q)
                        outside.append(q)
                    if b>=0: inside.append(p)
                    if b<=0: outside.append(p)
                yield outside
                poly=inside
    for tri in triangles:
        pieces=[tri]
        for lo,hi in boxes:
            pieces=[piece for poly in pieces for piece in subtract(poly,lo,hi)]
            if not pieces: break
        assert not pieces,pieces[0]


def inspect(report,log):
    bpy.ops.wm.open_mainfile(filepath=str(master),load_ui=False)
    sc=bpy.context.scene
    skip={'Service shoe','Service bolt','Service bolt.001','transfer'}
    for lib in (insert,product):
        with bpy.data.libraries.load(str(lib)) as (src,dst):
            dst.objects=src.objects
        for o in dst.objects: sc.collection.objects.link(o)
    bpy.context.view_layer.update()
    g=bpy.context.evaluated_depsgraph_get()
    nearby={}
    count=0
    for o in sc.objects:
        if o.name in skip or o.type not in ('MESH','CURVE'): continue
        if not o.name.startswith('stratos_') and int(o.users_collection[0].name[:2])>=80: continue
        count+=1
        a,tree=geometry(o,g)
        if np.all(a.min(0)<[-.14,2.28,.53]) and np.all(a.max(0)>[-.30,2.06,-1]):
            nearby[o.name]=(a,tree)
    parts={name:nearby.pop(name) for name in report['parts']}
    fork=parts['stratos_fork'][1]
    shoe=parts['stratos_shoe'][1]
    fasteners=[]
    for i,x in enumerate(SCREWS):
        bolt,thread=parts['stratos_anchor_'+str(i)]
        ring,washer=parts['stratos_ring_'+str(i)]
        assert not thread.overlap(fork) and not thread.overlap(shoe)
        assert abs(bolt[:,2].min()-LOW+.012)<1e-6
        assert abs(ring[:,2].min()-LOW+.002)<1e-6 and abs(ring[:,2].max()-LOW)<1e-6
        # Probe both bores from the screw axis. Use the actual faceted surfaces.
        gaps=[]
        for b,z in [(washer,LOW-.001),(fork,LOW+.009),(shoe,BASE+.010)]:
            pairs=[]
            for a in np.arange(144)*np.pi/72:
                d=Vector((np.cos(a),np.sin(a),0))
                p=Vector((x,Y,z))
                r1=thread.ray_cast(p,d,.008)[3]
                r2=b.ray_cast(p,d,.008)[3]
                assert r2>r1>0
                pairs.append((r2-r1)*1000)
            gaps.append(round(min(pairs),5))
        end=shoe.ray_cast(Vector((x,Y,BASE)),Vector((0,0,1)),.03)[0]
        engagement=bolt[:,2].max()-BASE
        bottom=end.z-bolt[:,2].max()
        assert engagement>.020 and bottom>.004
        fasteners.append(dict(bore_margins_mm=gaps,engagement_mm=round(float(engagement*1000),4),
                              bottom_mm=round(float(bottom*1000),4)))
    report['anchors']=fasteners
    for name,(a,b) in nearby.items():
        assert not fork.overlap(b),name
        if name!='Cassette bracket' and not name.startswith('stratos_shell_'):
            assert not shoe.overlap(b),name
    # All triangles lie on opposite sides of the measured horizontal
    # separating plane. Independent signed opposing rays locate both seats
    # and the recessed adhesive within their shared projected footprint.
    report['shoe_faces']={}
    zmax=parts['stratos_shoe'][0][:,2].max()
    up=Vector((0,0,1))
    for tag in ('shell_fore','shell_aft','bond'):
        a,b=nearby['stratos_'+tag]
        dz=a[:,2].min()-zmax
        adhesive=tag=='bond'
        expected=.00085 if adhesive else 0
        assert abs(dz-expected)<1e-6,(tag,dz)
        samples=[]
        stations=[0] if adhesive else np.linspace(.002,.008,4)*(-1 if tag=='shell_fore' else 1)
        for x in np.linspace(X-.032,X+.032,17):
            for y in stations:
                p=Vector((x,CENTER[1]+y,zmax))
                lo,n,_,_=shoe.ray_cast(p+.002*up,-up,.004)
                hi,m,_,_=b.ray_cast(p-.002*up,up,.004)
                assert lo and hi and n.z>.9999 and m.z<-.9999
                assert abs(hi.z-lo.z-expected)<1e-6
                samples.append(hi.z-lo.z)
        report['shoe_faces'][tag]=dict(role='clear' if adhesive else 'vertical seat',
            plane_um=round(float(dz*1e6),4),pairs=len(samples),
            signed_um=[round(float(t*1e6),4) for t in (min(samples),max(samples))])
    # The tube end must coincide with the inclined block seat. Confirm
    # the whole assembly on opposite sides of its mating plane.
    axis=Vector((.074,0,.009)).normalized()
    end=Vector((-.271,Y,Z))
    tube,tree=nearby['Cassette bracket']
    assert np.max((tube-end)@axis)<1e-6 and np.min((parts['stratos_shoe'][0]-end)@axis)>-1e-6
    for b,d in ((shoe,axis),(tree,-axis)):
        hit=b.ray_cast(end-.003*d,d,.006)[0]
        assert hit and (hit-end).length<1e-6
    gaps=[]
    for s,tag in ((-1,'fore'),(1,'aft')):
        case=nearby['stratos_shell_'+tag][1]
        for x in ARMS:
            samples=[]
            for dx in np.linspace(-.006,.006,7):
                for dz in np.linspace(-.003,.003,5):
                    p=Vector((x+dx,CENTER[1]+s*(DEPTH+P['cold_gap']/2),PAD+dz))
                    for b,d in ((fork,s),(case,-s)):
                        hit,n,_,dist=b.ray_cast(p,Vector((0,d,0)),.001)
                        assert hit and n.y*d<-.9999 and abs(dist-P['cold_gap']/2)<5e-7
                        samples.append(dist)
            gaps.append([round(1e6*sum(pair),3) for pair in zip(samples[::2],samples[1::2])])
    report['pad_gap_um']=[[min(a),max(a)] for a in gaps]
    report['rays']=2*sum(map(len,gaps))
    # Bound a rotating CV cylinder in XZ. The bridge and center webs
    # remain below BASE. All higher triangles are in one lateral strip.
    f=parts['stratos_fork'][0]
    radial=P['arm_offset']-WIDTH/2
    assert min(abs(f[f[:,2]>BASE+1e-6,0]-OUT))>=radial-1e-6
    cv=H['joint_study']['outer_radius']
    report['cv_margin_mm']=round(float((np.hypot(radial,H['rear_output'][2]-TOP)-cv)*1000),4)
    assert report['cv_margin_mm']>3
    # Convex box sweeps cover the two arm profiles and bridge down to Z=-1.
    # Split the risers clear of the tangential shell face by the cold gap.
    boxes=[]
    def box(x,w,y0,y1,z):
        boxes.append((np.array([x-w/2,y0,-1.])-.0000005,np.array([x+w/2,y1,z])+.0000005))
    span=P['bridge_span_y']/2+.002
    box(OUT,2*P['arm_offset']-.0098,Y-span,Y+span,BASE+.000001)
    for x in ARMS:
        box(x,WIDTH,CENTER[1]-.093,CENTER[1]+.093,BASE-.002)
        for s in (-1,1):
            box(x,WIDTH,*sorted(CENTER[1]+s*np.array([.046,.093])),.435)
            box(x,WIDTH,*sorted(CENTER[1]+s*np.array([CONTACT,.093])),TOP)
    def clashes(lo,hi):
        tree=BVHTree.FromPolygons([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])],
            [(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)])
        return [name for name,(a,b) in nearby.items() if np.all(a.min(0)<hi) and np.all(a.max(0)>lo)
                and (tree.overlap(b) or np.any(np.all((lo<a)&(a<hi),axis=1)))]
    triangles=f[[tuple(t.vertices) for t in bpy.data.objects['stratos_fork'].data.polygons]]
    prove_cover(triangles,boxes)
    report['sweep_triangles']=len(triangles)
    for bounds in boxes: assert not clashes(*bounds),(bounds,clashes(*bounds))
    # Verify a finite reserve to the angled support tube, including bevels.
    for lo,hi in boxes:
        assert 'Cassette bracket' not in clashes(lo-.00035,hi+.00035)
    report['tube_sweep_reserve_mm']=.35
    for x in SCREWS:
        box(x,.032,Y-.016,Y+.016,LOW-.002)
        assert not clashes(*boxes[-1])
        assert np.all(abs(x-ARMS)>WIDTH/2+.016)
    assert 'stratos_shell_aft' in clashes(np.array([ARMS[1]-.005,2.229,-1]),np.array([ARMS[1]+.005,2.24,TOP]))
    report.update(screened=count,nearby=sorted(nearby),swept_boxes=len(boxes),penetration_detected=True)
    print(report,file=log,flush=True)


def main():
    assert bpy.app.background and __debug__
    with (work/'run.log').open('w',encoding='utf8') as log:
        try:
            report=build()
            print(report,file=log,flush=True)
            inspect(report,log)
            (work/'saddle.json').write_text(json.dumps(report,indent=2)+'\n')
            if '--render' in sys.argv:
                from saddle_views import render
                render(work,product,insert,master,log)
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise


if __name__=='__main__': main()
