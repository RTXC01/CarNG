"""Axial SAT sweeps of the actual baked fasteners, test tooling and split packs."""
import bpy,bmesh,sys,json,traceback
from math import pi,sqrt
from mathutils import Vector
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(Path(__file__).parent),str(root/'scripts/automation')]
from flange import master,insert,support,product,material,cut,sha,WORK,collar,box_hits
from flange_layout import F,X,Y,Z,HALF,STATIONS,DEP,np,SIDES
from withdrawal import stroke,cylinder
from saddle_views import studio

def tool(x,z,sign,relief=True):
    def pin(a,b,r,n):
        bpy.ops.mesh.primitive_cylinder_add(vertices=n,radius=r,depth=b-a,
            location=(x,Y+sign*(DEP+(a+b)/2),z),rotation=(pi/2,0,0))
        ob=bpy.context.object
        bpy.ops.object.transform_apply(location=False,rotation=True,scale=True)
        return ob
    if sign<0:
        body=pin(.009,.044,.005,16)
        bit=pin(.0028,.010,.0049/sqrt(3),6)
        if relief:
            bm=bmesh.new()
            bm.from_mesh(bit.data)
            sides=[e for e in bm.edges if e.calc_length()>.006]
            assert len(sides)==6
            bmesh.ops.bevel(bm,geom=sides,offset=.0003,segments=1,affect='EDGES')
            bm.to_mesh(bit.data)
            bm.free()
        cut(body,bit,'UNION')
    else:
        start=collar['thickness']+collar['socket_gap'] if collar and relief else .0004
        body=pin(start,.044,.0079,24)
        cut(body,pin(-.001,.011,.0102/sqrt(3),6))
    return body


def triangles(o,g):
    a=o.evaluated_get(g)
    mesh=a.to_mesh()
    verts=np.array([v.co[:] for v in mesh.vertices])
    mat=np.array(a.matrix_world)
    world=verts@mat[:3,:3].T+mat[:3,3]
    tris=world[[tuple(t.vertices) for t in mesh.loop_triangles]]
    a.to_mesh_clear()
    return tris


def sweep(moving,obstacles,sign,travel,start=0.):
    # Reflect rearward trajectories to the negative-Y convention of stroke.
    reflect=[1,-sign,1]
    m=moving*reflect-[0,start,0]
    lo=m.min((0,1))-[0,travel-start,0]
    hi=m.max((0,1))
    hits={}
    for name,target in obstacles.items():
        t=target*reflect
        if np.any(t.max((0,1))<lo) or np.any(t.min((0,1))>hi): continue
        overlap=((t.max(1)>=lo)&(t.min(1)<=hi)).all(1)
        contact=stroke(m,t[overlap],travel-start)
        if contact is not None: hits[name]=round(contact+start*1000,4)
    return hits


def footprint(fastener,rail,x,z,d,s,step,*,pixels=False):
    """Common area of the two flat bearing lands, sampled by radial row."""
    lim=.008 if collar else .006
    coord=(np.arange(round(2*lim/step))+.5)*step-lim
    u,v=np.meshgrid(coord,coord)
    def mask(tris):
        land=tris[np.all(abs(tris[:,:,1]-Y-d*DEP)<1e-6,axis=1)]
        covered=np.zeros_like(u,dtype=bool)
        for tri in land:
            p=tri[:,[0,2]]-[x,z]
            if max(p[:,0])<-lim or min(p[:,0])>lim: continue
            p[:,1]*=s
            e=np.roll(p,-1,axis=0)-p
            c=np.array([dx*(v-b)-dy*(u-a) for (a,b),(dx,dy) in zip(p,e)])
            covered|=(c.min(0)>=-1e-14)|(c.max(0)<=1e-14)
        return covered
    common=mask(fastener)&mask(rail)
    return common if pixels else common.sum(1)


def compact(obstacles,x,z,a,b,*,left_only=False):
    """Conservative full axial travel of the bar through a centered swing."""
    from mathutils.bvhtree import BVHTree
    r=collar['bar_radius']
    half=collar['bar_half_span']
    height=max(F['tool_radius'],r+half*np.sin(np.radians(collar['stroke_deg']/2)))
    lo=np.array([x-half-r,a,z-height])
    hi=np.array([x+(F['tool_radius'] if left_only else half+r),b,z+height])
    candidates={}
    for k,t in obstacles.items():
        pts=t.reshape(-1,3)
        if np.any(pts.min(0)>hi) or np.any(pts.max(0)<lo): continue
        tree=BVHTree.FromPolygons(pts,np.arange(len(pts)).reshape(-1,3),all_triangles=True)
        candidates[k]=(pts,tree)
    return sorted(box_hits(candidates,lo,hi))


def inspect():
    bpy.ops.wm.open_mainfile(filepath=str(master),load_ui=False)
    sc=bpy.context.scene
    part_sets=[]
    for lib in (insert,support,product):
        with bpy.data.libraries.load(str(lib)) as (src,dst):
            dst.objects=src.objects
        for o in dst.objects: sc.collection.objects.link(o)
        part_sets.append({o.name for o in dst.objects})
    transfer,saddle,rails=part_sets
    sharp=tool(STATIONS[0],Z+HALF+F['rise'],-1,False)
    sharp.hide_render=True
    if collar:
        deep=tool(STATIONS[0],Z+HALF+F['rise'],1,False)
        deep.hide_render=True
    tools={}
    for row,s in SIDES.items():
        for i,x in enumerate(STATIONS):
            for d in (-1,1):
                o=tool(x,Z+s*(HALF+F['rise']),d)
                o.name=f'Probe_{row}_{i}_{d}'
                tools[row,i,d]=o
    bpy.context.view_layer.update()
    g=bpy.context.evaluated_depsgraph_get()
    solids={}
    for o in sc.objects:
        if o.type not in ('MESH','CURVE') or o.name in {'transfer','Service shoe','Service bolt','Service bolt.001'}: continue
        if o in tools.values() or o==sharp or (collar and o==deep): continue
        dog=o.name.startswith(('Fixed lug','Dog lug','Fixed dog','Front dog','Sliding dog'))
        if not dog and not o.name.startswith('stratos_') and int(o.users_collection[0].name[:2])>=80: continue
        a=o.evaluated_get(g)
        coords=np.array([tuple(a.matrix_world@Vector(v)) for v in a.bound_box])
        if np.any(coords.min(0)>[.30,Y+.16,.89]) or np.any(coords.max(0)<[-.37,Y-.16,.30]): continue
        solids[o.name]=triangles(o,g)
    assert (transfer|rails|saddle|{'primary'})<=solids.keys()
    external={n:v for n,v in solids.items() if n not in transfer|rails|saddle}
    after={n:v for n,v in solids.items() if n!='primary'}
    if '--motion' in sys.argv:
        from collar_motion import measure
        assert collar
        tool_meshes={k:triangles(o,g) for k,o in tools.items()}
        report=measure(after,tool_meshes)
        report['files']={p.name:sha(p) for p in (master,insert,support,product)}
        (WORK/'motion.json').write_text(json.dumps(report,indent=2)+'\n')
        return
    detached={n for n in external if n.startswith(('Fixed lug','Dog lug','Fixed dog','Front dog',
              'Sliding dog','CV '))}|{'primary','gearbox','Cooling run'}
    remaining={n:v for n,v in external.items() if n not in detached}
    lands={}
    handles={}
    for row,i,d in tools:
        key=f'{row}_{i}'
        side='fore' if d<0 else 'aft'
        s=SIDES[row]
        x,z=STATIONS[i],Z+s*(HALF+F['rise'])
        fast=after[('stratos_clamp_' if d<0 else 'stratos_lock_')+key]
        rail=after[f'stratos_rail_{row}_{side}']
        counts=[footprint(fast,rail,x,z,d,s,h) for h in (.00005,.000025)]
        areas=[float(a.sum()*h*h) for a,h in zip(counts,(.05,.025))]
        assert 25<areas[1]<(140 if collar else 60) and abs(areas[0]-areas[1])<.5,(key,areas)
        lands[key+'_'+side]=dict(area_mm2=areas,rows=counts[1].tolist())
        # A complete revolution and the 42 mm tool insertion, including
        # the handle thickness. Also test a vertical, outward-only stroke.
        a,b=sorted(Y+d*np.array([DEP+.044,DEP+.044+.012+.042]))
        obstacles={n:v for n,v in after.items() if n not in detached}
        def blocked(rad,center):
            return sorted(n for n,v in obstacles.items() if cylinder(v,x,center,a,b,rad))
        handles[key+'_'+side]=dict(full=blocked(.105,z),
            outward=blocked(.060,z+s*.045))
        if collar:
            handles[key+'_'+side].update(compact=compact(obstacles,x,z,a,b),
                                         primary_off=compact(after,x,z,a,b),
                                         toward_negative_x=compact(after,x,z,a,b,left_only=True))
    paths={}
    fault=sweep(triangles(sharp,g),{'head':after['stratos_clamp_upper_0']},-1,.042)
    assert fault=={'head':0.}
    # Socket goes on, driver holds, nut and socket back off together.
    # Driver releases before screw extraction. Reverse to assemble.
    for row,i,d in tools:
        key=f'{row}_{i}'
        if d==1: continue
        nut='stratos_lock_'+key
        bolt='stratos_clamp_'+key
        driver=triangles(tools[row,i,-1],g)
        socket=triangles(tools[row,i,1],g)
        def excluding(*names):
            return {k:v for k,v in after.items() if k not in names}
        # Test both tool insertions including their own mating hexagons.
        # 2 um initial separation only for the departing bearing faces.
        combined=np.concatenate([after[nut],socket])
        rear=excluding(nut)
        rear['driver']=driver
        paths[key]=dict(driver=sweep(driver,after,-1,.042),socket=sweep(socket,after,1,.042),
            nut_out=sweep(combined,rear,1,.042,.000002),
            screw_out=sweep(after[bolt],excluding(nut,bolt),-1,.042,.000002),
            primary=sweep(driver,{'primary':solids['primary']},-1,.042),
            triangles=[len(a) for a in (driver,socket,after[nut],after[bolt])])
    packs={}
    for tag in ('fore','aft'):
        names={n for n in transfer if sc.objects[n]['role'].endswith('_'+tag)}
        names.update(n for n in rails if n.endswith('_'+tag))
        packs[tag]={k:solids[k] for k in sorted(names)}
    # Primary, saddle, old service hardware and eight ties removed.
    # Separate cover packs from each other on a bare bench. Keep a second
    # run against every other nearby vehicle obstruction for comparison.
    cover={}
    rotors={n:solids[n] for n in transfer if sc.objects[n]['role']=='rotor'}
    assert len(rotors)==3
    for tag,other,d in [('fore','aft',-1),('aft','fore',1)]:
        moving=np.concatenate(list(packs[tag].values()))
        hits=sweep(moving,{n:v for n,v in external.items() if n!='primary'},d,.09,.000002)
        disconnected=sweep(moving,remaining,d,.09,.000002)
        bench=sweep(moving,packs[other],d,.09,.000002)
        inside={}
        for n,part in packs[tag].items():
            contact=sweep(part,rotors,d,.09,.000002)
            if contact: inside[n]=contact
        cover[tag]=dict(parts=len(packs[tag]),triangles=len(moving),vehicle=hits,opposite=bench,
                        rotors=inside,disconnected=disconnected)
    result=dict(files={p.name:sha(p) for p in (master,insert,support,product)},access=paths,
                packs=cover,external=sorted(external),tool_mm=42,cover_mm=90,sharp_bit=fault,
                lands=lands,handles=handles,detached=sorted(detached))
    if collar:
        result['deep_socket']=sweep(triangles(deep,g),{'nut':after['stratos_lock_upper_0']},1,.042)
        assert result['deep_socket']=={'nut':0.}
    (WORK/'service.json').write_text(json.dumps(result,indent=2)+'\n')
    print(paths,cover,file=log,flush=True)
    for k,path in paths.items():
        for phase in ('driver','socket','nut_out','screw_out'):
            assert not path[phase],(k,phase,path[phase])
    assert not any(c['opposite'] or c['rotors'] for c in cover.values())
    if '--render' in sys.argv:
        for o in sc.objects: o.hide_render=o.name not in transfer|rails|{'primary'}
        mat=material('Amber extension',(.83,.185,.021),.47,.28)
        for (row,i,d),o in tools.items():
            o.hide_render=row!='upper' or d==1
            o.data.materials.clear()
            o.data.materials.append(mat)
        center=Vector((X,Y-.04,Z+HALF+.008))
        lights,cam=studio(sc,center)
        for name,direction in [('blocked',(.55,.14,1)),('bench',(.62,-1,.69))]:
            if name=='bench':
                sc.objects['primary'].hide_render=True
                for (row,i,d),o in tools.items():
                    o.hide_render=row!='upper'
                    if d>0:
                        o.location.y+=.028
                        sc.objects[f'stratos_lock_{row}_{i}'].location.y+=.028
                center.y=Y
            cam.location=center+Vector(direction)
            cam.rotation_euler=(-Vector(direction)).to_track_quat('-Z','Y').to_euler()
            cam.data.ortho_scale=.265
            sc.render.filepath=str(WORK/(name+'.png'))
            bpy.ops.render.render(write_still=True)
            print(name,file=log,flush=True)


if __name__=='__main__':
    assert bpy.app.background and __debug__
    with (WORK/('motion.log' if '--motion' in sys.argv else 'service.log')).open('w',encoding='utf8') as log:
        try:
            inspect()
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
