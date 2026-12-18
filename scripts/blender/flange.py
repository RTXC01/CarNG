"""Stage the idler perimeter rails. Never save the inspection assembly."""
import bpy, sys, json, traceback
from pathlib import Path
from math import pi
from mathutils import Vector
from mathutils.bvhtree import BVHTree
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(Path(__file__).parent),str(root/'scripts/automation')]
from saddle import material,select,block,cut,finish,bake,geometry,master,insert,sha
from flange_layout import F,X,Y,Z,WIDTH,HEIGHT,HALF,STATIONS,DEP,WORK,np,SIDES
collar=None
variant='FLANGE'
if '--collar' in sys.argv:
    collar=json.loads((root/'engineering/powertrain/collar.json').read_bytes())
    variant='COLLAR'
    WORK=root/'builds/collar'
    assert max(F['head'],F['nut_radius'])<collar['radius']<F['tool_radius']
    assert 2*collar['bevel']<collar['thickness']<.002
source=WORK/f'STRATOS_{variant}_SOURCE.blend'
product=WORK/f'STRATOS_{variant}.blend'
support=root/('builds/saddle' if '--stage' in sys.argv else 'blender/production')/'STRATOS_SADDLE.blend'


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system='METRIC'
    alloy=material('Flange | magnesium grey',(.195,.242,.28),.74,.34)
    oxide=material('Fasteners | titanium bronze',(.43,.198,.064),.83,.28)
    steel=material('Nuts | blue steel',(.105,.142,.19),.8,.29)
    for label,s in SIDES.items():
        z=Z+s*(HALF+F['rise'])
        def cylinder(x,r,a,b,n=16):
            bpy.ops.mesh.primitive_cylinder_add(vertices=n,radius=r,depth=b-a,
                location=(x,Y+(a+b)/2,z),rotation=(pi/2,0,0))
            bpy.ops.object.transform_apply(location=False,rotation=True,scale=True)
            return bpy.context.object
        for tag,d in [('fore',-1),('aft',1)]:
            rail=block((X,Y+d*DEP/2,Z+s*(HALF+HEIGHT/2)),(WIDTH,DEP,HEIGHT))
            # Clip outer corners of the casting before spot facing the drill pattern.
            for v in rail.data.vertices:
                if s*v.co.z>0: v.co.x-=np.sign(v.co.x)*.006
            rail.data.update()
            for x in STATIONS:
                cut(rail,cylinder(x,F['bore'],-.025,.025))
            finish(rail,'rail_'+label+'_'+tag,alloy,.00042)
        for i,x in enumerate(STATIONS):
            t=collar['thickness'] if collar else 0
            screw=cylinder(x,F['head'],-DEP-.006,-DEP-t/2)
            if collar:
                cut(screw,cylinder(x,collar['radius'],-DEP-t,-DEP),'UNION')
            cut(screw,cylinder(x,F['shank'],-DEP-.001,F['grip']-DEP),'UNION')
            cut(screw,cylinder(x,.00289,-DEP-.007,-DEP-.002,6))
            finish(screw,f'clamp_{label}_{i}',oxide,collar['bevel'] if collar else .00021)
            nut=cylinder(x,F['nut_radius'],DEP+t/2,DEP+F['nut_depth'],6)
            if collar:
                cut(nut,cylinder(x,collar['radius'],DEP,DEP+t),'UNION')
            cut(nut,cylinder(x,F['thread'],DEP-.001,DEP+F['nut_depth']+.001))
            finish(nut,f'lock_{label}_{i}',steel,collar['bevel'] if collar else .00024)
    if collar:
        bpy.data.texts.new('collar.json').write((root/'engineering/powertrain/collar.json').read_text())
    for k in ('powertrain/flange.json','hardpoints.json'):
        bpy.data.texts.new(k).write((root/'engineering'/k).read_text())
    for o in bpy.context.scene.objects:
        o.modifiers['Machined edges'].segments=1
    select(rail)
    report=bake(source,product,'Flange',lambda name:F['density_alloy' if '_rail_' in name else 'density_steel'])
    report['saddle']=sha(support)
    return report


def box_hits(parts,lo,hi):
    corners=np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
    tree=BVHTree.FromPolygons(corners,[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)])
    for name,(pts,b) in parts.items():
        if np.any(pts.min(0)>hi) or np.any(pts.max(0)<lo): continue
        if tree.overlap(b) or np.any(np.all((lo<pts)&(pts<hi),axis=1)):
            yield name
            continue
        # Also catch a box wholly inside a closed solid.
        p=Vector((lo+hi)/2)
        q,n,_,_=b.find_nearest(p)
        if q is not None and (p-q).dot(n)<-1e-6: yield name


def inspect(r):
    bpy.ops.wm.open_mainfile(filepath=str(master),load_ui=False)
    sc=bpy.context.scene
    for lib in (insert,support,product):
        with bpy.data.libraries.load(str(lib)) as (src,dst):
            dst.objects=src.objects
        for o in dst.objects: sc.collection.objects.link(o)
    bpy.context.view_layer.update()
    g=bpy.context.evaluated_depsgraph_get()
    rest={}
    for o in sc.objects:
        if o.type not in ('MESH','CURVE') or o.name in {'Service shoe','Service bolt','Service bolt.001','transfer'}: continue
        if not o.name.startswith('stratos_') and int(o.users_collection[0].name[:2])>=80: continue
        rest[o.name]=geometry(o,g)
    parts={name:rest.pop(name) for name in r['parts']}
    r['screened']=len(rest)
    r['joints']=[]
    r['roots']={}
    r['access']={}
    for label,s in SIDES.items():
        z=Z+s*(HALF+F['rise'])
        up=Vector((0,0,s))
        along=Vector((0,1,0))
        rails=[]
        for tag,d in [('fore',-1),('aft',1)]:
            name='stratos_rail_'+label+'_'+tag
            pts,rail=parts[name]
            rails.append(rail)
            shell=rest['stratos_shell_'+tag]
            assert abs(min(s*(pts[:,2]-Z))-HALF)<1e-6
            assert abs(min(d*(pts[:,1]-Y)))<1e-6 and abs(max(d*(pts[:,1]-Y))-DEP)<1e-6
            assert abs(max(s*(shell[0][:,2]-Z))-HALF)<1e-6
            samples=[]
            for x in np.linspace(X-WIDTH/2+.002,X+WIDTH/2-.002,35):
                for dy in np.linspace(.002,DEP-.002,5):
                    p=Vector((x,Y+d*dy,Z+s*HALF))
                    a,n,_,_=shell[1].ray_cast(p+.001*up,-up,.002)
                    b,m,_,_=rail.ray_cast(p-.001*up,up,.002)
                    assert a and b and n.dot(up)>.999 and m.dot(up)<-.999
                    samples.append((b-a).dot(up)*1e6)
            assert max(map(abs,samples))<1
            r['roots'][name]=[len(samples),round(min(samples),5),round(max(samples),5)]
        # The 1 mm safety box would include the recessed film. Check its
        # exact global separating plane across all triangles independently.
        relief=HALF-max(s*(rest['stratos_bond'][0][:,2]-Z))
        assert relief>.000849
        r[label+'_relief_um']=round(relief*1e6,4)
        fixed={k:v for k,v in rest.items() if not k.startswith('stratos_shell_') and k!='stratos_bond'}
        lo=np.array([X-WIDTH/2,Y-DEP-.006,z-F['rise']])-.001
        hi=np.array([X+WIDTH/2,Y+F['grip']-DEP,z+F['rise']])+.001
        assert all(np.all((lo<a)&(a<hi)) for k,(a,b) in parts.items() if label in k)
        hits=list(box_hits(fixed,lo,hi))
        assert not hits,(label,hits)
        for i,x in enumerate(STATIONS):
            screw,shaft=parts[f'stratos_clamp_{label}_{i}']
            nut,thread=parts[f'stratos_lock_{label}_{i}']
            assert not shaft.overlap(thread)
            assert abs(max(screw[:,1])-Y-F['grip']+DEP)<1e-6
            assert abs(min(nut[:,1])-Y-DEP)<1e-6
            assert abs(max(nut[:,1])-Y-DEP-F['nut_depth'])<1e-6
            clear=[]
            for dy,body in zip((-DEP/2,DEP/2,DEP+.003),[*rails,thread]):
                gaps=[]
                p=Vector((x,Y+dy,z))
                for a in np.arange(128)*pi/64:
                    v=Vector((np.cos(a),0,np.sin(a)))
                    gaps.append(1000*(body.ray_cast(p,v,.005)[3]-shaft.ray_cast(p,v,.005)[3]))
                assert min(gaps)>.09
                clear.append(round(min(gaps),5))
            # Gauge clamp faces, both metal lands on each side of the
            # through hole, head shoulder and nut bearing face.
            seats=[]
            for a,b,y,radius in [(shaft,rails[0],-DEP,.0044),(rails[0],rails[1],0,.006),
                                 (rails[1],thread,DEP,.0044)]:
                for angle in np.arange(24)*pi/12:
                    p=Vector((x+radius*np.cos(angle),Y+y,z+radius*np.sin(angle)))
                    u,n,_,_=a.ray_cast(p+.0005*along,-along,.001)
                    v,m,_,_=b.ray_cast(p-.0005*along,along,.001)
                    assert u and v and n.y>.999 and m.y<-.999
                    seats.append((v.y-u.y)*1e6)
            assert max(map(abs,seats))<1
            r['joints'].append(dict(row=label,x_mm=round(x*1000,4),bore_mm=clear,
                face_pairs=len(seats),max_error_um=round(float(max(map(abs,seats))),4),
                protrusion_mm=round(float(1000*(max(screw[:,1])-max(nut[:,1]))),4)))
            for d,tag in [(-1,'fore'),(1,'aft')]:
                # 80 mm straight access from the bearing face, including a
                # complete 42 mm fastener retraction inside the same prism.
                v=F['tool_radius']
                a,b=sorted([Y+d*DEP,Y+d*(DEP+.08)])
                low=np.array([x-v,a,z-v])
                high=np.array([x+v,b,z+v])
                hits=sorted(box_hits(rest,low,high))
                r['access'][f'{label}_{i}_{tag}']=hits
                assert not any(n.startswith('stratos_') for n in hits),hits
    assert 'stratos_shell_fore' in list(box_hits(rest,np.array([X-.01,Y-.008,Z+HALF-.003]),
                                                   np.array([X+.01,Y-.002,Z+HALF+.003])))
    r['intrusion_detected']=True


if __name__=='__main__':
    assert bpy.app.background and __debug__
    WORK.mkdir(exist_ok=True)
    with (WORK/'run.log').open('w',encoding='utf8') as log:
        try:
            r=build()
            inspect(r)
            (WORK/'flange.json').write_text(json.dumps(r,indent=2,default=float)+'\n')
            print(r,file=log,flush=True)
            if '--render' in sys.argv:
                from flange_views import render
                render(WORK,log)
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
