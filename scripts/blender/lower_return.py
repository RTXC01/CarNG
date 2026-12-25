"""Recessed support and tapered split returns. Stages only in builds/return."""
import bpy,bmesh,sys,json,traceback
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(Path(__file__).parent),str(root/'scripts/automation')]
from saddle import (block,cut,material,select,finish,bake,geometry,master,insert,
                    pin,sha,SCREWS,BASE,LOW)
from return_layout import (X,Y,Z,Y0,A,B,LEFT,RIGHT,STEP,TOP,FLOOR,RELIEF,
                            PAD_RELIEF,POCKET,PAD_HALF,PAD_Y0,PAD_Y1,H,BREAK,D,
                            P,DROP,depth,np,CENTER,inputs)
from flange_service import triangles,sweep,tool
from flange_layout import STATIONS,HALF,SIDES,F
from saddle_views import studio
from collar_motion import measure
work=root/'builds/return'
work.mkdir(exist_ok=True)
source=work/'STRATOS_RETURN_SOURCE.blend'
product=work/'STRATOS_RETURN.blend'
support=root/('builds/saddle' if '--stage' in sys.argv else 'blender/production')/'STRATOS_SADDLE.blend'
collars=root/('builds/collar' if '--stage' in sys.argv else 'blender/production')/'STRATOS_COLLAR.blend'


def loft_film(path,name,mat):
    verts=[]
    for a,b in [(A,LEFT),(B,RIGHT)]:
        for y,z in path:
            x=a+(b-a)*(BREAK-z)/DROP
            verts.append((x-X,y,z))
    n=len(path)
    faces=[tuple(range(n)),tuple(reversed(range(n,2*n)))]
    for i in range(n):
        j=(i+1)%n
        faces.append((i,i+n,j+n,j))
    return _finish_loft(verts,faces,name,mat)


def loft_return(s,name,mat):
    """Four-station manifold return solid across [A, LEFT, RIGHT, B].
    Top root spans [A, B] at z=0, bottom seat spans [LEFT, RIGHT] at z=-DROP,
    and the inner film face matches stratos_return_film on both ramps and plateau.
    """
    radius=D['root_radius']
    y=D['depth']
    e=D['edge_break']
    fillet=[(y+radius*(1-np.sin(t)),radius*(np.cos(t)-1)) for t in np.linspace(0,np.pi/2,7)]
    sec=[(H,BREAK),(H+BREAK,0),*fillet,(y,-DROP+e),(y-e,-DROP),(H+BREAK,-DROP),(H,BREAK-DROP)]
    cap=[(H,BREAK),(H+BREAK,0),*((u,0.) for u,_ in fillet),(y-e,0.)]
    verts=[]
    def add(x,pts):
        base=len(verts)
        for u,z in pts: verts.append((x-X,s*u,z))
        return base
    ia,il,ir,ib=add(A,cap),add(LEFT,sec),add(RIGHT,sec),add(B,cap)
    faces=[]
    n=len(sec)
    # Middle plateau quads between LEFT and RIGHT.
    for i in range(n):
        j=(i+1)%n
        faces.append((il+i,il+j,ir+j,ir+i))
    # End ramps: exact oriented manifold closure onto the z=0 root line at A and B.
    def ramp(c,p,flip):
        f=[
            (c+0,p+0,p+12),
            (c+0,c+1,p+1,p+0),
            (p+1,c+2,p+2),
            (c+1,c+0,p+12,p+11),
            (c+1,p+11,p+10,c+9),
            (c+9,p+10,p+9),
            (c+9,p+9,c+8),
            (c+8,p+9,p+8),
        ]
        for k in range(2,8):
            f.extend([(c+k,c+k+1,p+k+1),(c+k,p+k+1,p+k)])
        chain=[1,9,8,7,6,5,4,3,2]
        for u,v in zip(chain,chain[1:]):
            f.append((p+1,c+u,c+v))
        if flip: f=[tuple(reversed(t)) for t in f]
        faces.extend(f)
    ramp(ia,il,False)
    ramp(ib,ir,True)
    if s<0: faces=[tuple(reversed(t)) for t in faces]
    return _finish_loft(verts,faces,name,mat)


def _finish_loft(verts,faces,name,mat):
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata(verts,[],faces)
    mesh.update()
    bm=bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    o=bpy.data.objects.new(name,mesh)
    bpy.context.scene.collection.objects.link(o)
    o.location=(X,Y0,TOP)
    finish(o,name,mat,.0001)
    # Profile includes the machined breaks. Keep mating lands exact.
    o.modifiers[0].angle_limit=np.pi
    # Split the machined end planes from the long side faces. Only the
    # six facets of each root radius should share smoothed normals.
    bm=bmesh.new()
    bm.from_mesh(o.data)
    bm.normal_update()
    for edge in bm.edges:
        edge.smooth=bool(edge.calc_face_angle()<np.radians(18))
    bm.to_mesh(o.data)
    bm.free()
    return o


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system='METRIC'
    dark=material('Stepped support | graphite',(.075,.12,.15),.62,.35)
    metal=material('Cast return | satin',(.33,.39,.43),.72,.29)
    film=material('Split | oxide',(.58,.14,.026),.27,.38)
    shoe=block((X,Y,Z),P['shoe_size'])
    for v in shoe.data.vertices:
        if v.co.x<0: v.co.x=-.271-X-v.co.z*.009/.074
    shoe.data.update()
    e=D['edge_break']
    # Relieve the raised bracket buttress below the original shell underside,
    # then recess the pocket floor and raise two defined contact pads matching
    # the 64 mm modeled seat centered at Y0 +/- 5 mm.
    cut(shoe,block((X,Y,TOP-RELIEF+.01),(.12,.09,.02)))
    cut(shoe,block((STEP+.06,Y,POCKET+.01),(.12,.09,.02)))
    pad_x=D['pad_length']+2*e
    pad_w=(PAD_Y1-PAD_Y0)+2*e
    pad_ym=(PAD_Y0+PAD_Y1)/2
    pad_z0=POCKET-.002
    for s in (-1,1):
        cut(shoe,block((X,Y0+s*pad_ym,(pad_z0+FLOOR)/2),(pad_x,pad_w,FLOOR-pad_z0)),'UNION')
    for x in SCREWS: cut(shoe,pin(x,P['tap_radius'],BASE-.003,BASE+P['tap_depth']))
    finish(shoe,'stepped_shoe',dark,e)
    for tag,s in [('fore',-1),('aft',1)]:
        loft_return(s,'return_'+tag,metal)
    # Clip the recessed adhesive strip on its own [BREAK, BREAK-DROP] planes.
    loft_film([(-H,BREAK),(H,BREAK),(H,BREAK-DROP),(-H,BREAK-DROP)],'return_film',film)
    for f in ('return','saddle','joints'):
        bpy.data.texts.new(f+'.json').write((root/f'engineering/powertrain/{f}.json').read_text())
    select(shoe)
    report=bake(source,product,'Output return',lambda n:
                1200 if n.endswith('film') else P['shoe_density'])
    report.update(saddle=sha(support),collar=sha(collars))
    return report


def inspect(report):
    bpy.ops.wm.open_mainfile(filepath=str(master),load_ui=False)
    sc=bpy.context.scene
    groups=[]
    for lib in (insert,support,collars,product):
        with bpy.data.libraries.load(str(lib)) as (src,dst):
            dst.objects=[n for n in src.objects if n!='stratos_shoe']
        groups.append(set(o.name for o in dst.objects))
        for o in dst.objects: sc.collection.objects.link(o)
    transfer,saddle,rails,added=groups
    tools={(row,i,d):tool(x,CENTER[2]+s*(HALF+F['rise']),d)
           for row,s in SIDES.items() for i,x in enumerate(STATIONS) for d in (-1,1)}
    bpy.context.view_layer.update()
    g=bpy.context.evaluated_depsgraph_get()
    solids={}
    trees={}
    skip={'transfer','Service shoe','Service bolt','Service bolt.001'}
    count=0
    for o in sc.objects:
        n=o.name
        if n in skip or o in tools.values() or o.type not in ('MESH','CURVE'): continue
        dog=n.startswith(('Fixed lug','Dog lug','Fixed dog','Front dog','Sliding dog'))
        if not dog and not n.startswith('stratos_') and int(o.users_collection[0].name[:2])>=80: continue
        count+=1
        bounds=np.array([tuple(o.matrix_world@Vector(v)) for v in o.evaluated_get(g).bound_box])
        if np.any(bounds.min(0)>[.30,Y0+.16,.89]) or np.any(bounds.max(0)<[-.37,Y0-.16,-1.]): continue
        solids[n]=triangles(o,g)
        trees[n]=geometry(o,g)[1]
    report['screened']=count
    assert (transfer|rails|saddle|added)<=solids.keys()
    shoe='stratos_stepped_shoe'
    adhesive='stratos_return_film'
    halves=['stratos_return_'+t for t in ('fore','aft')]
    for n in added:
        if n==shoe: allowed={shoe,'Cassette bracket','stratos_fork',*halves}
        elif n==adhesive: allowed={adhesive,'stratos_bond',*halves}
        else: allowed={n,shoe,adhesive,n.replace('return','shell')}
        for other,b in trees.items():
            if other not in allowed: assert not trees[n].overlap(b),(n,other)
    up=Vector((0,0,1))
    def probe(n,p,d,r=.003):
        hit,normal,_,_=trees[n].ray_cast(Vector(p)-d*r,d,2*r)
        assert hit and normal.dot(d)<-.9999,(n,p,d,hit,normal)
        return hit
    def bounds(values):
        assert np.max(np.abs(values))<1e-6
        return dict(pairs=len(values),error_um=[round(float(t*1e6),4) for t in (min(values),max(values))])
    gauges={}
    outside={}
    for n,s in zip(halves,(-1,1)):
        seats=[]
        roots=[]
        lands=[]
        for x in np.linspace(X-PAD_HALF+.0001,X+PAD_HALF-.0001,17):
            for y in np.linspace(PAD_Y0+.0001,PAD_Y1-.0001,4):
                p=(x,Y0+s*y,FLOOR)
                seats.append(probe(n,p,up).z-probe(shoe,p,-up).z)
        for x in np.linspace(A+.0001,B-.0001,51):
            for y in np.linspace(.0015,D['depth']+D['root_radius']-.0002,10):
                p=(x,Y0+s*y,TOP)
                roots.append(probe(n,p,-up).z-probe(n.replace('return','shell'),p,up).z)
        for x in np.linspace(LEFT,RIGHT,33):
            for z in np.linspace(FLOOR+BREAK+.0001,TOP+BREAK-.0001,7):
                p=(x,Y0+s*H,z)
                d=Vector((0,s,0))
                lands.append(probe(n,p,d,.00008).y-probe(adhesive,p,-d,.00008).y)
        # Also verify film-to-metal matching along both inclined end ramps,
        # and confirm neither metal half protrudes outside [A, B] or below the film.
        ramp_lands=[]
        for lo,hi in [(A,LEFT),(RIGHT,B)]:
            for x in np.linspace(lo,hi,9)[1:-1]:
                dx_h=depth(x)
                for z in np.linspace(TOP+BREAK-dx_h+.0001,TOP+BREAK-.0001,4):
                    p=(x,Y0+s*H,z)
                    d=Vector((0,s,0))
                    ramp_lands.append(probe(n,p,d,.00008).y-probe(adhesive,p,-d,.00008).y)
                # Verify no metal inner face exists below the film ramp edge.
                below=Vector((x,Y0+s*H,TOP+BREAK-dx_h-.0002))
                assert not trees[n].ray_cast(below-Vector((0,s*.00008,0)),Vector((0,s,0)),.00016)[0]
        assert solids[n][:,:,0].min()>=A-1e-6 and solids[n][:,:,0].max()<=B+1e-6
        gauges[n]=dict(seat=bounds(seats),root=bounds(roots),film=bounds(lands),ramp_film=bounds(ramp_lands))
        # Confirm positive relief outside the two defined pads: aft of the pads
        # toward the shoe +X end, outboard in Y, inboard of the pads, and
        # horizontally from the buttress step wall to the left ramp.
        aft_gaps=[]
        for x in np.linspace(X+PAD_HALF+.0015,X+P['shoe_size'][0]/2-.001,9):
            for y in np.linspace(PAD_Y0,PAD_Y1,4):
                p=(x,Y0+s*y,(POCKET+FLOOR)/2)
                aft_gaps.append(probe(n,p,up).z-probe(shoe,p,-up).z)
        out_gaps=[]
        for x in np.linspace(X-PAD_HALF,X+PAD_HALF,17):
            for y in np.linspace(PAD_Y1+.0015,D['depth']-.001,4):
                p=(x,Y0+s*y,(POCKET+FLOOR)/2)
                out_gaps.append(probe(n,p,up).z-probe(shoe,p,-up).z)
        in_gaps=[]
        for x in np.linspace(X-PAD_HALF,X+PAD_HALF,17):
            p=(x,Y0+s*.0011,(POCKET+FLOOR)/2)
            top=trees[n].ray_cast(Vector(p)-.003*up,up,.006)[0]
            bot=trees[shoe].ray_cast(Vector(p)+.003*up,-up,.006)[0]
            assert top and bot
            in_gaps.append(top.z-bot.z)
        step_gaps=[]
        right_vec=Vector((1,0,0))
        for z in np.linspace(FLOOR+.0008,TOP-RELIEF-.0008,5):
            for y in np.linspace(PAD_Y0,D['depth']-.001,4):
                p=(STEP,Y0+s*y,z)
                hit=trees[n].ray_cast(Vector(p),right_vec,.01)[0]
                assert hit
                step_gaps.append(hit.x-STEP)
        # Confirm the relieved bracket buttress stays strictly below both shells.
        shell_gaps=[]
        shell_name=n.replace('return','shell')
        for x in np.linspace(-.2722,STEP-.0008,7):
            for y in np.linspace(.0015,.013,6):
                p=(x,Y0+s*y,TOP-RELIEF/2)
                shell_gaps.append(probe(shell_name,p,up).z-probe(shoe,p,-up).z)
        assert min(aft_gaps)>PAD_RELIEF-1e-6 and min(out_gaps)>PAD_RELIEF-1e-6
        assert min(in_gaps)>.001 and min(step_gaps)>.002
        assert min(shell_gaps)>RELIEF-1e-6
        outside[n]=dict(aft_mm=round(float(min(aft_gaps)*1000),4),
                        outboard_mm=round(float(min(out_gaps)*1000),4),
                        inboard_mm=round(float(min(in_gaps)*1000),4),
                        step_wall_mm=round(float(min(step_gaps)*1000),4),
                        shell_mm=round(float(min(shell_gaps)*1000),4))
    # Measure the actual split height on the two ramps as well as on
    # the plateau. Probe the film from outside the solid in both directions.
    gauge=[]
    for lo,hi in [(A,LEFT),(LEFT,RIGHT),(RIGHT,B)]:
        for x in np.linspace(lo,hi,13)[1:-1]:
            top=trees[adhesive].ray_cast(Vector((x,Y0,TOP+.002)),-up,.01)[0]
            base=trees[adhesive].ray_cast(Vector((x,Y0,FLOOR-.002)),up,.01)[0]
            assert top and base
            gauge.append(top.z-base.z-depth(x))
    report['film_height']=bounds(gauge)
    report['gauges']=gauges
    report['relief_mm']=outside
    # Confirm the channel beneath the adhesive film clears the shoe everywhere.
    film_gaps=[]
    for x in np.linspace(LEFT,X+P['shoe_size'][0]/2-.001,25):
        p=(x,Y0,FLOOR)
        top=trees[adhesive].ray_cast(Vector(p)-.001*up,up,.005)[0]
        bot=probe(shoe,p,-up,.004)
        assert top
        film_gaps.append(top.z-bot.z)
    assert min(film_gaps)>BREAK+PAD_RELIEF-1e-6
    report['film_channel_mm']=round(float(min(film_gaps)*1000),4)
    axis=Vector((.074,0,.009)).normalized()
    end=Vector((-.271,Y,Z))
    assert np.min((solids[shoe]-end)@axis)>-1e-6
    assert np.max((solids['Cassette bracket']-end)@axis)<1e-6
    for n,d in [(shoe,axis),('Cassette bracket',-axis)]:
        assert (probe(n,end,d)-end).length<1e-6
    # Verify every vertex on the Cassette bracket end plane lands on the flat
    # inclined shoe face (not on the relieved top bevel).
    br_pts=solids['Cassette bracket'].reshape(-1,3)
    br_end=br_pts[np.abs((br_pts-np.array(end))@np.array(axis))<.0005]
    assert len(br_end)>=16
    for pt in br_end:
        assert (probe(shoe,tuple(pt),axis)-Vector(pt)).length<1e-6
    report['bracket_end_verts']=int(len(br_end))
    report['tap_roof_mm']=[]
    report['anchor_fit']=[]
    for i,x in enumerate(SCREWS):
        thread=trees['stratos_anchor_'+str(i)]
        gaps=[]
        for t in np.arange(144)*np.pi/72:
            p=Vector((x,Y,BASE+.010))
            direction=Vector((np.cos(t),np.sin(t),0))
            gaps.append(trees[shoe].ray_cast(p,direction,.008)[3]-thread.ray_cast(p,direction,.008)[3])
        assert min(gaps)>.00009
        report['anchor_fit'].append(round(float(min(gaps)*1000),4))
    for x in SCREWS:
        # Measure minimum roof above the tapped bore across its center and rim.
        roofs=[]
        for r,t in [(0,0),*((P['tap_radius']-.0002,a) for a in np.linspace(0,2*np.pi,16,endpoint=False))]:
            px,py=x+r*np.cos(t),Y+r*np.sin(t)
            bottom=trees[shoe].ray_cast(Vector((px,py,BASE+P['tap_depth']-.003)),up,.006)[0]
            roof=trees[shoe].ray_cast(Vector((px,py,FLOOR+.002)),-up,.01)[0]
            assert bottom and roof
            roofs.append(roof.z-bottom.z)
        assert min(roofs)>.01
        report['tap_roof_mm'].append(round(float(min(roofs)*1000),4))
    report['tube_x_mm']=round(float((min(solids[n][:,:,0].min() for n in added-{shoe})-
                                     solids['Cassette bracket'][:,:,0].max())*1000),4)
    assert report['tube_x_mm']>4
    report['recess_mm']=round(float((solids[adhesive][:,:,2].min()-FLOOR)*1000),4)
    assert abs(report['recess_mm']-1000*BREAK)<.001
    # Cover slides on bench with the stepped shoe retained in obstacles, after
    # removing the primary, ties, clamps and external disconnects.
    external=set(solids)-transfer-saddle-rails-added
    detached={n for n in external if n.startswith(('Fixed lug','Dog lug','Fixed dog','Front dog',
              'Sliding dog','CV '))}|{'primary','gearbox','Cooling run'}
    packs={}
    for tag in ('fore','aft'):
        names={n for n in transfer if sc.objects[n]['role'].endswith('_'+tag)}
        names.update(n for n in rails|added if n.endswith('_'+tag))
        packs[tag]={n:solids[n] for n in sorted(names)}
    report['packs']={}
    for tag,other,d in [('fore','aft',-1),('aft','fore',1)]:
        obstacles=(external-detached)|{shoe}|set(packs[other])|{n for n in transfer if sc.objects[n]['role']=='rotor'}
        hits=sweep(np.concatenate(list(packs[tag].values())),{n:solids[n] for n in obstacles},d,.09,.000002)
        assert not hits,hits
        report['packs'][tag]=dict(count=len(packs[tag]),hits=hits,removed=sorted(detached))
    # With the primary absent, repeat the indexed counterhold and socket checks.
    after={n:v for n,v in solids.items() if n!='primary'}
    report['tools']=measure(after,{k:triangles(o,g) for k,o in tools.items()})
    # Reorient Z into the sweep axis. Include the step and both extensions.
    def drop(name,targets,travel,start=0.):
        return sweep(solids[name][:,:,[0,2,1]],{n:solids[n][:,:,[0,2,1]] for n in targets},-1,travel,start)
    report['drop']={}
    fork='stratos_fork'
    fixed=set(solids)-saddle
    for i in range(2):
        anchor='stratos_anchor_'+str(i)
        ring='stratos_ring_'+str(i)
        report['drop'][anchor]=drop(anchor,fixed|{fork,ring},.07,.000002)
        report['drop'][ring]=drop(ring,fixed|{fork},.07,.000002)
    report['drop'][fork]=drop(fork,fixed,.22,.000002)
    assert not any(report['drop'].values()),report['drop']
    # A deliberately raised fork must strike the pocket floor at the bridge.
    intruder=solids[fork][:,:,[0,2,1]]+[0,.001,0]
    assert sweep(intruder,{shoe:solids[shoe][:,:,[0,2,1]]},-1,.01)=={shoe:0.}
    report['intrusion_detected']=True
    return sc


def render(sc,log):
    parts={}
    for o in sc.objects:
        o.hide_render=True
        if o.name.startswith('stratos_') or o.name in ('Cassette bracket','CV housing','CV register'):
            parts[o]=o.location.copy()
    lights,cam=studio(sc,Vector((X,Y0,FLOOR)))
    sc.cycles.samples=8
    views=dict(installed=((.53,-1,-.38),.376,-.185,.481),
               profile=((0,-1,0),.224,-.199,.443),
               split=((-1,-.48,.61),.259,-.198,.455),
               raking=((-1,-.48,.61),.259,-.198,.455),
               seat=((.45,-1,.86),.242,-.198,.444),
               underside=((.4,-.54,-1),.266,-.198,.439),
               exploded=((.47,-1,.58),.328,-.20,.441),
               section=((1,0,0),.124,-.18,.451))
    for title,(direction,width,x,z) in views.items():
        for o,base in parts.items():
            n=o.name
            o.location=base
            single=n.startswith(('stratos_return','stratos_stepped'))
            o.hide_render=not single and title not in ('installed','profile','exploded')
            if title=='profile':
                o.hide_render=not single and n not in ('Cassette bracket','stratos_shell_aft','stratos_bond')
            if title=='exploded':
                o.hide_render=not single and not n.startswith(('stratos_fork','stratos_anchor','stratos_ring'))
                if n.startswith('stratos_return'): o.location.z+=.044
                if n.startswith(('stratos_fork','stratos_anchor','stratos_ring')): o.location.z-=.042
            if title in ('seat','split','raking','exploded'):
                if n.endswith('return_fore'): o.location.y-=.018
                if n.endswith('return_aft'): o.location.y+=.018
                if n.startswith('stratos_return') and title=='seat': o.location.z+=.038
        for i,(o,p) in enumerate(lights):
            o.data.energy=p*([.1,2.4,.15,1][i] if title=='raking' else 1)
        cam.location=Vector((x,Y0,z))+Vector(direction)
        cam.rotation_euler=(-Vector(direction)).to_track_quat('-Z','Y').to_euler()
        cam.data.ortho_scale=width
        sc.render.filepath=str(work/(title+'.png'))
        bpy.ops.render.render(write_still=True)
        print(title,file=log,flush=True)



if __name__=='__main__':
    assert bpy.app.background and __debug__ and '--collar' in sys.argv
    with (work/'run.log').open('w',encoding='utf8') as log:
        try:
            before=inputs()
            report=build()
            report['inputs']=before
            print(report,file=log,flush=True)
            scene=inspect(report)
            (work/'return.json').write_text(json.dumps(report,indent=2)+'\n')
            if '--render' in sys.argv: render(scene,log)
            assert before==inputs()
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
