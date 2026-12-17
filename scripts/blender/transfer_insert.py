"""Build the separate transfer subassembly from the verified master in background Blender."""
import bpy, bmesh, sys, json, hashlib, traceback
from math import sin, cos, pi, tau, hypot
from pathlib import Path
from mathutils import Vector

root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(Path(__file__).parent))
sys.path.insert(0,str(root/'scripts/automation'))
from transfer import S,D,H,Y,N,AXES,R,MODULE,ROOT,layout,profile,calculate,np
from transfer_case import split_shape,make_shell
work = root/'builds/transfer'
work.mkdir(exist_ok=True)
editable = work/'STRATOS_TRANSFER_SOURCE.blend'
product = work/'STRATOS_TRANSFER.blend'
rows = list(layout(S))
half = S['face']/2
outside = S['outer_station']
relief = half-S['tip_relief_axial']
tip = R+MODULE
mat_names = ('01  /  Ground steel','02  /  Web','03  /  Cut flank','04  /  Bronze seal',
          '05  /  Billet carrier','06  /  Oxide','07  /  Satin casting')
colors = [(.43,.48,.52),(.095,.12,.15),(.31,.36,.4),(.73,.24,.048),
          (.052,.205,.239),(.018,.025,.033),(.095,.185,.21)]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def measure_case():
    # Bound every tooth orientation by circular disks at the axial profile breaks.
    # Each evaluated face defines a conservative interior halfspace.
    case = bpy.data.objects['transfer'].evaluated_get(bpy.context.evaluated_depsgraph_get())
    planes = [(p.normal.copy(),p.normal.dot(p.center)) for p in case.data.polygons]
    assert len(planes)>6 and all(abs(v-1)<1e-6 for v in case.scale)
    def gap(width,radius):
        return min(d-n.dot(Vector((x,Y,z))-case.location)
                   -abs(n.y)*width-radius*hypot(n.x,n.z)-D['wall']
                   for n,d in planes for x,z in AXES)
    after = min(gap(relief,tip),gap(half,tip-S['tip_relief_radial']))
    reserve = after*1000-calculate()['stack_mm']
    assert reserve>.25,reserve
    return dict(planes=len(planes),tangent_inset_mm=round(case.modifiers['Edge radius'].width*1000,4),
                square_mm=round(gap(half,tip)*1000,4),
                relieved_mm=round(after*1000,4),after_stack_mm=round(reserve,4))


def material(name,rgb):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*rgb,1)
    m.use_nodes = True
    p = m.node_tree.nodes.get('Principled BSDF').inputs
    p['Base Color'].default_value = (*rgb,1)
    p['Metallic'].default_value = .79 if name!=mat_names[5] else .12
    p['Roughness'].default_value = .23 if name in mat_names[:1]+mat_names[2:4] else .35
    if name==mat_names[6]:
        p['Roughness'].default_value=.58
        p['Metallic'].default_value=.54
    return m


def rings(a,role,section,slot):
    """Sweep an axial profile. A negative radius selects the toothed contour.
    Every strip advances strictly along V. The seam at U=0/1 splits each loop.
    """
    polar = profile(S)
    angles = polar[:,0]
    start = angles[0]
    verts,faces,uvs,indices = [],[],[],[]
    loops = []
    # Each shaft and its six stationary parts share a third of one atlas.
    lower,upper = [(0,.585),(.585,.655),(.655,.717),(.717,.752),
                   (.752,.822),(.822,.884),(.884,.919),(.919,.959),(.959,1)][slot]
    scale = (upper-lower-.006)/3
    base = (a['index']+lower+.003)/3
    weights = []
    for (y,r,_),(yy,rr,_) in zip(section,section[1:]+section[:1]):
        weights.append(max(.003,hypot(y-yy,abs(r)-abs(rr))))
    if section[0][1]==0:
        weights[-1]=0
    v = base
    for (y,r,mi),length in zip(section,weights):
        if r<0:
            # Relief tapers to zero below the last 2 mm of tooth height.
            radii = np.minimum(polar[:,1],-r)
            pairs = zip(angles,radii)
        elif role=='rotor' and r==a['pocket']+.007:
            # Keep each flank radial through the front face. Reduce only
            # between circular rings, where the strip cannot cross a tooth.
            pairs = [(angle,r) for angle in angles]
        else:
            count = (2 if role.startswith('thrust') else 3)*N
            if r==0: count=1
            pairs = [(start+j*tau/count,r) for j in range(count)]
        ring = []
        for angle,radius in pairs:
            ring.append((len(verts),(angle-start)/tau))
            verts.append((radius*cos(angle),y,radius*sin(angle)))
        loops.append((ring,v,mi))
        v += length*scale/sum(weights)
    def triangle(points,mi):
        faces.append([p[0] for p in points])
        uvs.append([(.004+.636*u,y) for _,u,y in points])
        indices.append(mi)
    for k,(A,y,mi) in enumerate(loops):
        B,z,_ = loops[(k+1)%len(loops)]
        if k==len(loops)-1: z=base+scale
        if len(A)==len(B)==1: continue
        def at(ring,j,v):
            index,u = ring[j%len(ring)]
            return (index,1. if j==len(ring) else u,v)
        if min(len(A),len(B))==1:
            edge,pole,ev,pv = (B,A,z,y) if len(A)==1 else (A,B,y,z)
            for i in range(len(edge)):
                triangle([at(edge,i,ev),at(edge,i+1,ev),(pole[0][0],(i+.5)/len(edge),pv)],mi)
            continue
        # Merge polar event sequences to reduce the 462-point rim to a 66-point hub.
        i=j=0
        while i<len(A) or j<len(B):
            p,q = at(A,i,y),at(B,j,z)
            if j==len(B) or (i<len(A) and at(A,i+1,y)[1]<=at(B,j+1,z)[1]):
                i+=1
                triangle([p,q,at(A,i,y)],mi)
            else:
                j+=1
                triangle([p,q,at(B,j,z)],mi)
    name = 'stratos_'+a['name']+'_'+role
    m = bpy.data.meshes.new(name)
    m.from_pydata(verts,[],faces)
    m.update()
    uv = m.uv_layers.new(name='Transfer')
    for mat in materials[:6]: m.materials.append(mat)
    for p,coords,idx in zip(m.polygons,uvs,indices):
        p.material_index = idx
        for loop,co in zip(p.loop_indices,coords): uv.data[loop].uv = co
    bm = bmesh.new()
    bm.from_mesh(m)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    for edge in bm.edges:
        edge.smooth = edge.calc_face_angle(0)<.24
    for f in bm.faces: f.smooth=True
    bm.to_mesh(m)
    bm.free()
    m.update()
    ob = bpy.data.objects.new(name,m)
    collection.objects.link(ob)
    x,z = AXES[a['index']]
    ob.location = (x,Y,z)
    ob.rotation_euler.y = -a['phase']
    ob['role'] = role
    ob['support'] = a['key']
    ob['atlas_slot'] = slot
    ob['station'] = a['index']
    if role=='rotor':
        ob['teeth'] = N
        ob['relative_speed'] = -1 if a['index']==1 else 1
        ob['pressure_angle_deg'] = S['pressure_deg']
    return ob


def assembly(a):
    s,p,j,b = a['seat'],a['pocket'],a['web'],a['bore']
    start,end = a['start'],a['end']
    section = [(start,b,1)]
    if a['index']==2:
        # Keep the existing dog and rear interfaces outside the bearing seats.
        neck = D['transfer']['journal_OD']/2
        section += [(start,neck,0),(-a['wall'],neck,1),(-a['wall'],s,0)]
    else:
        section += [(start,s-.001,0),(start+.001,s,0)]
    section += [(-j,s,1),(-j,p,2),(-half+.001,p,0),(-half,p+.001,1),
                (-half,p+.007,1),
                (-half,-(tip-S['tip_relief_radial']),0),(-relief,-tip,2),
                (relief,-tip,0),(half,-(tip-S['tip_relief_radial']),1),
                (half,p+.007,1),(half,p+.001,0),(half-.001,p,2),
                (j,p,1),(j,s,0)]
    if a['index'] in (0,2):
        land = a['hub'] if a['index']==0 else neck
        section += [(a['wall'],s,1),(a['wall'],land,0),(end,land,1)]
    else:
        section += [(end-.001,s,0),(end,s-.001,1)]
    section.append((end,b,5))
    rings(a,'rotor',section,0)
    for side,tag,k in [(-1,'fore',1),(1,'aft',4)]:
        def part(role,profile,slot):
            rings(a,role+'_'+tag,[(side*y,r,m) for y,r,m in profile],k+slot)
        t,u,v,w = a['shoulder'],a['od'],a['boss'],a['wall']
        e = outside+D['seal_width']
        h = a['seal']
        # Circumscribe the journal even when polygon flats face moving vertices.
        q=a['proxy']
        # Spend the buried bearing-envelope bevel on the visible seal lip.
        part('bearing',[(t,q,0),(t,u,2),(outside,u,0),(outside,q,5)],0)
        from joints import REINFORCEMENT
        flare=S['idler_flare'] if a['index']==1 else REINFORCEMENT['outer_flare']
        rear=[(flare['start'],v,4),(w,flare['foot_radius'],4)]
        part('carrier',[(t,u,4),(t,v-.001,0),(t+.001,v,4),
                        *rear,(w,h,5),(outside,h,4),(outside,u,4)],1)
        part('seal',[(outside,q,5),(outside,h,5),(e,h,3),(e,h-.002,5),(e,q,5)],2)
        if a['index']==1:
            d=S['idler_thrust']
            inside,outside_r=d['inner'],d['outer']
            c,mid,g=d['chamfer'],d['groove_radius'],d['groove_half_width']
            face=end+d['float_each']
            washer=[(w,inside,3),(face+c,inside,0),(face,inside+c,3),
                    (face,mid-g,5),(face+d['groove_depth'],mid,5),(face,mid+g,3),
                    (face,outside_r-c,0),(face+c,outside_r,3),(w,outside_r,3)]
            part('thrust',washer,(7 if side<0 else 8)-k)


def access():
    """Probe the 100 mm forward removal path against actual master obstacles."""
    from joints import J, DEPTH, locations
    from mathutils.bvhtree import BVHTree
    deps=bpy.context.evaluated_depsgraph_get()
    trees={}
    obstacles={}
    for o in bpy.context.scene.objects:
        if o.name=='transfer' or o.type not in ('CURVE','MESH'): continue
        dog=o.name.startswith(('Fixed lug','Dog lug','Fixed dog','Front dog','Sliding dog'))
        if not dog and not any(c.name[:2] in ('20','21','22','23','24','25','26') for c in o.users_collection): continue
        ob=o.evaluated_get(deps)
        ys=[(ob.matrix_world@Vector(v)).y for v in ob.bound_box]
        if min(ys)>Y+.021 or max(ys)<Y-DEPTH-.171: continue
        m=ob.to_mesh()
        if m.polygons:
            m.calc_loop_triangles()
            points=np.array([ob.matrix_world@v.co for v in m.vertices])
            obstacles[o.name]=points[[tuple(t.vertices) for t in m.loop_triangles]]
            trees[o.name]=BVHTree.FromPolygons([ob.matrix_world@v.co for v in m.vertices],
                                             [tuple(f.vertices) for f in m.polygons])
        ob.to_mesh_clear()
    report=[]
    for x,z in locations():
        count=0
        hits={}
        samples=[(0,0)]+[(r*cos(a),r*sin(a)) for r in (.004,J['head_radius']+.0005)
                          for a in np.arange(24)*tau/24]
        for dx,dz in samples:
            origin=Vector((x+dx,Y-DEPTH+.0005,z+dz))
            blocked=False
            for key,tree in trees.items():
                if tree.ray_cast(origin,Vector((0,-1,0)),.1005)[0] is not None:
                    hits[key]=hits.get(key,0)+1
                    blocked=True
            count+=int(blocked)
        report.append(dict(blocked=count,hits=hits))
    return report,obstacles


def withdrawal(obstacles):
    from joints import J, DEPTH, locations
    from withdrawal import cylinder,stroke
    face=Y-DEPTH
    tools=[]
    for x,z in locations():
        # Include the complete installed screw, 90 mm withdrawal and a
        # coaxial 80 mm long 24 mm OD extension outside the face.
        def hits(low,high,r):
            return sorted(key for key,tris in obstacles.items() if cylinder(tris,x,z,low,high,r))
        tools.append(dict(screw=hits(face-.09,face+J['length']+J['recess'],J['head_radius']+.0005),
                          driver=hits(face-.17,face+.0005,.012)))
    bpy.context.view_layer.update()
    parts=[]
    for ob in bpy.context.scene.objects:
        if not ob['role'].endswith('_fore'): continue
        coords=np.array([ob.matrix_world@v.co for v in ob.data.vertices])
        parts.append(coords[[tuple(f.vertices) for f in ob.data.polygons]])
    moving=np.concatenate(parts)
    # Omit the primary unit and its integral input. Include the separate dog.
    a,b=moving.min(axis=(0,1))-[0,.09,0],moving.max(axis=(0,1))
    hits={}
    for key,tris in obstacles.items():
        if key=='primary': continue
        if np.any(tris.max(axis=(0,1))<a) or np.any(tris.min(axis=(0,1))>b): continue
        hit=stroke(moving,tris,.09)
        if hit is not None: hits[key]=hit
    return dict(tools=tools,fore_parts=len(parts),fore_triangles=len(moving),
                obstacles=sorted(obstacles),stroke_mm=90,first_contact_mm=hits)


def master_interface():
    # Measure the original unchamfered layout rings and gearbox front plane.
    def coords(name):
        ob=bpy.data.objects[name]
        return np.array([ob.matrix_world@v.co for v in ob.data.vertices])
    sleeve=coords('Hollow output sleeve')
    face=coords('gearbox')[:,1].min()
    radius=np.linalg.norm(sleeve[:,[0,2]]-AXES[0],axis=1)
    assert abs(face-H['rear_output'][1])<1e-6
    bounds=[2*radius.min(),2*radius.max(),sleeve[:,1].max()-face]
    assert np.allclose(bounds,[D['return_bore'],D['return_OD'],D['return_engagement']],atol=1e-6)
    return dict(front_mm=round(float(face*1000),3),bore_od_depth_mm=[round(float(v*1000),3) for v in bounds])


def save(path):
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)


def build():
    global materials,collection
    assert bpy.app.background and __debug__
    stage='--stage' in sys.argv
    expected=root/('builds' if stage else 'blender/master')/'STRATOS_MASTER.blend'
    assert Path(bpy.data.filepath).resolve()==expected.resolve()
    master = sha(bpy.data.filepath)
    report=root/('builds/check.json' if stage else 'tests/validation/blockout.json')
    assert master==json.loads(report.read_text())['master_sha256']
    info = dict(master=master,case=measure_case(),calculation=calculate(),blender=bpy.app.version_string)
    info['gearbox']=master_interface()
    info['access'],obstacles=access()
    case = bpy.data.objects['transfer'].evaluated_get(bpy.context.evaluated_depsgraph_get())
    core=np.array(case.dimensions)/2-case.modifiers['Edge radius'].width
    planes=[(p.normal.copy(),p.normal.dot(p.center)) for p in case.data.polygons]
    # Densify only the unsaved background copy.
    bpy.data.objects['transfer'].modifiers['Edge radius'].segments=5
    bpy.context.view_layer.update()
    case=bpy.data.objects['transfer'].evaluated_get(bpy.context.evaluated_depsgraph_get())
    shapes = {side:split_shape(case,side,D['wall'],core,planes) for side in (-1,1)}
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = 'STRATOS / Transfer insert'
    scene.unit_settings.system='METRIC'
    scene['master_sha256']=master
    materials=[material(name,c) for name,c in zip(mat_names,colors)]
    shell=bpy.data.collections.new('Housing / show for closed case')
    scene.collection.children.link(shell)
    make_shell(shapes,shell,materials,H['transfer']['center'],AXES,rows,rows[0]['wall']+D['wall'],core)
    from transfer_joints import hardware
    ties=bpy.data.collections.new('Split posts / M8 recessed ties')
    scene.collection.children.link(ties)
    hardware(ties,materials)
    for a in rows:
        collection = bpy.data.collections.new(a['name'].title()+' / '+a['key'])
        scene.collection.children.link(collection)
        assembly(a)
    info['withdrawal']=withdrawal(obstacles)
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            view=area.spaces.active.region_3d
            view.view_location=Vector(H['transfer']['center'])
            view.view_distance=.81
            view.view_rotation=Vector((-.38,1,-.47)).to_track_quat('-Z','Y')
            area.spaces.active.shading.color_type='MATERIAL'
            area.spaces.active.overlay.show_overlays=False
    for key in ['vehicle_spec.json','hardpoints.json','powertrain/transfer.json','powertrain/joints.json']:
        bpy.data.texts.new(Path(key).name).write((root/'engineering'/key).read_text())
    scene['turn_radians']=0.0
    for ob in scene.objects:
        if ob['role']!='rotor': continue
        driver=ob.driver_add('rotation_euler',1).driver
        var=driver.variables.new()
        var.name='turn'
        var.targets[0].id_type='SCENE'
        var.targets[0].id=scene
        var.targets[0].data_path='["turn_radians"]'
        driver.expression=f"{ob.rotation_euler.y} + {ob['relative_speed']}*turn"
    save(editable)
    info['source']=sha(editable)
    # Keep only editable geometry and input snapshots in source. The production copy
    # stores the final split normals and atlas, stripped of the engineering texts.
    for t in list(bpy.data.texts): bpy.data.texts.remove(t)
    for ob in bpy.data.objects:
        if ob.animation_data: ob.animation_data_clear()
        ob['source_sha256']=info['source']
        mesh=ob.data
        if not mesh.has_custom_normals:
            mesh.normals_split_custom_set([c.vector.copy() for c in mesh.corner_normals])
    save(product)
    info['product']=sha(product)
    (work/'build.json').write_text(json.dumps(info,indent=2)+'\n')


if __name__=='__main__':
    with (work/'build.log').open('w') as log:
        try:
            build()
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
