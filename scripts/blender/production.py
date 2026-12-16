"""Bake only the forward cell into a separate UV-mapped part in a disposable process."""
from pathlib import Path
import bpy,bmesh,json,hashlib,traceback,math
from mathutils import Vector
root=Path(__file__).resolve().parents[2]
stage=root/'builds'
master=Path(bpy.data.filepath)
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def bake():
    assert bpy.app.background and master.resolve()==(stage/'STRATOS_MASTER.blend').resolve()
    scene=bpy.context.scene
    targets=list(next(c for c in scene.collection.children if c.name.startswith('25 ')).objects)
    assert len(targets)>20
    # Lower the bevel density before converting the editable objects.
    bpy.ops.object.select_all(action='DESELECT')
    for o in targets:
        o.select_set(True)
        for mod in o.modifiers:
            if mod.type=='BEVEL': mod.segments=3 if o.name=='Cell can' else 1
        if o.type=='CURVE': o.data.bevel_resolution=1
    bpy.context.view_layer.objects.active=scene.objects['Cell can']
    bpy.ops.object.convert(target='MESH')
    bpy.ops.object.join()
    part=bpy.context.active_object
    part.name=part.data.name='stratos_fuel_cell'
    data=part.data
    bm=bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.000001)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bmesh.ops.triangulate(bm,faces=list(bm.faces))
    assert all(e.is_manifold for e in bm.edges),sum(not e.is_manifold for e in bm.edges)
    assert min(f.calc_area() for f in bm.faces)>1e-11
    bm.to_mesh(data)
    bm.free()
    data.update()
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(62),island_margin=.003,scale_to_bounds=True)
    bpy.ops.object.mode_set(mode='OBJECT')
    uv=data.uv_layers.active
    coords=[tuple(x.uv) for x in uv.data]
    assert len(coords)==3*len(data.polygons)
    assert all(-.00001<=v<=1.00001 for p in coords for v in p)
    def area(t):
        (x,y),(a,b),(c,d)=[coords[i] for i in t.loop_indices]
        return abs((a-x)*(d-y)-(c-x)*(b-y))/2
    areas=list(map(area,data.polygons))
    assert min(areas)>1e-12
    # Triangle separating axes, allowing UV islands to share an edge.
    def separated(a,b):
        for i,(x,y) in enumerate(a):
            u,v=a[i-1]
            axis=(y-v,u-x)
            def projection(t):
                return [px*axis[0]+py*axis[1] for px,py in t]
            A,B=projection(a),projection(b)
            if min(max(A),max(B))-max(min(A),min(B))<=1e-12:return True
        return False
    triangles=[coords[i:i+3] for i in range(0,len(coords),3)]
    ordered=sorted((min(x),max(x),min(y),max(y),i) for i,t in enumerate(triangles) for x,y in [zip(*t)])
    conflicts=[]
    for k,(_,end,lo,hi,i) in enumerate(ordered):
        for start,_,bottom,top,j in ordered[k+1:]:
            if start>=end:break
            if bottom>=hi or lo>=top:continue
            a,b=triangles[i],triangles[j]
            if not (separated(a,b) or separated(b,a)):conflicts.append((i,j))
    assert not conflicts,(len(conflicts),conflicts[:10])
    source=digest(master)
    part['source_sha256']=source
    report=dict(uv_overlaps=len(conflicts),master_sha256=source,triangles=len(areas),vertices=len(data.vertices),uv_area=sum(areas),
                smallest_uv_triangle=min(areas),materials=[m.name for m in data.materials],
                origin_m=list(part.location),source_objects=len(targets))
    out=stage/'STRATOS_CELL.blend'
    # Strip the other collections only from the unsaved, disposable copy.
    for c in list(scene.collection.children):
        if c not in part.users_collection: bpy.data.collections.remove(c)
    for o in list(bpy.data.objects):
        if o!=part: bpy.data.objects.remove(o,do_unlink=True)
    for t in list(bpy.data.texts): bpy.data.texts.remove(t)
    scene.name='STRATOS / Forward cell'
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            view=area.spaces.active.region_3d
            view.view_distance=1.28
            view.view_location=part.location
            view.view_rotation=Vector((-.88,1.34,-.83)).to_track_quat('-Z','Y')
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(out),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(out))
    assert len(bpy.data.objects)==1
    mesh=bpy.data.objects['stratos_fuel_cell'].data
    assert len(mesh.polygons)==report['triangles'] and len(mesh.uv_layers)==1
    report['part_sha256']=digest(out)
    (stage/'production.json').write_text(json.dumps(report,indent=2)+'\n')
with (stage/'production.log').open('w') as log:
    try:
        bake()
        print('OK',file=log)
    except Exception:
        traceback.print_exc(file=log)
        raise
