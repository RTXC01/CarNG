"""Machine the flat forward panel and build the split post hardware."""
import bpy, bmesh
from math import cos, sin, tau, pi
from joints import J, DEPTH, LAND, CENTER, locations, fit, np


def turn(collection, name, x, z, section, strip=None, mats=None):
    """Turn a polygon section. Negative radius is a hex apothem."""
    n=J['facets']
    verts,faces,uvs,slots=[],[],[],[]
    loops=[]
    for y,r,_ in section:
        ring=[]
        for i in range(n if r else 1):
            t=tau*i/n
            a=r if r>=0 else -r/cos(t%(pi/3)-pi/6)
            ring.append(len(verts))
            verts.append((a*cos(t),y,a*sin(t)))
        loops.append(ring)
    for k,A in enumerate(loops):
        B=loops[(k+1)%len(loops)]
        if len(A)==len(B)==1: continue
        def coord(i,j):
            return (.647+.1*i/n,(strip+.06+.88*j/len(loops))/24)
        for i in range(n):
            corners=[(A,i,k),(A,i+1,k),(B,i+1,k+1),(B,i,k+1)]
            if len(A)==1: corners.pop(0)
            if len(B)==1: corners.pop(-1)
            faces.append([ring[p%len(ring)] for ring,p,_ in corners])
            if strip is not None: uvs.append([coord(p,q) for _,p,q in corners])
            slots.append(section[k][2])
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata(verts,[],faces)
    mesh.update()
    if mats:
        layer=mesh.uv_layers.new(name='Transfer')
        for mat in mats: mesh.materials.append(mat)
        for f,idx,uv in zip(mesh.polygons,slots,uvs):
            f.material_index=idx
            for loop,p in zip(f.loop_indices,uv): layer.data[loop].uv=p
    bm=bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    if mats:
        for e in bm.edges: e.smooth=e.calc_face_angle(0)<.42
        for f in bm.faces: f.smooth=True
        bmesh.ops.triangulate(bm,faces=list(bm.faces),quad_method='FIXED')
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    ob=bpy.data.objects.new(name,mesh)
    collection.objects.link(ob)
    ob.location=(x,CENTER[1],z)
    return ob


def machine(ob,collection):
    # Cut the countersinks before triangulating the large flat panel.
    a=J['head_radius']+J['recess']
    q=J['clear_radius']
    for x,z in locations():
        tool=turn(collection,'Seat',x,z,[(-DEPTH-.001,0,0),(-DEPTH-.001,a+.001,0),
            (-DEPTH+a-q,q,0),(-LAND+.001,q,0),(-LAND+.001,0,0)])
        tool.data.materials.append(ob.data.materials[0])
        mod=ob.modifiers.new('Countersink','BOOLEAN')
        mod.operation='DIFFERENCE'
        mod.solver='EXACT'
        mod.object=tool
        bpy.context.view_layer.objects.active=ob
        bpy.ops.object.modifier_apply(modifier=mod.name)
        bpy.data.objects.remove(tool,do_unlink=True)


def hardware(collection,mats):
    params=fit()
    assert len(params['sites_mm'])==8
    b,q,t,h,r,c=(J[k+'_radius'] for k in ('boss','clear','thread','head','shank','relief'))
    f=-DEPTH+J['recess']
    end=f+J['length']
    socket=-J['socket_flats']/2
    for i,(x,z) in enumerate(locations()):
        sections={
            'post_fore':[(-LAND,q,5),(-LAND,b,4),(-.001,b,0),(-.00055,b,4),
                         (0,b-.00055,0),(0,q,5)],
            'post_aft':[(0,t,0),(0,b-.00055,4),(.00055,b,4),(LAND-.002,b,0),
                        (LAND-.0015,b,4),(LAND,b,4),(LAND,c,5),
                        (J['tapped_depth'],c,5),(J['tapped_depth'],t,5)],
            'screw':[(f+J['socket_depth'],0,5),(f+J['socket_depth'],socket,1),
                     (f+.00028,socket,0),(f,socket-.00028,1),(f,h-.0012,3),
                     (f,h-.00082,1),(f,h,0),(f+h-r,r,0),(end-.00065,r,2),
                     (end,r-.00065,1),(end,0,1)]}
        for k,(role,section) in enumerate(sections.items()):
            o=turn(collection,f'stratos_{role}_{i+1:02}',x,z,section,i*3+k,mats)
            o['role']=role
            o['tie']=i
