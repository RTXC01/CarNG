"""Split the evaluated master envelope and offset the walls inwards."""
import bpy,bmesh
import numpy as np
from mathutils import Vector
from math import radians
from transfer import D


def split_shape(case,side,wall,core,planes):
    bm=bmesh.new()
    bm.from_mesh(case.data)
    bmesh.ops.bisect_plane(bm,geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
        dist=1e-7,plane_co=(0,0,0),plane_no=(0,side,0),clear_inner=True)
    bm.normal_update()
    bm.verts.index_update()
    outer,inner=[],[]
    # Intersect radial lines with the original 98 support planes. The
    # additional arc samples stay inside the original corner envelope.
    for v in bm.verts:
        anchor=Vector(np.clip(v.co,-core,core))
        n=(v.co-anchor).normalized()
        def distance(inset):
            return min((d-normal.dot(anchor)-inset)/normal.dot(n)
                       for normal,d in planes if normal.dot(n)>1e-5)
        # Round off the ridge vertices, leaving tangent planes unchanged.
        blend=1-max(map(abs,n))
        trim=.0006*blend
        outer.append(tuple(anchor+n*(distance(0)-trim)))
        # Move the tangent stations too: the offset of a faceted corner
        # meets the panel short of the exterior's tangent point. Keeping
        # that point fixed would thicken the entire planar end wall.
        for i in range(3):
            if abs(n[i])<1e-5 and abs(anchor[i])>1e-5:
                anchor[i]-=np.sign(anchor[i])*.002
        inner.append(tuple(anchor+n*(distance(wall)-trim)))
    n=len(outer)
    outside=[tuple(v.index for v in f.verts) for f in bm.faces]
    inside=[tuple(i+n for i in reversed(f)) for f in outside]
    rim=[(i,j,j+n,i+n) for e in bm.edges if e.is_boundary for i,j in [tuple(v.index for v in e.verts)]]
    bm.free()
    return outer+inner,outside+inside+rim


def make_shell(shapes,collection,mats,center,axes,rows,wall,core):
    for side,tag in [(-1,'fore'),(1,'aft')]:
        name='stratos_shell_'+tag
        mesh=bpy.data.meshes.new(name)
        points,faces=shapes[side]
        mesh.from_pydata(points,[],faces)
        mesh.update()
        bm=bmesh.new()
        bm.from_mesh(mesh)
        bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
        bm.to_mesh(mesh)
        bm.free()
        ob=bpy.data.objects.new(name,mesh)
        collection.objects.link(ob)
        ob.location=center
        ob['role']='shell_'+tag
        for mat in mats: mesh.materials.append(mat)
        for f in mesh.polygons: f.material_index=4
        for i in (0,2):
            x,z=axes[i]
            radius=rows[i]['seat']+.002
            if i==0 and side==-1:
                # The input alone traverses the front wall, inside the sleeve.
                radius=rows[i]['bore']-.001
            bpy.ops.mesh.primitive_cylinder_add(vertices=48,radius=radius,depth=.16,
                location=(x,center[1],z),rotation=(radians(90),0,0))
            tool=bpy.context.object
            tool.data.materials.append(mats[4])
            mod=ob.modifiers.new('Shaft aperture','BOOLEAN')
            mod.operation='DIFFERENCE'
            mod.solver='EXACT'
            mod.object=tool
            bpy.context.view_layer.objects.active=ob
            bpy.ops.object.modifier_apply(modifier=mod.name)
            bpy.data.objects.remove(tool,do_unlink=True)
        assert all(ob.data.materials)
        bm=bmesh.new()
        bm.from_mesh(ob.data)
        # Chamfer only the exposed lip and the outer aperture circles.
        edges=[e for e in bm.edges if e.calc_face_angle(0)>1 and
               all(abs(v.co.y)<1e-6 or abs(v.co.y)>wall-.00001 for v in e.verts)]
        bmesh.ops.bevel(bm,geom=edges,offset=.00085,segments=1,affect='EDGES',material=0)
        if side<0:
            from transfer_joints import machine
            bm.to_mesh(ob.data)
            bm.free()
            machine(ob,collection)
            bm=bmesh.new()
            bm.from_mesh(ob.data)
        bmesh.ops.triangulate(bm,faces=list(bm.faces))
        bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
        bm.normal_update()
        assert all(e.is_manifold for e in bm.edges)
        # Boolean and bevel operations can emit the same surface in a
        # different face order. Canonicalize before UV island generation.
        points=sorted(tuple(v.co) for v in bm.verts)
        ids={point:i for i,point in enumerate(points)}
        assert len(ids)==len(points)
        def cycle(face):
            t=tuple(ids[tuple(v.co)] for v in face.verts)
            return min(t[i:]+t[:i] for i in range(3))
        ordered=sorted((cycle(f),f.material_index) for f in bm.faces)
        bm.free()
        ob.data.clear_geometry()
        ob.data.from_pydata(points,[],[f for f,idx in ordered])
        ob.data.update()
        for face,(_,idx) in zip(ob.data.polygons,ordered):
            face.material_index=idx
            face.use_smooth=True
        bm=bmesh.new()
        bm.from_mesh(ob.data)
        for e in bm.edges: e.smooth=e.calc_face_angle(0)<.65
        bm.to_mesh(ob.data)
        bm.free()
        ob.data.update()
        bpy.ops.object.select_all(action='DESELECT')
        ob.select_set(True)
        bpy.context.view_layer.objects.active=ob
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bpy.ops.uv.smart_project(angle_limit=radians(35),island_margin=.005,scale_to_bounds=True)
        bpy.ops.object.mode_set(mode='OBJECT')
        layer=ob.data.uv_layers.active
        layer.name='Transfer'
        for c in layer.data:
            c.uv=(.753+.243*c.uv.x,(.004 if side<0 else .504)+.492*c.uv.y)
        # Use the rounded box's analytic normal field instead of interpolating
        # normals across the long triangles around each aperture.
        mesh=ob.data
        normals=[c.vector.copy() for c in mesh.corner_normals]
        for f in mesh.polygons:
            outward=f.center-Vector(np.clip(f.center,-core,core))
            if f.material_index==4 and f.normal.dot(outward)<-.028:
                f.material_index=6
            for i in f.loop_indices:
                v=mesh.vertices[mesh.loops[i].vertex_index].co
                n=(v-Vector(np.clip(v,-core,core))).normalized()
                alignment=f.normal.dot(n)
                if abs(alignment)>.9:
                    normals[i]=n if alignment>0 else -n
            # Keep long coplanar triangles around every machined opening
            # exactly parallel to the panel, including inner tangent rows.
            if abs(f.normal.y)>.999999 and all(abs(abs(mesh.vertices[j].co.y)-y)<1e-6
                    for y in [wall if abs(f.center.y)>wall-D['wall']/2 else wall-D['wall']] for j in f.vertices):
                for i in f.loop_indices: normals[i]=Vector((0,1 if f.normal.y>0 else -1,0))
        mesh.normals_split_custom_set(normals)
        ob.select_set(False)
        ob.hide_set(True)
