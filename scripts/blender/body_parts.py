"""Run against STRATOS_EXTERIOR.blend. Export only the new damage meshes."""
import hashlib
import json
import sys
from pathlib import Path
import bpy
import bmesh
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).parent))
import exterior as ex

assert Path(bpy.data.filepath).name == 'STRATOS_EXTERIOR.blend'
out = []


def emit(name, bm, materials):
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for m in materials:
        mesh.materials.append(m)
    obj = bpy.data.objects.new('stratos_bp_' + name, mesh)
    out.append(obj)
    return mesh


def split(src, names, boundary):
    """Classify connected pieces by foremost station, never cut a tube."""
    mesh = bpy.data.objects['stratos_' + src].data
    total = 0
    for keep, name in enumerate(names):
        bm = bmesh.new()
        bm.from_mesh(mesh)
        left = set(bm.verts)
        discard = []
        while left:
            group = [min(left, key=lambda v: v.index)]
            left.remove(group[0])
            for v in group:
                for edge in v.link_edges:
                    w = edge.other_vert(v)
                    if w in left:
                        group.append(w)
                        left.remove(w)
            if (min(v.co.y for v in group) >= boundary) != keep:
                discard.extend(group)
        bmesh.ops.delete(bm, geom=discard, context='VERTS')
        assert len(bm.faces)
        total += len(bm.faces)
        emit(name, bm, mesh.materials)
    assert total == len(mesh.polygons)


split('bumper_R', ('rack', 'rearbar'), 3.9)
for side, sign in [('L', 1), ('R', -1)]:
    split('side_intake_' + side, ('vent_' + side, 'scoop_' + side), 1.6)
    # Recessed carbon returns behind the lower LED pocket and arch/fascia corner seam.
    bm = bmesh.new()
    def pocket(x, z):
        return Vector(ex.fit_flare((sign * (x + .235 * max(0, x - .49)),
                                    -.812 + .157 * ((x - .48) / .54)**2 + .018 * (1.17-z), z)))
    ex.add_slab_bm(bm, [pocket(x, z) for x, z in
                         [(.473, 1.15), (.622, .965), (.754, .967), (.749, 1.09), (.55, 1.15)]],
                   Vector((0, .012, 0)))
    ex.add_slab_bm(bm, [Vector((sign*x, y, z)) for x, y, z in
                         [(.862, -.572, .894), (.948, -.544, .896), (.998, -.532, 1.107),
                          (.925, -.552, 1.08)]], Vector((0, .014, 0)))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    mesh = emit('returns_' + side, bm, [bpy.data.materials['stratos_carbon_composite']])
    uv = mesh.uv_layers.new()
    for loop in mesh.loops:
        p = mesh.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (abs(p.x)*.8, (p.z+p.y*.4)*.85)

# Cut only the belt extrusion and side weatherstrip at the B-pillar.
# The division bars, cowl corners and backlight surround remain on the cab.
def cut(bm, origin, normal, positive):
    res = bmesh.ops.bisect_plane(bm, geom=[*bm.verts,*bm.edges,*bm.faces],
                                 plane_co=origin, plane_no=normal, dist=1e-6,
                                 clear_inner=positive, clear_outer=not positive)
    edges = [e for e in res['geom_cut'] if isinstance(e,bmesh.types.BMEdge) and e.is_boundary]
    if edges:
        bmesh.ops.holes_fill(bm, edges=edges)
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))


seals = bpy.data.objects['stratos_glass_seals'].data
for side, sign in [('L', 1), ('R', -1)]:
    belt = bpy.data.objects['stratos_belt_reveal_' + side].data
    for fixed, part in [(True, 'fixed_'), (False, 'moving_')]:
        bm = bmesh.new()
        bm.from_mesh(belt)
        cut(bm, (0,1.861,0), (0,1,0), fixed)
        emit(part+'belt_'+side, bm, belt.materials)
        bm = bmesh.new()
        bm.from_mesh(seals)
        # Classify connected seal components geometrically (2 side aperture loops,
        # 2 B-pillar division bars, 2 cowl corner infills, and 1 centered backlight
        # surround assigned to L fixed only so it is not duplicated).
        left = set(bm.verts)
        components = []
        while left:
            group = [min(left, key=lambda v: v.index)]
            left.remove(group[0])
            for v in group:
                for edge in v.link_edges:
                    w = edge.other_vert(v)
                    if w in left:
                        group.append(w)
                        left.remove(w)
            components.append(group)
        assert len(components) == 7, f'Expected 7 seal components, found {len(components)}'
        discard = []
        retain = []
        for group in components:
            xs = [v.co.x for v in group]
            ys = [v.co.y for v in group]
            x_min, x_max = min(xs), max(xs)
            y_span = max(ys) - min(ys)
            x_mid = 0.5 * (x_min + x_max)
            is_backlight = (x_min < -0.1 and x_max > 0.1)
            is_aperture_loop = (not is_backlight and y_span > 1.0)
            if is_aperture_loop and sign * x_mid > 0:
                continue
            if fixed and ((is_backlight and sign == 1) or (not is_backlight and not is_aperture_loop and sign * x_mid > 0)):
                retain.extend(group)
            else:
                discard.extend(group)
        bmesh.ops.delete(bm, geom=discard, context='VERTS')
        # Restrict the cut to the aperture tube, avoiding the cowl infill.
        verts = set(bm.verts)-set(retain)
        geom = ([v for v in bm.verts if v in verts] +
                [e for e in bm.edges if e.verts[0] in verts] +
                [f for f in bm.faces if f.verts[0] in verts])
        res = bmesh.ops.bisect_plane(bm,geom=geom,plane_co=(0,1.85,1.48),plane_no=(0,1,.23),
                                     clear_inner=fixed,clear_outer=not fixed,dist=1e-6)
        bmesh.ops.holes_fill(bm,edges=[e for e in res['geom_cut'] if isinstance(e,bmesh.types.BMEdge) and e.is_boundary])
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        assert not any(not e.is_manifold for e in bm.edges)
        emit(part+'seal_'+side, bm, seals.materials)

# Project fracture art continuously over each pane, including the curved screen.
for name in ['windshield', 'backlight', 'doorglass_L', 'doorglass_R', 'quarterglass_L', 'quarterglass_R']:
    bm = bmesh.new()
    bm.from_mesh(bpy.data.objects['stratos_' + name].data)
    mesh = emit(name, bm, [bpy.data.materials['stratos_glass_laminated']])
    axes = (0 if name in ('windshield', 'backlight') else 1, 2)
    lo = [min(v.co[i] for v in mesh.vertices) for i in axes]
    span = [max(v.co[i] for v in mesh.vertices)-a for i, a in zip(axes, lo)]
    for loop in mesh.loops:
        p = mesh.vertices[loop.vertex_index].co
        mesh.uv_layers.active.data[loop.index].uv = tuple(.01+.98*(p[i]-a)/s for i,a,s in zip(axes,lo,span))

mats = sorted({m for o in out for m in o.data.materials}, key=lambda m: m.name)
report = ex.export_exterior_collada_141(out, mats, ex.MOD_DIR / 'stratos_body.dae')

mesh_summary = {}
total_verts = total_tris = total_nm = total_oob = 0
for obj in out:
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.triangulate(bm, faces=list(bm.faces))
    nm = sum(1 for e in bm.edges if not e.is_manifold)
    nv, nt = len(bm.verts), len(bm.faces)
    uv_layer = bm.loops.layers.uv.active
    oob = 0
    if uv_layer:
        for f in bm.faces:
            for l in f.loops:
                u, v = l[uv_layer].uv
                if u < -1e-4 or u > 1.0001 or v < -1e-4 or v > 1.0001:
                    oob += 1
    bm.free()
    assert nm == 0, f'Non-manifold edges in {obj.name}: {nm}'
    assert oob == 0, f'Out-of-bounds UVs in {obj.name}: {oob}'
    total_verts += nv
    total_tris += nt
    total_nm += nm
    total_oob += oob
    mesh_summary[obj.name] = {
        'verts': nv, 'tris': nt, 'non_manifold_edges': nm, 'uv_out_of_bounds': oob,
        'materials': [m.name for m in obj.data.materials],
    }

prod_blend = ex.ROOT / 'blender/production/STRATOS_BODY.blend'
prod_scene = bpy.data.scenes.new('Stratos_Body')
for obj in out:
    prod_scene.collection.objects.link(obj)
bpy.data.libraries.write(str(prod_blend), {prod_scene}, compress=True)
bpy.data.scenes.remove(prod_scene)

dae_path = ex.MOD_DIR / 'stratos_body.dae'
mesh_report = {
    'source_blend': 'blender/production/STRATOS_EXTERIOR.blend',
    'source_blend_sha256': hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest(),
    'production_blend': 'blender/production/STRATOS_BODY.blend',
    'dae_path': 'mod/vehicles/stratos/stratos_body.dae',
    'dae_sha256': hashlib.sha256(dae_path.read_bytes()).hexdigest(),
    'dae_bytes': dae_path.stat().st_size,
    'mesh_count': len(mesh_summary),
    'total_vertices': total_verts,
    'total_triangles': total_tris,
    'total_non_manifold_edges': total_nm,
    'total_uv_out_of_bounds': total_oob,
    'materials': [m.name for m in mats],
    'meshes': mesh_summary,
}
(ex.ROOT / 'tests/validation/body_mesh.json').write_text(
    json.dumps(mesh_report, indent=2) + '\n', encoding='utf-8', newline='\r\n'
)

for obj in out:
    data = obj.data
    bpy.data.objects.remove(obj)
    bpy.data.meshes.remove(data)
