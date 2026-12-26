"""Build, reopen, inspect and render the integral internal cover ribs and lower-corner gusset.
Stages only in builds/cover_ribs. Never modifies master or promoted files.
"""
import bpy, bmesh, sys, json, traceback
from pathlib import Path
from math import pi, radians, atan2, hypot
from mathutils import Vector, Matrix
root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).parent), str(root / 'scripts/automation')]
from saddle import material, select, block, cut, finish, bake, geometry, master, insert, sha
from flange_service import triangles, sweep
from saddle_views import studio
from transfer import AXES, S, N as TEETH, layout as transfer_layout
from joints import J, REINFORCEMENT as R, locations, CENTER
from cover_ribs_layout import (WORK, CR_CFG, X, Y, Z, Z_LO, RIB_W, RIB_H, RIB_BEVEL,
                               WALL_INNER_Y, RIB_TIP_Y, GUSSET_T, GUSSET_DEP, GUSSET_BEVEL,
                               GUSSET_X_FULL, GUSSET_X_END, GUSSET_Z_FULL, GUSSET_Z_END,
                               FILM_H, FILM_BREAK, FLAT_HALF_X, FLAT_HALF_Z,
                               X_INNER_WALL, Z_INNER_WALL, rib_segments, inputs, np)

WORK.mkdir(exist_ok=True)
source = WORK / 'STRATOS_COVER_RIBS_SOURCE.blend'
product = WORK / 'STRATOS_COVER_RIBS.blend'
stage = '--stage' in sys.argv
support = root / ('builds/saddle' if stage else 'blender/production') / 'STRATOS_SADDLE.blend'
collars = root / ('builds/collar' if stage else 'blender/production') / 'STRATOS_COLLAR.blend'
ret_lib = root / ('builds/return' if stage else 'blender/production') / 'STRATOS_RETURN.blend'
end_lib = root / ('builds/end_clamp' if stage else 'blender/production') / 'STRATOS_END_CLAMP.blend'

# Exact 6-vertex inner lower-left corner contour of stratos_shell_fore/aft (world XZ metres).
# Verified against reopened STRATOS_TRANSFER.blend in inspect() to < 1 um.
INNER_CORNER_XZ = [
    (-0.286000, 0.466000),
    (-0.298990, 0.469182),
    (-0.309072, 0.473990),
    (-0.317010, 0.481928),
    (-0.321818, 0.492010),
    (-0.325000, 0.505000),
]


def _make_rib_bar(p0, p1, side_d, width, y_tip, y_wall):
    """Create a single chamfered-crest rib bar along local (x, z) segment p0->p1.
    Includes exact 0.35 mm cast crest chamfers in the extruded profile so boolean
    unions and carrier-cone cuts miter cleanly with zero post-boolean bevel pinches.
    Carrier-facing endpoints extend inward so _make_envelope_cutters trims them
    flush against the sloped carrier cones across the full rib height (38 to 54 mm).
    """
    dx, dz = p1[0] - p0[0], p1[1] - p0[1]
    length = hypot(dx, dz)
    ux, uz = dx / length, dz / length
    def end_ext(pt):
        if hypot(pt[0], pt[1]) < 0.083:
            return 0.016
        if hypot(pt[0] - 0.186, pt[1] - 0.0245) < 0.0685 or hypot(pt[0] + 0.186, pt[1] + 0.0245) < 0.0685:
            return 0.011
        return 0.003
    e0, e1 = end_ext(p0), end_ext(p1)
    q0 = (p0[0] - e0 * ux, p0[1] - e0 * uz)
    q1 = (p1[0] + e1 * ux, p1[1] + e1 * uz)
    nx, nz = -uz, ux
    hw = width / 2.0
    ch = RIB_BEVEL
    # 6-point cross-section in (lateral_n, |dY|) with 45-deg crest chamfers at |dY| = y_tip.
    prof = [
        (-hw, y_wall), (hw, y_wall),
        (hw, y_tip + ch), (hw - ch, y_tip),
        (-hw + ch, y_tip), (-hw, y_tip + ch),
    ]
    verts = []
    for q in (q0, q1):
        for lat, dy in prof:
            verts.append((X + q[0] + lat * nx, Y + side_d * dy, Z + q[1] + lat * nz))
    n_p = len(prof)
    faces = [tuple(range(n_p)), tuple(reversed(range(n_p, 2 * n_p)))]
    for i in range(n_p):
        j = (i + 1) % n_p
        faces.append((i, i + n_p, j + n_p, j))
    if side_d < 0:
        faces = [tuple(reversed(f)) for f in faces]
    mesh = bpy.data.meshes.new('RibBar')
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    ob = bpy.data.objects.new('RibBar', mesh)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def _make_envelope_cutters(side_d):
    """Build exact smooth outer-envelope cutters for the 3 flared carriers and 8 tie posts.
    Adds 0.10 mm clearance over the circumscribed carrier/post polygons so the rib grid
    never self-intersects on faceted boolean seams and has zero BVH overlap with carriers/posts.
    """
    objs = []
    rows = list(transfer_layout(S))
    y0_f = float(S['idler_flare']['start'])          # 0.0345 m
    y1_f = WALL_INNER_Y                              # 0.0540 m
    clr = 0.00010
    for row in rows:
        idx = row['index']
        cx, cz = float(AXES[idx, 0]), float(AXES[idx, 1])
        r0 = float(row['boss']) + clr
        r1 = float(S['idler_flare']['foot_radius'] if idx == 1 else R['outer_flare']['foot_radius']) + clr
        # Extrapolate cone linearly 2 mm past both ends so boolean cuts cleanly through Y planes.
        slope = (r1 - r0) / (y1_f - y0_f)
        ya, yb = RIB_TIP_Y - 0.002, WALL_INNER_Y + 0.002
        ra, rb = r0 + slope * (ya - y0_f), r0 + slope * (yb - y0_f)
        # Blender cone along +Z: radius1 at -depth/2, radius2 at +depth/2; rotating +90 deg X maps +Z -> -Y.
        bpy.ops.mesh.primitive_cone_add(
            vertices=64, radius1=(rb if side_d < 0 else ra), radius2=(ra if side_d < 0 else rb),
            depth=(yb - ya), location=(cx, Y + side_d * (ya + yb) / 2.0, cz),
            rotation=(-pi / 2.0, 0.0, 0.0),
        )
        ob = bpy.context.object
        bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
        objs.append(ob)
    for tx, tz in locations():
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=32, radius=float(J['boss_radius']) + clr,
            depth=(WALL_INNER_Y - RIB_TIP_Y) + 0.004,
            location=(float(tx), Y + side_d * (RIB_TIP_Y + WALL_INNER_Y) / 2.0, float(tz)),
            rotation=(pi / 2.0, 0.0, 0.0),
        )
        ob = bpy.context.object
        bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
        objs.append(ob)
    return objs


def _build_corner_gusset(side_d, name, mat):
    """Build manifold lower-left internal corner thickening lip matching stratos_shell inner wall.
    Cross-section profile in (offset_inward, |dY|) matches stratos_return / stratos_bond bevels:
      - Seats flush on the 7 inner shell wall faces (Z=466, 5 corner facets, X=-325) for |dY| in [0.95, 14.0] mm
      - Matches the shell 0.85 mm inner lip bevel from (0, 0.95) to (-0.85, 0.10) mm
      - Forms a flat 6.00 mm added film land at |dY|=0.10 mm from offset=-0.85 to +5.15 mm
      - Smooth 8 mm linear taper at both ends (X=-264->-256 mm, Z=505.5->513.5 mm).
    """
    # Stations along the inner corner wall: (x, z, thickness_m)
    stations = [
        (GUSSET_X_END, Z_INNER_WALL, 0.0),
        (GUSSET_X_FULL, Z_INNER_WALL, GUSSET_T),
        *[(px, pz, GUSSET_T) for (px, pz) in INNER_CORNER_XZ],
        (X_INNER_WALL, GUSSET_Z_FULL, GUSSET_T),
        (X_INNER_WALL, GUSSET_Z_END, 0.0),
    ]
    # Compute smooth inward miter normals at each station.
    pts = np.array([[s[0], s[1]] for s in stations], float)
    n_st = len(stations)
    normals = []
    for i in range(n_st):
        segs_n = []
        if i > 0:
            v = pts[i] - pts[i - 1]
            v /= np.linalg.norm(v)
            # Moving left along Z- (-1, 0) -> inward normal is +Z (0, +1) = (-v_z, +v_x)?
            # Check: v=(-1, 0) -> (-0, -1) is -Z! So inward normal is (+v_z, -v_x): (0, +1)!
            # Check along X- up (0, +1) -> (+1, 0) is +X (inward)! Exact!
            segs_n.append(np.array([v[1], -v[0]]))
        if i < n_st - 1:
            v = pts[i + 1] - pts[i]
            v /= np.linalg.norm(v)
            segs_n.append(np.array([v[1], -v[0]]))
        n_avg = sum(segs_n)
        n_avg /= np.linalg.norm(n_avg)
        # Miter scale so constant perpendicular offset `t` stays exact on adjacent segments.
        miter = 1.0 / max(0.5, float(np.dot(n_avg, segs_n[0])))
        normals.append((n_avg, miter))

    h = FILM_H
    b = FILM_BREAK
    dep = GUSSET_DEP
    e = GUSSET_BEVEL
    # Full-section profile in (inward_offset, |dY|) for t = GUSSET_T:
    # 0: (-b, h)        -> split-plane outer bevel corner (meets stratos_bond inner edge)
    # 1: (0, h + b)     -> inner shell wall at end of lip bevel
    # 2: (0, dep)       -> inner shell wall at axial depth 14 mm
    # 3: (t - e, dep)   -> inner corner break at 14 mm
    # 4: (t, dep - e)   -> inner corner face at 14 mm - e
    # 5: (t, h + b)     -> inner corner face near split bevel
    # 6: (t - b, h)     -> split-plane inner bevel corner
    verts = []
    ring_ids = []
    for i, (px, pz, t) in enumerate(stations):
        n_vec, miter = normals[i]
        if t > 0:
            prof = [(-b, h), (0.0, h + b), (0.0, dep), (t - e, dep),
                    (t, dep - e), (t, h + b), (t - b, h)]
        else:
            # Collapse cleanly onto the inner wall / bevel line (zero thickness at taper tip).
            prof = [(-b, h), (0.0, h + b), (0.0, dep), (0.0, dep),
                    (0.0, dep), (0.0, h + b), (-b, h)]
        ids = []
        for off, dy in prof:
            c = pts[i] + n_vec * (off * miter)
            ids.append(len(verts))
            verts.append((float(c[0]), float(Y + side_d * dy), float(c[1])))
        ring_ids.append(ids)

    faces = []
    # Full quads between interior stations (indices 1 .. n_st-2).
    m_p = 7
    for k in range(1, n_st - 2):
        r0, r1 = ring_ids[k], ring_ids[k + 1]
        for j in range(m_p):
            jn = (j + 1) % m_p
            faces.append((r0[j], r0[jn], r1[jn], r1[j]))
    # Taper ramp closures at start (0 -> 1) and end (n_st-2 -> n_st-1).
    # Station 0 & n_st-1 collapse (0==6), (1==5), (2==3==4), so emit non-degenerate triangles/quads!
    def add_taper(r_tip, r_full, flip):
        # Distinct tip vertices: t0=r_tip[0] (-b,h), t1=r_tip[1] (0,h+b), t2=r_tip[2] (0,dep)
        t0, t1, t2 = r_tip[0], r_tip[1], r_tip[2]
        f = [
            (t0, t1, r_full[1], r_full[0]),       # bevel face
            (t1, t2, r_full[2], r_full[1]),       # outer shell-mating wall face
            (t2, r_full[3], r_full[2]),           # depth face triangle
            (t2, r_full[4], r_full[3]),           # inner bevel triangle
            (t2, t1, r_full[5], r_full[4]),       # inner wall ramp quad
            (t1, t0, r_full[6], r_full[5]),       # split-side inner bevel ramp quad
            (t0, r_full[0], r_full[6]),           # split film-face taper triangle
        ]
        if flip:
            f = [tuple(reversed(p)) for p in f]
        faces.extend(f)

    add_taper(ring_ids[0], ring_ids[1], False)
    add_taper(ring_ids[-1], ring_ids[-2], True)
    if side_d < 0:
        faces = [tuple(reversed(p)) for p in faces]

    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=1e-7)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    ob = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(ob)
    finish(ob, name, mat, 0.0001)
    # Profile already includes exact machined bevels; keep mating lands razor-flat.
    ob.modifiers['Machined edges'].angle_limit = pi
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bm.normal_update()
    for edge in bm.edges:
        edge.smooth = False
    bm.to_mesh(ob.data)
    bm.free()
    return ob


def _build_corner_film(name, mat):
    """Build manifold 0.20 mm recessed adhesive film strictly matching both corner gusset faces."""
    stations = [
        (GUSSET_X_END, Z_INNER_WALL, 0.0),
        (GUSSET_X_FULL, Z_INNER_WALL, GUSSET_T),
        *[(px, pz, GUSSET_T) for (px, pz) in INNER_CORNER_XZ],
        (X_INNER_WALL, GUSSET_Z_FULL, GUSSET_T),
        (X_INNER_WALL, GUSSET_Z_END, 0.0),
    ]
    pts = np.array([[s[0], s[1]] for s in stations], float)
    n_st = len(stations)
    normals = []
    for i in range(n_st):
        segs_n = []
        if i > 0:
            v = pts[i] - pts[i - 1]; v /= np.linalg.norm(v)
            segs_n.append(np.array([v[1], -v[0]]))
        if i < n_st - 1:
            v = pts[i + 1] - pts[i]; v /= np.linalg.norm(v)
            segs_n.append(np.array([v[1], -v[0]]))
        n_avg = sum(segs_n); n_avg /= np.linalg.norm(n_avg)
        miter = 1.0 / max(0.5, float(np.dot(n_avg, segs_n[0])))
        normals.append((n_avg, miter))

    h = FILM_H
    b = FILM_BREAK
    verts = []
    rings = []
    for i, (px, pz, t) in enumerate(stations):
        n_vec, miter = normals[i]
        o0 = -b
        o1 = (t - b) if t > 0 else -b
        c0 = pts[i] + n_vec * (o0 * miter)
        c1 = pts[i] + n_vec * (o1 * miter)
        ids = []
        for c, dy in [(c0, -h), (c1, -h), (c1, h), (c0, h)]:
            ids.append(len(verts))
            verts.append((float(c[0]), float(Y + dy), float(c[1])))
        rings.append(ids)

    faces = []
    for k in range(1, n_st - 2):
        r0, r1 = rings[k], rings[k + 1]
        for j in range(4):
            jn = (j + 1) % 4
            faces.append((r0[j], r0[jn], r1[jn], r1[j]))
    # Taper tips: c0 == c1, so tip has edge (r_tip[0], r_tip[3]) at -h and +h.
    def add_film_tip(rt, rf, flip):
        t0, t3 = rt[0], rt[3]
        f = [
            (t0, rf[1], rf[0]),           # fore face triangle
            (t3, rf[3], rf[2]),           # aft face triangle
            (t0, t3, rf[2], rf[1]),       # inner edge quad
            (t3, t0, rf[0], rf[3]),       # outer edge quad (meets stratos_bond)
        ]
        if flip:
            f = [tuple(reversed(p)) for p in f]
        faces.extend(f)
    add_film_tip(rings[0], rings[1], False)
    add_film_tip(rings[-1], rings[-2], True)

    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=1e-7)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    ob = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(ob)
    finish(ob, name, mat, 0.0001)
    ob.modifiers['Machined edges'].angle_limit = pi
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    for edge in bm.edges:
        edge.smooth = False
    bm.to_mesh(ob.data)
    bm.free()
    return ob


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = 'METRIC'
    rib_mat = material('Cover ribs | cast alloy', (.215, .285, .32), .74, .34)
    gus_mat = material('Corner gusset | satin alloy', (.33, .40, .44), .72, .29)
    flm_mat = material('Corner film | oxide', (.58, .14, .026), .27, .38)
    segs = rib_segments()

    # Build stratos_rib_grid_fore once cleanly, then mirror across Y = Y0 for exact symmetric aft grid.
    bars = [_make_rib_bar(p0, p1, -1, RIB_W, RIB_TIP_Y, WALL_INNER_Y) for p0, p1 in segs]
    fore_grid = bars[0]
    for b_ob in bars[1:]:
        cut(fore_grid, b_ob, 'UNION')
    clip_box = block((X, Y - (RIB_TIP_Y + WALL_INNER_Y) / 2.0, Z),
                     (2.0 * FLAT_HALF_X, WALL_INNER_Y - RIB_TIP_Y + 0.004, 2.0 * FLAT_HALF_Z))
    cut(fore_grid, clip_box, 'INTERSECT')
    for c_ob in _make_envelope_cutters(-1):
        cut(fore_grid, c_ob, 'DIFFERENCE')
    bm = bmesh.new()
    bm.from_mesh(fore_grid.data)
    bmesh.ops.dissolve_limit(bm, angle_limit=0.0005, verts=list(bm.verts), edges=list(bm.edges))
    bmesh.ops.triangulate(bm, faces=list(bm.faces), quad_method='BEAUTY', ngon_method='BEAUTY')
    bmesh.ops.dissolve_degenerate(bm, dist=3e-5, edges=list(bm.edges))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(fore_grid.data)
    bm.free()
    fore_grid.data.update()

    # Exact Y-mirror across Y = Y0 for stratos_rib_grid_aft (identical topology, mass and triangle count).
    aft_mesh = fore_grid.data.copy()
    aft_grid = bpy.data.objects.new('stratos_rib_grid_aft', aft_mesh)
    bpy.context.scene.collection.objects.link(aft_grid)
    aft_grid.matrix_world = fore_grid.matrix_world.copy()
    bm = bmesh.new()
    bm.from_mesh(aft_mesh)
    for v in bm.verts:
        v.co.y = 2.0 * Y - v.co.y
    for f in bm.faces:
        f.normal_flip()
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(aft_mesh)
    bm.free()
    aft_mesh.update()

    for tag, grid in [('fore', fore_grid), ('aft', aft_grid)]:
        grid.name = 'stratos_rib_grid_' + tag
        grid.data.name = grid.name
        grid.data.materials.clear()
        grid.data.materials.append(rib_mat)
        for f in grid.data.polygons:
            f.material_index = 0
            f.use_smooth = True
        bm = bmesh.new()
        bm.from_mesh(grid.data)
        bm.normal_update()
        for e in bm.edges:
            e.smooth = bool(e.calc_face_angle(0.0) < radians(22))
        bm.to_mesh(grid.data)
        bm.free()
        bev = grid.modifiers.new('Machined edges', 'BEVEL')
        bev.segments = 1
        bev.width = 0.0001
        bev.angle_limit = pi
        bev.harden_normals = True
        wn = grid.modifiers.new('Area weighted lands', 'WEIGHTED_NORMAL')
        wn.keep_sharp = True
        tr = grid.modifiers.new('Game triangles', 'TRIANGULATE')
        tr.keep_custom_normals = True

    for tag, d in [('fore', -1), ('aft', 1)]:
        _build_corner_gusset(d, 'corner_gusset_' + tag, gus_mat)

    _build_corner_film('corner_film', flm_mat)

    for k in ('powertrain/cover_ribs.json', 'powertrain/end_clamp.json',
              'powertrain/return.json', 'powertrain/transfer.json',
              'powertrain/joints.json', 'hardpoints.json'):
        bpy.data.texts.new(k).write((root / 'engineering' / k).read_text())

    select(bpy.data.objects['stratos_rib_grid_fore'])
    report = bake(source, product, 'Cover ribs',
                  lambda name: CR_CFG['density_film'] if name.endswith('film') else CR_CFG['density_alloy'])
    report.update(saddle=sha(support), collar=sha(collars),
                  lower_return=sha(ret_lib), end_clamp=sha(end_lib))
    return report


def inspect(report):
    bpy.ops.wm.open_mainfile(filepath=str(master), load_ui=False)
    sc = bpy.context.scene
    groups = []
    for lib in (insert, support, collars, ret_lib, end_lib, product):
        with bpy.data.libraries.load(str(lib)) as (src, dst):
            dst.objects = [n for n in src.objects if n != 'stratos_shoe']
        groups.append({o.name for o in dst.objects})
        for o in dst.objects:
            sc.collection.objects.link(o)
    transfer, saddle_set, idler_rails, lower_ret, end_rails, added = groups
    bpy.context.view_layer.update()
    g = bpy.context.evaluated_depsgraph_get()

    solids = {}
    trees = {}
    geom = {}
    skip = {'transfer', 'Service shoe', 'Service bolt', 'Service bolt.001'}
    count = 0
    for o in sc.objects:
        n = o.name
        if n in skip or o.type not in ('MESH', 'CURVE'):
            continue
        dog = n.startswith(('Fixed lug', 'Dog lug', 'Fixed dog', 'Front dog', 'Sliding dog'))
        if not dog and not n.startswith('stratos_') and int(o.users_collection[0].name[:2]) >= 80:
            continue
        count += 1
        pts, tree = geometry(o, g)
        if not len(pts):
            continue
        if np.any(pts.min(0) > [.30, Y + .22, .90]) or np.any(pts.max(0) < [-.52, Y - .22, -1.]):
            continue
        solids[n] = triangles(o, g)
        trees[n] = tree
        geom[n] = (pts, tree)

    report['screened'] = count
    assert (transfer | saddle_set | idler_rails | lower_ret | end_rails | added) <= solids.keys()

    # 1. Zero unintended overlaps across all screened vehicle objects.
    for n in added:
        if n == 'stratos_rib_grid_fore':
            allowed = {n, 'stratos_shell_fore'}
        elif n == 'stratos_rib_grid_aft':
            allowed = {n, 'stratos_shell_aft'}
        elif n == 'stratos_corner_gusset_fore':
            allowed = {n, 'stratos_shell_fore', 'stratos_corner_film', 'stratos_bond'}
        elif n == 'stratos_corner_gusset_aft':
            allowed = {n, 'stratos_shell_aft', 'stratos_corner_film', 'stratos_bond'}
        else:  # stratos_corner_film (shares exact 465.15 / -325.85 mm bevel boundary line with bond & shells)
            allowed = {n, 'stratos_corner_gusset_fore', 'stratos_corner_gusset_aft',
                       'stratos_bond', 'stratos_shell_fore', 'stratos_shell_aft'}
        for other, b in trees.items():
            if other not in allowed:
                assert not trees[n].overlap(b), (n, other)

    # 2. Root seating gauges for both rib grids against stratos_shell_fore/aft inner walls (|dY| = 54.0 mm).
    along_y = Vector((0, 1, 0))
    report['rib_roots'] = {}
    for tag, d in [('fore', -1), ('aft', 1)]:
        rname = 'stratos_rib_grid_' + tag
        sname = 'stratos_shell_' + tag
        rpts, rtree = geom[rname]
        stree = trees[sname]
        assert abs(min(d * (rpts[:, 1] - Y)) - RIB_TIP_Y) < 2e-6
        assert abs(max(d * (rpts[:, 1] - Y)) - WALL_INNER_Y) < 2e-6
        # Sample along every rib centerline where it clears carriers/posts and gauge both opposing planes.
        samples = []
        ties = locations() - CENTER[::2]
        for p0, p1 in rib_segments():
            for s_t in np.linspace(0.15, 0.85, 7):
                lx = p0[0] + s_t * (p1[0] - p0[0])
                lz = p0[1] + s_t * (p1[1] - p0[1])
                wx, wz = X + lx, Z + lz
                # Skip inside carrier feet or tie post radii + margin.
                if hypot(lx, lz) < 0.084: continue
                if hypot(lx - 0.186, lz - 0.0245) < 0.070: continue
                if hypot(lx + 0.186, lz + 0.0245) < 0.070: continue
                if any(hypot(lx - tx, lz - tz) < 0.011 for tx, tz in ties): continue
                p = Vector((wx, Y + d * WALL_INNER_Y, wz))
                a, na, _, _ = stree.ray_cast(p - d * 0.001 * along_y, d * along_y, 0.002)
                b, nb, _, _ = rtree.ray_cast(p + d * 0.001 * along_y, -d * along_y, 0.002)
                if a and b and na.dot(-d * along_y) > 0.999 and nb.dot(d * along_y) > 0.999:
                    samples.append((b.y - a.y) * d * 1e6)
        assert len(samples) >= 120 and max(map(abs, samples)) < 1.0, (tag, len(samples), min(samples), max(samples))
        report['rib_roots'][rname] = [len(samples), round(float(min(samples)), 5), round(float(max(samples)), 5)]

    # 3. Opposed planar gauges for corner gussets against shell inner wall and corner film (< 1 um).
    report['gusset_gauges'] = {}
    up = Vector((0, 0, 1))
    right = Vector((1, 0, 0))
    ftree = trees['stratos_corner_film']
    for tag, d in [('fore', -1), ('aft', 1)]:
        gname = 'stratos_corner_gusset_' + tag
        sname = 'stratos_shell_' + tag
        gtree, stree = trees[gname], trees[sname]
        z_wall, x_wall, arc_wall, flm_err, x_flm, arc_flm = [], [], [], [], [], []
        # Flat Z- inner wall seating (X in [-285, -265], |dY| in [2, 13] mm)
        for wx in np.linspace(-0.285, -0.265, 11):
            for dy in np.linspace(0.002, 0.013, 4):
                p = Vector((wx, Y + d * dy, Z_INNER_WALL))
                a, na, _, _ = stree.ray_cast(p + 0.001 * up, -up, 0.002)
                b, nb, _, _ = gtree.ray_cast(p - 0.001 * up, up, 0.002)
                assert a and b and na.z > 0.999 and nb.z < -0.999
                z_wall.append((b.z - a.z) * 1e6)
        # Flat X- inner wall seating (Z in [505.5, 511.0], |dY| in [2, 13] mm)
        for wz in np.linspace(0.5055, 0.5110, 6):
            for dy in np.linspace(0.002, 0.013, 4):
                p = Vector((X_INNER_WALL, Y + d * dy, wz))
                a, na, _, _ = stree.ray_cast(p + 0.001 * right, -right, 0.002)
                b, nb, _, _ = gtree.ray_cast(p - 0.001 * right, right, 0.002)
                assert a and b and na.x > 0.999 and nb.x < -0.999
                x_wall.append((b.x - a.x) * 1e6)
        # All 5 curved corner-arc shell facets (INNER_CORNER_XZ) normal seating (< 1 um)
        for (x0, z0), (x1, z1) in zip(INNER_CORNER_XZ, INNER_CORNER_XZ[1:]):
            seg_l = hypot(x1 - x0, z1 - z0)
            n_in = Vector(((z1 - z0) / seg_l, 0.0, -(x1 - x0) / seg_l))
            for s_t in (0.30, 0.70):
                px, pz = x0 + s_t * (x1 - x0), z0 + s_t * (z1 - z0)
                for dy in np.linspace(0.002, 0.013, 4):
                    p = Vector((px, Y + d * dy, pz))
                    a, na, _, _ = stree.ray_cast(p + 0.001 * n_in, -n_in, 0.002)
                    b, nb, _, _ = gtree.ray_cast(p - 0.001 * n_in, n_in, 0.002)
                    assert a and b and na.dot(n_in) > 0.999 and nb.dot(-n_in) > 0.999
                    arc_wall.append((b - a).dot(n_in) * 1e6)
        # Inner corner film land seating (|dY| = 0.10 mm): Z- flat, X- flat taper, and all 5 corner-arc facets
        for wx in np.linspace(-0.284, -0.265, 10):
            for wz in np.linspace(Z_INNER_WALL - FILM_BREAK + 0.0005, Z_INNER_WALL + GUSSET_T - FILM_BREAK - 0.0005, 5):
                p = Vector((wx, Y + d * FILM_H, wz))
                a, na, _, _ = ftree.ray_cast(p + d * 0.00008 * along_y, -d * along_y, 0.00016)
                b, nb, _, _ = gtree.ray_cast(p - d * 0.00008 * along_y, d * along_y, 0.00016)
                assert a and b and na.dot(d * along_y) > 0.999 and nb.dot(-d * along_y) > 0.999
                flm_err.append((b.y - a.y) * d * 1e6)
        for wz in np.linspace(0.5055, 0.5110, 6):
            t_loc = GUSSET_T * (GUSSET_Z_END - wz) / (GUSSET_Z_END - GUSSET_Z_FULL)
            for wx in np.linspace(X_INNER_WALL - FILM_BREAK + 0.0004, X_INNER_WALL + t_loc - FILM_BREAK - 0.0004, 3):
                p = Vector((wx, Y + d * FILM_H, wz))
                a, na, _, _ = ftree.ray_cast(p + d * 0.00008 * along_y, -d * along_y, 0.00016)
                b, nb, _, _ = gtree.ray_cast(p - d * 0.00008 * along_y, d * along_y, 0.00016)
                assert a and b and na.dot(d * along_y) > 0.999 and nb.dot(-d * along_y) > 0.999
                x_flm.append((b.y - a.y) * d * 1e6)
        for (x0, z0), (x1, z1) in zip(INNER_CORNER_XZ, INNER_CORNER_XZ[1:]):
            seg_l = hypot(x1 - x0, z1 - z0)
            nx_i, nz_i = (z1 - z0) / seg_l, -(x1 - x0) / seg_l
            for s_t in (0.30, 0.70):
                px, pz = x0 + s_t * (x1 - x0), z0 + s_t * (z1 - z0)
                for off in np.linspace(-FILM_BREAK + 0.0006, GUSSET_T - FILM_BREAK - 0.0006, 4):
                    p = Vector((px + off * nx_i, Y + d * FILM_H, pz + off * nz_i))
                    a, na, _, _ = ftree.ray_cast(p + d * 0.00008 * along_y, -d * along_y, 0.00016)
                    b, nb, _, _ = gtree.ray_cast(p - d * 0.00008 * along_y, d * along_y, 0.00016)
                    assert a and b and na.dot(d * along_y) > 0.999 and nb.dot(-d * along_y) > 0.999
                    arc_flm.append((b.y - a.y) * d * 1e6)
        for arr in (z_wall, x_wall, arc_wall, flm_err, x_flm, arc_flm):
            assert max(map(abs, arr)) < 1.0
        report['gusset_gauges'][gname] = dict(
            z_wall=[len(z_wall), round(float(min(z_wall)), 5), round(float(max(z_wall)), 5)],
            x_wall=[len(x_wall), round(float(min(x_wall)), 5), round(float(max(x_wall)), 5)],
            arc_wall=[len(arc_wall), round(float(min(arc_wall)), 5), round(float(max(arc_wall)), 5)],
            film=[len(flm_err), round(float(min(flm_err)), 5), round(float(max(flm_err)), 5)],
            x_film=[len(x_flm), round(float(min(x_flm)), 5), round(float(max(x_flm)), 5)],
            arc_film=[len(arc_flm), round(float(min(arc_flm)), 5), round(float(max(arc_flm)), 5)],
        )

    # 4. 96-phase full-pitch rotating gear clearance check (BVH overlap + two-sided find_nearest on ALL 96 phases).
    # Rotate each of the 3 rotors through 96 positions over one tooth pitch (2*pi / 22).
    rotors = {n: sc.objects[n] for n in ('stratos_return_rotor', 'stratos_idler_rotor', 'stratos_output_rotor')}
    base_rot = {n: o.rotation_euler.y for n, o in rotors.items()}
    min_axial_rib = 1.0
    min_radial_gusset = 1.0
    pitch_angle = 2.0 * pi / TEETH
    for step_k in range(96):
        ang = step_k * pitch_angle / 96.0
        for rn, ro in rotors.items():
            sgn = -1.0 if 'idler' in rn else 1.0
            ro.rotation_euler.y = base_rot[rn] + sgn * ang
        bpy.context.view_layer.update()
        g_rot = bpy.context.evaluated_depsgraph_get()
        for rn, ro in rotors.items():
            rpts, rtree = geometry(ro, g_rot)
            for an in added:
                assert not rtree.overlap(trees[an]), (step_k, rn, an)
            # Two-sided nearest distance on ALL 96 phases: part vertices -> rotor AND rotor vertices -> part.
            near_rib_rpts = rpts[np.abs(rpts[:, 1] - Y) > 0.020]
            for an in ('stratos_rib_grid_fore', 'stratos_rib_grid_aft'):
                for v in geom[an][0]:
                    q, _, _, d_m = rtree.find_nearest(Vector(v))
                    if q is not None and d_m < min_axial_rib:
                        min_axial_rib = d_m
                for v in near_rib_rpts:
                    q, _, _, d_m = trees[an].find_nearest(Vector(v))
                    if q is not None and d_m < min_axial_rib:
                        min_axial_rib = d_m
            if rn == 'stratos_output_rotor':
                near_corner_rpts = rpts[(rpts[:, 0] < -0.20) & (rpts[:, 2] < 0.56)]
                for an in ('stratos_corner_gusset_fore', 'stratos_corner_gusset_aft', 'stratos_corner_film'):
                    for v in geom[an][0]:
                        q, _, _, d_m = rtree.find_nearest(Vector(v))
                        if q is not None and d_m < min_radial_gusset:
                            min_radial_gusset = d_m
                    for v in near_corner_rpts:
                        q, _, _, d_m = trees[an].find_nearest(Vector(v))
                        if q is not None and d_m < min_radial_gusset:
                            min_radial_gusset = d_m
    # Restore rotor orientations cleanly.
    for rn, ro in rotors.items():
        ro.rotation_euler.y = base_rot[rn]
    bpy.context.view_layer.update()
    assert min_axial_rib >= CR_CFG['min_gear_axial_clearance'], min_axial_rib
    assert min_radial_gusset >= CR_CFG['min_gear_radial_clearance'], min_radial_gusset
    report['gear_clearance'] = dict(
        phases_checked=96,
        rib_min_3d_mm=round(float(min_axial_rib * 1000), 4),
        gusset_min_3d_mm=round(float(min_radial_gusset * 1000), 4),
    )

    # 5. Combined 25-piece cover packs 90 mm bench extraction (retaining stratos_stepped_shoe + stationary rotors).
    external = set(solids) - transfer - saddle_set - idler_rails - lower_ret - end_rails - added
    detached = {n for n in external if n.startswith(('Fixed lug', 'Dog lug', 'Fixed dog', 'Front dog',
                'Sliding dog', 'CV '))} | {'primary', 'gearbox', 'Cooling run'}
    packs = {}
    for tag in ('fore', 'aft'):
        names = {n for n in transfer if sc.objects[n]['role'].endswith('_' + tag)}
        names.update(n for n in idler_rails | lower_ret | end_rails | added if n.endswith('_' + tag))
        packs[tag] = {n: solids[n] for n in sorted(names)}
    report['packs'] = {}
    shoe = 'stratos_stepped_shoe'
    for tag, other, d in [('fore', 'aft', -1), ('aft', 'fore', 1)]:
        obstacles = ((external - detached) | {shoe} | set(packs[other]) |
                     {n for n in transfer if sc.objects[n]['role'] == 'rotor'})
        hits = sweep(np.concatenate(list(packs[tag].values())),
                     {n: solids[n] for n in obstacles}, d, 0.09, 0.000002)
        assert not hits, (tag, hits)
        report['packs'][tag] = dict(count=len(packs[tag]), hits=hits, removed=sorted(detached))

    # 6. Synthetic gear intrusion test: shifting rib_grid_fore +7 mm toward Y0 must strike rotors.
    intruder = solids['stratos_rib_grid_fore'] + np.array([0.0, 0.007, 0.0])
    hit_intr = sweep(intruder, {'stratos_idler_rotor': solids['stratos_idler_rotor']}, 1, 0.001)
    assert 'stratos_idler_rotor' in hit_intr
    report['intrusion_detected'] = True
    return sc


def render(sc, log):
    parts = {}
    for o in sc.objects:
        o.hide_render = True
        if o.name.startswith('stratos_'):
            parts[o] = o.location.copy()
    lights, cam = studio(sc, Vector((X, Y, Z)))
    sc.world.name = 'Cover ribs studio'
    sc.cycles.samples = 8

    fore_cover = {o.name for o in parts if o.name.endswith('_fore') or o.name.startswith(('stratos_screw_', 'stratos_clamp_', 'stratos_end_clamp_'))}
    aft_cover = {o.name for o in parts if o.name.endswith('_aft') or o.name.startswith(('stratos_lock_', 'stratos_end_lock_'))}
    rotors_set = {o.name for o in parts if o.name.endswith('_rotor')}
    added_set = {'stratos_rib_grid_fore', 'stratos_rib_grid_aft',
                 'stratos_corner_gusset_fore', 'stratos_corner_gusset_aft', 'stratos_corner_film'}

    views = dict(
        installed=((-0.65, -1.55, 0.42), 0.72, X - 0.015, Z - 0.01),
        elevation=((0, -1, 0), 0.74, X - 0.015, Z - 0.005),
        fore_inside=((0, 1, 0), 0.70, X, Z),
        aft_inside=((0, -1, 0), 0.70, X, Z),
        corner_detail=((-0.55, -1.35, 0.35), 0.24, -0.255, 0.500),
        raking=((-0.55, -1.35, 0.35), 0.48, -0.100, Z),
        section=((1, 0, 0), 0.42, X, Z),
        exploded=((-0.62, -1.35, 0.48), 0.74, X, Z),
    )

    for title, (direction, width, cx, cz) in views.items():
        for o, base in parts.items():
            n = o.name
            o.location = base
            if title == 'installed':
                # Open aft cover interior with gears, saddle, rails, and new ribs/gusset visible.
                o.hide_render = (n in fore_cover) or n in ('stratos_bond', 'stratos_return_film')
            elif title == 'elevation':
                # Clean calibrated front elevation of open aft cover + ribs + corner gusset + end rail + return.
                o.hide_render = (n in fore_cover) or (n in rotors_set) or n in ('stratos_bond', 'stratos_return_film', 'stratos_fork', 'stratos_anchor_0', 'stratos_anchor_1', 'stratos_ring_0', 'stratos_ring_1')
            elif title == 'fore_inside':
                # Looking from +Y toward the inside of the fore cover!
                o.hide_render = not (n in ('stratos_shell_fore', 'stratos_rib_grid_fore', 'stratos_corner_gusset_fore', 'stratos_corner_film') or
                                     n.startswith(('stratos_post_fore_', 'stratos_idler_carrier_fore', 'stratos_output_carrier_fore', 'stratos_return_carrier_fore')))
            elif title == 'aft_inside':
                # Looking from -Y toward the inside of the aft cover!
                o.hide_render = not (n in ('stratos_shell_aft', 'stratos_rib_grid_aft', 'stratos_corner_gusset_aft', 'stratos_corner_film') or
                                     n.startswith(('stratos_post_aft_', 'stratos_idler_carrier_aft', 'stratos_output_carrier_aft', 'stratos_return_carrier_aft')))
            elif title == 'corner_detail':
                # Close-up of the lower-left corner gusset + film + output rotor + stepped return + X- end rail.
                o.hide_render = (n in fore_cover) or n in ('stratos_bond', 'stratos_return_film', 'stratos_fork')
            elif title == 'raking':
                # Grazing light across the aft cover internal rib grid and corner gusset.
                o.hide_render = not (n in ('stratos_shell_aft', 'stratos_rib_grid_aft', 'stratos_corner_gusset_aft', 'stratos_corner_film') or
                                     n.startswith(('stratos_post_aft_', 'stratos_idler_carrier_aft', 'stratos_output_carrier_aft', 'stratos_return_carrier_aft')))
            elif title == 'section':
                # Side axial section view showing both rib grids, corner gussets, and all 3 rotors in Y!
                o.hide_render = not (n in added_set or n in rotors_set or 'carrier' in n)
            elif title == 'exploded':
                # Exploded view separating all 5 new parts cleanly in front of the aft cover shell.
                o.hide_render = not (n in added_set or n == 'stratos_shell_aft')
                if n == 'stratos_rib_grid_fore': o.location.y -= 0.070
                if n == 'stratos_corner_gusset_fore': o.location.y -= 0.030
                if n == 'stratos_corner_gusset_aft': o.location.y += 0.030
                if n == 'stratos_rib_grid_aft': o.location.y += 0.070
                if n == 'stratos_shell_aft': o.location.y += 0.135

        for i, (o, p) in enumerate(lights):
            o.location = Vector((cx, Y, cz)) + (o.location - Vector((X, Y, Z)))
            o.data.energy = p * ([0.08, 2.5, 0.12, 1.0][i] if title == 'raking' else 1.0)
        cam.location = Vector((cx, Y, cz)) + Vector(direction)
        cam.rotation_euler = (-Vector(direction)).to_track_quat('-Z', 'Y').to_euler()
        cam.data.ortho_scale = width
        sc.render.filepath = str(WORK / (title + '.png'))
        bpy.ops.render.render(write_still=True)
        for o, p in lights:
            o.location = Vector((X, Y, Z)) + (o.location - Vector((cx, Y, cz)))
        print(title, file=log, flush=True)


if __name__ == '__main__':
    assert bpy.app.background and __debug__
    with (WORK / 'run.log').open('w', encoding='utf8') as log:
        try:
            before = inputs()
            report = build()
            report['inputs'] = before
            print(report, file=log, flush=True)
            sc = inspect(report)
            (WORK / 'cover_ribs.json').write_bytes(
                (json.dumps(report, indent=2, default=float) + '\n').replace('\n', '\r\n').encode('utf-8')
            )
            if '--render' in sys.argv:
                render(sc, log)
            assert before == inputs()
            print('OK', file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
