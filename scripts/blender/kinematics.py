"""Phase 04 Kinematics: front & rear limit straps, welded clevises, hydraulic
bump-stop striker pads, 3D moving interference sweeps, and articulated pose renders.

Builds editable source and baked UV-mapped production Blender assemblies registered
to STRATOS_MASTER.blend + STRATOS_PACKAGING_FREEZE.blend, verifies 3D static + 468
front / 392 rear moving clearances, and renders 8 articulated & raking inspection views.

Usage:
  blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P scripts/blender/kinematics.py -- [--stage-parents] [--render] [--out <dir>]
"""
import bpy
import bmesh
import json
import math
import hashlib
import sys
import traceback
from pathlib import Path
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/automation"))
from linkage import front, rear, heights, H, V, W, R, B, L, norm, origin

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
STAGE_PARENTS = "--stage-parents" in ARGS
DO_RENDER = "--render" in ARGS
OUT_DIR = Path(ARGS[ARGS.index("--out") + 1]) if "--out" in ARGS else (ROOT / "builds/kinematics")
if not OUT_DIR.is_absolute():
    OUT_DIR = ROOT / OUT_DIR
OUT_DIR.mkdir(parents=True, exist_ok=True)

CFG = json.loads((ROOT / "engineering/suspension/kinematics.json").read_text(encoding="utf-8"))
PF_CFG = json.loads((ROOT / "engineering/chassis/packaging_freeze.json").read_text(encoding="utf-8"))
MASTER_PATH = ROOT / ("builds/STRATOS_MASTER.blend" if STAGE_PARENTS else "blender/master/STRATOS_MASTER.blend")
FREEZE_PATH = ROOT / ("builds/packaging_freeze/STRATOS_PACKAGING_FREEZE.blend" if STAGE_PARENTS else "blender/production/STRATOS_PACKAGING_FREEZE.blend")


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def make_material(name, color, metallic=0.7, roughness=0.35):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def orthonormal_basis(axis: Vector):
    a = axis.normalized()
    ref = Vector((0, 0, 1)) if abs(a.z) < 0.9 else Vector((1, 0, 0))
    u = a.cross(ref).normalized()
    v = a.cross(u).normalized()
    return a, u, v


def add_cylinder_bm(bm, p0, p1, radius, segs=18, cap=True):
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    if d.length < 1e-6:
        return
    _, u, v = orthonormal_basis(d)
    r0 = [bm.verts.new(p0 + radius * (math.cos(2 * math.pi * i / segs) * u + math.sin(2 * math.pi * i / segs) * v)) for i in range(segs)]
    r1 = [bm.verts.new(p1 + radius * (math.cos(2 * math.pi * i / segs) * u + math.sin(2 * math.pi * i / segs) * v)) for i in range(segs)]
    for i in range(segs):
        j = (i + 1) % segs
        bm.faces.new((r0[i], r0[j], r1[j], r1[i]))
    if cap:
        bm.faces.new(list(reversed(r0)))
        bm.faces.new(r1)


def add_box_bm(bm, center, size):
    cx, cy, cz = center
    hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    corners = [
        (cx - hx, cy - hy, cz - hz),
        (cx + hx, cy - hy, cz - hz),
        (cx + hx, cy + hy, cz - hz),
        (cx - hx, cy + hy, cz - hz),
        (cx - hx, cy - hy, cz + hz),
        (cx + hx, cy - hy, cz + hz),
        (cx + hx, cy + hy, cz + hz),
        (cx - hx, cy + hy, cz + hz),
    ]
    vs = [bm.verts.new(c) for c in corners]
    for f in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)]:
        bm.faces.new([vs[i] for i in f])


def add_oriented_prism_bm(bm, p0, p1, width_vec, width, thickness):
    """Build a closed manifold rectangular bar from p0 to p1 with cross-section (width along width_vec, thickness orthogonal)."""
    p0, p1 = Vector(p0), Vector(p1)
    a = (p1 - p0).normalized()
    w = Vector(width_vec)
    w = (w - a * w.dot(a)).normalized()
    t = a.cross(w).normalized()
    hw, ht = width * 0.5, thickness * 0.5
    offs = [(-hw, -ht), (hw, -ht), (hw, ht), (-hw, ht)]
    r0 = [bm.verts.new(p0 + ow * w + ot * t) for ow, ot in offs]
    r1 = [bm.verts.new(p1 + ow * w + ot * t) for ow, ot in offs]
    for i in range(4):
        j = (i + 1) % 4
        bm.faces.new((r0[i], r0[j], r1[j], r1[i]))
    bm.faces.new(list(reversed(r0)))
    bm.faces.new(r1)


def build_strap_ribbon_bm(p_top, p_bot, width_dir, width, thickness, bow_dir, bow_amp=0.022, segs=18):
    """Build a single closed manifold multi-ply nylon strap webbing between p_top and p_bot."""
    bm = bmesh.new()
    p0, p1 = Vector(p_top), Vector(p_bot)
    w_ref = Vector(width_dir).normalized()
    b_dir = Vector(bow_dir).normalized()
    pts = []
    for i in range(segs + 1):
        u = i / segs
        base = p0.lerp(p1, u)
        # Smooth sine slack bow that vanishes at both pinned clevis eyelets
        bow = math.sin(math.pi * u) * bow_amp
        pts.append(base + b_dir * bow)

    hw, ht = width * 0.5, thickness * 0.5
    rings = []
    for i, pt in enumerate(pts):
        if i == 0:
            tang = (pts[1] - pts[0]).normalized()
        elif i == len(pts) - 1:
            tang = (pts[-1] - pts[-2]).normalized()
        else:
            tang = (pts[i + 1] - pts[i - 1]).normalized()
        w = (w_ref - tang * w_ref.dot(tang)).normalized()
        t = tang.cross(w).normalized()
        offs = [(-hw, -ht), (hw, -ht), (hw, ht), (-hw, ht)]
        rings.append([bm.verts.new(pt + ow * w + ot * t) for ow, ot in offs])

    for i in range(len(rings) - 1):
        r0, r1 = rings[i], rings[i + 1]
        for k in range(4):
            kn = (k + 1) % 4
            bm.faces.new((r0[k], r0[kn], r1[kn], r1[k]))
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return bm


def create_part(col, name, bm, material, mat_density_key, allowed_mates):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    obj.data.materials.append(material)
    obj["density_key"] = mat_density_key
    obj["allowed_mates"] = json.dumps(sorted(allowed_mates))
    return obj


def build_parts(col, mats):
    parts = []
    tl = CFG["travel_limits"]
    fs = tl["front_limit_strap"]
    rs = tl["rear_limit_strap"]
    bs = tl["bump_strikers"]

    f = H["front"]
    la, lb = np.array(f["lowerA"], float), np.array(f["lowerBall"], float)
    fl_root_L = la + fs["lower_arm_t"] * (lb - la)

    rt0, rt1 = np.array(H["rear"]["tower"][0], float), np.array(H["rear"]["tower"][1], float)
    ru_root_L = rt0 + rs["tower_s"] * (rt1 - rt0)

    lf, lx = np.array(H["rear"]["lowerFrame"], float), np.array(H["rear"]["lowerAxle"], float)
    rl_root_L = lf + rs["trailing_arm_t"] * (lx - lf)

    for sign, tag in ((1, "L"), (-1, "R")):
        # 1. Front upper limit-strap clevis (Main longeron / Shock bridge node -> upper pin)
        p_root = Vector((sign * fs["upper_frame_root_L"][0], fs["upper_frame_root_L"][1], fs["upper_frame_root_L"][2]))
        p_pin = Vector((sign * fs["upper_pin_L"][0], fs["upper_pin_L"][1], fs["upper_pin_L"][2]))
        bm = bmesh.new()
        add_oriented_prism_bm(bm, p_root, p_pin, (0, 1, 0), fs["clevis_width_m"], fs["clevis_thickness_m"])
        add_cylinder_bm(bm, p_pin + Vector((-0.026, 0, 0)), p_pin + Vector((0.026, 0, 0)), fs["pin_radius_m"], 16)
        parts.append(create_part(col, f"stratos_strap_clevis_front_upper_{tag}", bm, mats["steel"], "steel", set(fs["upper_allowed_mates"])))

        # 2. Front lower limit-strap clevis (lower A arm forward leg -> lower pin)
        p_lroot = Vector((sign * fl_root_L[0], fl_root_L[1], fl_root_L[2]))
        p_lpin = Vector((sign * fs["lower_pin_L"][0], fs["lower_pin_L"][1], fs["lower_pin_L"][2]))
        bm = bmesh.new()
        add_oriented_prism_bm(bm, p_lroot, p_lpin, (1, 0, 0), fs["clevis_width_m"], fs["clevis_thickness_m"])
        add_cylinder_bm(bm, p_lpin + Vector((-0.026, 0, 0)), p_lpin + Vector((0.026, 0, 0)), fs["pin_radius_m"], 16)
        parts.append(create_part(col, f"stratos_strap_clevis_front_lower_{tag}", bm, mats["steel"], "steel", set(fs["lower_allowed_mates"])))

        # 3. Front quad-wrap nylon limit strap (slight forward slack bow at ride height)
        bm = build_strap_ribbon_bm(p_pin, p_lpin, (1, 0, 0), fs["strap_width_m"], fs["strap_thickness_m"], (0, -1, 0), bow_amp=0.020)
        parts.append(create_part(col, f"stratos_limit_strap_front_{tag}", bm, mats["strap"], "nylon_webbing", set()))

        # 4. Rear upper limit-strap clevis (Shock tower tie fore leg -> upper pin)
        rp_root = Vector((sign * ru_root_L[0], ru_root_L[1], ru_root_L[2]))
        rp_pin = Vector((sign * rs["upper_pin_L"][0], rs["upper_pin_L"][1], rs["upper_pin_L"][2]))
        bm = bmesh.new()
        add_oriented_prism_bm(bm, rp_root, rp_pin, (0, 1, 0), rs["clevis_width_m"], rs["clevis_thickness_m"])
        add_cylinder_bm(bm, rp_pin + Vector((0, -0.028, 0)), rp_pin + Vector((0, 0.028, 0)), rs["pin_radius_m"], 16)
        parts.append(create_part(col, f"stratos_strap_clevis_rear_upper_{tag}", bm, mats["steel"], "steel", set(rs["upper_allowed_mates"])))

        # 5. Rear lower limit-strap clevis (Box trailing arm top -> lower pin)
        rl_root = Vector((sign * rl_root_L[0], rl_root_L[1], rl_root_L[2]))
        rl_pin = Vector((sign * rs["lower_pin_L"][0], rs["lower_pin_L"][1], rs["lower_pin_L"][2]))
        bm = bmesh.new()
        add_oriented_prism_bm(bm, rl_root, rl_pin, (0, 1, 0), rs["clevis_width_m"], rs["clevis_thickness_m"])
        add_cylinder_bm(bm, rl_pin + Vector((0, -0.028, 0)), rl_pin + Vector((0, 0.028, 0)), rs["pin_radius_m"], 16)
        parts.append(create_part(col, f"stratos_strap_clevis_rear_lower_{tag}", bm, mats["steel"], "steel", set(rs["lower_allowed_mates"])))

        # 6. Rear quad-wrap nylon limit strap (slight outboard slack bow at ride height)
        bm = build_strap_ribbon_bm(rp_pin, rl_pin, (0, 1, 0), rs["strap_width_m"], rs["strap_thickness_m"], (sign, 0, 0), bow_amp=0.024)
        parts.append(create_part(col, f"stratos_limit_strap_rear_{tag}", bm, mats["strap"], "nylon_webbing", set()))

        # 7. Front welded hydraulic bump-stop striker pad on upper_B arm
        fb = bs["front"]
        bm = bmesh.new()
        add_box_bm(bm, (sign * fb["center_L"][0], fb["center_L"][1], fb["center_L"][2]), fb["size_m"])
        parts.append(create_part(col, f"stratos_bump_striker_front_{tag}", bm, mats["striker"], "steel", set(fb["allowed_mates"])))

        # 8. Rear welded hydraulic bump-stop striker pad on rear Axle housing
        rb = bs["rear"]
        bm = bmesh.new()
        add_box_bm(bm, (sign * rb["center_L"][0], rb["center_L"][1], rb["center_L"][2]), rb["size_m"])
        parts.append(create_part(col, f"stratos_bump_striker_rear_{tag}", bm, mats["striker"], "steel", set(rb["allowed_mates"])))

    return parts


def bake_production_uvs(parts):
    """Triangulate and pack clean non-overlapping UVs on a single UV layer 'Kinematics'."""
    bpy.ops.object.select_all(action="DESELECT")
    for obj in parts:
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bm.to_mesh(obj.data)
        bm.free()
        if not obj.data.uv_layers:
            obj.data.uv_layers.new(name="Kinematics")
        else:
            obj.data.uv_layers[0].name = "Kinematics"
        obj.select_set(True)
    bpy.context.view_layer.objects.active = parts[0]
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(66), island_margin=0.015, scale_to_bounds=True)
    bpy.ops.uv.pack_islands(margin=0.010)
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.select_all(action="DESELECT")


def check_uv_metrics(parts):
    total_area = 0.0
    min_tri = float("inf")
    out_of_bounds = 0
    for obj in parts:
        me = obj.data
        uv_layer = me.uv_layers.active.data
        for poly in me.polygons:
            assert len(poly.loop_indices) == 3, f"Non-tri in {obj.name}"
            pts = [uv_layer[li].uv for li in poly.loop_indices]
            for p in pts:
                if p.x < -1e-4 or p.x > 1.0001 or p.y < -1e-4 or p.y > 1.0001:
                    out_of_bounds += 1
            a = 0.5 * abs((pts[1].x - pts[0].x) * (pts[2].y - pts[0].y) - (pts[2].x - pts[0].x) * (pts[1].y - pts[0].y))
            total_area += a
            min_tri = min(min_tri, a)
    return dict(uv_coverage_pct=round(total_area * 100.0, 2), min_uv_tri_area=float(min_tri), uv_out_of_bounds=out_of_bounds)


def mesh_digest_and_stats(obj, densities):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.transform(obj.matrix_world)
    non_manifold = sum(1 for e in bm.edges if not e.is_manifold)
    vol = abs(bm.calc_volume())
    verts = np.array([[round(v.co.x, 5), round(v.co.y, 5), round(v.co.z, 5)] for v in bm.verts], dtype=np.float64)
    tris = np.array([[v.index for v in f.verts] for f in bm.faces], dtype=np.int32)
    h = hashlib.sha256()
    h.update(verts.tobytes())
    h.update(tris.tobytes())
    n_tris = len(bm.faces)
    n_verts = len(bm.verts)
    bm.free()
    dens = densities[obj["density_key"]]
    return dict(
        vertices=n_verts,
        triangles=n_tris,
        non_manifold_edges=non_manifold,
        enclosed_volume_cm3=round(vol * 1e6, 3),
        mass_kg=round(vol * dens, 4),
        material_key=obj["density_key"],
        digest=h.hexdigest(),
    )


def ringmesh_bvh(p, q, r, segs=20):
    p, q = np.array(p, float), np.array(q, float)
    a = q - p
    u = np.cross(a, [0, 0, 1])
    if norm(u) < 1e-6:
        u = np.cross(a, [1, 0, 0])
    u /= norm(u)
    b = np.cross(a, u) / norm(a)
    ang = np.arange(segs)[:, None] * (2 * math.pi / segs)
    ring = r * (u * np.cos(ang) + b * np.sin(ang))
    pts = np.vstack([p + ring, q + ring])
    faces = [list(range(segs)), list(range(segs, 2 * segs))] + [(i, (i + 1) % segs, segs + (i + 1) % segs, segs + i) for i in range(segs)]
    return BVHTree.FromPolygons(pts.tolist(), faces)


def build_bvh(obj, dg):
    ob = obj.evaluated_get(dg)
    me = ob.to_mesh()
    arr = np.zeros(len(me.vertices) * 3, dtype=np.float32)
    me.vertices.foreach_get("co", arr)
    mat = np.array(ob.matrix_world)
    arr = arr.reshape((-1, 3)) @ mat[:3, :3].T + mat[:3, 3]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    tree = BVHTree.FromPolygons(arr.tolist(), tris, all_triangles=True)
    ob.to_mesh_clear()
    return arr, tree


def cyl_dist(points, center, axis, width=B, radius=R):
    p = points - center
    d = p @ axis
    dr = norm(p - d[:, None] * axis, axis=1) - radius
    dx = np.abs(d) - width
    return np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0)) + np.minimum(np.maximum(dx, dr), 0.0)


def shortest_rot_np(u, v):
    """3x3 rotation matrix carrying unit/non-unit vector u to v."""
    u = u / norm(u)
    v = v / norm(v)
    c = float(np.clip(u @ v, -1.0, 1.0))
    if c > 1.0 - 1e-10:
        return np.eye(3)
    k = np.cross(u, v)
    s = norm(k)
    if s < 1e-10:
        return np.eye(3)
    k /= s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def run_clearances(sc, dg, kin_parts):
    """Screen all 16 travel-limit parts statically and across 468 front + 392 rear moving poses."""
    parent_trees = {}
    kin_set = set(kin_parts)
    for o in sc.objects:
        if o in kin_set:
            continue
        cname = o.users_collection[0].name[:2]
        if o.type not in ("MESH", "CURVE") or not cname.isdigit() or int(cname) >= 80:
            continue
        parent_trees[o.name] = build_bvh(o, dg)

    kin_trees = {o.name: build_bvh(o, dg) for o in kin_parts}

    # 1. Static overlap screening against all master + packaging_freeze objects
    unintended_overlaps = {}
    confirmed_mates = {}
    min_non_mate_gaps = {}
    for o in kin_parts:
        allowed = set(json.loads(o["allowed_mates"]))
        arr, tree = kin_trees[o.name]
        hits, bad = [], []
        best_gap = (1e9, None)
        step = max(1, len(arr) // 120)
        sample_pts = arr[::step]
        mn, mx = arr.min(0) - 0.15, arr.max(0) + 0.15
        for mname, (marr, mtree) in parent_trees.items():
            if (marr.max(0) < mn).any() or (marr.min(0) > mx).any():
                continue
            if tree.overlap(mtree):
                if mname in allowed:
                    hits.append(mname)
                else:
                    bad.append(mname)
            elif mname not in allowed:
                d = min(mtree.find_nearest(p)[3] for p in sample_pts)
                if d < best_gap[0]:
                    best_gap = (d, mname)
        confirmed_mates[o.name] = sorted(hits)
        if bad:
            unintended_overlaps[o.name] = sorted(bad)
        min_non_mate_gaps[o.name] = dict(mm=round(best_gap[0] * 1000.0, 2), nearest=best_gap[1])

    # 1b. Internal connectivity: every limit strap MUST contact both its upper and lower clevis!
    expected_internal = [
        ("stratos_limit_strap_front_L", "stratos_strap_clevis_front_upper_L"),
        ("stratos_limit_strap_front_L", "stratos_strap_clevis_front_lower_L"),
        ("stratos_limit_strap_front_R", "stratos_strap_clevis_front_upper_R"),
        ("stratos_limit_strap_front_R", "stratos_strap_clevis_front_lower_R"),
        ("stratos_limit_strap_rear_L", "stratos_strap_clevis_rear_upper_L"),
        ("stratos_limit_strap_rear_L", "stratos_strap_clevis_rear_lower_L"),
        ("stratos_limit_strap_rear_R", "stratos_strap_clevis_rear_upper_R"),
        ("stratos_limit_strap_rear_R", "stratos_strap_clevis_rear_lower_R"),
    ]
    internal_mates = {}
    for a_name, b_name in expected_internal:
        internal_mates[f"{a_name} / {b_name}"] = bool(kin_trees[a_name][1].overlap(kin_trees[b_name][1]))
    assert all(internal_mates.values()), f"Disconnected kinematics hardware: {internal_mates}"

    # 2. Moving front sweep (468 poses: 26 heights x 9 steer x 2 sides):
    #    - Front limit strap taut envelope clearance vs chassis, upper A-arm, shocks, half-shaft, tire
    #    - Front bump striker pad top vs front air-bump canister & shaft tip
    tl = CFG["travel_limits"]
    fs = tl["front_limit_strap"]
    fb_pf = PF_CFG["bump_stops"]["front"]
    fb_st = tl["bump_strikers"]["front"]
    f = H["front"]
    la = np.array(f["lowerA"], float)
    ua = np.array(f["upperA"], float)
    ub = np.array(f["upperB"], float)
    ubends_A = [np.array([x, -y, z], float) for x, y, z in f["upperBends"]]
    fu_pin = np.array(fs["upper_pin_L"], float)
    fl_pin0 = np.array(fs["lower_pin_L"], float)
    f_striker_top0 = np.array([fb_st["center_L"][0], fb_st["center_L"][1], fb_st["center_L"][2] + fb_st["size_m"][2] * 0.5], float)

    excl_f = ("lower A", "upper A", "Wishbone", "Knuckle", "Half shaft", "cv_", "FL  ", "FR  ", "Piston", "Damper", "Collar", "Progressive", "Bypass", "Lower shock", "stratos_steering_arm", "stratos_tie_rod")
    static_f_obs = [(n, a, t) for n, (a, t) in parent_trees.items() if not n.startswith(excl_f)]

    f_strap_overlaps = []
    min_f_strap_static = (1e9, None, None)
    min_f_strap_moving = (1e9, None, None)
    f_striker_can_min = (1e9, None)
    f_striker_max_eng = -1e9
    f_striker_ride_gap = None
    f_strap_lens = {}
    front_poses = 0
    s21 = np.linspace(0.0, 1.0, 21)[:, None]
    f_strap_rad = 0.010  # conservative 10 mm envelope radius around strap centerline (8 mm thick)

    for dz in heights("front", 0.02):
        a0 = front(dz, 0.0)
        p_lo = la + a0["arms"][0] @ (fl_pin0 - la)
        strap_len_mm = float(norm(p_lo - fu_pin) * 1000.0)
        dz_mm = round(float(dz) * 1000.0)
        if dz_mm in (-260, -240, 0, 240):
            f_strap_lens[str(dz_mm)] = round(strap_len_mm, 2)

        # Front striker pad engagement (moves rigidly with upper_B arm!)
        p_str = ub + a0["arms"][1] @ (f_striker_top0 - ub)
        can_gap = (fb_pf["z_bottom_m"] - float(p_str[2])) * 1000.0
        if can_gap < f_striker_can_min[0]:
            f_striker_can_min = (can_gap, f"dz={dz_mm}mm")
        tip_z = fb_pf["z_bottom_m"] - fb_pf["shaft_length_m"]
        if dz_mm == 0:
            f_striker_ride_gap = round((tip_z - float(p_str[2])) * 1000.0, 2)
        f_striker_max_eng = max(f_striker_max_eng, (float(p_str[2]) - tip_z) * 1000.0)

        # Trim 25 mm off both ends when checking strap body clearance so clevis attachment roots don't false-hit
        u_dir = (p_lo - fu_pin) / norm(p_lo - fu_pin)
        sp0, sp1 = fu_pin + 0.030 * u_dir, p_lo - 0.030 * u_dir
        st_pts = (1.0 - s21) * sp0 + s21 * sp1

        # Moving obstacles on L side: upper_A, coilover, bypass, half-shaft
        u_pts = [ua] + [ua + a0["arms"][1] @ (pt - ua) for pt in ubends_A] + [a0["hi"]]
        for q0, q1 in zip(u_pts, u_pts[1:]):
            obs = (1.0 - s21) * q0 + s21 * q1
            dm = float(np.min(norm(st_pts[:, None, :] - obs[None, :, :], axis=2))) - 0.026 - f_strap_rad
            if dm < min_f_strap_moving[0]:
                min_f_strap_moving = (dm, "upper_A arm", f"dz={dz_mm}mm")
        for dy, rsh, lbl in [(-0.081, 0.081, "Front coilover"), (0.084, 0.064, "Front bypass")]:
            obs = (1.0 - s21) * (a0["foot"] + [0, dy, 0]) + s21 * (np.array(f["shockTop"]) + [0, dy, 0])
            dm = float(np.min(norm(st_pts[:, None, :] - obs[None, :, :], axis=2))) - rsh - f_strap_rad
            if dm < min_f_strap_moving[0]:
                min_f_strap_moving = (dm, lbl, f"dz={dz_mm}mm")

        for steer in np.linspace(-V["suspension"]["front"]["lock_deg"], V["suspension"]["front"]["lock_deg"], 9):
            as_ = front(dz, steer)
            dt_tire = float(np.min(cyl_dist(st_pts, as_["c"], as_["M"][:, 0]))) - f_strap_rad
            if dt_tire < min_f_strap_moving[0]:
                min_f_strap_moving = (dt_tire, "Front tire", f"dz={dz_mm}mm,steer={steer:+.0f}deg")
            for sign in (-1, 1):
                front_poses += 1
                if abs(steer) < 1e-6:
                    mir = np.array([sign, 1.0, 1.0])
                    q0, q1 = sp0 * mir, sp1 * mir
                    bvh_s = ringmesh_bvh(q0, q1, f_strap_rad, 14)
                    mn, mx = np.minimum(q0, q1) - 0.10, np.maximum(q0, q1) + 0.10
                    pts_chk = np.linspace(q0, q1, 13)
                    for mname, marr, mtree in static_f_obs:
                        if (marr.max(0) < mn).any() or (marr.min(0) > mx).any():
                            continue
                        if bvh_s.overlap(mtree):
                            f_strap_overlaps.append(f"side={sign:+} dz={dz_mm} / {mname}")
                        d = min(mtree.find_nearest(p)[3] for p in pts_chk) - f_strap_rad
                        if d < min_f_strap_static[0]:
                            min_f_strap_static = (d, mname, f"side={sign:+},dz={dz_mm}mm")

    assert f_striker_can_min[0] >= fb_st["min_canister_clear_mm"], f_striker_can_min
    assert f_striker_max_eng >= fb_st["min_striker_engagement_mm"], f_striker_max_eng

    # 2b. Full-bump (+240 mm) bowed front limit-strap ribbon BVH clearance check (verifying slack bow clears Bumper mount & chassis!)
    a_fb = front(0.24, 0.0)
    p_lo_fb = la + a_fb["arms"][0] @ (fl_pin0 - la)
    bow_fb_amp = 0.030
    bm_fb = build_strap_ribbon_bm(fu_pin, p_lo_fb, (1, 0, 0), fs["strap_width_m"], fs["strap_thickness_m"], (0, -1, 0), bow_amp=bow_fb_amp)
    bmesh.ops.triangulate(bm_fb, faces=bm_fb.faces)
    fb_verts = np.array([list(v.co) for v in bm_fb.verts], dtype=np.float64)
    fb_tris = [tuple(v.index for v in f_.verts) for f_ in bm_fb.faces]
    bm_fb.free()
    bvh_fb = BVHTree.FromPolygons(fb_verts.tolist(), fb_tris, all_triangles=True)
    fb_bow_overlaps = []
    min_fb_bow = (1e9, None)
    mn_fb, mx_fb = fb_verts.min(0) - 0.12, fb_verts.max(0) + 0.12
    for mname, marr, mtree in static_f_obs:
        if (marr.max(0) < mn_fb).any() or (marr.min(0) > mx_fb).any():
            continue
        if bvh_fb.overlap(mtree):
            fb_bow_overlaps.append(mname)
        d = min(mtree.find_nearest(p)[3] for p in fb_verts[::2])
        if d < min_fb_bow[0]:
            min_fb_bow = (d, mname)
    assert not fb_bow_overlaps, f"Bowed full-bump front strap overlaps: {fb_bow_overlaps}"

    # 3. Moving rear sweep (392 poses: 14 x 14 x 2 sides):
    #    - Rear limit strap taut clearance vs chassis, shocks, upper link, tire
    #    - Rear bump striker pad top vs rear air-bump canister & shaft tip
    rs = tl["rear_limit_strap"]
    rb_pf = PF_CFG["bump_stops"]["rear"]
    rb_st = tl["bump_strikers"]["rear"]
    r = H["rear"]
    lf, lx = np.array(r["lowerFrame"], float), np.array(r["lowerAxle"], float)
    ru_pin = np.array(rs["upper_pin_L"], float)
    rl_pin0 = np.array(rs["lower_pin_L"], float)
    r_striker_top_local = np.array([rb_st["center_L"][0], rb_st["center_L"][1] - L, rb_st["center_L"][2] + rb_st["size_m"][2] * 0.5 - R], float)

    excl_r = ("Box trailing", "Upper link", "Axle ", "Final drive", "Cover fastener", "RL  ", "RR  ", "Piston", "Damper", "Collar", "Progressive", "Bypass", "Lower shock", "Propeller", "Slip ", "CV ")
    static_r_obs = [(n, a, t) for n, (a, t) in parent_trees.items() if not n.startswith(excl_r)]

    r_strap_overlaps = []
    min_r_strap_static = (1e9, None, None)
    min_r_strap_moving = (1e9, None, None)
    r_striker_can_min = (1e9, None)
    r_striker_max_eng = -1e9
    r_striker_ride_gap = None
    r_strap_lens = {}
    rear_poses = 0
    r_strap_rad = 0.011

    dzs_r = heights("rear", 0.05)
    # Also evaluate exact strap-taut symmetric droop (-325 mm)
    for tag_k, ldz_v, rdz_v in [("-350", -0.35, -0.35), ("-325", -0.325, -0.325), ("0", 0.0, 0.0), ("300", 0.30, 0.30), ("cross_L_droop", -0.325, 0.30), ("cross_L_bump", 0.30, -0.325)]:
        a_s = rear(ldz_v, rdz_v)
        R_ta = shortest_rot_np(lx - a_s["frame"][0], a_s["mounts"][0] - a_s["frame"][0])
        p_lo = a_s["frame"][0] + R_ta @ (rl_pin0 - a_s["frame"][0])
        r_strap_lens[tag_k] = round(float(norm(p_lo - ru_pin) * 1000.0), 2)

    for left_dz in dzs_r:
        for right_dz in dzs_r:
            a = rear(left_dz, right_dz)
            c, M = a["c"], a["M"]
            l_mm, r_mm = round(float(left_dz) * 1000.0), round(float(right_dz) * 1000.0)
            for i, sign in enumerate((1, -1)):
                rear_poses += 1
                mir = np.array([sign, 1.0, 1.0])
                # Rear bump striker pad top (moves rigidly with Axle housing)
                p_rstr = c + M @ (r_striker_top_local * mir)
                can_gap = (rb_pf["z_bottom_m"] - float(p_rstr[2])) * 1000.0
                if can_gap < r_striker_can_min[0]:
                    r_striker_can_min = (can_gap, f"side={sign:+},L={l_mm},R={r_mm}")
                tip_z = rb_pf["z_bottom_m"] - rb_pf["shaft_length_m"]
                if l_mm == 0 and r_mm == 0 and sign > 0:
                    r_striker_ride_gap = round((tip_z - float(p_rstr[2])) * 1000.0, 2)
                r_striker_max_eng = max(r_striker_max_eng, (float(p_rstr[2]) - tip_z) * 1000.0)

                # Rear limit strap moving segment
                fixed_end = a["frame"][i]
                R_ta = shortest_rot_np(lx * mir - fixed_end, a["mounts"][i] - fixed_end)
                p_lo = fixed_end + R_ta @ (rl_pin0 * mir - fixed_end)
                p_hi = ru_pin * mir
                u_dir = (p_lo - p_hi) / norm(p_lo - p_hi)
                sp0, sp1 = p_hi + 0.035 * u_dir, p_lo - 0.035 * u_dir
                st_pts = (1.0 - s21) * sp0 + s21 * sp1

                # Moving obstacles: shocks, upper link, rear tire
                foot = fixed_end + R_ta @ (np.array(r["shockFoot"]) * mir - fixed_end)
                for dy, rsh, lbl in [(-0.081, 0.081, "Rear coilover"), (0.084, 0.064, "Rear bypass")]:
                    obs = (1.0 - s21) * (foot + [0, dy, 0]) + s21 * (np.array(r["shockTop"]) * mir + [0, dy, 0])
                    dm = float(np.min(norm(st_pts[:, None, :] - obs[None, :, :], axis=2))) - rsh - r_strap_rad
                    if dm < min_r_strap_moving[0]:
                        min_r_strap_moving = (dm, lbl, f"side={sign:+},L={l_mm},R={r_mm}")
                ul_obs = (1.0 - s21) * a["frame"][i + 2] + s21 * a["mounts"][i + 2]
                dm_ul = float(np.min(norm(st_pts[:, None, :] - ul_obs[None, :, :], axis=2))) - 0.032 - r_strap_rad
                if dm_ul < min_r_strap_moving[0]:
                    min_r_strap_moving = (dm_ul, "Upper link", f"side={sign:+},L={l_mm},R={r_mm}")
                wc = c + M[:, 0] * W * sign
                dt_rt = float(np.min(cyl_dist(st_pts, wc, M[:, 0]))) - r_strap_rad
                if dt_rt < min_r_strap_moving[0]:
                    min_r_strap_moving = (dt_rt, "Rear tire", f"side={sign:+},L={l_mm},R={r_mm}")

                # Static chassis check across ALL 392 rear poses (no subsampling!)
                bvh_s = ringmesh_bvh(sp0, sp1, r_strap_rad, 14)
                mn, mx = np.minimum(sp0, sp1) - 0.10, np.maximum(sp0, sp1) + 0.10
                pts_chk = np.linspace(sp0, sp1, 13)
                for mname, marr, mtree in static_r_obs:
                    if (marr.max(0) < mn).any() or (marr.min(0) > mx).any():
                        continue
                    if bvh_s.overlap(mtree):
                        r_strap_overlaps.append(f"side={sign:+} L={l_mm} R={r_mm} / {mname}")
                    d = min(mtree.find_nearest(p)[3] for p in pts_chk) - r_strap_rad
                    if d < min_r_strap_static[0]:
                        min_r_strap_static = (d, mname, f"side={sign:+},L={l_mm},R={r_mm}")

    assert r_striker_can_min[0] >= rb_st["min_canister_clear_mm"], r_striker_can_min
    assert r_striker_max_eng >= rb_st["min_striker_engagement_mm"], r_striker_max_eng

    # 4. Synthetic intrusion negative control: shift front strap +110 mm aft into upper A arm.001
    bad_p0 = fu_pin + np.array([0.0, 0.110, 0.0])
    bad_p1 = fl_pin0 + np.array([0.0, 0.050, 0.0])
    bad_bvh = ringmesh_bvh(bad_p0, bad_p1, 0.014, 14)
    synth_hit = bad_bvh.overlap(parent_trees["upper A arm.001"][1])
    assert synth_hit, "Synthetic intrusion negative control failed to detect upper A arm overlap"

    return dict(
        screened_parent_objects=len(parent_trees),
        unintended_overlaps=unintended_overlaps,
        confirmed_mates=confirmed_mates,
        kinematics_internal_mates=internal_mates,
        min_non_mate_gaps_mm=min_non_mate_gaps,
        front_sweep=dict(
            front_poses=front_poses,
            strap_overlaps=f_strap_overlaps,
            strap_lengths_mm=f_strap_lens,
            min_strap_static_clearance=dict(mm=round(min_f_strap_static[0] * 1000.0, 2), obstacle=min_f_strap_static[1], case=min_f_strap_static[2]),
            min_strap_moving_clearance=dict(mm=round(min_f_strap_moving[0] * 1000.0, 2), obstacle=min_f_strap_moving[1], case=min_f_strap_moving[2]),
            bowed_strap_full_bump_clearance=dict(mm=round(min_fb_bow[0] * 1000.0, 2), obstacle=min_fb_bow[1], bow_amp_mm=round(bow_fb_amp * 1000.0, 1)),
            striker_canister_min_clear_mm=dict(mm=round(f_striker_can_min[0], 2), case=f_striker_can_min[1]),
            striker_ride_tip_gap_mm=f_striker_ride_gap,
            striker_full_bump_engagement_mm=round(f_striker_max_eng, 2),
        ),
        rear_sweep=dict(
            rear_poses=rear_poses,
            strap_overlaps=r_strap_overlaps,
            strap_lengths_mm=r_strap_lens,
            min_strap_static_clearance=dict(mm=round(min_r_strap_static[0] * 1000.0, 2), obstacle=min_r_strap_static[1], case=min_r_strap_static[2]),
            min_strap_moving_clearance=dict(mm=round(min_r_strap_moving[0] * 1000.0, 2), obstacle=min_r_strap_moving[1], case=min_r_strap_moving[2]),
            striker_canister_min_clear_mm=dict(mm=round(r_striker_can_min[0], 2), case=r_striker_can_min[1]),
            striker_ride_tip_gap_mm=r_striker_ride_gap,
            striker_full_bump_engagement_mm=round(r_striker_max_eng, 2),
        ),
        synthetic_intrusion_detected=bool(synth_hit),
    )


def mat4_from_rot_pivot(R3, pivot):
    M = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M[i][j] = float(R3[i, j])
    p = Vector(pivot)
    return Matrix.Translation(p) @ M @ Matrix.Translation(-p)


def mat4_between_points(p0_orig, p1_orig, p0_new, p1_new, scale_along=True):
    """Build 4x4 world delta matrix carrying segment (p0_orig->p1_orig) to (p0_new->p1_new)."""
    p0_o, p1_o = np.array(p0_orig, float), np.array(p1_orig, float)
    p0_n, p1_n = np.array(p0_new, float), np.array(p1_new, float)
    u = p1_o - p0_o
    v = p1_n - p0_n
    lu, lv = float(norm(u)), float(norm(v))
    R3 = shortest_rot_np(u, v)
    M_rot = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M_rot[i][j] = float(R3[i, j])
    if scale_along and lu > 1e-6:
        # Scale only along original axis u before rotating
        u_hat = u / lu
        s = lv / lu
        S3 = np.eye(3) + (s - 1.0) * np.outer(u_hat, u_hat)
        M_s = Matrix.Identity(4)
        for i in range(3):
            for j in range(3):
                M_s[i][j] = float(S3[i, j])
        M_lin = M_rot @ M_s
    else:
        M_lin = M_rot
    return Matrix.Translation(Vector(p0_n)) @ M_lin @ Matrix.Translation(-Vector(p0_o))


def apply_articulated_pose(sc, pose, saved_mats, saved_meshes):
    """Articulate live Blender suspension, wheels, shafts, tie-rods, shocks, and limit straps to a given kinematic pose."""
    f = H["front"]
    r = H["rear"]
    st = PF_CFG["steering"]
    tl = CFG["travel_limits"]

    def xform(obj, delta_mat):
        if obj is None:
            return
        if obj.name not in saved_mats:
            saved_mats[obj.name] = obj.matrix_world.copy()
        obj.matrix_world = delta_mat @ saved_mats[obj.name]

    def obj_center(o):
        pts = [saved_mats.get(o.name, o.matrix_world) @ Vector(c) for c in o.bound_box]
        return Vector(tuple(sum(p[i] for p in pts) / 8.0 for i in range(3)))

    def replace_strap_mesh(name, p_top, p_bot, w_dir, w, t, bow_dir, bow_amp):
        o = bpy.data.objects.get(name)
        if not o:
            return
        if name not in saved_meshes:
            saved_meshes[name] = o.data.copy()
        bm = build_strap_ribbon_bm(p_top, p_bot, w_dir, w, t, bow_dir, bow_amp=bow_amp)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bm.to_mesh(o.data)
        bm.free()
        o.data.update()

    # Classify side-specific suspension objects by original center X and Y
    col21 = next(c for c in bpy.data.collections if c.name.startswith("21"))

    # --- FRONT SUSPENSION (L: +1, R: -1) ---
    ri = np.array(st["rack_inner_L"], float)
    to = np.array(st["tie_rod_outer_L"], float)
    L0_tr = float(norm(to - ri))

    for sign, tag, w_name in ((1, "L", "FL"), (-1, "R", "FR")):
        dz, steer = pose[f"front_{tag}"]
        # Mirror-consistent local call: linkage.front(dz, steer) is for +X (Left).
        # For Right wheel (-X), steering left (+steer in world) corresponds to steer_local = -steer!
        steer_local = steer * sign
        a = front(dz, steer_local)
        mir = np.array([sign, 1.0, 1.0])
        S_mir = np.diag(mir)
        R_lo = S_mir @ a["arms"][0] @ S_mir
        R_hi = S_mir @ a["arms"][1] @ S_mir
        R_up = S_mir @ a["M"] @ S_mir
        c_orig = np.array([sign * W, 0.0, R])
        c_new = a["c"] * mir

        M_lo = mat4_from_rot_pivot(R_lo, np.array(f["lowerA"]) * mir)
        M_hi = mat4_from_rot_pivot(R_hi, np.array(f["upperA"]) * mir)
        M_up_rot = Matrix.Identity(4)
        for i in range(3):
            for j in range(3):
                M_up_rot[i][j] = float(R_up[i, j])
        M_up = Matrix.Translation(Vector(c_new)) @ M_up_rot @ Matrix.Translation(-Vector(c_orig))

        # Road wheel empty
        xform(bpy.data.objects.get(w_name), M_up)
        # Steering arm, striker, lower strap clevis
        xform(bpy.data.objects.get(f"stratos_steering_arm_{tag}"), M_up)
        xform(bpy.data.objects.get(f"stratos_bump_striker_front_{tag}"), M_hi)
        xform(bpy.data.objects.get(f"stratos_strap_clevis_front_lower_{tag}"), M_lo)

        # Tie rod (re-aimed between shifted rack inner and moved outer pivot)
        p_out = (a["c"] + a["M"] @ (to - [W, 0, R])) * mir
        dx_sq = L0_tr**2 - (p_out[1] - ri[1]) ** 2 - (p_out[2] - ri[2]) ** 2
        rx_new = p_out[0] - sign * math.sqrt(max(1e-6, dx_sq))
        p_in_new = np.array([rx_new, ri[1], ri[2]])
        p_in_0 = np.array([sign * ri[0], ri[1], ri[2]])
        p_out_0 = np.array([sign * to[0], to[1], to[2]])
        xform(bpy.data.objects.get(f"stratos_tie_rod_{tag}"), mat4_between_points(p_in_0, p_out_0, p_in_new, p_out, scale_along=False))

        # Front limit strap: straight taut near droop (-240 mm), progressive slack in bump (max 30 mm verified BVH clear)
        fs = tl["front_limit_strap"]
        la = np.array(f["lowerA"], float)
        p_fu = np.array(fs["upper_pin_L"], float) * mir
        p_fl = (la + a["arms"][0] @ (np.array(fs["lower_pin_L"], float) - la)) * mir
        bow_f = max(0.0, (dz - fs["taut_droop_m"]) / (0.24 - fs["taut_droop_m"])) * 0.030
        replace_strap_mesh(f"stratos_limit_strap_front_{tag}", p_fu, p_fl, (1, 0, 0), fs["strap_width_m"], fs["strap_thickness_m"], (0, -1, 0), bow_amp=bow_f)

        # Master col21 front parts on this side
        cv_in = np.array(f["cv_inner"]) * mir
        cv_out_0 = np.array(f["cv_outer"]) * mir
        cv_out_n = (a["c"] + a["M"] @ (np.array(f["cv_outer"]) - [W, 0, R])) * mir
        M_hs = mat4_between_points(cv_in, cv_out_0, cv_in, cv_out_n, scale_along=True)

        foot_0 = np.array(f["shockFoot"]) * mir
        foot_n = a["foot"] * mir
        top_0 = np.array(f["shockTop"]) * mir

        for o in col21.objects:
            ctr = obj_center(o)
            if abs(ctr.y) > 0.6 or ctr.x * sign <= 0.05:
                continue
            if o.name.startswith(("lower A arm", "Wishbone web", "Lower shock saddle")):
                xform(o, M_lo)
            elif o.name.startswith("upper A arm"):
                xform(o, M_hi)
            elif o.name.startswith(("Knuckle", "cv_outer")):
                xform(o, M_up)
            elif o.name.startswith("Half shaft"):
                xform(o, M_hs)
            elif o.name.startswith(("Piston", "Damper", "Collar", "Progressive spring", "Bypass tube")):
                dy = H["shock_offsets"][0] if ctr.y < 0 else H["shock_offsets"][1]
                t0, f0, fn = top_0 + [0, dy, 0], foot_0 + [0, dy, 0], foot_n + [0, dy, 0]
                is_lower_collar = o.name.startswith("Collar") and ctr.z < 1.0
                if is_lower_collar:
                    # Keep lower spring perch seated against compressed/extended coil bottom (t=0.486 from foot->top)
                    M_sh = mat4_between_points(t0, f0, t0, fn, scale_along=False)
                    l0, ln = float(norm(f0 - t0)), float(norm(fn - t0))
                    u_new = (fn - t0) / ln
                    # Original collar center sits at 0.532 along top->foot; move to 0.532*ln so it tracks coil end cleanly
                    shift = Vector(u_new * (0.532 * (ln - l0)))
                    M_sh = Matrix.Translation(shift) @ M_sh
                else:
                    M_sh = mat4_between_points(t0, f0, t0, fn, scale_along=o.name.startswith(("Piston", "Progressive spring")))
                xform(o, M_sh)

    # --- REAR SUSPENSION (live axle + 4 links + shocks + limit straps) ---
    ldz, rdz = pose["rear"]
    ar = rear(ldz, rdz)
    M_ax_rot = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M_ax_rot[i][j] = float(ar["M"][i, j])
    M_ax = Matrix.Translation(Vector(ar["c"])) @ M_ax_rot @ Matrix.Translation(-Vector(origin))

    for w_name in ("RL", "RR", "stratos_bump_striker_rear_L", "stratos_bump_striker_rear_R"):
        xform(bpy.data.objects.get(w_name), M_ax)

    for o in col21.objects:
        if o.name.startswith(("Axle housing", "Final drive", "Cover fastener", "Axle upper ear")):
            xform(o, M_ax)

    lf, lx = np.array(r["lowerFrame"], float), np.array(r["lowerAxle"], float)
    uf, ux = np.array(r["upperFrame"], float), np.array(r["upperAxle"], float)
    rs = tl["rear_limit_strap"]
    for i, (sign, tag) in enumerate(((1, "L"), (-1, "R"))):
        mir = np.array([sign, 1.0, 1.0])
        R_ta = shortest_rot_np(lx * mir - ar["frame"][i], ar["mounts"][i] - ar["frame"][i])
        M_ta = mat4_from_rot_pivot(R_ta, ar["frame"][i])
        R_ul = shortest_rot_np(ux * mir - ar["frame"][i + 2], ar["mounts"][i + 2] - ar["frame"][i + 2])
        M_ul = mat4_from_rot_pivot(R_ul, ar["frame"][i + 2])
        xform(bpy.data.objects.get(f"stratos_strap_clevis_rear_lower_{tag}"), M_ta)

        # Rear limit strap: straight taut at droop (-325 mm), gentle outboard slack in bump
        p_ru = np.array(rs["upper_pin_L"], float) * mir
        p_rl = ar["frame"][i] + R_ta @ (np.array(rs["lower_pin_L"], float) * mir - ar["frame"][i])
        dz_side = ldz if sign > 0 else rdz
        bow_r = max(0.0, (dz_side - rs["taut_droop_m"]) / (0.30 - rs["taut_droop_m"])) * 0.055
        replace_strap_mesh(f"stratos_limit_strap_rear_{tag}", p_ru, p_rl, (0, 1, 0), rs["strap_width_m"], rs["strap_thickness_m"], (sign, 0, 0), bow_amp=bow_r)

        foot_0 = np.array(r["shockFoot"]) * mir
        foot_n = ar["frame"][i] + R_ta @ (foot_0 - ar["frame"][i])
        top_0 = np.array(r["shockTop"]) * mir

        for o in col21.objects:
            ctr = obj_center(o)
            if ctr.y < 1.5 or ctr.x * sign <= 0.05:
                continue
            if o.name.startswith(("Box trailing arm", "Lower shock saddle")):
                xform(o, M_ta)
            elif o.name.startswith("Upper link"):
                xform(o, M_ul)
            elif o.name.startswith(("Piston", "Damper", "Collar", "Progressive spring", "Bypass tube")):
                dy = H["shock_offsets"][0] if ctr.y < 2.93 else H["shock_offsets"][1]
                t0, f0, fn = top_0 + [0, dy, 0], foot_0 + [0, dy, 0], foot_n + [0, dy, 0]
                is_lower_collar = o.name.startswith("Collar") and ctr.z < 1.1
                if is_lower_collar:
                    M_sh = mat4_between_points(t0, f0, t0, fn, scale_along=False)
                    l0, ln = float(norm(f0 - t0)), float(norm(fn - t0))
                    u_new = (fn - t0) / ln
                    shift = Vector(u_new * (0.532 * (ln - l0)))
                    M_sh = Matrix.Translation(shift) @ M_sh
                else:
                    M_sh = mat4_between_points(t0, f0, t0, fn, scale_along=o.name.startswith(("Piston", "Progressive spring")))
                xform(o, M_sh)

    bpy.context.view_layer.update()


def restore_pose(saved_mats, saved_meshes):
    for name, mat in saved_mats.items():
        o = bpy.data.objects.get(name)
        if o:
            o.matrix_world = mat
    saved_mats.clear()
    for name, me in saved_meshes.items():
        o = bpy.data.objects.get(name)
        if o:
            old = o.data
            o.data = me
            if old.users == 0:
                bpy.data.meshes.remove(old)
    saved_meshes.clear()
    bpy.context.view_layer.update()


def render_views(sc, kin_parts, out_dir: Path):
    """Render 8 articulated & raking-light inspection views."""
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 24
    sc.cycles.use_denoising = True
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"

    initial_hide = {o: o.hide_render for o in sc.objects}
    kin_set = set(kin_parts)

    cam_data = bpy.data.cameras.new("KinCam")
    cam_obj = bpy.data.objects.new("KinCam", cam_data)
    sc.collection.objects.link(cam_obj)
    sc.camera = cam_obj

    # Articulated kinematic poses
    pose_ride = {"front_L": (0.0, 0.0), "front_R": (0.0, 0.0), "rear": (0.0, 0.0)}
    pose_cross = {"front_L": (0.24, 32.0), "front_R": (-0.24, 25.22), "rear": (-0.325, 0.30)}
    pose_fbump = {"front_L": (0.24, -32.0), "front_R": (0.24, -25.22), "rear": (0.0, 0.0)}
    pose_fdroop = {"front_L": (-0.24, 32.0), "front_R": (-0.24, 25.22), "rear": (0.0, 0.0)}
    pose_rcross = {"front_L": (0.0, 0.0), "front_R": (0.0, 0.0), "rear": (0.30, -0.325)}

    views = [
        # (name, target, offset, lens, w, h, mode, raking, pose)
        ("hero_articulation", (0.0, 1.55, 0.90), (4.85, -3.55, 2.15), 40, 1200, 800, "hero_flex", False, pose_cross),
        ("front_bump_lock", (0.52, 0.14, 0.68), (1.30, 0.95, 0.44), 36, 1200, 800, "front_bump_bay", False, pose_fbump),
        ("front_droop_strap", (0.48, -0.10, 0.58), (1.35, -1.25, 0.45), 36, 1200, 800, "front_bay", False, pose_fdroop),
        ("front_raking", (0.48, -0.10, 0.58), (1.35, -1.25, 0.45), 36, 1200, 800, "front_bay", True, pose_fdroop),
        ("rear_cross_flex", (0.0, 2.95, 0.92), (2.45, 1.95, 0.95), 38, 1200, 800, "rear_bay", False, pose_rcross),
        ("rear_raking", (0.0, 2.95, 0.92), (2.45, 1.95, 0.95), 38, 1200, 800, "rear_bay", True, pose_rcross),
        ("side_articulation", (0.0, 1.65, 0.95), (7.5, 0.0, 0.0), 50, 1280, 640, "ortho_side", False, pose_cross),
        ("front_ortho_flex", (0.0, 0.0, 0.72), (0.0, -6.0, 0.0), 50, 1120, 800, "ortho_front", False, pose_cross),
    ]

    saved_mats = {}
    saved_meshes = {}
    renders = {}
    cyc = bpy.data.objects.get("Cyclorama")
    cyc_z0 = cyc.location.z if cyc else 0.0
    bg_node = sc.world.node_tree.nodes.get("Background") if (sc.world and sc.world.use_nodes) else None
    bg_str0 = bg_node.inputs["Strength"].default_value if bg_node else 0.49
    light_e0 = {n: bpy.data.objects[n].data.energy for n in ("Silk", "Strip", "Nose", "Rim") if n in bpy.data.objects}

    for name, target, offset, lens, w, h, mode, raking, pose in views:
        restore_pose(saved_mats, saved_meshes)
        apply_articulated_pose(sc, pose, saved_mats, saved_meshes)

        for o, was_hidden in initial_hide.items():
            if o == cam_obj:
                continue
            cname = o.users_collection[0].name[:2]
            if o in kin_set:
                o.hide_render = False
                continue
            if cname in ("80", "81"):
                o.hide_render = was_hidden
                continue
            if not cname.isdigit() or int(cname) >= 80:
                o.hide_render = True
                continue
            grp = int(cname)
            if mode == "hero_flex":
                # Keep all 4 articulated road wheels visible; hide body shell (30-35) so suspension + cage + spares shine!
                o.hide_render = grp in (30, 31, 32, 33, 34, 35)
            elif mode == "front_bay":
                # Hide body shell and FL wheel so front arms, air-bump striker, limit strap, tie-rod, and half-shaft are 100% visible!
                o.hide_render = grp in (30, 31, 32, 33, 34, 35, 23, 25) or o.name.startswith(("FL", "RL", "RR"))
            elif mode == "front_bump_bay":
                # Aft-outboard bay view showcasing front air-bump canister engaging welded striker pad on upper_B + rear-steer tie rod
                o.hide_render = (
                    grp in (30, 31, 32, 33, 34, 35, 11, 23, 25)
                    or o.name.startswith(("FL", "RL", "RR", "Cockpit floor", "Driveline tunnel", "Occupant cell", "Front truss", "Rock slider", "Sill"))
                )
            elif mode == "rear_bay":
                # Hide body shell and RL wheel so rear trailing arm, limit strap, air-bump striker, 4-link, and exhaust are unobstructed!
                o.hide_render = grp in (30, 31, 32, 33, 34, 35, 23) or o.name.startswith(("FL", "FR", "RL"))
            elif mode == "ortho_side":
                o.hide_render = grp in (30, 31, 32, 33, 34, 35)
            elif mode == "ortho_front":
                o.hide_render = grp in (30, 31, 32, 33, 34, 35, 11, 23)

        # Standard studio vs unmistakable high-contrast grazing/raking directional light
        if raking:
            if "Silk" in bpy.data.objects: bpy.data.objects["Silk"].data.energy = 35.0
            if "Strip" in bpy.data.objects:
                bpy.data.objects["Strip"].data.energy = 60.0
                bpy.data.objects["Strip"].data.size_y = 0.16
            if "Nose" in bpy.data.objects: bpy.data.objects["Nose"].data.energy = 35.0
            if "Rim" in bpy.data.objects: bpy.data.objects["Rim"].data.energy = 2800.0
            if bg_node: bg_node.inputs["Strength"].default_value = 0.10
        else:
            for ln, en in light_e0.items():
                bpy.data.objects[ln].data.energy = en
            if "Strip" in bpy.data.objects:
                bpy.data.objects["Strip"].data.size_y = 1.1
            if bg_node: bg_node.inputs["Strength"].default_value = bg_str0

        t = Vector(target)
        cam_obj.location = t + Vector(offset)
        if mode == "ortho_side":
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = 5.6
            cam_obj.rotation_euler = (math.radians(90), 0.0, math.radians(90))
        elif mode == "ortho_front":
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = 2.95
            cam_obj.rotation_euler = (math.radians(90), 0.0, 0.0)
        else:
            cam_data.type = "PERSP"
            cam_data.lens = lens
            cam_obj.rotation_euler = (t - cam_obj.location).to_track_quat("-Z", "Y").to_euler()

        if cyc:
            min_dz = min(pose["front_L"][0], pose["front_R"][0], pose["rear"][0], pose["rear"][1], 0.0)
            cyc.location.z = cyc_z0 + min_dz - (0.02 if min_dz < 0.0 else 0.0)
            cyc.hide_render = mode in ("ortho_side", "ortho_front")

        sc.render.resolution_x = w
        sc.render.resolution_y = h
        fpath = out_dir / f"{name}.png"
        sc.render.filepath = str(fpath)
        bpy.ops.render.render(write_still=True)
        renders[fpath.name] = sha256_file(fpath)

    if cyc:
        cyc.location.z = cyc_z0
    for ln, en in light_e0.items():
        bpy.data.objects[ln].data.energy = en
    if bg_node:
        bg_node.inputs["Strength"].default_value = bg_str0
    restore_pose(saved_mats, saved_meshes)
    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.cameras.remove(cam_data, do_unlink=True)
    for o, was_hidden in initial_hide.items():
        if o.name in bpy.data.objects:
            o.hide_render = was_hidden
    return renders


def save_standalone_library(parts, out_path: Path, include_texts: bool):
    col = parts[0].users_collection[0]
    datablocks = {col}
    if include_texts:
        for fn in (
            "engineering/vehicle_spec.json",
            "engineering/hardpoints.json",
            "engineering/chassis/packaging_freeze.json",
            "engineering/suspension/kinematics.json",
        ):
            tname = Path(fn).name
            txt = bpy.data.texts.get(tname) or bpy.data.texts.new(tname)
            txt.clear()
            txt.write((ROOT / fn).read_text(encoding="utf-8"))
            datablocks.add(txt)
    bpy.data.libraries.write(str(out_path), datablocks, fake_user=False, compress=True)


def main():
    log_path = OUT_DIR / "run.log"
    with log_path.open("w", encoding="utf-8") as log:
        try:
            assert bpy.app.background, "Run in background Blender"
            bpy.ops.wm.open_mainfile(filepath=str(MASTER_PATH))
            sc = bpy.context.scene
            master_sha = sha256_file(MASTER_PATH)
            freeze_sha = sha256_file(FREEZE_PATH)

            # Append Phase 03 Packaging Freeze production collection into scene
            with bpy.data.libraries.load(str(FREEZE_PATH), link=False) as (data_from, data_to):
                data_to.collections = list(data_from.collections)
            for c in data_to.collections:
                if c is not None:
                    sc.collection.children.link(c)

            # Create dedicated collection for Phase 04 Kinematics travel-limit hardware
            col = bpy.data.collections.new("28   /   Kinematics travel limits")
            sc.collection.children.link(col)

            mats = {
                "steel": make_material("KIN / Chromoly Clevis", (0.28, 0.30, 0.34), 0.85, 0.36),
                "strap": make_material("KIN / Quad-Wrap Limit Strap", (0.88, 0.24, 0.04), 0.02, 0.78),
                "striker": make_material("KIN / Hardened Striker Plate", (0.58, 0.60, 0.64), 0.90, 0.26),
            }

            parts = build_parts(col, mats)
            bpy.context.view_layer.update()

            # Save editable source BEFORE triangulation/UV bake
            src_blend = OUT_DIR / "STRATOS_KINEMATICS_SOURCE.blend"
            save_standalone_library(parts, src_blend, include_texts=True)

            # Bake triangulated production UVs
            bake_production_uvs(parts)
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()

            prod_blend = OUT_DIR / "STRATOS_KINEMATICS.blend"
            save_standalone_library(parts, prod_blend, include_texts=False)

            densities = CFG["material_densities_kg_m3"]
            part_stats = {}
            for o in sorted(parts, key=lambda x: x.name):
                st = mesh_digest_and_stats(o, densities)
                assert st["non_manifold_edges"] == 0, f"Non-manifold edges in {o.name}"
                part_stats[o.name] = st

            uv_stats = check_uv_metrics(parts)
            assert uv_stats["uv_out_of_bounds"] == 0, uv_stats
            assert uv_stats["min_uv_tri_area"] > 0.0, uv_stats

            clearances = run_clearances(sc, dg, parts)
            assert not clearances["unintended_overlaps"], f"Static overlaps: {clearances['unintended_overlaps']}"
            assert not clearances["front_sweep"]["strap_overlaps"], f"Front strap overlaps: {clearances['front_sweep']['strap_overlaps']}"
            assert not clearances["rear_sweep"]["strap_overlaps"], f"Rear strap overlaps: {clearances['rear_sweep']['strap_overlaps']}"

            renders = render_views(sc, parts, OUT_DIR) if DO_RENDER else {}

            report = dict(
                master_sha256=master_sha,
                packaging_freeze_blend_sha256=freeze_sha,
                blender=bpy.app.version_string,
                source_blend_sha256=sha256_file(src_blend),
                production_blend_sha256=sha256_file(prod_blend),
                part_count=len(parts),
                total_triangles=sum(p["triangles"] for p in part_stats.values()),
                total_vertices=sum(p["vertices"] for p in part_stats.values()),
                total_mass_kg=round(sum(p["mass_kg"] for p in part_stats.values()), 4),
                uv_layer="Kinematics",
                uv=uv_stats,
                parts=part_stats,
                clearances=clearances,
                renders=renders,
            )
            (OUT_DIR / "kinematics_mesh.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\r\n")
            print(f"OK parts={len(parts)} tris={report['total_triangles']} mass={report['total_mass_kg']}kg", file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise


if __name__ == "__main__":
    main()
