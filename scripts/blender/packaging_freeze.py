"""Phase 03 Packaging Freeze: steering rack/tie-rods, radiator mounts, shock-tower
cross-braces, twin V8 exhaust, and hydraulic bump-stop canisters.

Builds editable source and baked UV-mapped production Blender assemblies registered
to STRATOS_MASTER.blend, verifies 3D static + 468 front / 392 rear moving clearances
plus frame cutaway clearances, and renders inspection views.

Usage:
  blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P scripts/blender/packaging_freeze.py -- [--stage-parents] [--render] [--out <dir>]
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
from linkage import front, rear, heights, H, V, W, R, B, L, norm

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
STAGE_PARENTS = "--stage-parents" in ARGS
DO_RENDER = "--render" in ARGS
OUT_DIR = Path(ARGS[ARGS.index("--out") + 1]) if "--out" in ARGS else (ROOT / "builds/packaging_freeze")
if not OUT_DIR.is_absolute():
    OUT_DIR = ROOT / OUT_DIR
OUT_DIR.mkdir(parents=True, exist_ok=True)

CFG = json.loads((ROOT / "engineering/chassis/packaging_freeze.json").read_text(encoding="utf-8"))
MASTER_PATH = ROOT / ("builds/STRATOS_MASTER.blend" if STAGE_PARENTS else "blender/master/STRATOS_MASTER.blend")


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


def add_cylinder_bm(bm, p0, p1, radius, segs=20, cap=True):
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    if d.length < 1e-6:
        return
    a, u, v = orthonormal_basis(d)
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


def add_polyline_tube_bm(bm, pts, radius, segs=20, tip_radius=None, recess_depth=0.0):
    """Build a single continuous closed manifold mitered tube along a 3D polyline.
    When recess_depth > 0, recesses the exit tip bore inward for a realistic hollow pipe end."""
    pts = [Vector(p) for p in pts]
    n = len(pts)
    assert n >= 2
    tangents = []
    for i in range(n):
        if i == 0:
            t = (pts[1] - pts[0]).normalized()
        elif i == n - 1:
            t = (pts[-1] - pts[-2]).normalized()
        else:
            t1 = (pts[i] - pts[i - 1]).normalized()
            t2 = (pts[i + 1] - pts[i]).normalized()
            t = (t1 + t2).normalized()
        tangents.append(t)

    # Parallel-transport frame along polyline to avoid twisting
    _, u, v = orthonormal_basis(tangents[0])
    rings = []
    frames = []
    for i, (p, t) in enumerate(zip(pts, tangents)):
        if i > 0:
            prev_t = tangents[i - 1]
            rot_axis = prev_t.cross(t)
            if rot_axis.length > 1e-6:
                ang = prev_t.angle(t)
                q = Matrix.Rotation(ang, 3, rot_axis.normalized())
                u = (q @ u).normalized()
                v = t.cross(u).normalized()
        rad = tip_radius if (tip_radius is not None and i == n - 1) else radius
        ring = [bm.verts.new(p + rad * (math.cos(2 * math.pi * k / segs) * u + math.sin(2 * math.pi * k / segs) * v)) for k in range(segs)]
        rings.append(ring)
        frames.append((p, t, u.copy(), v.copy(), rad))

    for i in range(n - 1):
        r0, r1 = rings[i], rings[i + 1]
        for k in range(segs):
            kn = (k + 1) % segs
            bm.faces.new((r0[k], r0[kn], r1[kn], r1[k]))
    bm.faces.new(list(reversed(rings[0])))

    if recess_depth > 0.0:
        p_end, t_end, u_end, v_end, rad_end = frames[-1]
        r_in = rad_end * 0.84
        rim_in = [bm.verts.new(p_end + r_in * (math.cos(2 * math.pi * k / segs) * u_end + math.sin(2 * math.pi * k / segs) * v_end)) for k in range(segs)]
        p_deep = p_end - t_end * recess_depth
        deep_in = [bm.verts.new(p_deep + r_in * (math.cos(2 * math.pi * k / segs) * u_end + math.sin(2 * math.pi * k / segs) * v_end)) for k in range(segs)]
        r_out = rings[-1]
        for k in range(segs):
            kn = (k + 1) % segs
            bm.faces.new((r_out[k], r_out[kn], rim_in[kn], rim_in[k]))
            bm.faces.new((rim_in[k], rim_in[kn], deep_in[kn], deep_in[k]))
        bm.faces.new(deep_in)
    else:
        bm.faces.new(rings[-1])


def create_part(col, name, bm, material, mat_density_key, allowed_mates, section_key="solid"):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    obj.data.materials.append(material)
    obj["density_key"] = mat_density_key
    obj["section_key"] = section_key
    obj["allowed_mates"] = json.dumps(sorted(allowed_mates))
    return obj


def build_parts(col, mats):
    parts = []
    st = CFG["steering"]
    fc = CFG["frame_completion"]
    ex = CFG["exhaust"]
    bs = CFG["bump_stops"]

    rc = st["rack_center"]
    ri = st["rack_inner_L"]
    to = st["tie_rod_outer_L"]
    kr = st["knuckle_arm_root_L"]

    # 1. Steering rack housing + pinion boss (pinion starts cleanly at rack OD surface)
    bm = bmesh.new()
    add_cylinder_bm(bm, (-ri[0], rc[1], rc[2]), (ri[0], rc[1], rc[2]), st["rack_radius_m"], 24)
    pin_dir = Vector((0.025, 0.055, 0.075)).normalized()
    p0 = Vector((st["pinion_x_m"], rc[1], rc[2])) + pin_dir * (st["rack_radius_m"] * 0.85)
    p1 = p0 + pin_dir * st["pinion_length_m"]
    add_cylinder_bm(bm, p0, p1, st["pinion_radius_m"], 20)
    parts.append(create_part(col, "stratos_steering_rack", bm, mats["billet"], "aluminum", set(), "rack_housing"))

    # 2. Steering rack mounting pedestals + lateral triangulation struts (L & R)
    for sign, tag in ((1, "L"), (-1, "R")):
        bm = bmesh.new()
        px = sign * st["pedestal_x_m"]
        z0, z1 = st["pedestal_z_base_m"], rc[2]
        add_box_bm(bm, (px, rc[1], 0.5 * (z0 + z1)), (st["pedestal_size_m"][0], st["pedestal_size_m"][1], z1 - z0))
        parts.append(create_part(col, f"stratos_rack_pedestal_{tag}", bm, mats["steel"], "steel", {"Belly pan"}, "solid"))

        bm = bmesh.new()
        bt = st["brace_rail_target_L"]
        add_cylinder_bm(bm, (sign * (st["pedestal_x_m"] + 0.015), rc[1], rc[2]), (sign * bt[0], bt[1], bt[2]), st["brace_radius_m"], 16)
        parts.append(create_part(col, f"stratos_rack_brace_{tag}", bm, mats["steel"], "steel", {"Main longeron", "Main longeron.001"}, "frame_tube"))

        # Steering boot (rubber bellows on inner tie-rod end)
        p_in = Vector((sign * ri[0], ri[1], ri[2]))
        p_out = Vector((sign * to[0], to[1], to[2]))
        u_tr = (p_out - p_in).normalized()
        bm = bmesh.new()
        add_cylinder_bm(bm, p_in, p_in + u_tr * st["boot_length_m"], st["boot_radius_m"], 18)
        parts.append(create_part(col, f"stratos_rack_boot_{tag}", bm, mats["rubber"], "rubber", set(), "rubber_boot"))

        # Billet tie rod (from boot end to outer heim pivot)
        bm = bmesh.new()
        add_cylinder_bm(bm, p_in + u_tr * (st["boot_length_m"] - 0.005), p_out, st["tie_rod_radius_m"], 16)
        parts.append(create_part(col, f"stratos_tie_rod_{tag}", bm, mats["billet"], "aluminum", set(), "solid"))

        # Knuckle steering arm (from Knuckle upright to outer tie-rod pivot)
        bm = bmesh.new()
        add_cylinder_bm(bm, (sign * kr[0], kr[1], kr[2]), p_out, st["arm_radius_m"], 16)
        parts.append(create_part(col, f"stratos_steering_arm_{tag}", bm, mats["steel"], "steel", {"Knuckle", "Knuckle.001"}, "solid"))

    # 3. Front shock-tower cross-braces (fore & aft)
    for bspec in fc["shock_tower_braces"]:
        bm = bmesh.new()
        add_cylinder_bm(bm, bspec["start"], bspec["end"], bspec["radius_m"], 20)
        parts.append(create_part(col, bspec["name"], bm, mats["steel"], "steel", {"Shock bridge", "Shock bridge.001"}, "frame_tube"))

    # 4. Radiator side isolation mounts + lower cradle beam & chassis hanger struts
    rm = fc["radiator_mounts"]
    for sign, tag in ((1, "L"), (-1, "R")):
        bm = bmesh.new()
        x0, x1 = sign * rm["side_x_inner_m"], sign * rm["side_x_outer_m"]
        add_box_bm(bm, (0.5 * (x0 + x1), rm["side_y_m"], rm["side_z_m"]), (abs(x1 - x0), rm["side_size_yz_m"][0], rm["side_size_yz_m"][1]))
        parts.append(create_part(col, f"stratos_rad_mount_side_{tag}", bm, mats["steel"], "steel", {"radiator", "Main longeron", "Main longeron.001"}, "solid"))

        bm = bmesh.new()
        st_top = rm["cradle_strut_top_L"]
        add_cylinder_bm(bm, (sign * rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]), (sign * st_top[0], st_top[1], st_top[2]), rm["cradle_strut_radius_m"], 16)
        parts.append(create_part(col, f"stratos_rad_cradle_strut_{tag}", bm, mats["steel"], "steel", {"Main longeron", "Main longeron.001"}, "frame_tube"))

        bm = bmesh.new()
        z_pad_bot = rm["cradle_z_m"]
        z_pad_top = rm["pad_z_top_m"]
        add_box_bm(bm, (sign * rm["pad_x_m"], rm["cradle_y_m"], 0.5 * (z_pad_bot + z_pad_top)), (0.044, 0.056, z_pad_top - z_pad_bot))
        parts.append(create_part(col, f"stratos_rad_pad_{tag}", bm, mats["rubber"], "rubber", {"radiator"}, "solid"))

    bm = bmesh.new()
    add_cylinder_bm(bm, (-rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]), (rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]), rm["cradle_radius_m"], 20)
    parts.append(create_part(col, "stratos_rad_cradle_beam", bm, mats["steel"], "steel", set(), "frame_tube"))

    # 5. Rear-mid V8 twin exhaust (headers + collectors + hollow-tip center-channel tailpipes)
    for sign, tag in ((1, "L"), (-1, "R")):
        fc_l = ex["flange_center_L"]
        bm = bmesh.new()
        add_box_bm(bm, (sign * fc_l[0], fc_l[1], fc_l[2]), ex["flange_size_m"])
        parts.append(create_part(col, f"stratos_exhaust_flange_{tag}", bm, mats["exhaust"], "stainless", {"engine"}, "solid"))

        pts = [(sign * p[0], p[1], p[2]) for p in ex["path_L"]]
        bm = bmesh.new()
        add_polyline_tube_bm(bm, pts, ex["pipe_radius_m"], segs=20, tip_radius=ex["tip_radius_m"], recess_depth=0.045)
        parts.append(create_part(col, f"stratos_exhaust_pipe_{tag}", bm, mats["exhaust"], "stainless", set(), "exhaust_tube"))

        bm = bmesh.new()
        hp = ex["hanger_pipe_L"]
        hf = ex["hanger_frame_L"]
        add_cylinder_bm(bm, (sign * hp[0], hp[1], hp[2]), (sign * hf[0], hf[1], hf[2]), ex["hanger_radius_m"], 12)
        parts.append(create_part(col, f"stratos_exhaust_hanger_{tag}", bm, mats["steel"], "steel", {"Bulkhead.006"}, "solid"))

    # 6. Front & Rear 2.5" Hydraulic Bump-Stop Canisters + Frame Clamps
    for end, spec in (("front", bs["front"]), ("rear", bs["rear"])):
        for sign, tag in ((1, "L"), (-1, "R")):
            bm = bmesh.new()
            add_cylinder_bm(bm, (sign * spec["x_m"], spec["y_m"], spec["z_bottom_m"]), (sign * spec["x_m"], spec["y_m"], spec["z_top_m"]), spec["canister_radius_m"], 22)
            add_cylinder_bm(bm, (sign * spec["x_m"], spec["y_m"], spec["z_bottom_m"] - spec["shaft_length_m"]), (sign * spec["x_m"], spec["y_m"], spec["z_bottom_m"]), spec["shaft_radius_m"], 18)
            parts.append(create_part(col, f"stratos_bumpstop_{end}_{tag}", bm, mats["anodized"], "aluminum", {"Main longeron", "Main longeron.001"} if end == "rear" else set(), "bumpstop_can"))

            if end == "front":
                bm = bmesh.new()
                x0, x1 = sign * spec["bracket_rail_x_m"], sign * spec["x_m"]
                add_box_bm(bm, (0.5 * (x0 + x1), spec["y_m"], spec["bracket_z_m"]), (abs(x1 - x0) + 0.012, 0.056, 0.068))
                parts.append(create_part(col, f"stratos_bumpstop_mount_{end}_{tag}", bm, mats["steel"], "steel", {"Main longeron", "Main longeron.001", "Pickup bridge.001", "Pickup bridge.003"}, "solid"))

    return parts


def bake_production_uvs(parts):
    """Triangulate and pack clean non-overlapping UVs on a single UV layer 'Packaging freeze'."""
    bpy.ops.object.select_all(action="DESELECT")
    for obj in parts:
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bm.to_mesh(obj.data)
        bm.free()
        if not obj.data.uv_layers:
            obj.data.uv_layers.new(name="Packaging freeze")
        else:
            obj.data.uv_layers[0].name = "Packaging freeze"
        obj.select_set(True)
    bpy.context.view_layer.objects.active = parts[0]
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(66), island_margin=0.012, scale_to_bounds=True)
    bpy.ops.uv.pack_islands(margin=0.008)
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


def mesh_digest_and_stats(obj, densities, fill_factors):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.transform(obj.matrix_world)
    non_manifold = sum(1 for e in bm.edges if not e.is_manifold)
    vol = abs(bm.calc_volume())
    # Deterministic sorted vertex + triangle digest
    verts = np.array([[round(v.co.x, 5), round(v.co.y, 5), round(v.co.z, 5)] for v in bm.verts], dtype=np.float64)
    tris = np.array([[v.index for v in f.verts] for f in bm.faces], dtype=np.int32)
    h = hashlib.sha256()
    h.update(verts.tobytes())
    h.update(tris.tobytes())
    n_tris = len(bm.faces)
    n_verts = len(bm.verts)
    bm.free()
    dens = densities[obj["density_key"]]
    fill = fill_factors[obj["section_key"]]
    return dict(
        vertices=n_verts,
        triangles=n_tris,
        non_manifold_edges=non_manifold,
        enclosed_volume_cm3=round(vol * 1e6, 3),
        section_key=obj["section_key"],
        fill_factor=fill,
        mass_kg=round(vol * dens * fill, 4),
        material_key=obj["density_key"],
        digest=h.hexdigest(),
    )


def ringmesh_bvh(p, q, r, segs=24):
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


def run_clearances(sc, dg, freeze_parts):
    # Screen ALL vehicle objects (<80) in STRATOS_MASTER.blend
    master_trees = {}
    for o in sc.objects:
        cname = o.users_collection[0].name[:2]
        if o in freeze_parts:
            continue
        if o.type not in ("MESH", "CURVE") or not cname.isdigit() or int(cname) >= 80:
            continue
        master_trees[o.name] = build_bvh(o, dg)

    freeze_trees = {o.name: build_bvh(o, dg) for o in freeze_parts}

    # 1. Static overlap check: every freeze part against all 1,084 master objects
    unintended_overlaps = {}
    confirmed_mates = {}
    min_non_mate_gaps = {}
    for o in freeze_parts:
        allowed = set(json.loads(o["allowed_mates"]))
        arr, tree = freeze_trees[o.name]
        hits = []
        bad = []
        best_gap = (1e9, None)
        # Subsample vertices of freeze part for fast exact nearest-surface distance to non-mates
        step = max(1, len(arr) // 160)
        sample_pts = arr[::step]
        mn, mx = arr.min(0) - 0.15, arr.max(0) + 0.15
        for mname, (marr, mtree) in master_trees.items():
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

    # 1b. Verify internal freeze-part-to-freeze-part connectivity (zero floating components!)
    expected_internal_pairs = [
        ("stratos_rack_pedestal_L", "stratos_steering_rack"),
        ("stratos_rack_pedestal_R", "stratos_steering_rack"),
        ("stratos_rack_brace_L", "stratos_rack_pedestal_L"),
        ("stratos_rack_brace_R", "stratos_rack_pedestal_R"),
        ("stratos_rack_boot_L", "stratos_steering_rack"),
        ("stratos_rack_boot_R", "stratos_steering_rack"),
        ("stratos_rack_boot_L", "stratos_tie_rod_L"),
        ("stratos_rack_boot_R", "stratos_tie_rod_R"),
        ("stratos_tie_rod_L", "stratos_steering_arm_L"),
        ("stratos_tie_rod_R", "stratos_steering_arm_R"),
        ("stratos_rad_cradle_strut_L", "stratos_rad_cradle_beam"),
        ("stratos_rad_cradle_strut_R", "stratos_rad_cradle_beam"),
        ("stratos_rad_pad_L", "stratos_rad_cradle_beam"),
        ("stratos_rad_pad_R", "stratos_rad_cradle_beam"),
        ("stratos_exhaust_pipe_L", "stratos_exhaust_flange_L"),
        ("stratos_exhaust_pipe_R", "stratos_exhaust_flange_R"),
        ("stratos_exhaust_pipe_L", "stratos_exhaust_hanger_L"),
        ("stratos_exhaust_pipe_R", "stratos_exhaust_hanger_R"),
        ("stratos_bumpstop_front_L", "stratos_bumpstop_mount_front_L"),
        ("stratos_bumpstop_front_R", "stratos_bumpstop_mount_front_R"),
    ]
    internal_mates = {}
    missing_internal = []
    for a_name, b_name in expected_internal_pairs:
        connected = bool(freeze_trees[a_name][1].overlap(freeze_trees[b_name][1]))
        internal_mates[f"{a_name} / {b_name}"] = connected
        if not connected:
            missing_internal.append(f"{a_name} / {b_name}")
    assert not missing_internal, f"Disconnected freeze hardware pairs: {missing_internal}"

    # 2. Moving tie-rod sweep across ALL 468 front poses (26 heights x 9 steer x 2 sides)
    st = CFG["steering"]
    f = H["front"]
    ri = np.array(st["rack_inner_L"], float)
    to = np.array(st["tie_rod_outer_L"], float)
    L0 = norm(to - ri)
    tr_rad = st["tie_rod_radius_m"]
    excl_tr = ("lower A", "upper A", "Wishbone", "Knuckle", "Half shaft", "cv_", "FL  ", "FR  ", "Piston", "Damper", "Collar", "Progressive", "Bypass", "Lower shock")
    static_tr_obs = [(n, a, t) for n, (a, t) in master_trees.items() if not n.startswith(excl_tr)]

    tr_overlaps = []
    min_tr_static = (1e9, None, None)
    min_tr_moving = (1e9, None, None)
    max_rack_stroke = 0.0
    ride_inner_shift = 0.0
    front_poses = 0
    for dz in heights("front", 0.02):
        for steer in np.linspace(-V["suspension"]["front"]["lock_deg"], V["suspension"]["front"]["lock_deg"], 9):
            a = front(dz, steer)
            p_out_l = a["c"] + a["M"] @ (to - [W, 0, R])
            dx_sq = L0**2 - (p_out_l[1] - ri[1]) ** 2 - (p_out_l[2] - ri[2]) ** 2
            assert dx_sq > 0, f"Tie-rod bind at dz={dz}, steer={steer}"
            rx_m = p_out_l[0] - math.sqrt(dx_sq)
            shift = abs(rx_m - ri[0])
            max_rack_stroke = max(max_rack_stroke, shift)
            if abs(dz) < 1e-6 and abs(steer - V["suspension"]["front"]["lock_deg"]) < 1e-6:
                ride_inner_shift = shift
            p_in_l = np.array([rx_m, ri[1], ri[2]])
            # Moving clearance to Half shaft, lower A arm, upper A arm
            cv_in = np.array(f["cv_inner"])
            cv_out = a["c"] + a["M"] @ (np.array(f["cv_outer"]) - [W, 0, R])
            tr_pts = np.linspace(p_in_l, p_out_l, 21)
            for label, p0, p1, r_obs in [
                ("Half shaft", cv_in, cv_out, 0.029),
                ("lower A arm", np.array(f["lowerA"]), a["lo"], 0.038),
                ("upper A arm", np.array(f["upperA"]), a["hi"], 0.026),
            ]:
                obs_pts = np.linspace(p0, p1, 21)
                dm = float(np.min(norm(tr_pts[:, None, :] - obs_pts[None, :, :], axis=2))) - r_obs - tr_rad
                if dm < min_tr_moving[0]:
                    min_tr_moving = (dm, label, f"dz={dz*1000:.0f}mm,steer={steer:+.0f}deg")

            for sign in (-1, 1):
                front_poses += 1
                mir = np.array([sign, 1.0, 1.0])
                p0, p1 = p_in_l * mir, p_out_l * mir
                tr_bvh = ringmesh_bvh(p0, p1, tr_rad, 16)
                mn, mx = np.minimum(p0, p1) - 0.12, np.maximum(p0, p1) + 0.12
                pts_chk = np.linspace(p0, p1, 15)
                for mname, marr, mtree in static_tr_obs:
                    if (marr.max(0) < mn).any() or (marr.min(0) > mx).any():
                        continue
                    if tr_bvh.overlap(mtree):
                        tr_overlaps.append(f"{sign:+} dz={dz*1000:.0f} st={steer:+.0f} / {mname}")
                    d = min(mtree.find_nearest(p)[3] for p in pts_chk) - tr_rad
                    if d < min_tr_static[0]:
                        min_tr_static = (d, mname, f"side={sign:+},dz={dz*1000:.0f}mm,steer={steer:+.0f}deg")

    # 3. Moving front & rear bump-stop engagement + rear axle/exhaust sweep across ALL 392 rear poses
    bs = CFG["bump_stops"]
    # Front bump-stop check against moving upper_B arm across full travel dz in [-260, +240] mm:
    fb = bs["front"]
    u_rad = 0.026
    fb_can_min = (1e9, None)
    fb_ride_tip_gap = None
    fb_max_engagement = -1e9
    for dz in heights("front", 0.02):
        a = front(dz, 0.0)
        # Reconstruct upper_B path points at this dz
        u_path = [np.array(f["upperB"], float)]
        for ux, uy, uz in f["upperBends"]:
            u_path.append(np.array(f["upperB"], float) + a["arms"][1] @ (np.array([ux, uy, uz], float) - np.array(f["upperB"], float)))
        u_path.append(a["hi"])
        # Sample along segment 0->1 (spans X=0.321..0.525 right under canister at X=0.500, Y=0.192)
        seg_pts = np.linspace(u_path[0], u_path[1], 81)
        idx = int(np.argmin(np.abs(seg_pts[:, 0] - fb["x_m"])))
        arm_pt = seg_pts[idx]
        arm_top_z = float(arm_pt[2] + u_rad)
        can_gap_mm = (fb["z_bottom_m"] - arm_top_z) * 1000.0
        if can_gap_mm < fb_can_min[0]:
            fb_can_min = (can_gap_mm, f"dz={dz*1000:.0f}mm")
        tip_z = fb["z_bottom_m"] - fb["shaft_length_m"]
        if abs(dz) < 1e-6:
            fb_ride_tip_gap = round((tip_z - arm_top_z) * 1000.0, 2)
        fb_max_engagement = max(fb_max_engagement, (arm_top_z - tip_z) * 1000.0)
    assert fb_can_min[0] >= fb["min_canister_clear_mm"], f"Front bump canister too close: {fb_can_min}"
    assert fb_max_engagement >= fb["min_striker_engagement_mm"], f"Front bump striker engagement too small: {fb_max_engagement}"

    exh_trees = [(n, freeze_trees[n][0], freeze_trees[n][1]) for n in ("stratos_exhaust_pipe_L", "stratos_exhaust_pipe_R", "stratos_exhaust_hanger_L", "stratos_exhaust_hanger_R")]
    rear_exh_overlaps = []
    min_axle_to_exh = (1e9, None, None)
    min_axle_to_rbump_canister = (1e9, None)
    rb_max_engagement = -1e9
    rb_ride_tip_gap = None
    rear_poses = 0
    dzs = heights("rear", 0.05)
    for left_dz in dzs:
        for right_dz in dzs:
            rear_poses += 2
            a = rear(left_dz, right_dz)
            c, M = a["c"], a["M"]
            for part_label, s0, s1, rad in [("Axle tube", [-0.967, 0, 0], [0.967, 0, 0], 0.087), ("Final drive", [0, -0.185, 0], [0, 0.086, 0], 0.168)]:
                p, q = c + M @ s0, c + M @ s1
                bvh_ax = ringmesh_bvh(p, q, rad, 20)
                pts_ax = np.linspace(p, q, 25)
                for ename, earr, etree in exh_trees:
                    if bvh_ax.overlap(etree):
                        rear_exh_overlaps.append(f"L={left_dz*1000:.0f},R={right_dz*1000:.0f} {part_label} / {ename}")
                    d = min(etree.find_nearest(pt)[3] for pt in pts_ax) - rad
                    if d < min_axle_to_exh[0]:
                        min_axle_to_exh = (d, f"{part_label} / {ename}", f"L={left_dz*1000:.0f},R={right_dz*1000:.0f}")
                if part_label == "Axle tube":
                    rb = bs["rear"]
                    tip_z = rb["z_bottom_m"] - rb["shaft_length_m"]
                    for sign in (-1, 1):
                        pt_x = c + M @ np.array([sign * rb["x_m"], 0, 0])
                        tube_top_z = float(pt_x[2] + rad)
                        gap_can = (rb["z_bottom_m"] - tube_top_z) * 1000.0
                        if gap_can < min_axle_to_rbump_canister[0]:
                            min_axle_to_rbump_canister = (gap_can, f"L={left_dz*1000:.0f},R={right_dz*1000:.0f}")
                        rb_max_engagement = max(rb_max_engagement, (tube_top_z - tip_z) * 1000.0)
                        if abs(left_dz) < 1e-6 and abs(right_dz) < 1e-6 and sign > 0:
                            rb_ride_tip_gap = round((tip_z - tube_top_z) * 1000.0, 2)
    assert min_axle_to_rbump_canister[0] >= bs["rear"]["min_canister_clear_mm"], min_axle_to_rbump_canister
    assert rb_max_engagement >= bs["rear"]["min_striker_engagement_mm"], rb_max_engagement

    # 3b. Persist critical front tire-to-body and arm-to-casing sub-clearances directly in JSON
    def cyl_dist(points, center, axis, width=B, radius=R):
        p = points - center
        d = p @ axis
        dr = norm(p - d[:, None] * axis, axis=1) - radius
        dx = np.abs(d) - width
        return np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0)) + np.minimum(np.maximum(dx, dr), 0.0)

    a_bump_l = front(0.24, -32.0)
    c_b = a_bump_l["c"] * np.array([-1.0, 1.0, 1.0])
    ax_b = a_bump_l["M"][:, 0] * np.array([-1.0, 1.0, 1.0])
    front_body_breakdown = {}
    for bname in ("Wheel tub", "Basalt wheel eyebrow", "Front clamshell"):
        if bname in master_trees:
            pts = master_trees[bname][0]
            sub = pts[(np.abs(pts[:, 1]) < 0.83) & (pts[:, 0] * (-1.0) > 0.48)]
            if len(sub):
                front_body_breakdown[bname] = round(float(np.min(cyl_dist(sub, c_b, ax_b))) * 1000.0, 3)

    a_droop_l = front(-0.26, -32.0)
    c_d = a_droop_l["c"] * np.array([-1.0, 1.0, 1.0])
    ax_d = a_droop_l["M"][:, 0] * np.array([-1.0, 1.0, 1.0])
    front_arm_breakdown = {}
    s81 = np.linspace(0.0, 1.0, 81)[:, None]
    for k, ball, arad in (("lower", a_droop_l["lo"], 0.038), ("upper", a_droop_l["hi"], 0.026)):
        for side_k in ("A", "B"):
            path = [np.array(f[k + side_k], float)]
            if k == "upper":
                for ux, uy, uz in f["upperBends"]:
                    pt = np.array([ux, -uy if side_k == "A" else uy, uz], float)
                    path.append(np.array(f[k + side_k], float) + a_droop_l["arms"][1] @ (pt - np.array(f[k + side_k], float)))
            path.append(ball)
            pts = np.concatenate([(1.0 - s81) * q + s81 * u for q, u in zip(path, path[1:])]) * np.array([-1.0, 1.0, 1.0])
            delta = pts - c_d
            radial = norm(delta - (delta @ ax_d)[:, None] * ax_d, axis=1)
            gap = np.maximum(cyl_dist(pts, c_d, ax_d), V["wheel"]["bead"] / 2.0 - radial) - arad
            front_arm_breakdown[f"{k}_{side_k}"] = round(float(np.min(gap)) * 1000.0, 3)

    # 4. Synthetic intrusion negative control (shift rack +50 mm into Front prop and assert BVH catches it!)
    p_bad_0 = np.array([-0.2814, 0.375, 0.555])
    p_bad_1 = np.array([0.2814, 0.375, 0.555])
    bad_bvh = ringmesh_bvh(p_bad_0, p_bad_1, st["rack_radius_m"], 16)
    synth_hit = bad_bvh.overlap(master_trees["Front prop"][1])
    assert synth_hit, "Synthetic intrusion negative control failed to detect Front prop overlap"

    # 5. Frame cutaway clearances in STRATOS_MASTER.blend (glazing, roof, fuel cell, powertrain)
    frame_cutaways = {}
    cutaway_pairs = [
        ("Hood crown / Front tower brace aft", "Hood crown", "stratos_front_tower_brace_aft"),
        ("Hood crown / Front tower brace fore", "Hood crown", "stratos_front_tower_brace_fore"),
        ("Cell can / Front tower brace aft", "Cell can", "stratos_front_tower_brace_aft"),
        ("Front prop / Steering rack", "Front prop", "stratos_steering_rack"),
        ("ReserveL / Exhaust pipe L", "ReserveL  39 • Carcass", "stratos_exhaust_pipe_L"),
        ("ReserveR / Exhaust pipe R", "ReserveR  39 • Carcass", "stratos_exhaust_pipe_R"),
        ("Rear hoop L / Exhaust pipe L", "Rear hoop.001", "stratos_exhaust_pipe_L"),
        ("Cooling fan L / Radiator cradle", "Cooling fan.001", "stratos_rad_cradle_beam"),
        ("Progressive spring L / Front bumpstop L", "Progressive spring.002", "stratos_bumpstop_front_L"),
    ]
    for label, mname, fname in cutaway_pairs:
        farr, _ = freeze_trees[fname]
        _, mtree = master_trees[mname]
        step = max(1, len(farr) // 160)
        d = min(mtree.find_nearest(p)[3] for p in farr[::step])
        frame_cutaways[label] = round(d * 1000.0, 2)

    return dict(
        screened_master_objects=len(master_trees),
        unintended_overlaps=unintended_overlaps,
        confirmed_mates=confirmed_mates,
        freeze_internal_mates=internal_mates,
        min_non_mate_gaps_mm=min_non_mate_gaps,
        front_tire_body_breakdown_mm=front_body_breakdown,
        front_arm_casing_breakdown_mm=front_arm_breakdown,
        steering_sweep=dict(
            front_poses=front_poses,
            overlaps=tr_overlaps,
            ride_inner_lock_rack_shift_mm=round(ride_inner_shift * 1000.0, 2),
            max_combined_travel_lock_rack_shift_mm=round(max_rack_stroke * 1000.0, 2),
            min_static_clearance=dict(mm=round(min_tr_static[0] * 1000.0, 2), obstacle=min_tr_static[1], case=min_tr_static[2]),
            min_moving_clearance=dict(mm=round(min_tr_moving[0] * 1000.0, 2), obstacle=min_tr_moving[1], case=min_tr_moving[2]),
        ),
        bump_stop_sweep=dict(
            front_canister_min_clear_mm=dict(mm=round(fb_can_min[0], 2), case=fb_can_min[1]),
            front_ride_tip_gap_mm=fb_ride_tip_gap,
            front_full_bump_striker_engagement_mm=round(fb_max_engagement, 2),
            rear_canister_min_clear_mm=dict(mm=round(min_axle_to_rbump_canister[0], 2), case=min_axle_to_rbump_canister[1]),
            rear_ride_tip_gap_mm=rb_ride_tip_gap,
            rear_full_bump_striker_engagement_mm=round(rb_max_engagement, 2),
        ),
        rear_sweep=dict(
            rear_poses=rear_poses,
            exhaust_overlaps=rear_exh_overlaps,
            min_axle_to_exhaust=dict(mm=round(min_axle_to_exh[0] * 1000.0, 2), pair=min_axle_to_exh[1], case=min_axle_to_exh[2]),
            min_axle_to_bumpstop_canister_mm=dict(mm=round(min_axle_to_rbump_canister[0], 2), case=min_axle_to_rbump_canister[1]),
        ),
        synthetic_intrusion_detected=bool(synth_hit),
        cutaway_clearances_mm=frame_cutaways,
    )


def render_views(sc, freeze_parts, out_dir: Path):
    """Render 8 inspection views including cutaways and alternate raking lighting."""
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 24
    sc.cycles.use_denoising = True
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"

    # Hide body shell (30-35) and left road wheels for chassis cutaway inspection
    initial_hide = {o: o.hide_render for o in sc.objects}
    freeze_set = set(freeze_parts)

    cam_data = bpy.data.cameras.new("FreezeCam")
    cam_obj = bpy.data.objects.new("FreezeCam", cam_data)
    sc.collection.objects.link(cam_obj)
    sc.camera = cam_obj

    views = [
        # (name, target, offset, lens, w, h, mode, raking)
        ("hero_cutaway", (0.0, 1.55, 0.90), (4.8, -3.4, 2.3), 42, 1200, 800, "cutaway", False),
        ("front_steering", (0.08, 0.30, 0.50), (0.92, 1.28, 0.62), 34, 1200, 800, "front_bay", False),
        ("front_raking", (0.08, 0.30, 0.50), (0.92, 1.28, 0.62), 34, 1200, 800, "front_bay", True),
        ("rear_exhaust", (0.0, 3.25, 1.05), (1.65, 2.25, 0.95), 42, 1200, 800, "rear_bay", False),
        ("rear_raking", (0.0, 3.25, 1.05), (1.65, 2.25, 0.95), 42, 1200, 800, "rear_bay", True),
        ("side_cutaway", (0.0, 1.65, 0.98), (7.5, 0.0, 0.0), 50, 1280, 640, "ortho_side", False),
        ("top_chassis", (0.0, 1.65, 0.95), (0.0, 0.0, 7.5), 50, 1280, 640, "ortho_top", False),
        ("exploded", (0.0, 1.65, 0.95), (4.6, -3.2, 2.5), 40, 1200, 800, "only_freeze", False),
    ]

    renders = {}
    for name, target, offset, lens, w, h, mode, raking in views:
        for o, was_hidden in initial_hide.items():
            if o == cam_obj:
                continue
            cname = o.users_collection[0].name[:2]
            if o in freeze_set:
                o.hide_render = False
                continue
            if cname in ("80", "81"):
                o.hide_render = was_hidden
                continue
            if not cname.isdigit() or int(cname) >= 80:
                o.hide_render = True
                continue
            grp = int(cname)
            if mode == "only_freeze":
                o.hide_render = True
            elif mode in ("cutaway", "ortho_side", "ortho_top"):
                # Expose bare frame, suspension, powertrain, spares & freeze hardware; hide shell (30-35) & front-left/rear-left wheels on perspective
                hide = grp in (30, 31, 32, 33, 34, 35)
                if mode == "cutaway":
                    hide |= o.name.startswith(("FL  ", "RL  "))
                if mode == "ortho_side":
                    hide |= o.name.startswith(("FL  ", "RL  ", "ReserveL"))
                o.hide_render = hide
            elif mode == "front_bay":
                # Hide shell, cockpit floor/tunnel, fuel cell, and foreground A-pillar so the entire rear-steer rack, pedestals, braces, boots, tie rods, and Front prop corridor render unobstructed
                hide = (
                    grp in (30, 31, 32, 33, 34, 35, 11, 23, 25)
                    or o.name.startswith(("FL  ", "RL  ", "RR  ", "Cockpit floor", "Driveline tunnel", "Occupant cell", "Front truss", "Rock slider", "Sill"))
                )
                o.hide_render = hide
            elif mode == "rear_bay":
                hide = grp in (30, 31, 32, 33, 34, 35, 23) or o.name.startswith(("FL  ", "FR  ", "RL  "))
                o.hide_render = hide

        # Lighting control (standard studio vs alternate grazing/raking light with strong directional contrast)
        if "Silk" in bpy.data.objects and "Rim" in bpy.data.objects and "Strip" in bpy.data.objects:
            bpy.data.objects["Silk"].data.energy = 60 if raking else 595
            bpy.data.objects["Rim"].data.energy = 2100 if raking else 580
            bpy.data.objects["Strip"].data.size_y = 0.16 if raking else 1.1

        t = Vector(target)
        cam_obj.location = t + Vector(offset)
        if mode == "ortho_side":
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = 5.6
            cam_obj.rotation_euler = (math.radians(90), 0.0, math.radians(90))
        elif mode == "ortho_top":
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = 5.6
            cam_obj.rotation_euler = (0.0, 0.0, math.radians(90))
        else:
            cam_data.type = "PERSP"
            cam_data.lens = lens
            cam_obj.rotation_euler = (t - cam_obj.location).to_track_quat("-Z", "Y").to_euler()

        if "Cyclorama" in bpy.data.objects:
            bpy.data.objects["Cyclorama"].hide_render = mode in ("ortho_side", "ortho_top")

        sc.render.resolution_x = w
        sc.render.resolution_y = h
        fpath = out_dir / f"{name}.png"
        sc.render.filepath = str(fpath)
        bpy.ops.render.render(write_still=True)
        renders[fpath.name] = sha256_file(fpath)

    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.cameras.remove(cam_data, do_unlink=True)
    for o, was_hidden in initial_hide.items():
        if o.name in bpy.data.objects:
            o.hide_render = was_hidden
    return renders


def save_standalone_library(parts, out_path: Path, include_texts: bool):
    """Save only the freeze hardware into a clean standalone .blend (editable source or baked production)."""
    # Export by deleting master objects in a fresh copy? Simpler: write datablocks directly with bpy.data.libraries.write!
    col = parts[0].users_collection[0]
    datablocks = {col}
    if include_texts:
        for fn in ("engineering/vehicle_spec.json", "engineering/hardpoints.json", "engineering/chassis/packaging_freeze.json"):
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

            # Create dedicated collection for Phase 03 Packaging Freeze hardware
            col = bpy.data.collections.new("27   /   Packaging freeze hardware")
            sc.collection.children.link(col)

            mats = {
                "billet": make_material("PF / Billet Aluminum", (0.76, 0.78, 0.80), 0.90, 0.25),
                "steel": make_material("PF / Chromoly Steel", (0.34, 0.36, 0.39), 0.85, 0.38),
                "exhaust": make_material("PF / Inconel Exhaust", (0.68, 0.56, 0.42), 0.88, 0.30),
                "anodized": make_material("PF / Anodized Orange", (0.86, 0.28, 0.04), 0.75, 0.28),
                "rubber": make_material("PF / EPDM Boot", (0.06, 0.06, 0.07), 0.05, 0.72),
            }

            parts = build_parts(col, mats)
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()

            # Save editable source BEFORE triangulation/bake
            src_blend = OUT_DIR / "STRATOS_PACKAGING_FREEZE_SOURCE.blend"
            save_standalone_library(parts, src_blend, include_texts=True)

            # Bake triangulated production UVs
            bake_production_uvs(parts)
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()

            prod_blend = OUT_DIR / "STRATOS_PACKAGING_FREEZE.blend"
            save_standalone_library(parts, prod_blend, include_texts=False)

            densities = CFG["mass_reconciliation"]["material_densities_kg_m3"]
            fill_factors = CFG["mass_reconciliation"]["section_fill_factors"]
            part_stats = {}
            for o in sorted(parts, key=lambda x: x.name):
                st = mesh_digest_and_stats(o, densities, fill_factors)
                assert st["non_manifold_edges"] == 0, f"Non-manifold edges in {o.name}"
                part_stats[o.name] = st

            uv_stats = check_uv_metrics(parts)
            assert uv_stats["uv_out_of_bounds"] == 0, uv_stats
            assert uv_stats["min_uv_tri_area"] > 0.0, uv_stats

            clearances = run_clearances(sc, dg, parts)
            assert not clearances["unintended_overlaps"], f"Static overlaps: {clearances['unintended_overlaps']}"
            assert not clearances["steering_sweep"]["overlaps"], f"Tie-rod overlaps: {clearances['steering_sweep']['overlaps']}"
            assert not clearances["rear_sweep"]["exhaust_overlaps"], f"Exhaust overlaps: {clearances['rear_sweep']['exhaust_overlaps']}"

            renders = render_views(sc, parts, OUT_DIR) if DO_RENDER else {}

            report = dict(
                master_sha256=master_sha,
                blender=bpy.app.version_string,
                source_blend_sha256=sha256_file(src_blend),
                production_blend_sha256=sha256_file(prod_blend),
                part_count=len(parts),
                total_triangles=sum(p["triangles"] for p in part_stats.values()),
                total_vertices=sum(p["vertices"] for p in part_stats.values()),
                total_mass_kg=round(sum(p["mass_kg"] for p in part_stats.values()), 4),
                uv_layer="Packaging freeze",
                uv=uv_stats,
                parts=part_stats,
                clearances=clearances,
                renders=renders,
            )
            (OUT_DIR / "packaging_freeze_mesh.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            print(f"OK parts={len(parts)} tris={report['total_triangles']} mass={report['total_mass_kg']}kg", file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise


if __name__ == "__main__":
    main()
