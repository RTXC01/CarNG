"""Phase 09 Production Interior & Cockpit Builder, Ergonomic/Optical Auditor, Collada Exporter & Renderer.

Builds:
  1. Editable non-destructive source:  `blender/master/STRATOS_INTERIOR_SOURCE.blend`
  2. Baked game-ready production set:  `blender/production/STRATOS_INTERIOR.blend`
  3. BeamNG Collada 1.4.1 export:      `mod/vehicles/stratos/stratos_interior.dae`
     (flexbodies shifted Y -1.60 m with smooth per-loop normals; 7 animated cockpit props
     exported in local pivot space with translation-only shifted Collada node matrices!)
  4. 3D ergonomic/optical/clearance report: `tests/validation/interior_mesh.json`
  5. 10 studio/cockpit/driver-POV/detail/raking renders (`--render`)

Usage:
  blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P scripts/blender/interior.py -- [--render] [--stage] [--out <dir>]
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree

ROOT = Path(__file__).resolve().parents[2]
ARGS = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
DO_RENDER = "--render" in ARGS
ONLY_RENDERS = set(ARGS[ARGS.index("--only") + 1].split(",")) if "--only" in ARGS else None
STAGE_MODE = "--stage" in ARGS
OUT_DIR = Path(ARGS[ARGS.index("--out") + 1]) if "--out" in ARGS else (ROOT / "builds" / "interior")
if not OUT_DIR.is_absolute():
    OUT_DIR = ROOT / OUT_DIR
OUT_DIR.mkdir(parents=True, exist_ok=True)

SPEC = json.loads((ROOT / "engineering" / "interior" / "interior_spec.json").read_text(encoding="utf-8"))
VSPEC = json.loads((ROOT / "engineering" / "vehicle_spec.json").read_text(encoding="utf-8"))
HP = json.loads((ROOT / "engineering" / "hardpoints.json").read_text(encoding="utf-8"))

EXTERIOR_BLEND = ROOT / "blender" / "production" / "STRATOS_EXTERIOR.blend"
MECHANICAL_BLEND = ROOT / "blender" / "production" / "STRATOS_MECHANICAL.blend"
SOURCE_BLEND = (OUT_DIR / "STRATOS_INTERIOR_SOURCE.blend") if STAGE_MODE else (ROOT / "blender" / "master" / "STRATOS_INTERIOR_SOURCE.blend")
PROD_BLEND = (OUT_DIR / "STRATOS_INTERIOR.blend") if STAGE_MODE else (ROOT / "blender" / "production" / "STRATOS_INTERIOR.blend")
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DAE_PATH = (OUT_DIR / "stratos_interior.dae") if STAGE_MODE else (MOD_DIR / "stratos_interior.dae")
RENDERS_DIR = (OUT_DIR / "renders") if STAGE_MODE else (ROOT / "renders" / "interior")
REPORT_PATH = (OUT_DIR / "interior_mesh.json") if STAGE_MODE else (ROOT / "tests" / "validation" / "interior_mesh.json")

Y_EXPORT_OFFSET = float(SPEC["coordinate_systems"]["beamng_export_offset_m"][1])  # -1.60 m
MID_Y = float(VSPEC["length"]) / 2.0 - float(VSPEC["front_overhang"])
ERG = SPEC["ergonomics"]
MIR = SPEC["mirrors"]

PROP_MESH_NAMES = set(SPEC["animated_props"].keys())


def V(xyz, side: int = 1) -> Vector:
    return Vector((side * float(xyz[0]), float(xyz[1]), float(xyz[2])))


def ensure_collection(name: str) -> bpy.types.Collection:
    col = bpy.data.collections.get(name)
    if col is None:
        col = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(col)
    return col


def build_materials() -> tuple[list[bpy.types.Material], dict[str, int]]:
    mats = []
    m_idx = {}
    all_mat_defs = list(SPEC["materials"].items()) + list(SPEC.get("engine_builtin_mirror_materials", {}).items())
    for i, (name, cfg) in enumerate(all_mat_defs):
        mat = bpy.data.materials.new(name=name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        rgba = cfg["baseColorFactor"]
        mat.diffuse_color = tuple(rgba)
        if bsdf:
            bsdf.inputs["Base Color"].default_value = tuple(rgba)
            bsdf.inputs["Metallic"].default_value = float(cfg.get("metallicFactor", 0.0))
            bsdf.inputs["Roughness"].default_value = float(cfg.get("roughnessFactor", 0.35))
            if "clearCoatFactor" in cfg and "Coat Weight" in bsdf.inputs:
                bsdf.inputs["Coat Weight"].default_value = float(cfg["clearCoatFactor"])
                bsdf.inputs["Coat Roughness"].default_value = float(cfg.get("clearCoatRoughnessFactor", 0.14))
            if "emissiveFactor" in cfg and "Emission Color" in bsdf.inputs:
                ef = cfg["emissiveFactor"]
                bsdf.inputs["Emission Color"].default_value = (ef[0], ef[1], ef[2], 1.0)
                bsdf.inputs["Emission Strength"].default_value = 1.6
            if "atlas" in cfg:
                tex = mat.node_tree.nodes.new("ShaderNodeTexImage")
                tex.image = bpy.data.images.load(str(MOD_DIR / cfg["atlas"]))
                tex.image.pack()
                for channel in ("Base Color", "Emission Color"):
                    mat.node_tree.links.new(tex.outputs["Color"], bsdf.inputs[channel])
                bsdf.inputs["Emission Strength"].default_value = 0.8
        mats.append(mat)
        m_idx[name] = i
    return mats, m_idx


# -----------------------------------------------------------------------------
# Watertight Closed-Manifold BMesh Primitives
# -----------------------------------------------------------------------------
def _tag_faces(verts, mat_idx: int) -> None:
    seen = set()
    for v in verts:
        for f in v.link_faces:
            if f not in seen:
                f.material_index = mat_idx
                seen.add(f)


def add_cylinder_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    r0: float,
    r1: float | None = None,
    segs: int = 14,
    mat_idx: int = 0,
) -> None:
    if r1 is None:
        r1 = r0
    vec = p1 - p0
    length = vec.length
    if length < 1e-6:
        return
    z_axis = vec.normalized()
    ref = Vector((0, 0, 1)) if abs(z_axis.z) < 0.95 else Vector((1, 0, 0))
    x_axis = ref.cross(z_axis).normalized()
    y_axis = z_axis.cross(x_axis).normalized()
    rot = Matrix((x_axis, y_axis, z_axis)).transposed().to_4x4()
    xform = Matrix.Translation((p0 + p1) * 0.5) @ rot
    ret = bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=True,
        segments=segs,
        radius1=r0,
        radius2=r1,
        depth=length,
        matrix=xform,
    )
    _tag_faces(ret["verts"], mat_idx)


def add_box_bm(
    bm: bmesh.types.BMesh,
    center: Vector,
    size: tuple[float, float, float],
    mat_idx: int = 0,
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> None:
    mat = (
        Matrix.Translation(center)
        @ Matrix.Rotation(rot_euler[2], 4, "Z")
        @ Matrix.Rotation(rot_euler[1], 4, "Y")
        @ Matrix.Rotation(rot_euler[0], 4, "X")
        @ Matrix.Diagonal((size[0], size[1], size[2], 1.0))
    )
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    _tag_faces(ret["verts"], mat_idx)


def add_oriented_box_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    width: float,
    thickness: float,
    up_hint: Vector = Vector((0, 0, 1)),
    mat_idx: int = 0,
) -> None:
    vec = p1 - p0
    length = vec.length
    if length < 1e-6:
        return
    y_ax = vec.normalized()
    x_ax = up_hint.cross(y_ax)
    if x_ax.length < 1e-5:
        x_ax = Vector((1, 0, 0)).cross(y_ax)
    x_ax.normalize()
    z_ax = x_ax.cross(y_ax).normalized()
    rot = Matrix((x_ax, y_ax, z_ax)).transposed().to_4x4()
    mat = Matrix.Translation((p0 + p1) * 0.5) @ rot @ Matrix.Diagonal((width, length, thickness, 1.0))
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    _tag_faces(ret["verts"], mat_idx)


def add_hollow_tube_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    r_out: float,
    r_in: float,
    segs: int = 18,
    mat_idx: int = 0,
    mat_inner: int | None = None,
) -> None:
    if mat_inner is None:
        mat_inner = mat_idx
    vec = p1 - p0
    length = vec.length
    if length < 1e-6 or r_in >= r_out - 1e-5:
        return
    z_axis = vec.normalized()
    ref = Vector((0, 0, 1)) if abs(z_axis.z) < 0.95 else Vector((1, 0, 0))
    x_axis = ref.cross(z_axis).normalized()
    y_axis = z_axis.cross(x_axis).normalized()
    r0o, r0i, r1o, r1i = [], [], [], []
    for k in range(segs):
        ang = 2.0 * math.pi * k / segs
        rad = x_axis * math.cos(ang) + y_axis * math.sin(ang)
        r0o.append(bm.verts.new(p0 + rad * r_out))
        r0i.append(bm.verts.new(p0 + rad * r_in))
        r1o.append(bm.verts.new(p1 + rad * r_out))
        r1i.append(bm.verts.new(p1 + rad * r_in))
    for k in range(segs):
        k1 = (k + 1) % segs
        f1 = bm.faces.new((r0o[k], r0o[k1], r1o[k1], r1o[k]))
        f1.material_index = mat_idx
        f2 = bm.faces.new((r0i[k1], r0i[k], r1i[k], r1i[k1]))
        f2.material_index = mat_inner
        f3 = bm.faces.new((r0i[k], r0i[k1], r0o[k1], r0o[k]))
        f3.material_index = mat_idx
        f4 = bm.faces.new((r1o[k], r1o[k1], r1i[k1], r1i[k]))
        f4.material_index = mat_idx


def add_hex_bolt_bm(
    bm: bmesh.types.BMesh,
    base_pos: Vector,
    normal_dir: Vector,
    head_r: float = 0.006,
    head_h: float = 0.005,
    mat_idx: int = 0,
) -> None:
    n = normal_dir.normalized()
    add_cylinder_bm(bm, base_pos, base_pos + n * (head_h * 0.30), head_r * 1.25, head_r * 1.25, segs=8, mat_idx=mat_idx)
    add_cylinder_bm(bm, base_pos + n * (head_h * 0.30), base_pos + n * (head_h * 1.30), head_r, head_r, segs=6, mat_idx=mat_idx)


def add_swept_pipe_bm(
    bm: bmesh.types.BMesh,
    pts: list[Vector],
    radius: float,
    segs: int = 12,
    mat_idx: int = 0,
    closed: bool = False,
) -> None:
    if len(pts) < 2:
        return
    clean = [pts[0]]
    for p in pts[1:]:
        if (p - clean[-1]).length > 1e-5:
            clean.append(p)
    if len(clean) < 2:
        return
    n = len(clean)
    rings = []
    prev_x = None
    for i in range(n):
        if closed:
            t = (clean[(i + 1) % n] - clean[(i - 1) % n]).normalized()
        elif i == 0:
            t = (clean[1] - clean[0]).normalized()
        elif i == n - 1:
            t = (clean[-1] - clean[-2]).normalized()
        else:
            t1 = (clean[i] - clean[i - 1]).normalized()
            t2 = (clean[i + 1] - clean[i]).normalized()
            t = (t1 + t2)
            t = t.normalized() if t.length > 1e-5 else t2
        if prev_x is None:
            ref = Vector((0, 0, 1)) if abs(t.z) < 0.92 else Vector((1, 0, 0))
            x_ax = ref.cross(t).normalized()
        else:
            x_ax = prev_x - t * prev_x.dot(t)
            if x_ax.length < 1e-5:
                ref = Vector((0, 0, 1)) if abs(t.z) < 0.92 else Vector((1, 0, 0))
                x_ax = ref.cross(t)
            x_ax.normalize()
        y_ax = t.cross(x_ax).normalized()
        prev_x = x_ax
        ring = []
        for k in range(segs):
            ang = 2.0 * math.pi * k / segs
            ring.append(bm.verts.new(clean[i] + (x_ax * math.cos(ang) + y_ax * math.sin(ang)) * radius))
        rings.append(ring)

    n_seg = n if closed else (n - 1)
    for i in range(n_seg):
        r0 = rings[i]
        r1 = rings[(i + 1) % n]
        for k in range(segs):
            k1 = (k + 1) % segs
            f = bm.faces.new((r0[k], r0[k1], r1[k1], r1[k]))
            f.material_index = mat_idx
    if not closed:
        f0 = bm.faces.new(list(reversed(rings[0])))
        f0.material_index = mat_idx
        f1 = bm.faces.new(rings[-1])
        f1.material_index = mat_idx


def add_swept_strap_bm(
    bm: bmesh.types.BMesh,
    pts: list[Vector],
    width: float,
    thickness: float,
    side_hint: Vector,
    mat_idx: int = 0,
) -> None:
    """Watertight closed-manifold flat webbing ribbon along a 3D centerline."""
    if len(pts) < 2:
        return
    rings = []
    hw = width * 0.5
    ht = thickness * 0.5
    n = len(pts)
    for i, p in enumerate(pts):
        if i == 0:
            t = (pts[1] - pts[0]).normalized()
        elif i == n - 1:
            t = (pts[-1] - pts[-2]).normalized()
        else:
            t = (pts[i + 1] - pts[i - 1]).normalized()
        # Strap width axis projects side_hint orthogonal to tangent
        w_ax = side_hint - t * side_hint.dot(t)
        if w_ax.length < 1e-5:
            w_ax = Vector((1, 0, 0)) - t * t.x
        w_ax.normalize()
        n_ax = t.cross(w_ax).normalized()
        corners = [
            p - w_ax * hw - n_ax * ht,
            p + w_ax * hw - n_ax * ht,
            p + w_ax * hw + n_ax * ht,
            p - w_ax * hw + n_ax * ht,
        ]
        rings.append([bm.verts.new(c) for c in corners])
    for i in range(n - 1):
        r0, r1 = rings[i], rings[i + 1]
        for k in range(4):
            k1 = (k + 1) % 4
            f = bm.faces.new((r0[k], r0[k1], r1[k1], r1[k]))
            f.material_index = mat_idx
    f0 = bm.faces.new(list(reversed(rings[0])))
    f0.material_index = mat_idx
    f1 = bm.faces.new(rings[-1])
    f1.material_index = mat_idx


def add_loft_closed_bm(
    bm: bmesh.types.BMesh,
    rings_pts: list[list[Vector]],
    mat_idx: int = 0,
) -> None:
    """Watertight closed loft across N stations each having M ordered profile points."""
    if len(rings_pts) < 2:
        return
    m_pts = len(rings_pts[0])
    v_rings = [[bm.verts.new(p) for p in ring] for ring in rings_pts]
    for i in range(len(v_rings) - 1):
        r0, r1 = v_rings[i], v_rings[i + 1]
        for k in range(m_pts):
            k1 = (k + 1) % m_pts
            f = bm.faces.new((r0[k], r0[k1], r1[k1], r1[k]))
            f.material_index = mat_idx
    f0 = bm.faces.new(list(reversed(v_rings[0])))
    f0.material_index = mat_idx
    f1 = bm.faces.new(v_rings[-1])
    f1.material_index = mat_idx


def finalize_bmesh_obj(
    name: str,
    bm: bmesh.types.BMesh,
    mats: list[bpy.types.Material],
    col: bpy.types.Collection,
    bevel_w: float = 0.0,
    bevel_segs: int = 2,
    location: Vector | None = None,
    rotation_euler: tuple[float, float, float] | None = None,
) -> bpy.types.Object:
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for mt in mats:
        me.materials.append(mt)
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    if location is not None:
        obj.location = location
    if rotation_euler is not None:
        obj.rotation_euler = Euler(rotation_euler, "XYZ")
    if bevel_w > 0.0:
        bv = obj.modifiers.new("Bevel", "BEVEL")
        bv.width = bevel_w
        bv.segments = bevel_segs
        bv.limit_method = "ANGLE"
        bv.angle_limit = math.radians(32.0)
        bv.use_clamp_overlap = True
    return obj


# -----------------------------------------------------------------------------
# Subsystem 1: Two Complete FIA Carbon-Shell Race Seats & 5-Point Harnesses
# -----------------------------------------------------------------------------
def build_seats_and_restraints(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("01_Seats_And_Restraints")
    objs: list[bpy.types.Object] = []

    hip_x = float(ERG["driver_hip_m"][0])      # 0.481
    hip_y = float(ERG["driver_hip_m"][1])      # 1.520
    hip_z = float(ERG["driver_hip_m"][2])      # 0.895
    floor_z = float(ERG["cockpit_floor_z_m"])  # 0.675
    sw = float(ERG["seat_width_m"])            # 0.514
    recline = math.radians(float(ERG["seat_back_recline_deg"]))  # 14.5 deg

    for s, suf in ((1, "L"), (-1, "R")):
        sx = s * hip_x
        bm_s = bmesh.new()

        # 1a. Dual steel sliding floor tracks + CNC billet side-mount L-brackets (mated cleanly on Z=0.675 floor)
        for u in (-1, 1):
            tx = sx + u * 0.168
            # Lower fixed track rail + upper slider bar
            add_box_bm(bm_s, Vector((tx, hip_y - 0.04, floor_z + 0.016)), (0.044, 0.44, 0.026), mat_idx=m["stratos_int_billet_gunmetal"])
            add_box_bm(bm_s, Vector((tx, hip_y - 0.04, floor_z + 0.038)), (0.034, 0.40, 0.018), mat_idx=m["stratos_int_billet_silver"])
            # CNC Billet side-mount L-bracket rising cleanly to seat shell sides
            bx = sx + u * (sw * 0.44)
            add_box_bm(bm_s, Vector((tx + u * 0.028, hip_y - 0.03, floor_z + 0.052)), (0.072, 0.36, 0.012), mat_idx=m["stratos_int_billet_gunmetal"])
            add_box_bm(bm_s, Vector((bx, hip_y - 0.02, floor_z + 0.125)), (0.012, 0.34, 0.140), mat_idx=m["stratos_int_billet_gunmetal"])
            # 4 floor bolts + 2 side-mount anodized orange hex bolts per side
            for dy_b in (-0.17, 0.17):
                add_hex_bolt_bm(bm_s, Vector((tx, hip_y - 0.04 + dy_b, floor_z + 0.058)), Vector((0, 0, 1)), head_r=0.006, head_h=0.005, mat_idx=m["stratos_int_billet_silver"])
            for dy_s in (-0.11, 0.11):
                add_hex_bolt_bm(bm_s, Vector((bx + u * 0.006, hip_y - 0.02 + dy_s, floor_z + 0.165)), Vector((u, 0, 0)), head_r=0.007, head_h=0.005, mat_idx=m["stratos_int_anodized_orange"])
        # Front track release bar under front thigh edge
        add_swept_pipe_bm(
            bm_s,
            [
                Vector((sx - 0.168, hip_y - 0.24, floor_z + 0.045)),
                Vector((sx - 0.168, hip_y - 0.31, floor_z + 0.052)),
                Vector((sx + 0.168, hip_y - 0.31, floor_z + 0.052)),
                Vector((sx + 0.168, hip_y - 0.24, floor_z + 0.045)),
            ],
            radius=0.0065,
            segs=8,
            mat_idx=m["stratos_int_anodized_orange"],
        )

        # 1b. Sculpted FIA Carbon-Kevlar Bucket Mono-Shell (base pan + reclined backrest + thigh/rib/HANS bolsters)
        # Base carbon bucket cradle (Y from hip_y-0.31 to hip_y+0.12)
        base_rings = []
        for iy, (yy, z_bot, w_half, lip_h) in enumerate([
            (hip_y - 0.315, hip_z - 0.105, sw * 0.45, 0.085),
            (hip_y - 0.220, hip_z - 0.118, sw * 0.48, 0.130),
            (hip_y - 0.080, hip_z - 0.130, sw * 0.49, 0.155),
            (hip_y + 0.055, hip_z - 0.115, sw * 0.48, 0.165),
            (hip_y + 0.145, hip_z - 0.065, sw * 0.46, 0.150),
        ]):
            t_sh = 0.018
            # Closed U-section ring around seat pan (outer bottom -> outer wall -> inner lip -> inner floor)
            ring = [
                Vector((sx - w_half, yy, z_bot + lip_h)),
                Vector((sx - w_half * 1.02, yy, z_bot + 0.035)),
                Vector((sx - w_half * 0.78, yy, z_bot)),
                Vector((sx + w_half * 0.78, yy, z_bot)),
                Vector((sx + w_half * 1.02, yy, z_bot + 0.035)),
                Vector((sx + w_half, yy, z_bot + lip_h)),
                Vector((sx + w_half - t_sh, yy, z_bot + lip_h)),
                Vector((sx + w_half * 0.80, yy, z_bot + t_sh + 0.012)),
                Vector((sx - w_half * 0.80, yy, z_bot + t_sh + 0.012)),
                Vector((sx - w_half + t_sh, yy, z_bot + lip_h)),
            ]
            base_rings.append(ring)
        add_loft_closed_bm(bm_s, base_rings, mat_idx=m["stratos_int_carbon_matte"])

        # Reclined sculpted carbon backrest + rib containment + HANS head halo
        # Backrest local spine origin at (sx, hip_y + 0.145, hip_z - 0.025), leaning aft by `recline` (14.5 deg)
        # Note: helmet rear is at Y = 1.625 + 0.162 = 1.787 m, Z = 1.607 m -> ensure headrest front face >= 1.808 m!
        back_origin = Vector((sx, hip_y + 0.145, hip_z - 0.015))
        dir_up = Vector((0.0, math.sin(recline), math.cos(recline)))
        dir_fwd = Vector((0.0, -math.cos(recline), math.sin(recline)))

        back_rings = []
        # (along_spine_h, half_width, side_wing_depth, thickness)
        for h_sp, hw, w_dep, thk in [
            (0.00, sw * 0.45, 0.125, 0.026),
            (0.14, sw * 0.47, 0.155, 0.028),
            (0.30, sw * 0.48, 0.170, 0.028),
            (0.46, sw * 0.46, 0.145, 0.026),
            (0.58, sw * 0.41, 0.105, 0.024),
            (0.66, sw * 0.28, 0.085, 0.024),  # neck waist below HANS halo
            (0.74, sw * 0.34, 0.115, 0.024),  # HANS head restraint lower flare
            (0.84, sw * 0.33, 0.105, 0.022),  # HANS head restraint crown (top Z ~ 1.69 m, Y_front ~ 1.815 m!)
        ]:
            c_back = back_origin + dir_up * h_sp
            ring = [
                c_back + Vector((-hw, 0, 0)) + dir_fwd * w_dep,
                c_back + Vector((-hw * 1.03, 0, 0)) + dir_fwd * (w_dep * 0.25),
                c_back + Vector((-hw * 0.82, 0, 0)) - dir_fwd * thk,
                c_back + Vector((hw * 0.82, 0, 0)) - dir_fwd * thk,
                c_back + Vector((hw * 1.03, 0, 0)) + dir_fwd * (w_dep * 0.25),
                c_back + Vector((hw, 0, 0)) + dir_fwd * w_dep,
                c_back + Vector((hw - 0.024, 0, 0)) + dir_fwd * w_dep,
                c_back + Vector((hw * 0.76, 0, 0)) + dir_fwd * 0.012,
                c_back + Vector((-hw * 0.76, 0, 0)) + dir_fwd * 0.012,
                c_back + Vector((-hw + 0.024, 0, 0)) + dir_fwd * w_dep,
            ]
            back_rings.append(ring)
        add_loft_closed_bm(bm_s, back_rings, mat_idx=m["stratos_int_carbon_matte"])

        # 1c. Contoured Perforated Alcantara Seat Cushions, Thigh Bolsters, Lumbar & Headrest Pads
        # Split dual leg-support cushions (motorsport thigh bolsters)
        for u in (-1, 1):
            add_box_bm(
                bm_s,
                Vector((sx + u * 0.092, hip_y - 0.195, hip_z - 0.068)),
                (0.165, 0.210, 0.068),
                mat_idx=m["stratos_int_alcantara_perf"],
                rot_euler=(math.radians(8.0), 0.0, 0.0),
            )
        # Main seat squab cushion + orange stitched piping accents
        add_box_bm(
            bm_s,
            Vector((sx, hip_y - 0.015, hip_z - 0.072)),
            (0.355, 0.235, 0.064),
            mat_idx=m["stratos_int_alcantara_perf"],
            rot_euler=(math.radians(5.0), 0.0, 0.0),
        )
        # Side thigh & rib bolster pads inside shell
        for u in (-1, 1):
            add_box_bm(
                bm_s,
                Vector((sx + u * 0.202, hip_y - 0.075, hip_z - 0.010)),
                (0.056, 0.36, 0.088),
                mat_idx=m["stratos_int_alcantara_dark"],
                rot_euler=(math.radians(4.0), u * math.radians(-10.0), 0.0),
            )
            p_rib = back_origin + dir_up * 0.27 + dir_fwd * 0.088 + Vector((u * 0.195, 0, 0))
            add_box_bm(
                bm_s,
                p_rib,
                (0.052, 0.086, 0.34),
                mat_idx=m["stratos_int_alcantara_dark"],
                rot_euler=(-recline, 0.0, u * math.radians(12.0)),
            )
            # Signature orange contrast shoulder accent stripe flush on inner rib bolster cushion
            p_str = back_origin + dir_up * 0.27 + dir_fwd * 0.132 + Vector((u * 0.194, 0, 0))
            add_box_bm(bm_s, p_str, (0.012, 0.006, 0.28), mat_idx=m["stratos_int_stitch_orange"], rot_euler=(-recline, 0.0, u * math.radians(12.0)))

        # Segmented lumbar, upper-back & headrest Alcantara pads (clearance checked against the helmet proxy)
        for h_pad, w_pad, len_pad, thk_pad, mat_p in [
            (0.14, 0.315, 0.19, 0.034, m["stratos_int_alcantara_perf"]),
            (0.37, 0.325, 0.22, 0.032, m["stratos_int_alcantara_perf"]),
            (0.56, 0.295, 0.12, 0.028, m["stratos_int_alcantara_dark"]),
            (0.75, 0.225, 0.15, 0.022, m["stratos_int_alcantara_dark"]),
        ]:
            pc = back_origin + dir_up * h_pad + dir_fwd * (0.014 + thk_pad * 0.45)
            add_box_bm(bm_s, pc, (w_pad, thk_pad, len_pad), mat_idx=mat_p, rot_euler=(-recline, 0.0, 0.0))

        # Twin anodized billet shoulder harness pass-through grommet bezels on upper backrest (h_sp = 0.56)
        for u in (-1, 1):
            pg = back_origin + dir_up * 0.565 + dir_fwd * 0.008 + Vector((u * 0.095, 0, 0))
            add_box_bm(bm_s, pg, (0.088, 0.036, 0.046), mat_idx=m["stratos_int_billet_gunmetal"], rot_euler=(-recline, 0.0, 0.0))
            add_box_bm(bm_s, pg + dir_fwd * 0.016, (0.070, 0.010, 0.028), mat_idx=m["stratos_int_anodized_orange"], rot_euler=(-recline, 0.0, 0.0))

        objs.append(finalize_bmesh_obj(f"stratos_int_seat_{suf}", bm_s, mats, col, bevel_w=0.0025))

        # 1d. Complete 5-Point SFI Racing Harness (`stratos_int_harness_L/R`)
        bm_h = bmesh.new()
        bar_y, bar_z = 1.898, 1.445
        cam_pos = Vector((sx, hip_y - 0.075, hip_z + 0.022))

        for u in (-1, 1):
            # Shoulder belt path: harness bar -> pass-through grommet -> over shoulder bolster -> camlock buckle
            p_bar = Vector((sx + u * 0.095, bar_y, bar_z))
            p_grom = back_origin + dir_up * 0.565 + dir_fwd * 0.026 + Vector((u * 0.095, 0, 0))
            p_shld = back_origin + dir_up * 0.525 + dir_fwd * 0.068 + Vector((u * 0.095, 0, 0))
            p_chest = back_origin + dir_up * 0.300 + dir_fwd * 0.082 + Vector((u * 0.082, 0, 0))
            p_lap_in = cam_pos + Vector((u * 0.032, 0.010, 0.015))
            add_swept_strap_bm(
                bm_h,
                [p_bar, p_grom, p_shld, p_chest, p_lap_in],
                width=0.056,
                thickness=0.006,
                side_hint=Vector((1, 0, 0)),
                mat_idx=m["stratos_int_harness_red"],
            )
            # SFI padded black shoulder sleeve + clean top/bottom anodized orange trim bands + billet adjuster
            add_oriented_box_bm(bm_h, p_shld.lerp(p_chest, 0.12), p_shld.lerp(p_chest, 0.72), width=0.068, thickness=0.016, up_hint=Vector((0, -1, 0)), mat_idx=m["stratos_int_alcantara_dark"])
            for t_band in (0.16, 0.68):
                add_oriented_box_bm(bm_h, p_shld.lerp(p_chest, t_band - 0.025), p_shld.lerp(p_chest, t_band + 0.025), width=0.070, thickness=0.018, up_hint=Vector((0, -1, 0)), mat_idx=m["stratos_int_stitch_orange"])
            p_adj = p_chest.lerp(p_lap_in, 0.45)
            add_box_bm(bm_h, p_adj, (0.066, 0.014, 0.032), mat_idx=m["stratos_int_billet_silver"], rot_euler=(-recline, 0.0, 0.0))

            # Lap belt from floor anchor eye-bolt -> side hip bolster -> camlock buckle
            p_anc = Vector((sx + u * 0.228, hip_y + 0.04, floor_z + 0.030))
            p_hip = Vector((sx + u * 0.185, hip_y - 0.025, hip_z - 0.005))
            p_cam_side = cam_pos + Vector((u * 0.038, 0.0, 0.0))
            add_swept_strap_bm(
                bm_h,
                [p_anc, p_hip, p_cam_side],
                width=0.052,
                thickness=0.006,
                side_hint=Vector((0, 1, 0)),
                mat_idx=m["stratos_int_harness_red"],
            )
            # Floor eye-bolt hardware
            add_cylinder_bm(bm_h, p_anc - Vector((0, 0, 0.020)), p_anc + Vector((0, 0, 0.012)), 0.014, segs=10, mat_idx=m["stratos_int_billet_silver"])

        # Anti-submarine crotch strap emerging through base cushion slot
        add_swept_strap_bm(
            bm_h,
            [
                Vector((sx, hip_y - 0.135, hip_z - 0.075)),
                Vector((sx, hip_y - 0.110, hip_z - 0.035)),
                cam_pos + Vector((0, -0.010, -0.028)),
            ],
            width=0.044,
            thickness=0.006,
            side_hint=Vector((1, 0, 0)),
            mat_idx=m["stratos_int_harness_red"],
        )

        # Forged billet quick-release rotary camlock buckle + anodized orange release lever
        add_cylinder_bm(bm_h, cam_pos + Vector((0, 0.014, -0.008)), cam_pos + Vector((0, -0.018, 0.012)), 0.038, 0.035, segs=16, mat_idx=m["stratos_int_billet_gunmetal"])
        add_cylinder_bm(bm_h, cam_pos + Vector((0, -0.018, 0.012)), cam_pos + Vector((0, -0.026, 0.017)), 0.022, 0.020, segs=12, mat_idx=m["stratos_int_anodized_orange"])
        add_box_bm(bm_h, cam_pos + Vector((0, -0.024, 0.016)), (0.058, 0.010, 0.014), mat_idx=m["stratos_int_anodized_orange"])

        objs.append(finalize_bmesh_obj(f"stratos_int_harness_{suf}", bm_h, mats, col))

    # 1e. Rear Chromoly SFI Harness Cross-Bar (`Y = 1.898, Z = 1.445`, strictly clear of firewall Y=1.939 & seatbacks!)
    bm_hb = bmesh.new()
    add_cylinder_bm(bm_hb, Vector((-0.68, 1.898, 1.445)), Vector((0.68, 1.898, 1.445)), 0.020, segs=16, mat_idx=m["stratos_int_billet_gunmetal"])
    for s in (1, -1):
        # End weld clevises to B-pillar cage
        add_cylinder_bm(bm_hb, Vector((s * 0.66, 1.898, 1.445)), Vector((s * 0.71, 1.898, 1.445)), 0.028, segs=12, mat_idx=m["stratos_int_billet_silver"])
        # 4 machined harness retention collars per side
        for u in (-1, 1):
            cx = s * hip_x + u * 0.095
            for dx in (-0.036, 0.036):
                add_cylinder_bm(bm_hb, Vector((cx + dx - 0.005, 1.898, 1.445)), Vector((cx + dx + 0.005, 1.898, 1.445)), 0.026, segs=12, mat_idx=m["stratos_int_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_int_harness_bar", bm_hb, mats, col))

    return objs


# -----------------------------------------------------------------------------
# Subsystem 2: Sculpted Dashboard, HVAC/Defroster Vents, Displays & Column
# -----------------------------------------------------------------------------
def build_dashboard_and_instruments(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("02_Dashboard_Vents_And_Instruments")
    objs: list[bpy.types.Object] = []

    # 2a. Multi-Tier Anti-Glare Alcantara & Carbon Motorsport Dashboard (`X ∈ [-0.745, +0.745]`, sealed forward to windshield base!)
    bm_d = bmesh.new()
    x_stations = [-0.745, -0.62, -0.46, -0.24, 0.0, 0.24, 0.46, 0.62, 0.745]
    dash_rings = []
    for xs in x_stations:
        ax = abs(xs)
        # Forward upper cowl tucks cleanly beneath lower windshield rubber seal (Y=0.375 center -> 0.520 edges, >= 16 mm clear of glass!)
        y_fwd = 0.375 + 0.145 * (ax / 0.75) ** 2
        y_aft = 0.992 - 0.028 * (ax / 0.75) ** 2
        # Dual sculpted instrument binnacle brows over driver telemetry cluster AND co-driver Baja GPS!
        brow_l = 0.046 * math.exp(-((xs - 0.46) / 0.20) ** 2)
        brow_r = 0.042 * math.exp(-((xs + 0.46) / 0.19) ** 2)
        brow = max(brow_l, brow_r)
        z_top_f = 1.430 - 0.032 * (ax / 0.75) ** 2
        z_top_r = 1.368 + brow - 0.010 * (ax / 0.75) ** 2
        z_mid_r = 1.245
        z_bot_r = 1.155
        z_bot_f = 1.340 - 0.018 * (ax / 0.75) ** 2
        ring = [
            Vector((xs, y_fwd, z_top_f)),
            Vector((xs, y_aft - 0.035, z_top_r)),
            Vector((xs, y_aft, z_top_r - 0.022)),
            Vector((xs, y_aft, z_mid_r)),
            Vector((xs, y_aft - 0.038, z_bot_r)),
            Vector((xs, y_fwd + 0.040, z_bot_f)),
        ]
        dash_rings.append(ring)
    add_loft_closed_bm(bm_d, dash_rings, mat_idx=m["stratos_int_alcantara_dark"])

    # Lower structural matte-carbon fascia inlay & cleanly split L/R Stratos Orange signature blades flanking switch pod!
    add_box_bm(bm_d, Vector((0.0, 0.985, 1.235)), (1.36, 0.032, 0.135), mat_idx=m["stratos_int_carbon_matte"])
    for s_b in (1, -1):
        add_box_bm(bm_d, Vector((s_b * 0.420, 0.999, 1.182)), (0.545, 0.012, 0.014), mat_idx=m["stratos_int_anodized_orange"])

    # Driver-angled Center Switch-Bank Pod (6 billet toggles, 3 orange flip guards, push-button starter, 2 HVAC dials)
    add_box_bm(bm_d, Vector((0.0, 0.992, 1.248)), (0.245, 0.042, 0.165), mat_idx=m["stratos_int_carbon_matte"], rot_euler=(math.radians(-10.0), 0.0, math.radians(6.0)))
    # Top row: 6 anodized toggle switches (ignition, fuel pump, cooling fans, lightbar, chase bar, intercom)
    for idx_sw in range(6):
        sw_x = -0.088 + idx_sw * 0.035
        sw_p = Vector((sw_x, 1.010, 1.288))
        add_cylinder_bm(bm_d, sw_p - Vector((0, 0.008, 0)), sw_p + Vector((0, 0.006, 0)), 0.008, segs=10, mat_idx=m["stratos_int_billet_silver"])
        add_cylinder_bm(bm_d, sw_p + Vector((0, 0.004, 0)), sw_p + Vector((0, 0.024, 0.008)), 0.0035, 0.0045, segs=8, mat_idx=m["stratos_int_billet_silver"])
        if idx_sw < 3:
            # Flip-up anodized orange safety guard hood over critical race switches
            add_box_bm(bm_d, sw_p + Vector((0, 0.014, 0.012)), (0.018, 0.022, 0.012), mat_idx=m["stratos_int_anodized_orange"])
    # Bottom row: Start Engine anodized orange push-button + twin knurled billet HVAC rotary dials
    add_cylinder_bm(bm_d, Vector((0.072, 1.006, 1.218)), Vector((0.072, 1.022, 1.218)), 0.018, segs=16, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_d, Vector((0.072, 1.020, 1.218)), Vector((0.072, 1.028, 1.218)), 0.013, segs=16, mat_idx=m["stratos_int_anodized_orange"])
    for dx_d in (-0.068, -0.005):
        add_cylinder_bm(bm_d, Vector((dx_d, 1.004, 1.218)), Vector((dx_d, 1.024, 1.218)), 0.019, segs=18, mat_idx=m["stratos_int_billet_gunmetal"])
        add_cylinder_bm(bm_d, Vector((dx_d, 1.022, 1.218)), Vector((dx_d, 1.026, 1.218)), 0.015, segs=18, mat_idx=m["stratos_int_anodized_orange"])

    objs.append(finalize_bmesh_obj("stratos_int_dashboard", bm_d, mats, col, bevel_w=0.0020))

    # 2b. 4 Directional Turbine-Style Circular HVAC Vents + Full-Width Windshield Defroster Strip
    bm_v = bmesh.new()
    vent_positions = [
        (0.665, 0.988, 1.258),
        (0.175, 0.996, 1.258),
        (-0.175, 0.996, 1.258),
        (-0.665, 0.988, 1.258),
    ]
    for vx, vy, vz in vent_positions:
        vc = Vector((vx, vy, vz))
        # Outer machined gunmetal turbine barrel + anodized orange inner accent ring
        add_hollow_tube_bm(bm_v, vc - Vector((0, 0.022, 0)), vc + Vector((0, 0.016, 0)), 0.044, 0.036, segs=20, mat_idx=m["stratos_int_billet_gunmetal"])
        add_hollow_tube_bm(bm_v, vc + Vector((0, 0.012, 0)), vc + Vector((0, 0.018, 0)), 0.037, 0.033, segs=20, mat_idx=m["stratos_int_anodized_orange"])
        # Backing plenum + 5 angled louver blades + center turbine directional boss
        add_cylinder_bm(bm_v, vc - Vector((0, 0.022, 0)), vc - Vector((0, 0.016, 0)), 0.036, segs=16, mat_idx=m["stratos_int_soft_polymer"])
        for dz_v in (-0.020, -0.010, 0.0, 0.010, 0.020):
            chord = 2.0 * math.sqrt(max(0.033 ** 2 - dz_v ** 2, 1e-5))
            add_box_bm(bm_v, vc + Vector((0, 0.004, dz_v)), (chord, 0.018, 0.003), mat_idx=m["stratos_int_soft_polymer"], rot_euler=(math.radians(14.0), 0.0, 0.0))
        add_cylinder_bm(bm_v, vc - Vector((0, 0.014, 0)), vc + Vector((0, 0.016, 0)), 0.0085, 0.0065, segs=10, mat_idx=m["stratos_int_billet_silver"])

    # Full-width windshield defroster plenum slot + 16 angled defroster louver fins along forward cowl
    add_box_bm(bm_v, Vector((0.0, 0.625, 1.386)), (1.06, 0.038, 0.012), mat_idx=m["stratos_int_soft_polymer"])
    for k in range(16):
        fx = -0.495 + k * (0.99 / 15.0)
        add_box_bm(bm_v, Vector((fx, 0.625, 1.391)), (0.008, 0.034, 0.010), mat_idx=m["stratos_int_billet_gunmetal"], rot_euler=(0.0, math.radians(18.0), 0.0))
    objs.append(finalize_bmesh_obj("stratos_int_vents", bm_v, mats, col))

    # 2c. Driver 12.3" Digital Telemetry Cluster & Co-Driver Baja Rally GPS Nav Screen (nested cleanly beneath dash brows!)
    bm_disp = bmesh.new()
    drv_c = Vector((0.481, 1.006, 1.312))
    drv_rot = (math.radians(9.0), 0.0, 0.0)
    add_box_bm(bm_disp, drv_c, (0.305, 0.024, 0.118), mat_idx=m["stratos_int_billet_gunmetal"], rot_euler=drv_rot)
    add_box_bm(bm_disp, drv_c + Vector((0, 0.011, 0)), (0.282, 0.006, 0.096), mat_idx=m["stratos_int_screen_cluster"], rot_euler=drv_rot)
    # 7-LED progressive RPM shift-light bar nested under binnacle lip
    for i_led in range(7):
        lx = 0.481 - 0.090 + i_led * 0.030
        mat_led = m["stratos_int_anodized_orange"] if i_led >= 5 else (m["stratos_int_screen_gps"] if i_led >= 3 else m["stratos_int_screen_cluster"])
        add_box_bm(bm_disp, Vector((lx, 1.011, 1.366)), (0.020, 0.008, 0.007), mat_idx=mat_led, rot_euler=drv_rot)

    # Co-Driver Baja 1000 Rally GPS / Split-Timer Display (nested cleanly beneath right binnacle brow!)
    cod_c = Vector((-0.465, 1.013, 1.313))
    cod_rot = (math.radians(9.0), 0.0, math.radians(-4.0))
    add_box_bm(bm_disp, cod_c, (0.252, 0.026, 0.128), mat_idx=m["stratos_int_billet_gunmetal"], rot_euler=cod_rot)
    add_box_bm(bm_disp, cod_c + Vector((0, 0.004, 0)), (0.260, 0.014, 0.136), mat_idx=m["stratos_int_anodized_orange"], rot_euler=cod_rot)
    add_box_bm(bm_disp, cod_c + Vector((0, 0.013, 0)), (0.226, 0.006, 0.104), mat_idx=m["stratos_int_screen_gps"], rot_euler=cod_rot)
    objs.append(finalize_bmesh_obj("stratos_int_dash_displays", bm_disp, mats, col))

    # 2d. Driver Billet 68 mm Analog Tachometer / Boost Gauge Pod (hosts animated `stratos_int_tach_needle`!)
    bm_gp = bmesh.new()
    tp = V(ERG["tach_needle_pivot_m"])
    pod_pitch = math.radians(12.0)
    pod_dir = Vector((0.0, math.cos(pod_pitch), math.sin(pod_pitch)))  # normal pointing aft-up toward driver eyes
    p_back = tp - pod_dir * 0.048
    p_face = tp - pod_dir * 0.005
    p_rim = tp + pod_dir * 0.012
    # Outer billet barrel & recessed anodized orange bezel ring
    add_cylinder_bm(bm_gp, p_back, p_face, 0.039, 0.040, segs=22, mat_idx=m["stratos_int_billet_gunmetal"])
    add_hollow_tube_bm(bm_gp, p_face, p_rim, 0.040, 0.033, segs=22, mat_idx=m["stratos_int_billet_gunmetal"])
    add_hollow_tube_bm(bm_gp, p_rim - pod_dir * 0.004, p_rim + pod_dir * 0.002, 0.036, 0.033, segs=22, mat_idx=m["stratos_int_anodized_orange"])
    # Dial face + 12 radial tick marks (last 3 in redline orange!) + mounting stalk into dash
    add_cylinder_bm(bm_gp, p_face - pod_dir * 0.002, p_face + pod_dir * 0.001, 0.034, segs=22, mat_idx=m["stratos_int_dial_face"])
    up_d = Vector((0.0, -math.sin(pod_pitch), math.cos(pod_pitch)))
    right_d = Vector((-1.0, 0.0, 0.0))  # driver's right = -X
    for k in range(15):
        # 240 deg arc from -120 deg (8 o'clock) to +120 deg (4 o'clock)
        ang = math.radians(-120.0 + k * (240.0 / 14.0))
        rad_v = right_d * math.sin(ang) + up_d * math.cos(ang)
        t_mat = m["stratos_int_anodized_orange"] if k >= 12 else m["stratos_int_billet_silver"]
        add_oriented_box_bm(bm_gp, p_face + pod_dir * 0.002 + rad_v * (0.024 if k % 2 == 0 else 0.027), p_face + pod_dir * 0.002 + rad_v * 0.031, width=0.003, thickness=0.002, up_hint=pod_dir, mat_idx=t_mat)
    add_cylinder_bm(bm_gp, tp - Vector((0, 0.020, 0.038)), tp - Vector((0, 0.020, 0.068)), 0.012, segs=10, mat_idx=m["stratos_int_billet_gunmetal"])
    objs.append(finalize_bmesh_obj("stratos_int_gauge_pod", bm_gp, mats, col))

    # 2e. Co-Driver Heavy-Duty CNC Off-Road Grab Handle (`stratos_int_grab_handle_R`)
    bm_gh = bmesh.new()
    gh_pts = [
        Vector((-0.65, 0.985, 1.218)),
        Vector((-0.65, 1.045, 1.218)),
        Vector((-0.27, 1.045, 1.218)),
        Vector((-0.27, 0.985, 1.218)),
    ]
    add_swept_pipe_bm(bm_gh, gh_pts, 0.016, segs=14, mat_idx=m["stratos_int_alcantara_dark"])
    for gx in (-0.65, -0.27):
        add_cylinder_bm(bm_gh, Vector((gx, 0.978, 1.218)), Vector((gx, 1.006, 1.218)), 0.024, segs=14, mat_idx=m["stratos_int_anodized_orange"])
        add_cylinder_bm(bm_gh, Vector((gx, 1.045, 1.218)) + Vector((0.03 if gx < -0.5 else -0.03, 0, 0)), Vector((gx, 1.045, 1.218)) + Vector((0.055 if gx < -0.5 else -0.055, 0, 0)), 0.018, segs=14, mat_idx=m["stratos_int_billet_gunmetal"])
    objs.append(finalize_bmesh_obj("stratos_int_grab_handle_R", bm_gh, mats, col, bevel_w=0.0015))

    # 2f. Collapsible Motorsport Steering Column, Quick-Release Boss, Stalks & Firewall Intermediate Shaft
    bm_col = bmesh.new()
    wc = V(ERG["steering_wheel_center_m"])
    p_entry = V(ERG["steering_column_dash_entry_m"])
    col_dir = (wc - p_entry).normalized()
    p_col_end = wc - col_dir * 0.042  # stops cleanly behind animated steering wheel hub!
    p_col_start = p_entry - col_dir * 0.085
    # Main collapsible column shroud + billet tilt bracket + anodized orange quick-release spline collar
    add_cylinder_bm(bm_col, p_col_start, p_col_end - col_dir * 0.028, 0.036, 0.032, segs=18, mat_idx=m["stratos_int_soft_polymer"])
    add_cylinder_bm(bm_col, p_col_end - col_dir * 0.028, p_col_end, 0.034, 0.034, segs=18, mat_idx=m["stratos_int_anodized_orange"])
    add_cylinder_bm(bm_col, p_col_end, wc - col_dir * 0.010, 0.016, 0.016, segs=14, mat_idx=m["stratos_int_billet_silver"])
    # Upper billet dash clamp collar
    add_box_bm(bm_col, p_entry + Vector((0, 0.04, 0.038)), (0.095, 0.075, 0.055), mat_idx=m["stratos_int_billet_gunmetal"])
    # Join the Phase 08 shaft at its cabin endpoint.
    p_uj = p_col_start
    p_rack_near = Vector((0.395, 0.738, 0.942))
    add_cylinder_bm(bm_col, p_uj - Vector((0, 0.02, 0.01)), p_uj + Vector((0, 0.02, 0.01)), 0.024, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_col, p_uj, p_rack_near, 0.013, segs=12, mat_idx=m["stratos_int_billet_silver"])
    add_cylinder_bm(bm_col, p_rack_near, p_rack_near.lerp(p_uj, 0.14), 0.021, segs=12, mat_idx=m["stratos_int_anodized_orange"])
    # Steel socket slips over the rack stub. Recess the coupling end inside
    # the socket, keeping the base steering assembly intact.
    shaft = V(ERG["rack_shaft_end_m"])
    steering = json.loads((ROOT / "engineering/chassis/packaging_freeze.json").read_text())["steering"]
    pin = V(steering["rack_center"]) + Vector((steering["pinion_x_m"], 0, 0.068))
    axis = (shaft - pin).normalized()
    add_hollow_tube_bm(bm_col, shaft - axis * 0.021, shaft + axis * 0.009,
                       0.020, 0.0145, segs=16, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_col, shaft + axis * 0.004, p_rack_near + axis * 0.004,
                    0.017, segs=16, mat_idx=m["stratos_int_billet_silver"])
    # Bellows surround the exposed shaft where it passes the toe board.
    for start, end, outer in ((0.036, 0.053, 0.023), (0.051, 0.073, 0.026),
                              (0.071, 0.100, 0.030), (0.098, 0.148, 0.034)):
        add_hollow_tube_bm(bm_col, shaft - axis * end, shaft - axis * start,
                           outer, 0.015, segs=16, mat_idx=m["stratos_int_soft_polymer"])
    # Left turn-signal & right wiper/lightbar column stalks
    p_stalk_base = p_col_end - col_dir * 0.052
    for u in (-1, 1):
        p_s1 = p_stalk_base + Vector((u * 0.125, 0.012, 0.018))
        add_cylinder_bm(bm_col, p_stalk_base + Vector((u * 0.028, 0, 0)), p_s1, 0.006, 0.0085, segs=10, mat_idx=m["stratos_int_soft_polymer"])
        add_cylinder_bm(bm_col, p_s1, p_s1 + Vector((u * 0.022, 0.002, 0.003)), 0.009, 0.0085, segs=10, mat_idx=m["stratos_int_billet_gunmetal"])
    objs.append(finalize_bmesh_obj("stratos_int_steering_column", bm_col, mats, col))

    return objs


# -----------------------------------------------------------------------------
# Subsystem 3: Center Console, Cockpit Floors, Pedal Box, Door Cards & Cabin Trim
# -----------------------------------------------------------------------------
def build_console_and_cabin_trim(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("03_Console_Floor_And_Cabin_Trim")
    objs: list[bpy.types.Object] = []
    floor_z = float(ERG["cockpit_floor_z_m"])

    # 3a. Sculpted Carbon & Alcantara Center Console (sits cleanly at Z >= 0.676 m, 10 mm above mech tunnel Z=0.666!)
    bm_con = bmesh.new()
    # Multi-station sculpted console spine (Y = 0.88..1.82 m, half-width <= 0.185 m -> > 35 mm clear of seats!)
    con_rings = []
    for yy, hw_bot, hw_top, z_top in [
        (0.88, 0.165, 0.135, 1.140),  # forward waterfall tying under center dash switch bank
        (0.99, 0.175, 0.145, 0.940),
        (1.06, 0.182, 0.155, 0.855),  # shifter & handbrake billet deck
        (1.26, 0.182, 0.155, 0.845),
        (1.40, 0.180, 0.152, 0.835),  # 2WD/4WD selector deck
        (1.48, 0.176, 0.148, 0.920),  # raised padded Alcantara armrest
        (1.78, 0.172, 0.142, 0.920),
        (1.85, 0.155, 0.125, 0.805),
    ]:
        z_bot = 0.678
        ring = [
            Vector((-hw_bot, yy, z_bot)),
            Vector((hw_bot, yy, z_bot)),
            Vector((hw_top, yy, z_top)),
            Vector((-hw_top, yy, z_top)),
        ]
        con_rings.append(ring)
    add_loft_closed_bm(bm_con, con_rings, mat_idx=m["stratos_int_carbon_matte"])

    # Padded Alcantara armrest lid + orange contrast side piping
    add_box_bm(bm_con, Vector((0.0, 1.63, 0.932)), (0.275, 0.30, 0.030), mat_idx=m["stratos_int_alcantara_dark"])
    for u in (-1, 1):
        add_box_bm(bm_con, Vector((u * 0.142, 1.63, 0.922)), (0.008, 0.29, 0.010), mat_idx=m["stratos_int_stitch_orange"])
        # Knee bolster pads flanking forward console sides
        add_box_bm(bm_con, Vector((u * 0.178, 1.06, 0.785)), (0.018, 0.24, 0.115), mat_idx=m["stratos_int_alcantara_dark"])

    # CNC Billet PRNDSM Gated Shifter Bezel Plate (around shifter pivot `(0.058, 1.125, 0.765)`)
    add_box_bm(bm_con, Vector((0.058, 1.125, 0.855)), (0.095, 0.175, 0.014), mat_idx=m["stratos_int_billet_gunmetal"])
    add_box_bm(bm_con, Vector((0.058, 1.125, 0.863)), (0.022, 0.135, 0.005), mat_idx=m["stratos_int_soft_polymer"])
    for k in range(6):
        gy = 1.125 - 0.099 * math.tan(math.radians(14 - k * 5.6))
        add_box_bm(bm_con, Vector((0.088, gy, 0.864)), (0.014, 0.004, 0.004), mat_idx=m["stratos_int_anodized_orange"] if k in (0, 5) else m["stratos_int_billet_silver"])

    # Hydraulic Handbrake Billet Base Collar (around `(-0.072, 1.185, 0.765)`)
    add_box_bm(bm_con, Vector((-0.072, 1.185, 0.854)), (0.068, 0.145, 0.014), mat_idx=m["stratos_int_billet_gunmetal"])
    add_box_bm(bm_con, Vector((-0.072, 1.185, 0.862)), (0.018, 0.105, 0.005), mat_idx=m["stratos_int_soft_polymer"])

    # 2WD / 4WD Mechanical Transfer-Case Selector Gate (`(0.058, 1.330, 0.745)`)
    add_box_bm(bm_con, Vector((0.058, 1.330, 0.844)), (0.082, 0.110, 0.014), mat_idx=m["stratos_int_billet_gunmetal"])
    add_box_bm(bm_con, Vector((0.058, 1.330, 0.852)), (0.018, 0.074, 0.005), mat_idx=m["stratos_int_soft_polymer"])
    add_box_bm(bm_con, Vector((0.085, 1.305, 0.852)), (0.014, 0.014, 0.004), mat_idx=m["stratos_int_anodized_orange"])
    add_box_bm(bm_con, Vector((0.085, 1.355, 0.852)), (0.014, 0.014, 0.004), mat_idx=m["stratos_int_billet_silver"])

    # Rugged Race Intercom Head Unit & Twin Billet Bottle Holders
    add_box_bm(bm_con, Vector((0.0, 0.965, 1.015)), (0.215, 0.045, 0.088), mat_idx=m["stratos_int_billet_gunmetal"], rot_euler=(math.radians(-38.0), 0.0, 0.0))
    for kx in (-0.068, 0.0, 0.068):
        add_cylinder_bm(bm_con, Vector((kx, 0.980, 1.015)), Vector((kx, 1.000, 1.032)), 0.011, segs=12, mat_idx=m["stratos_int_anodized_orange"])
    add_hollow_tube_bm(bm_con, Vector((-0.072, 1.355, 0.822)), Vector((-0.072, 1.355, 0.854)), 0.044, 0.037, segs=18, mat_idx=m["stratos_int_anodized_orange"])

    objs.append(finalize_bmesh_obj("stratos_int_console", bm_con, mats, col, bevel_w=0.0020))

    # 3b. Left & Right Anti-Slip Cockpit Floorpans + Sealed Toe-Board & Footwell Bulkhead Curtain
    for s, suf in ((1, "L"), (-1, "R")):
        bm_fl = bmesh.new()
        # Main bead-rolled floorpan: X ∈ [±0.215, ±0.742], Z ∈ [0.658, 0.675] plus upper lip tucked cleanly under console edge (Z=0.671..0.676, X=0.175..0.220, strictly above mech tunnel Z=0.666!)
        add_box_bm(bm_fl, Vector((s * 0.478, 1.29, floor_z - 0.008)), (0.526, 1.18, 0.016), mat_idx=m["stratos_int_floor_grip"])
        add_box_bm(bm_fl, Vector((s * 0.198, 1.34, floor_z - 0.001)), (0.044, 1.04, 0.006), mat_idx=m["stratos_int_floor_grip"])
        # Raised bead-roll stiffening channels
        for dx_r in (-0.14, 0.0, 0.14):
            add_box_bm(bm_fl, Vector((s * (0.482 + dx_r), 1.34, floor_z + 0.002)), (0.032, 0.96, 0.005), mat_idx=m["stratos_int_billet_gunmetal"])
        # Forward slanted toe-board (seals footwell cleanly ahead of pedals!)
        add_oriented_box_bm(
            bm_fl,
            Vector((s * 0.482, 0.70, floor_z - 0.006)),
            Vector((s * 0.482, 0.618, floor_z + 0.145)),
            width=0.51,
            thickness=0.014,
            up_hint=Vector((0, 1, 0)),
            mat_idx=m["stratos_int_floor_grip"],
        )
        if s == 1:
            # Driver billet perforated heel-rest plate + outboard dead-pedal footrest
            add_box_bm(bm_fl, Vector((0.475, 0.855, floor_z + 0.005)), (0.31, 0.20, 0.008), mat_idx=m["stratos_int_billet_silver"])
            add_oriented_box_bm(bm_fl, Vector((0.685, 0.745, floor_z + 0.015)), Vector((0.685, 0.675, floor_z + 0.210)), width=0.078, thickness=0.016, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_int_billet_silver"])
        else:
            # Co-driver angled billet desert-rally foot-brace plate (with traction ribs!)
            add_oriented_box_bm(bm_fl, Vector((-0.485, 0.765, floor_z + 0.012)), Vector((-0.485, 0.665, floor_z + 0.205)), width=0.35, thickness=0.016, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_int_billet_silver"])
        objs.append(finalize_bmesh_obj(f"stratos_int_floor_{suf}", bm_fl, mats, col))

    # 3b2. Contoured Carbon Front Footwell Firewall Bulkhead (seals cockpit cleanly behind fuel cell & steering rack!)
    bm_fb = bmesh.new()
    # Center bridge aft of fuel cell (fuel cell Y_max = 0.600 -> Y = 0.625 gives 18 mm clearance!)
    add_box_bm(bm_fb, Vector((0.0, 0.625, 1.045)), (0.58, 0.014, 0.44), mat_idx=m["stratos_int_carbon_matte"])
    # Inner footwell kick panels close the view down the tunnel ahead of the shifter.
    for side in (-1, 1):
        add_box_bm(bm_fb, Vector((side * 0.166, 0.763, 0.918)), (0.014, 0.278, 0.48),
                   mat_idx=m["stratos_int_carbon_matte"])
        add_box_bm(bm_fb, Vector((side * 0.198, 0.728, 0.751)), (0.072, 0.218, 0.155),
                   mat_idx=m["stratos_int_floor_grip"])
    # Passenger side full-height carbon bulkhead
    add_box_bm(bm_fb, Vector((-0.515, 0.625, 1.035)), (0.45, 0.014, 0.43), mat_idx=m["stratos_int_carbon_matte"])
    # Driver side bulkhead notched cleanly around intermediate steering shaft pass-through `(0.38, 0.72, 0.92)`!
    add_box_bm(bm_fb, Vector((0.585, 0.625, 1.035)), (0.30, 0.014, 0.43), mat_idx=m["stratos_int_carbon_matte"])
    add_box_bm(bm_fb, Vector((0.365, 0.625, 1.135)), (0.16, 0.014, 0.23), mat_idx=m["stratos_int_carbon_matte"])
    # Close the rectangular opening behind the inclined shaft boot.
    add_box_bm(bm_fb, Vector((0.3625, 0.616, 0.9325)), (0.151, 0.008, 0.181),
               mat_idx=m["stratos_int_soft_polymer"])
    add_box_bm(bm_fb, Vector((0.388, 0.616, 0.830)), (0.100, 0.008, 0.025),
               mat_idx=m["stratos_int_soft_polymer"])
    objs.append(finalize_bmesh_obj("stratos_int_front_bulkhead", bm_fb, mats, col))

    # 3c. Overhead Billet Twin-Master-Cylinder Race Pedal Box (`stratos_int_pedal_box`, clear of rack!)
    bm_pb = bmesh.new()
    add_box_bm(bm_pb, Vector((0.432, 0.815, 1.082)), (0.345, 0.072, 0.076), mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_pb, Vector((0.268, 0.815, 1.055)), Vector((0.605, 0.815, 1.055)), 0.012, segs=12, mat_idx=m["stratos_int_billet_silver"])
    # Dual horizontal billet brake master cylinders + anodized orange reservoir caps
    for mx in (0.515, 0.595):
        add_cylinder_bm(bm_pb, Vector((mx, 0.770, 1.090)), Vector((mx, 0.820, 1.090)), 0.016, segs=12, mat_idx=m["stratos_int_billet_silver"])
        add_cylinder_bm(bm_pb, Vector((mx, 0.784, 1.106)), Vector((mx, 0.784, 1.135)), 0.018, segs=12, mat_idx=m["stratos_int_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_int_pedal_box", bm_pb, mats, col))

    # 3d. Lightweight Carbon Inner Door Cards with Armrests, Billet Latches & Orange Pull-Straps
    # Placed strictly at X ∈ [±0.758, ±0.798] -> >= 20 mm clear of seats (0.738) and >= 14 mm clear of stratos_door_L (0.8125)!
    for s, suf in ((1, "L"), (-1, "R")):
        bm_dc = bmesh.new()
        # Main contoured carbon door card panel
        add_box_bm(bm_dc, Vector((s * 0.785, 1.305, 1.065)), (0.022, 1.08, 0.535), mat_idx=m["stratos_int_carbon_matte"])
        # Sculpted upper Alcantara window-sill bolster rail
        add_box_bm(bm_dc, Vector((s * 0.778, 1.305, 1.348)), (0.038, 1.09, 0.044), mat_idx=m["stratos_int_alcantara_dark"])
        # Horizontal billet structural trim bar + diagonal carbon stiffening rib
        add_box_bm(bm_dc, Vector((s * 0.771, 1.305, 1.245)), (0.012, 0.98, 0.020), mat_idx=m["stratos_int_billet_gunmetal"])
        add_oriented_box_bm(bm_dc, Vector((s * 0.770, 0.86, 0.88)), Vector((s * 0.770, 1.74, 1.16)), width=0.012, thickness=0.028, up_hint=Vector((s, 0, 0)), mat_idx=m["stratos_int_billet_gunmetal"])
        # Contoured Alcantara armrest pad (recessed cleanly below elbow line, clearing seat bolster!)
        add_box_bm(bm_dc, Vector((s * 0.766, 1.38, 1.045)), (0.026, 0.42, 0.058), mat_idx=m["stratos_int_alcantara_dark"])
        # Signature Stratos Orange Nylon Door Pull-Strap + Billet Anchor Boss
        add_box_bm(bm_dc, Vector((s * 0.768, 1.14, 1.135)), (0.016, 0.044, 0.036), mat_idx=m["stratos_int_billet_silver"])
        add_swept_strap_bm(
            bm_dc,
            [
                Vector((s * 0.768, 1.14, 1.130)),
                Vector((s * 0.748, 1.14, 1.065)),
                Vector((s * 0.752, 1.14, 1.020)),
                Vector((s * 0.768, 1.14, 1.055)),
            ],
            width=0.034,
            thickness=0.005,
            side_hint=Vector((0, 1, 0)),
            mat_idx=m["stratos_int_anodized_orange"],
        )
        # Billet inner release handle lever near forward upper card
        add_box_bm(bm_dc, Vector((s * 0.768, 0.96, 1.245)), (0.018, 0.115, 0.036), mat_idx=m["stratos_int_billet_silver"])
        # Speaker / intercom tweeter grille pod at lower front corner
        add_cylinder_bm(bm_dc, Vector((s * 0.782, 0.92, 0.885)), Vector((s * 0.766, 0.92, 0.885)), 0.068, 0.064, segs=18, mat_idx=m["stratos_int_billet_gunmetal"])
        add_hollow_tube_bm(bm_dc, Vector((s * 0.768, 0.92, 0.885)), Vector((s * 0.762, 0.92, 0.885)), 0.066, 0.058, segs=18, mat_idx=m["stratos_int_anodized_orange"])
        objs.append(finalize_bmesh_obj(f"stratos_int_doorcard_{suf}", bm_dc, mats, col, bevel_w=0.0018))

    # 3e. Contoured Rear Cockpit Acoustic Carbon Bulkhead Liner (`Y = 1.922 m`, 17 mm clear of firewall Y=1.939!)
    bm_rb = bmesh.new()
    add_box_bm(bm_rb, Vector((0.0, 1.922, 1.045)), (1.16, 0.014, 0.675), mat_idx=m["stratos_int_carbon_matte"])
    # Quilted acoustic sound-deadening panels & orange billet perimeter strip
    for u in (-1, 1):
        add_box_bm(bm_rb, Vector((u * 0.34, 1.912, 1.065)), (0.42, 0.008, 0.56), mat_idx=m["stratos_int_alcantara_perf"])
    add_box_bm(bm_rb, Vector((0.0, 1.912, 1.385)), (1.18, 0.022, 0.024), mat_idx=m["stratos_int_billet_gunmetal"])
    objs.append(finalize_bmesh_obj("stratos_int_rear_bulkhead_trim", bm_rb, mats, col))

    # 3f. Overhead Windshield Header Console & Interior Roof/Pillar Trim (clear of helmets >= 100 mm!)
    bm_hl = bmesh.new()
    # Sleek Alcantara upper windshield header bridge (Y ∈ [0.99, 1.15], Z = 1.812 m — below roof/windshield top)
    add_box_bm(bm_hl, Vector((0.0, 1.075, 1.812)), (1.06, 0.145, 0.032), mat_idx=m["stratos_int_alcantara_dark"], rot_euler=(math.radians(18.0), 0.0, 0.0))
    # Overhead comms / map-light switch pod at centerline (`X ∈ [-0.14, +0.14]`)
    add_box_bm(bm_hl, Vector((0.0, 1.105, 1.792)), (0.24, 0.115, 0.028), mat_idx=m["stratos_int_carbon_matte"], rot_euler=(math.radians(14.0), 0.0, 0.0))
    for lx in (-0.065, 0.065):
        add_box_bm(bm_hl, Vector((lx, 1.110, 1.776)), (0.042, 0.028, 0.006), mat_idx=m["stratos_int_screen_cluster"], rot_euler=(math.radians(14.0), 0.0, 0.0))
    # Aft headliner spine pad around center roof
    add_box_bm(bm_hl, Vector((0.0, 1.56, 1.832)), (0.42, 0.72, 0.018), mat_idx=m["stratos_int_alcantara_dark"])
    objs.append(finalize_bmesh_obj("stratos_int_headliner_trim", bm_hl, mats, col))

    # 3g. High-Density SFI 45.1 Rollcage Foam Padding Sleeves along A-pillar & Roof Side Rails (offset clear of cage metal!)
    bm_cp = bmesh.new()
    cage = HP["cage"]
    for s in (1, -1):
        # Upper A-pillar segment (cage[1] -> cage[2]) & Roof side rail (cage[2] -> cage[3])
        p_a0 = V(cage[1], s).lerp(V(cage[2], s), 0.25)
        p_a1 = V(cage[1], s).lerp(V(cage[2], s), 0.88)
        p_r0 = V(cage[2], s).lerp(V(cage[3], s), 0.08)
        p_r1 = V(cage[2], s).lerp(V(cage[3], s), 0.90)
        # Sleeve wraps around 33 mm cage tube cleanly with R_in = 0.036, R_out = 0.044 (zero overlap with 33 mm frame tube!)
        add_hollow_tube_bm(bm_cp, p_a0, p_a1, 0.044, 0.036, segs=14, mat_idx=m["stratos_int_cage_foam"])
        add_hollow_tube_bm(bm_cp, p_r0, p_r1, 0.044, 0.036, segs=14, mat_idx=m["stratos_int_cage_foam"])
        # Orange SFI zip-tie / velcro retainer bands
        for t_b in (0.15, 0.50, 0.85):
            pa = p_a0.lerp(p_a1, t_b)
            da = (p_a1 - p_a0).normalized()
            add_hollow_tube_bm(bm_cp, pa - da * 0.005, pa + da * 0.005, 0.0465, 0.0435, segs=14, mat_idx=m["stratos_int_anodized_orange"])
            pr = p_r0.lerp(p_r1, t_b)
            dr = (p_r1 - p_r0).normalized()
            add_hollow_tube_bm(bm_cp, pr - dr * 0.005, pr + dr * 0.005, 0.0465, 0.0435, segs=14, mat_idx=m["stratos_int_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_int_cage_padding", bm_cp, mats, col))

    # 3h. Twin Slim Carbon Racing Sun Visors (folded flush along windshield header rake -> wide panoramic upward vision!)
    for s, suf in ((1, "L"), (-1, "R")):
        bm_sv = bmesh.new()
        add_box_bm(bm_sv, Vector((s * 0.34, 1.070, 1.814)), (0.30, 0.072, 0.010), mat_idx=m["stratos_int_carbon_matte"], rot_euler=(math.radians(-22.0), 0.0, 0.0))
        add_cylinder_bm(bm_sv, Vector((s * 0.190, 1.045, 1.820)), Vector((s * 0.490, 1.045, 1.820)), 0.0045, segs=8, mat_idx=m["stratos_int_billet_gunmetal"])
        objs.append(finalize_bmesh_obj(f"stratos_int_sunvisor_{suf}", bm_sv, mats, col))

    # 3i. SFI Cockpit Fire Suppression Bottle on Passenger Forward Floor (`X = -0.48, Y = 1.02, Z = 0.735`)
    bm_fe = bmesh.new()
    fc = Vector((-0.48, 1.04, floor_z + 0.056))
    # Gloss red aluminum cylinder lying laterally across passenger forward floor ahead of seat tracks
    add_cylinder_bm(bm_fe, fc + Vector((-0.145, 0, 0)), fc + Vector((0.115, 0, 0)), 0.046, segs=18, mat_idx=m["stratos_int_fire_red"])
    add_cylinder_bm(bm_fe, fc + Vector((0.115, 0, 0)), fc + Vector((0.155, 0, 0)), 0.044, 0.018, segs=16, mat_idx=m["stratos_int_fire_red"])
    # Billet valve head, nozzle & anodized orange quick-release pull-ring
    add_cylinder_bm(bm_fe, fc + Vector((0.155, 0, 0)), fc + Vector((0.195, 0, 0)), 0.016, segs=12, mat_idx=m["stratos_int_billet_silver"])
    add_box_bm(bm_fe, fc + Vector((0.175, 0, 0.025)), (0.045, 0.016, 0.024), mat_idx=m["stratos_int_anodized_orange"])
    # Twin billet quick-release floor cradle clamps
    for dx_c in (-0.085, 0.055):
        add_hollow_tube_bm(bm_fe, fc + Vector((dx_c - 0.012, 0, 0)), fc + Vector((dx_c + 0.012, 0, 0)), 0.051, 0.046, segs=18, mat_idx=m["stratos_int_billet_gunmetal"])
        add_box_bm(bm_fe, Vector((-0.48 + dx_c, 1.04, floor_z + 0.010)), (0.032, 0.115, 0.014), mat_idx=m["stratos_int_billet_gunmetal"])
    objs.append(finalize_bmesh_obj("stratos_int_fire_extinguisher", bm_fe, mats, col))

    return objs


# -----------------------------------------------------------------------------
# Subsystem 4: Interior Rearview Mirror & Wing Mirror Reflective Glass Inserts
# -----------------------------------------------------------------------------
def build_mirrors(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("04_Mirrors")
    objs: list[bpy.types.Object] = []

    # 4a. Frameless Wide-Angle Interior Rearview Mirror anchored to windshield header
    bm_rm = bmesh.new()
    mc = V(MIR["interior_rearview_center_m"])
    ms = MIR["interior_rearview_size_m"]
    m_rot = (math.radians(float(MIR["interior_rearview_pitch_deg"])), 0.0, math.radians(float(MIR["interior_rearview_yaw_deg"])))
    # Billet drop stem & ball-socket swivel
    add_box_bm(bm_rm, Vector((0.0, 1.028, 1.798)), (0.048, 0.042, 0.014), mat_idx=m["stratos_int_billet_gunmetal"])
    add_swept_pipe_bm(bm_rm, [Vector((0.0, 1.028, 1.796)), Vector((0.0, 0.962, 1.771)), mc + Vector((0, -0.017, 0.008))], 0.0085, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    # Chamfered carbon rearview housing & recessed reflective mirror glass (`mirror_F` built-in BeamNG dynamic flat mirror!)
    add_box_bm(bm_rm, mc, (ms[0], ms[1], ms[2]), mat_idx=m["stratos_int_carbon_matte"], rot_euler=m_rot)
    rot_m = Matrix.Rotation(m_rot[2], 3, "Z") @ Matrix.Rotation(m_rot[0], 3, "X")
    glass_off = rot_m @ Vector((0.0, ms[1] * 0.50 + 0.001, 0.0))
    add_box_bm(bm_rm, mc + glass_off, (ms[0] - 0.018, 0.0025, ms[2] - 0.016), mat_idx=m["mirror_F"], rot_euler=m_rot)
    objs.append(finalize_bmesh_obj("stratos_int_rearview_mirror", bm_rm, mats, col, bevel_w=0.0015))

    # 4b. Left & Right Precision-Fitted Reflective Wing Mirror Glass Inserts (`mirror_CX` built-in BeamNG convex mirror!)
    wgs = MIR["wing_mirror_glass_size_m"]
    for s, suf in ((1, "L"), (-1, "R")):
        bm_wg = bmesh.new()
        gc = V(MIR[f"wing_mirror_glass_{suf}_center_m"])
        # Sit cleanly on aft face of Phase 07 stratos_mirror_L/R housing with slim black gasket bezel + convex dynamic mirror glass
        # Match the reflected plane to the physical glass. A tapered shroud
        # bridges the Phase 07 swept housing to the inboard-facing insert.
        yaw = s * math.radians(MIR["wing_yaw_deg"][suf])
        pitch = math.radians(MIR["wing_pitch_deg"][suf])
        rot = Euler((pitch, 0, yaw)).to_matrix()
        rim = [Vector((x, 0, z)) for x, z in
               ((-0.076, -0.036), (-0.067, -0.045), (0.067, -0.045), (0.076, -0.036),
                (0.076, 0.036), (0.067, 0.045), (-0.067, 0.045), (-0.076, 0.036))]
        add_loft_closed_bm(bm_wg, [
            [Vector((gc.x, 0.902, gc.z)) + v * 0.89 for v in rim],
            [gc + rot @ v for v in rim],
        ], mat_idx=m["stratos_int_soft_polymer"])
        add_box_bm(bm_wg, gc + rot @ Vector((0, 0.002, 0)), wgs,
                   mat_idx=m["mirror_CX"], rot_euler=(pitch, 0, yaw))
        objs.append(finalize_bmesh_obj(f"stratos_int_mirror_glass_{suf}", bm_wg, mats, col))

    return objs


# -----------------------------------------------------------------------------
# Subsystem 5: 7 Local-Pivot Animated BeamNG Cockpit Control Props
# -----------------------------------------------------------------------------
def build_animated_controls(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("05_Animated_Controls")
    objs: list[bpy.types.Object] = []

    # 5a. Flat-Bottom 336 mm Alcantara/Carbon Motorsport Steering Wheel (`steering`)
    # Built in local pivot space (0,0,0) with spin axis along local +Y; installed pitch = +21.47 deg around X!
    bm_sw = bmesh.new()
    wr = float(ERG["steering_wheel_radius_m"])  # 0.168 m
    n_rim = 40
    rim_pts = []
    for k in range(n_rim):
        ang = 2.0 * math.pi * k / n_rim
        rx = wr * math.cos(ang)
        rz = wr * math.sin(ang)
        # Subtle D-shaped motorsport flat bottom (clamped at -0.87*wr)
        if rz < -0.87 * wr:
            rz = -0.87 * wr
        rim_pts.append(Vector((rx, 0.022, rz)))
    add_swept_pipe_bm(bm_sw, rim_pts, 0.0165, segs=12, mat_idx=m["stratos_int_alcantara_dark"], closed=True)
    # Iconic anodized-orange 12-o'clock top centering marker band
    add_cylinder_bm(bm_sw, Vector((-0.013, 0.022, wr)), Vector((0.013, 0.022, wr)), 0.0176, segs=12, mat_idx=m["stratos_int_anodized_orange"])
    # Ergonomic 9-and-3 thumb grips
    for u in (-1, 1):
        add_box_bm(bm_sw, Vector((u * (wr - 0.014), 0.018, 0.032)), (0.028, 0.024, 0.044), mat_idx=m["stratos_int_alcantara_perf"])
    # Forged billet 3-spoke core (3, 6, 9 o'clock) + center carbon boss + 6 hex hub bolts + horn button
    add_cylinder_bm(bm_sw, Vector((0, -0.026, 0)), Vector((0, 0.028, 0)), 0.048, 0.044, segs=20, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_sw, Vector((0, 0.026, 0)), Vector((0, 0.033, 0)), 0.024, segs=18, mat_idx=m["stratos_int_anodized_orange"])
    for k in range(6):
        ang = k * math.pi / 3.0 + math.pi / 6.0
        add_hex_bolt_bm(bm_sw, Vector((math.cos(ang) * 0.035, 0.027, math.sin(ang) * 0.035)), Vector((0, 1, 0)), head_r=0.0035, head_h=0.003, mat_idx=m["stratos_int_billet_silver"])
    # Left & right horizontal spokes with thumb rotary buttons
    for u in (-1, 1):
        add_oriented_box_bm(bm_sw, Vector((u * 0.038, 0.012, 0.0)), Vector((u * (wr - 0.008), 0.022, 0.0)), width=0.036, thickness=0.012, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_int_carbon_matte"])
        add_cylinder_bm(bm_sw, Vector((u * 0.095, 0.018, 0.006)), Vector((u * 0.095, 0.029, 0.006)), 0.009, segs=10, mat_idx=m["stratos_int_anodized_orange"])
        add_cylinder_bm(bm_sw, Vector((u * 0.072, 0.018, -0.006)), Vector((u * 0.072, 0.028, -0.006)), 0.007, segs=10, mat_idx=m["stratos_int_billet_silver"])
        # CNC billet magnetic shift paddles behind spokes (left = downshift, right = upshift)
        add_box_bm(bm_sw, Vector((u * 0.112, -0.016, 0.020)), (0.044, 0.006, 0.088), mat_idx=m["stratos_int_billet_silver"], rot_euler=(0.0, 0.0, u * math.radians(-10.0)))
    # Lower 6-o'clock twin split billet spoke
    for u in (-1, 1):
        add_oriented_box_bm(bm_sw, Vector((u * 0.018, 0.012, -0.036)), Vector((u * 0.026, 0.022, -0.87 * wr + 0.008)), width=0.016, thickness=0.011, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_int_billet_gunmetal"])
    sw_pitch = math.radians(float(ERG["steering_column_pitch_deg"]))
    objs.append(
        finalize_bmesh_obj(
            "stratos_int_steering_wheel",
            bm_sw,
            mats,
            col,
            bevel_w=0.0012,
            location=V(ERG["steering_wheel_center_m"]),
            rotation_euler=(sw_pitch, 0.0, 0.0),
        )
    )

    # 5b. Drilled Billet Race Throttle Pedal (`throttle`, pivot at `(0.382, 0.728, 1.045)`)
    bm_pt = bmesh.new()
    pt_piv = V(ERG["throttle_pedal_pivot_m"])
    pt_face_rel = V(ERG["throttle_pedal_face_m"]) - pt_piv  # relative to local pivot
    add_cylinder_bm(bm_pt, Vector((-0.018, 0, 0)), Vector((0.018, 0, 0)), 0.015, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_oriented_box_bm(bm_pt, Vector((0, 0, 0)), pt_face_rel, width=0.016, thickness=0.024, up_hint=Vector((1, 0, 0)), mat_idx=m["stratos_int_billet_gunmetal"])
    # Tall sculpted billet throttle pad + grip ribs
    add_box_bm(bm_pt, pt_face_rel + Vector((0, 0.010, -0.015)), (0.056, 0.012, 0.135), mat_idx=m["stratos_int_billet_silver"], rot_euler=(math.radians(-16.0), 0.0, 0.0))
    for dz_g in (-0.042, -0.014, 0.014, 0.042):
        add_box_bm(bm_pt, pt_face_rel + Vector((0, 0.016, -0.015 + dz_g)), (0.042, 0.005, 0.008), mat_idx=m["stratos_int_anodized_orange"], rot_euler=(math.radians(-16.0), 0.0, 0.0))
    objs.append(finalize_bmesh_obj("stratos_int_pedal_throttle", bm_pt, mats, col, location=pt_piv))

    # 5c. Wide Drilled Billet Race Brake Pedal (`brake`, spec pivot)
    bm_pbp = bmesh.new()
    pb_piv = V(ERG["brake_pedal_pivot_m"])
    pb_face_rel = V(ERG["brake_pedal_face_m"]) - pb_piv
    add_cylinder_bm(bm_pbp, Vector((-0.024, 0, 0)), Vector((0.024, 0, 0)), 0.017, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_oriented_box_bm(bm_pbp, Vector((0, 0, 0)), pb_face_rel, width=0.022, thickness=0.028, up_hint=Vector((1, 0, 0)), mat_idx=m["stratos_int_billet_gunmetal"])
    # Wide two-foot off-road brake pad with anti-slip serrated grip ribs
    add_box_bm(bm_pbp, pb_face_rel + Vector((0, 0.012, 0.0)), (0.112, 0.014, 0.088), mat_idx=m["stratos_int_billet_silver"], rot_euler=(math.radians(-16.0), 0.0, 0.0))
    for dz_g in (-0.024, 0.0, 0.024):
        add_box_bm(bm_pbp, pb_face_rel + Vector((0, 0.018, dz_g)), (0.094, 0.006, 0.009), mat_idx=m["stratos_int_soft_polymer"], rot_euler=(math.radians(-16.0), 0.0, 0.0))
    objs.append(finalize_bmesh_obj("stratos_int_pedal_brake", bm_pbp, mats, col, location=pb_piv))

    # 5d. Tall Billet PRNDSM Gated Automatic Shifter Lever (`gear_A`, pivot at `(0.058, 1.125, 0.765)`)
    bm_sh = bmesh.new()
    sh_piv = V(ERG["shifter_pivot_m"])
    add_cylinder_bm(bm_sh, Vector((-0.018, 0, 0)), Vector((0.018, 0, 0)), 0.016, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_sh, Vector((0, 0, 0.008)), Vector((0, 0, 0.192)), 0.010, 0.0085, segs=12, mat_idx=m["stratos_int_billet_silver"])
    # Sculpted knurled pistol-grip shift handle with anodized orange collar & lockout trigger (cleanly spaced caps -> 0 non-manifold!)
    add_cylinder_bm(bm_sh, Vector((0, 0, 0.193)), Vector((0, 0, 0.214)), 0.014, 0.017, segs=16, mat_idx=m["stratos_int_anodized_orange"])
    add_cylinder_bm(bm_sh, Vector((0, 0, 0.215)), Vector((0, 0.008, 0.294)), 0.019, 0.017, segs=16, mat_idx=m["stratos_int_alcantara_dark"])
    add_cylinder_bm(bm_sh, Vector((0, 0.008, 0.295)), Vector((0, 0.009, 0.308)), 0.017, 0.012, segs=16, mat_idx=m["stratos_int_anodized_orange"])
    add_box_bm(bm_sh, Vector((0, -0.020, 0.250)), (0.014, 0.012, 0.036), mat_idx=m["stratos_int_billet_silver"])
    objs.append(finalize_bmesh_obj("stratos_int_shifter_lever", bm_sh, mats, col, bevel_w=0.0010, location=sh_piv))

    # 5e. Vertical Billet Hydraulic Rally Handbrake Lever (`parkingbrake`, pivot at `(-0.072, 1.185, 0.765)`)
    bm_hb = bmesh.new()
    hb_piv = V(ERG["handbrake_pivot_m"])
    add_cylinder_bm(bm_hb, Vector((-0.016, 0, 0)), Vector((0.016, 0, 0)), 0.016, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_oriented_box_bm(bm_hb, Vector((0, 0, 0)), Vector((0, -0.025, 0.235)), width=0.014, thickness=0.026, up_hint=Vector((1, 0, 0)), mat_idx=m["stratos_int_billet_gunmetal"])
    # Vertical anodized-orange knurled rally pull grip
    add_cylinder_bm(bm_hb, Vector((0, -0.025, 0.225)), Vector((0, -0.036, 0.335)), 0.017, 0.016, segs=16, mat_idx=m["stratos_int_anodized_orange"])
    add_cylinder_bm(bm_hb, Vector((0, -0.036, 0.335)), Vector((0, -0.038, 0.348)), 0.015, 0.011, segs=16, mat_idx=m["stratos_int_billet_silver"])
    objs.append(finalize_bmesh_obj("stratos_int_handbrake_lever", bm_hb, mats, col, bevel_w=0.0010, location=hb_piv))

    # 5f. Mechanical Billet 2WD / 4WD Transfer-Case Selector Lever (`transfercase_state`, pivot at `(0.058, 1.330, 0.745)`)
    bm_tc = bmesh.new()
    tc_piv = V(ERG["tcase_lever_pivot_m"])
    add_cylinder_bm(bm_tc, Vector((-0.014, 0, 0)), Vector((0.014, 0, 0)), 0.014, segs=12, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_tc, Vector((0, 0, 0)), Vector((0, 0, 0.145)), 0.008, 0.007, segs=12, mat_idx=m["stratos_int_billet_silver"])
    add_cylinder_bm(bm_tc, Vector((0, 0, 0.140)), Vector((0, 0, 0.185)), 0.017, 0.016, segs=16, mat_idx=m["stratos_int_billet_gunmetal"])
    add_cylinder_bm(bm_tc, Vector((0, 0, 0.183)), Vector((0, 0, 0.193)), 0.014, 0.010, segs=16, mat_idx=m["stratos_int_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_int_tcase_lever", bm_tc, mats, col, location=tc_piv))

    # 5g. Live Analog Tachometer Needle (`rpm`, spec pivot, spins around local +Y!)
    bm_tn = bmesh.new()
    tn_piv = V(ERG["tach_needle_pivot_m"])
    # Local +Y = dial normal pointing aft-up toward driver eyes; needle rests at 8 o'clock (-120 deg from +Z toward +X left!)
    # Looking along -Y (driver's view): +X is left, -X is right, +Z is up.
    # 8 o'clock = down-left = (+sin(60) = +0.866 X, -0.50 Z) -> angle_from_up = +120 deg toward +X!
    ang0 = math.radians(120.0)
    tip_dir = Vector((math.sin(ang0), 0.0, math.cos(ang0)))
    add_cylinder_bm(bm_tn, Vector((0, -0.004, 0)), Vector((0, 0.006, 0)), 0.0065, 0.0055, segs=12, mat_idx=m["stratos_int_billet_silver"])
    add_oriented_box_bm(bm_tn, -tip_dir * 0.007 + Vector((0, 0.003, 0)), tip_dir * 0.029 + Vector((0, 0.003, 0)), width=0.0028, thickness=0.0022, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_int_anodized_orange"])
    objs.append(
        finalize_bmesh_obj(
            "stratos_int_tach_needle",
            bm_tn,
            mats,
            col,
            location=tn_piv,
            rotation_euler=(math.radians(12.0), 0.0, 0.0),
        )
    )

    return objs


# -----------------------------------------------------------------------------
# Bake Production Meshes + Smooth Normals + Smart-UV + KDTree L/R Symmetry
# -----------------------------------------------------------------------------
def map_instruments(obj, source=False):
    """Project the front faces into three padded atlas regions, preserving Smart UV elsewhere."""
    if obj.name not in ("stratos_int_dash_displays", "stratos_int_gauge_pod"):
        return
    me = obj.data
    uv = me.uv_layers.active or me.uv_layers.new(name="UVMap")
    atlas = me.materials.find("stratos_int_graphics")
    assert atlas >= 0
    count = 0
    for face in me.polygons:
        material = me.materials[face.material_index].name
        if source:
            if material not in ("stratos_int_screen_cluster", "stratos_int_screen_gps", "stratos_int_dial_face"):
                continue
            if face.normal.y < 0.9 or (material != "stratos_int_dial_face" and face.area < 0.0009):
                continue
            face.material_index = atlas
        elif face.material_index != atlas:
            continue
        count += 1
        if obj.name == "stratos_int_gauge_pod":
            cx, cy, width, height, pitch, yaw = 108, 917, 200, 200, 12, 0
            origin = V(ERG["tach_needle_pivot_m"])
            size_x = size_z = 0.068
        elif face.center.x > 0:
            cx, cy, width, height, pitch, yaw = 512, 174, 1008, 336, 9, 0
            origin = face.center
            size_x, size_z = 0.282, 0.096
        else:
            cx, cy, width, height, pitch, yaw = 512, 582, 1008, 444, 9, -4
            origin = face.center
            size_x, size_z = 0.226, 0.104
        inv = Euler((math.radians(pitch), 0, math.radians(yaw))).to_matrix().transposed()
        for li in face.loop_indices:
            p = inv @ (me.vertices[me.loops[li].vertex_index].co - origin)
            uv.data[li].uv = ((cx - width*p.x/size_x)/1024, 1 - (cy - height*p.z/size_z)/1024)
    assert count == (2 if obj.name.endswith("displays") else 22), (obj.name, count)


def bake_and_uv_production(objs: list[bpy.types.Object]) -> dict:
    dg = bpy.context.evaluated_depsgraph_get()
    total_tris = 0
    total_verts = 0
    total_non_manifold = 0
    uv_oob = 0
    mesh_info = {}
    angle_sharp = math.radians(40.0)

    for obj in objs:
        eval_obj = obj.evaluated_get(dg)
        new_me = bpy.data.meshes.new_from_object(eval_obj, preserve_all_data_layers=True, depsgraph=dg)
        old_me = obj.data
        obj.modifiers.clear()
        obj.data = new_me
        new_me.name = obj.name
        if old_me.users == 0:
            bpy.data.meshes.remove(old_me)

        bm = bmesh.new()
        bm.from_mesh(new_me)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        nm_edges = sum(1 for e in bm.edges if not e.is_manifold)
        total_non_manifold += nm_edges
        for f in bm.faces:
            f.smooth = True
        for e in bm.edges:
            if len(e.link_faces) == 2:
                e.smooth = e.calc_face_angle(0.0) < angle_sharp
            else:
                e.smooth = False
        bm.to_mesh(new_me)
        bm.free()

        # Strip unused material slots cleanly AFTER caching orig_indices
        orig_indices = [p.material_index for p in new_me.polygons]
        used_idx = sorted(set(orig_indices))
        if len(used_idx) < len(new_me.materials):
            old_mats = list(new_me.materials)
            remap = {old_i: new_i for new_i, old_i in enumerate(used_idx)}
            new_me.materials.clear()
            for old_i in used_idx:
                if old_i < len(old_mats) and old_mats[old_i] is not None:
                    new_me.materials.append(old_mats[old_i])
            for poly, old_i in zip(new_me.polygons, orig_indices):
                poly.material_index = remap[old_i]

        is_right_mirror = obj.name.endswith("_R") and obj.name != "stratos_int_grab_handle_R"
        if is_right_mirror:
            for v in new_me.vertices:
                v.co.x = -v.co.x
            new_me.flip_normals()
            new_me.update()

        uv_layer = new_me.uv_layers.new(name="UVMap") if not new_me.uv_layers else new_me.uv_layers[0]
        uv_layer.name = "UVMap"
        new_me.uv_layers.active = uv_layer

        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.uv.smart_project(
            angle_limit=math.radians(66.0),
            island_margin=0.012,
            area_weight=0.0,
            correct_aspect=True,
            scale_to_bounds=True,
        )
        bpy.ops.object.mode_set(mode="OBJECT")

        if is_right_mirror:
            for v in new_me.vertices:
                v.co.x = -v.co.x
            new_me.flip_normals()
            new_me.update()

        map_instruments(obj)
        uv_layer = new_me.uv_layers.active
        for lp in uv_layer.data:
            uu, vv = lp.uv.x, lp.uv.y
            if uu < -1e-4 or uu > 1.0001 or vv < -1e-4 or vv > 1.0001:
                uv_oob += 1

        new_me.calc_loop_triangles()
        area_3d = sum(p.area for p in new_me.polygons)
        area_uv = 0.0
        for tri in new_me.loop_triangles:
            p0, p1, p2 = uv_layer.data[tri.loops[0]].uv, uv_layer.data[tri.loops[1]].uv, uv_layer.data[tri.loops[2]].uv
            area_uv += 0.5 * abs((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y))

        n_tris = len(new_me.loop_triangles)
        n_verts = len(new_me.vertices)
        total_tris += n_tris
        total_verts += n_verts

        h = hashlib.sha256()
        for v in new_me.vertices:
            h.update(f"{v.co.x:.4f},{v.co.y:.4f},{v.co.z:.4f};".encode())
        mesh_info[obj.name] = {
            "collection": obj.users_collection[0].name,
            "is_animated_prop": obj.name in PROP_MESH_NAMES,
            "vertices": n_verts,
            "triangles": n_tris,
            "non_manifold_edges": nm_edges,
            "surface_area_m2": round(area_3d, 4),
            "uv_area": round(area_uv, 4),
            "texel_density_px_per_m_at_2k": round(2048.0 * math.sqrt(max(area_uv, 1e-6) / max(area_3d, 1e-6)), 1),
            "materials": [mt.name for mt in new_me.materials if mt],
            "geom_sha256": h.hexdigest()[:16],
        }

    # Match coincident bilateral faces for mirrored UVs
    obj_by_name = {o.name: o for o in objs}
    for obj_r in objs:
        nm = obj_r.name
        if not nm.endswith("_R") or nm == "stratos_int_grab_handle_R":
            continue
        nm_l = nm[:-2] + "_L"
        if nm_l not in obj_by_name:
            continue
        me_l = obj_by_name[nm_l].data
        me_r = obj_r.data
        uv_l = me_l.uv_layers.active.data
        uv_r = me_r.uv_layers.active.data
        # Match using polygon center and mirrored normal.
        kd = KDTree(len(me_l.polygons))
        for idx_p, pl in enumerate(me_l.polygons):
            kd.insert(pl.center, idx_p)
        kd.balance()
        matched = 0
        for pr in me_r.polygons:
            c = pr.center
            nr = pr.normal
            target_c = Vector((-c.x, c.y, c.z))
            target_n = Vector((-nr.x, nr.y, nr.z))
            cands = kd.find_range(target_c, 0.012)
            if not cands:
                continue
            _, idx_l, _ = min(cands, key=lambda item: (item[2] * 10.0) + (me_l.polygons[item[1]].normal - target_n).length)
            pl = me_l.polygons[idx_l]
            if len(pl.loop_indices) != len(pr.loop_indices):
                continue
            l_verts = [(me_l.vertices[me_l.loops[li].vertex_index].co, uv_l[li].uv) for li in pl.loop_indices]
            correspondence = []
            for li_r in pr.loop_indices:
                co = me_r.vertices[me_r.loops[li_r].vertex_index].co
                target_co = Vector((-co.x, co.y, co.z))
                nearest = min(range(len(l_verts)), key=lambda k: (l_verts[k][0] - target_co).length_squared)
                if (l_verts[nearest][0] - target_co).length > 0.0001:
                    break
                correspondence.append(nearest)
            # Retain the independent unwrap for asymmetric or non-bijective faces.
            if len(set(correspondence)) == len(pr.loop_indices):
                for li_r, idx in zip(pr.loop_indices, correspondence):
                    uv_r[li_r].uv = l_verts[idx][1]
                    matched += 1
        if matched > 0:
            me_r.calc_loop_triangles()
            area_3d = sum(p.area for p in me_r.polygons)
            area_uv = 0.0
            for tri in me_r.loop_triangles:
                p0, p1, p2 = uv_r[tri.loops[0]].uv, uv_r[tri.loops[1]].uv, uv_r[tri.loops[2]].uv
                area_uv += 0.5 * abs((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y))
            mesh_info[nm]["uv_area"] = round(area_uv, 4)
            mesh_info[nm]["texel_density_px_per_m_at_2k"] = round(2048.0 * math.sqrt(max(area_uv, 1e-6) / max(area_3d, 1e-6)), 1)

    # The two angled shrouds differ in area. Match the packed texel density
    # without stretching individual faces or growing either island set.
    wings = ["stratos_int_mirror_glass_L", "stratos_int_mirror_glass_R"]
    density_key = "texel_density_px_per_m_at_2k"
    target_density = min(mesh_info[name][density_key] for name in wings)
    for name in wings:
        info = mesh_info[name]
        scale = target_density / info[density_key]
        if scale < 1:
            for loop in obj_by_name[name].data.uv_layers.active.data:
                loop.uv = tuple(0.5 + (v - 0.5) * scale for v in loop.uv)
            info["uv_area"] = round(info["uv_area"] * scale**2, 4)
            info[density_key] = target_density

    lr_deltas = {}
    for nm, info_l in mesh_info.items():
        if nm.endswith("_L"):
            nm_r = nm[:-2] + "_R"
            if nm_r in mesh_info:
                al = max(info_l["uv_area"], 1e-6)
                ar = max(mesh_info[nm_r]["uv_area"], 1e-6)
                lr_deltas[nm] = round(abs(al - ar) / max(al, ar) * 100.0, 2)

    return {
        "mesh_count": len(objs),
        "animated_prop_count": sum(1 for o in objs if o.name in PROP_MESH_NAMES),
        "flexbody_count": sum(1 for o in objs if o.name not in PROP_MESH_NAMES),
        "total_vertices": total_verts,
        "total_triangles": total_tris,
        "total_non_manifold_edges": total_non_manifold,
        "uv_out_of_bounds": uv_oob,
        "mean_uv_coverage_fraction": round(float(np.mean([min(1.0, i["uv_area"]) for i in mesh_info.values()])), 4),
        "uv_lr_max_asymmetry_pct": max(lr_deltas.values()) if lr_deltas else 0.0,
        "uv_lr_asymmetry_pct": lr_deltas,
        "meshes": mesh_info,
    }


# -----------------------------------------------------------------------------
# 3D Ergonomics, Helmet Clearance, Eye-Line, Mirror Sightlines & Animation Sweep
# -----------------------------------------------------------------------------
def _build_bvh(obj: bpy.types.Object, custom_mw: Matrix | None = None) -> tuple[BVHTree, list[Vector]]:
    me = obj.data
    me.calc_loop_triangles()
    mw = custom_mw if custom_mw is not None else obj.matrix_world
    verts = [mw @ v.co for v in me.vertices]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    return BVHTree.FromPolygons(verts, tris, all_triangles=True), verts


def _min_dist_bvh(bvh_a: BVHTree, verts_a: list[Vector], bvh_b: BVHTree, verts_b: list[Vector]) -> float:
    if bvh_a.overlap(bvh_b):
        return 0.0
    dmin = 1e9
    for v in verts_a:
        loc, _, _, d = bvh_b.find_nearest(v)
        if loc is not None and d < dmin:
            dmin = d
    for v in verts_b:
        loc, _, _, d = bvh_a.find_nearest(v)
        if loc is not None and d < dmin:
            dmin = d
    return round(dmin * 1000.0, 2)


def _min_dist_mm(obj_a: bpy.types.Object, obj_b: bpy.types.Object) -> float:
    ba, va = _build_bvh(obj_a)
    bb, vb = _build_bvh(obj_b)
    return _min_dist_bvh(ba, va, bb, vb)


def _make_ellipsoid_bvh(center: Vector, radii: tuple[float, float, float]) -> tuple[BVHTree, list[Vector]]:
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=14, radius=1.0)
    bmesh.ops.triangulate(bm, faces=list(bm.faces))
    verts = [Vector((center.x + v.co.x * radii[0], center.y + v.co.y * radii[1], center.z + v.co.z * radii[2])) for v in bm.verts]
    tris = [[v.index for v in f.verts] for f in bm.faces]
    bm.free()
    return BVHTree.FromPolygons(verts, tris, all_triangles=True), verts


def audit_interior_ergonomics_and_clearances(obj_map: dict[str, bpy.types.Object]) -> dict:
    # Load relevant Phase 07 Exterior and Phase 08 Mechanical context objects into a temporary collection
    col_ctx = ensure_collection("_TempContextAudit")
    ctx_obs: dict[str, bpy.types.Object] = {}

    if EXTERIOR_BLEND.exists():
        want_ext = (
            "stratos_windshield", "stratos_doorglass_L", "stratos_doorglass_R", "stratos_backlight",
            "stratos_roof", "stratos_cant_rail_L", "stratos_cant_rail_R", "stratos_door_L", "stratos_door_R",
            "stratos_mirror_L", "stratos_mirror_R", "stratos_hood", "stratos_hood_extractor",
            "stratos_cowl_panel", "stratos_fender_FL", "stratos_fender_FR",
        )
        with bpy.data.libraries.load(str(EXTERIOR_BLEND), link=False) as (df, dt):
            dt.objects = [n for n in want_ext if n in df.objects]
        for ob in dt.objects:
            if ob is not None:
                col_ctx.objects.link(ob)
                ctx_obs[ob.name] = ob

    if MECHANICAL_BLEND.exists():
        want_mech = (
            "stratos_mech_frame", "stratos_mech_firewall_shield", "stratos_mech_fuelcell",
            "stratos_mech_coolant_circuit", "stratos_mech_rack_body", "stratos_mech_spares",
        )
        with bpy.data.libraries.load(str(MECHANICAL_BLEND), link=False) as (df, dt):
            dt.objects = [n for n in want_mech if n in df.objects]
        for ob in dt.objects:
            if ob is not None:
                col_ctx.objects.link(ob)
                ctx_obs[ob.name] = ob

    # Prebuild BVHs for all interior & context meshes
    bvh_cache: dict[str, tuple[BVHTree, list[Vector]]] = {}
    for nm, ob in {**obj_map, **ctx_obs}.items():
        bvh_cache[nm] = _build_bvh(ob)

    # 1. Bilateral 95th-Percentile Helmet Clearance Audit (L & R)
    helmet_audit = {}
    hr = tuple(float(x) for x in ERG["helmet_radii_m"])
    for s, suf in ((1, "L"), (-1, "R")):
        hc = V(ERG["helmet_center_L_m"], s)
        hbvh, hverts = _make_ellipsoid_bvh(hc, hr)
        h_row = {}
        for lbl, target_nm in [
            ("helmet_to_roof_mm", "stratos_roof"),
            ("helmet_to_cage_mm", "stratos_mech_frame"),
            ("helmet_to_cage_padding_mm", "stratos_int_cage_padding"),
            ("helmet_to_headrest_mm", f"stratos_int_seat_{suf}"),
            ("helmet_to_side_glass_mm", f"stratos_doorglass_{suf}"),
            ("helmet_to_headliner_mm", "stratos_int_headliner_trim"),
            ("helmet_to_sunvisor_mm", f"stratos_int_sunvisor_{suf}"),
        ]:
            if target_nm in bvh_cache:
                tb, tv = bvh_cache[target_nm]
                h_row[lbl] = _min_dist_bvh(hbvh, hverts, tb, tv)
        h_row["helmet_overlap_count"] = sum(1 for v in h_row.values() if v <= 0.0)
        helmet_audit[suf] = h_row

    # 2. Driver & Co-Driver Knee Clearance Audit (2-link IK knee from hip -> ankle!)
    knee_audit = {}
    thigh_l = float(HP["occupant"]["thigh"])
    shank_l = float(HP["occupant"]["shank"])
    knee_r = float(HP["occupant"]["knee_radius"])
    leg_sp = float(HP["occupant"]["leg_spacing"])
    for s, suf in ((1, "L"), (-1, "R")):
        hip = V(ERG["driver_hip_m"], s)
        ankle = V(HP["occupant"]["ankle"], s)
        # Solve 2D sagittal knee position ABOVE hip->ankle chord (knee bends upward +Z!)
        dy = hip.y - ankle.y
        dz = hip.z - ankle.z
        chord = math.hypot(dy, dz)
        cos_a = max(-1.0, min(1.0, (thigh_l ** 2 + chord ** 2 - shank_l ** 2) / (2.0 * thigh_l * chord)))
        ang_c = math.atan2(-dz, -dy)  # angle from hip toward ankle (-Y, -Z) in (-pi, -pi/2)
        ang_k = ang_c - math.acos(cos_a)  # subtracting rotates toward (-Y, +Z), placing knee above chord!
        ky = hip.y + thigh_l * math.cos(ang_k)
        kz = hip.z + thigh_l * math.sin(ang_k)
        min_gap = 1e9
        limiter = ""
        for leg_sign in (-1, 1):
            kp = Vector((hip.x + leg_sign * leg_sp, ky, kz))
            for t_nm in ("stratos_int_dashboard", "stratos_int_steering_wheel", "stratos_int_steering_column", "stratos_int_fire_extinguisher"):
                if t_nm in bvh_cache:
                    loc, _, _, d = bvh_cache[t_nm][0].find_nearest(kp)
                    if loc is not None:
                        gap_mm = (d - knee_r) * 1000.0
                        if gap_mm < min_gap:
                            min_gap = gap_mm
                            limiter = t_nm
        knee_audit[suf] = {
            "knee_pos_m": [round(hip.x, 4), round(ky, 4), round(kz, 4)],
            "min_knee_gap_mm": round(min_gap, 2),
            "limiter": limiter,
        }

    # 3. 3D Raycast Forward Eye-Line & Upward/Downward Sightline Audit (Driver Eye)
    eye = V(ERG["driver_eye_m"])
    glazing_exclude = {"stratos_windshield", "stratos_doorglass_L", "stratos_doorglass_R", "stratos_backlight"}
    opaque_pool = [(nm, bvh_cache[nm][0]) for nm in bvh_cache if nm not in glazing_exclude and nm not in ("stratos_int_seat_L", "stratos_int_harness_L")]

    def cast_ray(origin: Vector, direction: Vector, max_dist: float = 12.0) -> tuple[float | None, str | None]:
        d_n = direction.normalized()
        best_d = None
        best_n = None
        for nm, tree in opaque_pool:
            loc, _, _, dist = tree.ray_cast(origin, d_n, max_dist)
            if loc is not None and dist > 0.02 and (best_d is None or dist < best_d):
                best_d = dist
                best_n = nm
        return best_d, best_n

    _, horiz_blocker = cast_ray(eye, Vector((0, -1, 0)))
    first_down_deg = None
    first_down_blocker = None
    ground_intercept_m = None
    for k in range(1, 200):
        deg = k * 0.1
        rad = math.radians(deg)
        _, bn = cast_ray(eye, Vector((0, -math.cos(rad), -math.sin(rad))))
        if bn is not None:
            first_down_deg = round(deg, 1)
            first_down_blocker = bn
            ground_intercept_m = round(eye.z * math.cos(rad) / math.sin(rad) - eye.y, 2)
            break

    first_up_deg = None
    first_up_blocker = None
    for k in range(1, 450):
        deg = k * 0.1
        rad = math.radians(deg)
        _, bn = cast_ray(eye, Vector((0, -math.cos(rad), math.sin(rad))))
        if bn is not None:
            first_up_deg = round(deg, 1)
            first_up_blocker = bn
            break

    # 4. 3D Optical Sightline Raycast to All 3 Mirrors (L wing, R wing, Interior Rearview!)
    mirror_audit = {}
    for m_lbl, m_target_nm, m_center in [
        ("left_wing_mirror", "stratos_int_mirror_glass_L", V(MIR["wing_mirror_glass_L_center_m"])),
        ("right_wing_mirror", "stratos_int_mirror_glass_R", V(MIR["wing_mirror_glass_R_center_m"])),
        ("interior_rearview_mirror", "stratos_int_rearview_mirror", V(MIR["interior_rearview_center_m"])),
    ]:
        vec_m = m_center - eye
        dist_m = vec_m.length
        hit_d, hit_n = cast_ray(eye, vec_m, max_dist=dist_m + 0.15)
        clear = hit_n == m_target_nm
        az_deg = round(math.degrees(math.atan2(vec_m.x, -vec_m.y)), 1)
        el_deg = round(math.degrees(math.atan2(vec_m.z, math.hypot(vec_m.x, vec_m.y))), 1)
        mirror_audit[m_lbl] = {
            "clear_sightline": clear,
            "first_hit_mesh": hit_n,
            "distance_m": round(dist_m, 3),
            "azimuth_deg": az_deg,
            "elevation_deg": el_deg,
        }

    # Check interior rearview mirror rear viewing cone through backlight (15-ray horizontal/vertical fan!)
    rm_origin = V(MIR["interior_rearview_center_m"]) + Vector((0, 0.03, 0))
    clear_rear_rays = 0
    total_rear_rays = 0
    for az_r in (-10.0, -5.0, 0.0, 5.0, 10.0):
        for el_r in (-4.0, -1.0, 2.0):
            total_rear_rays += 1
            ar, er = math.radians(az_r), math.radians(el_r)
            rd = Vector((math.sin(ar) * math.cos(er), math.cos(ar) * math.cos(er), math.sin(er)))
            _, rh_n = cast_ray(rm_origin, rd, max_dist=5.0)
            if rh_n is None:
                clear_rear_rays += 1
    mirror_audit["interior_rearview_rear_channel"] = {
        "rear_rays_clear_to_5m": clear_rear_rays,
        "rear_rays_total": total_rear_rays,
        "rear_clear_fraction": round(clear_rear_rays / max(total_rear_rays, 1), 3),
        "note": "Paired upright spares and rear cage cross-brace partially frame the center backlight; only direct optical lanes are tested.",
    }

    eyeline_audit = {
        "driver_eye_m": [round(eye.x, 4), round(eye.y, 4), round(eye.z, 4)],
        "horizontal_blocker": horiz_blocker,
        "first_downward_blocker": first_down_blocker,
        "first_downward_deg": first_down_deg,
        "ground_intercept_from_front_axle_m": ground_intercept_m,
        "first_upward_blocker": first_up_blocker,
        "first_upward_clear_deg": first_up_deg,
    }

    # 5. Cross-Assembly Non-Mating Collision Screen (Interior vs Interior, Mechanical, Exterior!)
    screen_pairs = [
        ("seat_L_to_console", "stratos_int_seat_L", "stratos_int_console"),
        ("seat_R_to_console", "stratos_int_seat_R", "stratos_int_console"),
        ("seat_L_to_doorcard_L", "stratos_int_seat_L", "stratos_int_doorcard_L"),
        ("seat_R_to_doorcard_R", "stratos_int_seat_R", "stratos_int_doorcard_R"),
        ("seat_L_to_firewall", "stratos_int_seat_L", "stratos_mech_firewall_shield"),
        ("seat_R_to_firewall", "stratos_int_seat_R", "stratos_mech_firewall_shield"),
        ("seat_L_to_rear_bulkhead", "stratos_int_seat_L", "stratos_int_rear_bulkhead_trim"),
        ("seat_R_to_rear_bulkhead", "stratos_int_seat_R", "stratos_int_rear_bulkhead_trim"),
        ("console_to_mech_tunnel", "stratos_int_console", "stratos_mech_firewall_shield"),
        ("floor_L_to_coolant", "stratos_int_floor_L", "stratos_mech_coolant_circuit"),
        ("floor_R_to_coolant", "stratos_int_floor_R", "stratos_mech_coolant_circuit"),
        ("floor_L_to_mech_tunnel", "stratos_int_floor_L", "stratos_mech_firewall_shield"),
        ("floor_R_to_mech_tunnel", "stratos_int_floor_R", "stratos_mech_firewall_shield"),
        ("dashboard_to_windshield", "stratos_int_dashboard", "stratos_windshield"),
        ("dashboard_to_fuelcell", "stratos_int_dashboard", "stratos_mech_fuelcell"),
        ("dashboard_to_door_L", "stratos_int_dashboard", "stratos_door_L"),
        ("dashboard_to_door_R", "stratos_int_dashboard", "stratos_door_R"),
        ("doorcard_L_to_door_L", "stratos_int_doorcard_L", "stratos_door_L"),
        ("doorcard_R_to_door_R", "stratos_int_doorcard_R", "stratos_door_R"),
        ("rear_bulkhead_to_firewall", "stratos_int_rear_bulkhead_trim", "stratos_mech_firewall_shield"),
        ("cage_padding_to_frame", "stratos_int_cage_padding", "stratos_mech_frame"),
        ("pedal_box_to_rack", "stratos_int_pedal_box", "stratos_mech_rack_body"),
        ("steering_column_to_rack", "stratos_int_steering_column", "stratos_mech_rack_body"),
        ("front_bulkhead_to_tunnel", "stratos_int_front_bulkhead", "stratos_mech_firewall_shield"),
        ("front_bulkhead_to_fuelcell", "stratos_int_front_bulkhead", "stratos_mech_fuelcell"),
        ("front_bulkhead_to_rack", "stratos_int_front_bulkhead", "stratos_mech_rack_body"),
        ("fire_extinguisher_to_seat_R", "stratos_int_fire_extinguisher", "stratos_int_seat_R"),
    ]
    non_mating_mm = {}
    for lbl, a_nm, b_nm in screen_pairs:
        if a_nm in bvh_cache and b_nm in bvh_cache:
            non_mating_mm[lbl] = _min_dist_bvh(*bvh_cache[a_nm], *bvh_cache[b_nm])
    overlaps = [k for k, v in non_mating_mm.items() if v <= 0.0]

    # 6. Full-Range Animated Control Sweep BVH Verification (all 7 animated props across travel!)
    anim_sweep = {}
    sweep_overlaps = []

    def check_prop_sweep(prop_nm: str, angles_deg: list[float], axis: str, base_pitch_deg: float, check_targets: list[str]) -> dict:
        ob = obj_map[prop_nm]
        piv = ob.location.copy()
        min_d = 1e9
        worst_ang = 0.0
        worst_tgt = ""
        for ang in angles_deg:
            r_base = Matrix.Rotation(math.radians(base_pitch_deg), 4, "X")
            r_anim = Matrix.Rotation(math.radians(ang), 4, axis)
            mw = Matrix.Translation(piv) @ r_base @ r_anim
            pb, pv = _build_bvh(ob, custom_mw=mw)
            for t_nm in check_targets:
                if t_nm in bvh_cache:
                    d_mm = _min_dist_bvh(pb, pv, *bvh_cache[t_nm])
                    if d_mm < min_d:
                        min_d = d_mm
                        worst_ang = ang
                        worst_tgt = t_nm
        if min_d <= 0.0:
            sweep_overlaps.append(f"{prop_nm}@{worst_ang}deg->{worst_tgt}")
        return {"poses_tested": len(angles_deg), "angles_deg": angles_deg, "min_clearance_mm": min_d, "worst_angle_deg": worst_ang, "closest_mesh": worst_tgt}

    anim_sweep["stratos_int_steering_wheel"] = check_prop_sweep(
        "stratos_int_steering_wheel", list(range(-180, 180, 15)), "Y", float(ERG["steering_column_pitch_deg"]),
        ["stratos_int_dashboard", "stratos_int_dash_displays", "stratos_int_seat_L", "stratos_int_doorcard_L", "stratos_int_gauge_pod"],
    )
    anim_sweep["stratos_int_pedal_throttle"] = check_prop_sweep(
        "stratos_int_pedal_throttle", [0, -6, -12, -18], "X", 0.0,
        ["stratos_int_floor_L", "stratos_int_front_bulkhead", "stratos_int_steering_column", "stratos_int_console", "stratos_mech_rack_body"],
    )
    anim_sweep["stratos_int_pedal_brake"] = check_prop_sweep(
        "stratos_int_pedal_brake", [0, -5, -10, -15], "X", 0.0,
        ["stratos_int_floor_L", "stratos_int_front_bulkhead", "stratos_int_steering_column", "stratos_mech_rack_body"],
    )
    anim_sweep["stratos_int_shifter_lever"] = check_prop_sweep(
        "stratos_int_shifter_lever", [14, 8.4, 2.8, -2.8, -8.4, -14], "X", 0.0,
        ["stratos_int_dashboard", "stratos_int_seat_L", "stratos_int_handbrake_lever"],
    )
    anim_sweep["stratos_int_handbrake_lever"] = check_prop_sweep(
        "stratos_int_handbrake_lever", [0, -9, -18, -26], "X", 0.0,
        ["stratos_int_dashboard", "stratos_int_seat_R", "stratos_int_shifter_lever"],
    )
    anim_sweep["stratos_int_tcase_lever"] = check_prop_sweep(
        "stratos_int_tcase_lever", [8.4, 0.0, -7.8, -15.6], "X", 0.0,
        ["stratos_int_seat_L", "stratos_int_shifter_lever", "stratos_int_handbrake_lever"],
    )
    anim_sweep["stratos_int_tach_needle"] = check_prop_sweep(
        "stratos_int_tach_needle", [0, -60, -120, -180, -240], "Y", 12.0,
        ["stratos_int_steering_wheel", "stratos_int_dashboard"],
    )

    # Cleanup temporary context objects
    for ob in ctx_obs.values():
        bpy.data.objects.remove(ob, do_unlink=True)
    bpy.data.collections.remove(col_ctx)

    return {
        "helmet_clearances": helmet_audit,
        "knee_clearances": knee_audit,
        "eyeline": eyeline_audit,
        "mirrors": mirror_audit,
        "non_mating_clearances_mm": non_mating_mm,
        "non_mating_overlaps": overlaps,
        "non_mating_overlap_count": len(overlaps),
        "animation_sweeps": anim_sweep,
        "animation_sweep_overlaps": sweep_overlaps,
        "animation_sweep_overlap_count": len(sweep_overlaps),
    }


# -----------------------------------------------------------------------------
# Smooth-Normal Collada 1.4.1 Exporter (Flexbodies + Translation-Only Local Props!)
# -----------------------------------------------------------------------------
def export_collada_141(objects: list[bpy.types.Object], materials: list[bpy.types.Material], out_path: Path, y_offset: float = 0.0) -> dict:
    NS = "http://www.collada.org/2005/11/COLLADASchema"
    root = ET.Element("COLLADA", {"xmlns": NS, "version": "1.4.1"})
    asset = ET.SubElement(root, "asset")
    contrib = ET.SubElement(asset, "contributor")
    ET.SubElement(contrib, "author").text = "Project Stratos"
    ET.SubElement(contrib, "authoring_tool").text = "Stratos Phase 09 Smooth-Normal Interior Collada Exporter (Blender 5.3.1)"
    ET.SubElement(asset, "created").text = "2026-12-28T00:00:00Z"
    ET.SubElement(asset, "modified").text = "2026-12-28T00:00:00Z"
    ET.SubElement(asset, "unit", {"name": "meter", "meter": "1"})
    ET.SubElement(asset, "up_axis").text = "Z_UP"

    lib_effects = ET.SubElement(root, "library_effects")
    lib_mats = ET.SubElement(root, "library_materials")
    for mat in materials:
        mname = mat.name
        eff = ET.SubElement(lib_effects, "effect", {"id": f"{mname}-effect"})
        prof = ET.SubElement(eff, "profile_COMMON")
        tech = ET.SubElement(prof, "technique", {"sid": "common"})
        lamb = ET.SubElement(tech, "lambert")
        diff = ET.SubElement(lamb, "diffuse")
        rgba = mat.diffuse_color
        ET.SubElement(diff, "color", {"sid": "diffuse"}).text = f"{rgba[0]:.4f} {rgba[1]:.4f} {rgba[2]:.4f} {rgba[3]:.4f}"
        m_el = ET.SubElement(lib_mats, "material", {"id": f"{mname}-material", "name": mname})
        ET.SubElement(m_el, "instance_effect", {"url": f"#{mname}-effect"})

    lib_geoms = ET.SubElement(root, "library_geometries")
    lib_scenes = ET.SubElement(root, "library_visual_scenes")
    vscene = ET.SubElement(lib_scenes, "visual_scene", {"id": "Scene", "name": "Scene"})

    shift_mat = Matrix.Translation((0.0, y_offset, 0.0))
    total_tris = 0
    total_verts = 0

    for obj in objects:
        me = obj.data
        me.calc_loop_triangles()
        name = obj.name
        gid = f"{name}-mesh"
        is_prop = name in PROP_MESH_NAMES
        geom = ET.SubElement(lib_geoms, "geometry", {"id": gid, "name": name})
        mesh_el = ET.SubElement(geom, "mesh")

        # Props: keep vertices axis-aligned in local pivot space, write translation-only shifted matrix
        # (exact rest pitch/yaw is applied via JBeam baseRotation -> zero double-rotation in BeamNG!).
        if is_prop:
            v_mat = Matrix.Identity(4)
            loc = obj.location
            node_mat = Matrix.Translation((loc.x, loc.y + y_offset, loc.z))
        else:
            v_mat = shift_mat @ obj.matrix_world
            node_mat = Matrix.Identity(4)

        rot_3 = v_mat.to_3x3()
        pos_vals = []
        for v in me.vertices:
            co = v_mat @ v.co
            pos_vals.extend((f"{co.x:.5f}", f"{co.y:.5f}", f"{co.z:.5f}"))
        total_verts += len(me.vertices)

        src_pos = ET.SubElement(mesh_el, "source", {"id": f"{gid}-positions"})
        ET.SubElement(src_pos, "float_array", {"id": f"{gid}-positions-array", "count": str(len(pos_vals))}).text = " ".join(pos_vals)
        tc_pos = ET.SubElement(src_pos, "technique_common")
        acc_pos = ET.SubElement(tc_pos, "accessor", {"source": f"#{gid}-positions-array", "count": str(len(me.vertices)), "stride": "3"})
        for ax in ("X", "Y", "Z"):
            ET.SubElement(acc_pos, "param", {"name": ax, "type": "float"})

        uv_data = me.uv_layers.active.data if me.uv_layers.active else None
        corner_normals = me.corner_normals if hasattr(me, "corner_normals") else None
        norm_vals: list[str] = []
        norm_dedup: dict[tuple[str, str, str], int] = {}
        uv_vals: list[str] = []
        uv_dedup: dict[tuple[str, str], int] = {}
        tri_groups: dict[int, list[tuple[int, int, int, int, int, int, int, int, int]]] = {}
        for tri in me.loop_triangles:
            v_ids = [tri.vertices[0], tri.vertices[1], tri.vertices[2]]
            n_ids, uv_ids = [], []
            for li in tri.loops:
                cn = ((rot_3 @ corner_normals[li].vector) if corner_normals is not None else (rot_3 @ tri.normal)).normalized()
                nkey = (f"{cn.x:.4f}", f"{cn.y:.4f}", f"{cn.z:.4f}")
                ni = norm_dedup.get(nkey)
                if ni is None:
                    ni = len(norm_dedup)
                    norm_dedup[nkey] = ni
                    norm_vals.extend(nkey)
                n_ids.append(ni)
                u, v_c = (uv_data[li].uv if uv_data else (0.0, 0.0))
                # Keep Blender float32 UVs distinct even on narrow bevels.
                ukey = (f"{u:.9g}", f"{v_c:.9g}")
                ui = uv_dedup.get(ukey)
                if ui is None:
                    ui = len(uv_dedup)
                    uv_dedup[ukey] = ui
                    uv_vals.extend(ukey)
                uv_ids.append(ui)
            tri_groups.setdefault(tri.material_index, []).append(
                (v_ids[0], n_ids[0], uv_ids[0], v_ids[1], n_ids[1], uv_ids[1], v_ids[2], n_ids[2], uv_ids[2])
            )
            total_tris += 1

        src_norm = ET.SubElement(mesh_el, "source", {"id": f"{gid}-normals"})
        ET.SubElement(src_norm, "float_array", {"id": f"{gid}-normals-array", "count": str(len(norm_vals))}).text = " ".join(norm_vals)
        tc_norm = ET.SubElement(src_norm, "technique_common")
        acc_norm = ET.SubElement(tc_norm, "accessor", {"source": f"#{gid}-normals-array", "count": str(len(norm_dedup)), "stride": "3"})
        for ax in ("X", "Y", "Z"):
            ET.SubElement(acc_norm, "param", {"name": ax, "type": "float"})

        src_uv = ET.SubElement(mesh_el, "source", {"id": f"{gid}-map-0"})
        ET.SubElement(src_uv, "float_array", {"id": f"{gid}-map-0-array", "count": str(len(uv_vals))}).text = " ".join(uv_vals)
        tc_uv = ET.SubElement(src_uv, "technique_common")
        acc_uv = ET.SubElement(tc_uv, "accessor", {"source": f"#{gid}-map-0-array", "count": str(len(uv_vals) // 2), "stride": "2"})
        for ax in ("S", "T"):
            ET.SubElement(acc_uv, "param", {"name": ax, "type": "float"})

        verts_el = ET.SubElement(mesh_el, "vertices", {"id": f"{gid}-vertices"})
        ET.SubElement(verts_el, "input", {"semantic": "POSITION", "source": f"#{gid}-positions"})

        used_mats = []
        for mat_idx, rows in sorted(tri_groups.items()):
            mat = me.materials[mat_idx] if mat_idx < len(me.materials) and me.materials[mat_idx] else materials[0]
            msym = f"{mat.name}-material"
            used_mats.append(mat.name)
            t_el = ET.SubElement(mesh_el, "triangles", {"material": msym, "count": str(len(rows))})
            ET.SubElement(t_el, "input", {"semantic": "VERTEX", "source": f"#{gid}-vertices", "offset": "0"})
            ET.SubElement(t_el, "input", {"semantic": "NORMAL", "source": f"#{gid}-normals", "offset": "1"})
            ET.SubElement(t_el, "input", {"semantic": "TEXCOORD", "source": f"#{gid}-map-0", "offset": "2", "set": "0"})
            ET.SubElement(t_el, "p").text = " ".join(str(val) for row in rows for val in row)

        node_el = ET.SubElement(vscene, "node", {"id": name, "name": name, "type": "NODE"})
        mat_flat = [f"{node_mat[r][c]:.6f}" for r in range(4) for c in range(4)]
        ET.SubElement(node_el, "matrix", {"sid": "transform"}).text = " ".join(mat_flat)
        ig = ET.SubElement(node_el, "instance_geometry", {"url": f"#{gid}", "name": name})
        bm_el = ET.SubElement(ig, "bind_material")
        tc_bm = ET.SubElement(bm_el, "technique_common")
        for mn in sorted(set(used_mats)):
            im = ET.SubElement(tc_bm, "instance_material", {"symbol": f"{mn}-material", "target": f"#{mn}-material"})
            ET.SubElement(im, "bind_vertex_input", {"semantic": f"{gid}-map-0", "input_semantic": "TEXCOORD", "input_set": "0"})

    scene_el = ET.SubElement(root, "scene")
    ET.SubElement(scene_el, "instance_visual_scene", {"url": "#Scene"})

    out_path.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    xml_bytes = ET.tostring(root, encoding="utf-8", xml_declaration=True).replace(b"\r\n", b"\n") + b"\n"
    out_path.write_bytes(xml_bytes)
    return {
        "dae_path": str(out_path.relative_to(ROOT)).replace("\\", "/"),
        "mesh_count": len(objects),
        "animated_prop_nodes": sorted(PROP_MESH_NAMES),
        "total_vertices": total_verts,
        "total_triangles": total_tris,
        "dae_bytes": out_path.stat().st_size,
        "dae_sha256": hashlib.sha256(xml_bytes).hexdigest(),
        "smooth_corner_normals": True,
    }


# -----------------------------------------------------------------------------
# 10-Plate Interior Studio, Driver POV, Cutaway, Detail & Clothed Raking Renders
# -----------------------------------------------------------------------------
def render_interior_views(obj_map: dict[str, bpy.types.Object]) -> list[str]:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 20
    sc.cycles.max_bounces = 6
    sc.cycles.use_denoising = True
    sc.render.resolution_x = 1280
    sc.render.resolution_y = 720
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"

    world = bpy.data.worlds.new("IntStudioWorld")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.28, 0.31, 0.36, 1.0)
    bg.inputs["Strength"].default_value = 0.85

    bpy.ops.mesh.primitive_plane_add(size=36.0, location=(0.0, MID_Y, -0.002))
    ground = bpy.context.active_object
    ground.name = "StudioGround"
    gmat = bpy.data.materials.new("StudioGroundMat")
    gmat.use_nodes = True
    gmat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.18, 0.20, 0.23, 1.0)
    gmat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.72
    ground.data.materials.append(gmat)

    def add_area(name: str, loc, target, energy: float, w: float, h: float, color=(1.0, 0.97, 0.93)):
        ld = bpy.data.lights.new(name, "AREA")
        ld.energy = energy
        ld.shape = "RECTANGLE"
        ld.size = w
        ld.size_y = h
        ld.color = color
        lo = bpy.data.objects.new(name, ld)
        lo.location = Vector(loc)
        lo.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        sc.collection.objects.link(lo)
        return lo

    cab_tgt = Vector((0.0, 1.32, 1.18))
    l_key = add_area("KeyLight", (3.2, 0.4, 3.4), cab_tgt, 720, 3.6, 2.4, (1.0, 0.97, 0.92))
    l_fill = add_area("FillLight", (-3.4, 1.6, 2.8), cab_tgt, 460, 3.8, 2.2, (0.86, 0.92, 1.0))
    l_cab = add_area("CabinDomeLight", (0.0, 1.35, 1.72), Vector((0.0, 1.25, 0.90)), 38, 0.65, 0.65, (1.0, 0.98, 0.95))

    # Load Mechanical + Exterior context for true in-vehicle renders!
    mech_obs: list[bpy.types.Object] = []
    if MECHANICAL_BLEND.exists():
        col_m = ensure_collection("90_Mech_Context")
        with bpy.data.libraries.load(str(MECHANICAL_BLEND), link=False) as (df, dt):
            dt.objects = list(df.objects)
        for ob in dt.objects:
            if ob is not None:
                col_m.objects.link(ob)
                mech_obs.append(ob)

    ext_obs: list[bpy.types.Object] = []
    if EXTERIOR_BLEND.exists():
        col_e = ensure_collection("91_Ext_Context")
        with bpy.data.libraries.load(str(EXTERIOR_BLEND), link=False) as (df, dt):
            dt.objects = list(df.objects)
        for ob in dt.objects:
            if ob is not None:
                col_e.objects.link(ob)
                ext_obs.append(ob)

    cam_d = bpy.data.cameras.new("IntCam")
    cam_o = bpy.data.objects.new("IntCam", cam_d)
    sc.collection.objects.link(cam_o)
    sc.camera = cam_o

    def aim(loc, look_at, lens=32.0, ortho=False, oscale=2.2, roll_z=0.0):
        cam_o.location = Vector(loc)
        q = (Vector(look_at) - Vector(loc)).to_track_quat("-Z", "Y")
        if abs(roll_z) > 1e-6:
            q = q @ Matrix.Rotation(math.radians(roll_z), 4, "Z").to_quaternion()
        cam_o.rotation_euler = q.to_euler()
        cam_d.type = "ORTHO" if ortho else "PERSP"
        if ortho:
            cam_d.ortho_scale = oscale
        else:
            cam_d.lens = lens
            cam_d.clip_start = 0.05

    eye = V(ERG["driver_eye_m"])
    shots = [
        ("cockpit_3q_driver.png", (1.68, 1.92, 1.62), (0.05, 1.18, 1.12), 28.0, False, 2.2, 0.0, "open_driver"),
        ("cockpit_3q_passenger.png", (-1.68, 1.92, 1.62), (-0.05, 1.18, 1.12), 28.0, False, 2.2, 0.0, "open_pass"),
        ("driver_pov_eyeline.png", (eye.x, eye.y, eye.z), (eye.x - 0.14, 0.0, eye.z - 0.14), 20.0, False, 2.0, 0.0, "full_clothed"),
        ("cockpit_top_cutaway.png", (0.0, 1.32, 3.80), (0.0, 1.32, 1.00), 50.0, True, 2.05, 90.0, "top_cutaway"),
        ("cockpit_side_section.png", (3.60, 1.32, 1.24), (0.0, 1.32, 1.24), 50.0, True, 2.15, 0.0, "side_cutaway"),
        ("detail_seats_harnesses.png", (1.35, 0.85, 1.48), (0.18, 1.56, 1.14), 36.0, False, 1.8, 0.0, "open_driver"),
        ("detail_dash_steering_vents.png", (0.28, 1.68, 1.46), (0.28, 0.96, 1.28), 32.0, False, 1.6, 0.0, "open_driver"),
        ("detail_console_shifter_pedals.png", (1.18, 1.56, 1.34), (0.18, 0.98, 0.92), 34.0, False, 1.6, 0.0, "open_driver"),
        ("detail_mirrors_headliner.png", (0.48, 1.68, 1.54), (-0.05, 0.96, 1.68), 30.0, False, 1.6, 0.0, "full_clothed"),
        ("raking_interior_clothed.png", (2.65, 0.25, 1.58), (0.12, 1.32, 1.16), 38.0, False, 3.0, 0.0, "raking_clothed"),
    ]

    ext_open_L = {"stratos_door_L", "stratos_doorglass_L", "stratos_door_hinges_L", "stratos_door_handle_L", "stratos_door_striker_L", "stratos_mirror_L", "stratos_rocker_L", "stratos_glass_seals", "stratos_belt_reveal_L"}
    ext_open_R = {"stratos_door_R", "stratos_doorglass_R", "stratos_door_hinges_R", "stratos_door_handle_R", "stratos_door_striker_R", "stratos_mirror_R", "stratos_rocker_R", "stratos_glass_seals", "stratos_belt_reveal_R"}
    ext_roof_set = {"stratos_roof", "stratos_roof_duct", "stratos_lightbar_F", "stratos_lightbar_R", "stratos_windshield", "stratos_windshield_seal"}

    rendered = []
    for fname, loc, look, lens, ortho, oscale, roll_z, mode in shots:
        if ONLY_RENDERS is not None and fname not in ONLY_RENDERS:
            if (RENDERS_DIR / fname).exists():
                rendered.append(fname)
            continue

        # Reset visibility
        for ob in obj_map.values():
            ob.hide_render = False
        for ob in mech_obs:
            ob.hide_render = False
        for ob in ext_obs:
            ob.hide_render = False

        if mode == "open_driver":
            for ob in ext_obs:
                ob.hide_render = ob.name in ext_open_L or ob.name in {"stratos_roof", "stratos_cant_rail_L", "stratos_sail_L", "stratos_quarterglass_L"}
            obj_map["stratos_int_doorcard_L"].hide_render = True
            obj_map["stratos_int_mirror_glass_L"].hide_render = True
            l_cab.data.energy = 45
        elif mode == "open_pass":
            for ob in ext_obs:
                ob.hide_render = ob.name in ext_open_R or ob.name in {"stratos_roof", "stratos_cant_rail_R", "stratos_sail_R", "stratos_quarterglass_R"}
            obj_map["stratos_int_doorcard_R"].hide_render = True
            obj_map["stratos_int_mirror_glass_R"].hide_render = True
            l_cab.data.energy = 45
        elif mode == "top_cutaway":
            for ob in ext_obs:
                ob.hide_render = ob.name in ext_roof_set or ob.name in {"stratos_cant_rail_L", "stratos_cant_rail_R"}
            for nm in ("stratos_int_headliner_trim", "stratos_int_sunvisor_L", "stratos_int_sunvisor_R", "stratos_int_rearview_mirror", "stratos_int_cage_padding"):
                obj_map[nm].hide_render = True
            l_cab.data.energy = 25
        elif mode == "side_cutaway":
            for ob in ext_obs:
                ob.hide_render = ob.name in ext_open_L or ob.name in {"stratos_fender_FL", "stratos_eyebrow_FL", "stratos_wheeltub_FL", "stratos_cant_rail_L", "stratos_sail_L", "stratos_quarterglass_L", "stratos_bedside_L"}
            obj_map["stratos_int_doorcard_L"].hide_render = True
            obj_map["stratos_int_mirror_glass_L"].hide_render = True
            l_cab.data.energy = 42
        elif mode == "raking_clothed":
            for ob in ext_obs:
                ob.hide_render = ob.name in {"stratos_door_L", "stratos_doorglass_L", "stratos_door_handle_L", "stratos_door_hinges_L", "stratos_door_striker_L", "stratos_mirror_L", "stratos_glass_seals", "stratos_belt_reveal_L"}
            obj_map["stratos_int_doorcard_L"].hide_render = True
            obj_map["stratos_int_mirror_glass_L"].hide_render = True
            l_key.location = Vector((4.8, -0.4, 1.55))
            l_key.rotation_euler = (cab_tgt - l_key.location).to_track_quat("-Z", "Y").to_euler()
            l_key.data.energy = 1150
            l_fill.data.energy = 220
            l_cab.data.energy = 55
        else:  # full_clothed (driver POV & mirror header check!)
            l_key.location = Vector((3.2, 0.4, 3.4))
            l_key.rotation_euler = (cab_tgt - l_key.location).to_track_quat("-Z", "Y").to_euler()
            l_key.data.energy = 720
            l_fill.data.energy = 460
            l_cab.data.energy = 52

        aim(loc, look, lens, ortho, oscale, roll_z)
        sc.render.filepath = str(RENDERS_DIR / fname)
        bpy.ops.render.render(write_still=True)
        rendered.append(fname)

    return rendered


def main() -> None:
    log_path = OUT_DIR / "run.log"
    try:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        mats, m_idx = build_materials()

        all_objs: list[bpy.types.Object] = []
        all_objs.extend(build_seats_and_restraints(mats, m_idx))
        all_objs.extend(build_dashboard_and_instruments(mats, m_idx))
        all_objs.extend(build_console_and_cabin_trim(mats, m_idx))
        all_objs.extend(build_mirrors(mats, m_idx))
        all_objs.extend(build_animated_controls(mats, m_idx))

        for obj in all_objs:
            map_instruments(obj, source=True)

        # 1. Save editable non-destructive source .blend (with live BEVEL modifiers preserved!)
        source_live_modifiers = sum(len(o.modifiers) for o in all_objs)
        SOURCE_BLEND.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(SOURCE_BLEND))

        # 2. Bake production meshes, assign 40-deg auto-smooth normals, Smart-UV + L/R KDTree mirror
        topo_report = bake_and_uv_production(all_objs)
        obj_map = {o.name: o for o in all_objs}

        # 3. Save baked game-ready production .blend
        PROD_BLEND.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(PROD_BLEND))

        # 4. Run 3D ergonomics, helmet, eye-line, mirror sightline, animation-sweep & cross-assembly audits
        ergo_report = audit_interior_ergonomics_and_clearances(obj_map)

        # 5. Export smooth-normal Collada 1.4.1 DAE (shifted Y -1.60 m; local-pivot animated props!)
        dae_info = export_collada_141(all_objs, mats, DAE_PATH, y_offset=Y_EXPORT_OFFSET)

        # 6. Render 10 visual verification plates if --render passed
        renders = render_interior_views(obj_map) if DO_RENDER else []

        all_pts = [o.matrix_world @ v.co for o in all_objs for v in o.data.vertices]
        bmin = [round(min(p[i] for p in all_pts), 4) for i in range(3)]
        bmax = [round(max(p[i] for p in all_pts), 4) for i in range(3)]

        report = {
            "phase": "09_interior_mesh",
            "blender_version": bpy.app.version_string.split()[0],
            "source_blend": str(SOURCE_BLEND.relative_to(ROOT)).replace("\\", "/") if SOURCE_BLEND.is_relative_to(ROOT) else str(SOURCE_BLEND),
            "source_live_modifiers_count": source_live_modifiers,
            "production_blend": str(PROD_BLEND.relative_to(ROOT)).replace("\\", "/") if PROD_BLEND.is_relative_to(ROOT) else str(PROD_BLEND),
            "bounds_m": {"min_m": bmin, "max_m": bmax, "extent_m": [round(bmax[i] - bmin[i], 4) for i in range(3)]},
            "topology_and_uv": topo_report,
            "ergonomics_and_clearances": ergo_report,
            "collada_export": dae_info,
            "renders": renders,
        }
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\r\n")

        summary = (
            f"OK {topo_report['mesh_count']} meshes ({topo_report['flexbody_count']} flex + {topo_report['animated_prop_count']} props), "
            f"{topo_report['total_triangles']} tris, {topo_report['total_non_manifold_edges']} non-manifold, "
            f"UV={topo_report['mean_uv_coverage_fraction']*100:.1f}% (L/R asym={topo_report['uv_lr_max_asymmetry_pct']}%), "
            f"src_mods={source_live_modifiers}, overlaps={ergo_report['non_mating_overlap_count']}, "
            f"anim_overlaps={ergo_report['animation_sweep_overlap_count']}, "
            f"eyeline_horiz={ergo_report['eyeline']['horizontal_blocker']}, "
            f"down_deg={ergo_report['eyeline']['first_downward_deg']}, "
            f"mirrors_ok={all(ergo_report['mirrors'][k]['clear_sightline'] for k in ('left_wing_mirror','right_wing_mirror','interior_rearview_mirror'))}, "
            f"DAE={dae_info['dae_bytes']}B, renders={len(renders)}"
        )
        log_path.write_text(summary + "\n", encoding="utf-8")
        print(summary)
    except Exception:
        tb = traceback.format_exc()
        log_path.write_text(tb, encoding="utf-8")
        print(tb, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
