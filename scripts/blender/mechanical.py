"""Phase 08 Production Mechanical Geometry Builder, 3D Clearance Auditor, Collada Exporter & Renderer.

Builds:
  1. Editable non-destructive source:  `blender/master/STRATOS_MECHANICAL_SOURCE.blend`
  2. Baked game-ready production set:  `blender/production/STRATOS_MECHANICAL.blend`
  3. BeamNG Collada 1.4.1 export:      `mod/vehicles/stratos/stratos_mechanical.dae`
     (flexbodies shifted Y -1.60 m with smooth per-loop normals; 7 animated props exported
     in local pivot space with world-shifted Collada node matrices for clean BeamNG spin!)
  4. 3D verification report:           `tests/validation/mechanical_mesh.json`
  5. 12 studio/detail/underside/raking renders (`--render`)

Usage:
  blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P scripts/blender/mechanical.py -- [--render] [--stage] [--out <dir>]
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
OUT_DIR = Path(ARGS[ARGS.index("--out") + 1]) if "--out" in ARGS else (ROOT / "builds" / "mechanical")
if not OUT_DIR.is_absolute():
    OUT_DIR = ROOT / OUT_DIR
OUT_DIR.mkdir(parents=True, exist_ok=True)

SPEC = json.loads((ROOT / "engineering" / "mechanical" / "mechanical_spec.json").read_text(encoding="utf-8"))
VSPEC = json.loads((ROOT / "engineering" / "vehicle_spec.json").read_text(encoding="utf-8"))
HP = json.loads((ROOT / "engineering" / "hardpoints.json").read_text(encoding="utf-8"))
PF = json.loads((ROOT / "engineering" / "chassis" / "packaging_freeze.json").read_text(encoding="utf-8"))
KIN = json.loads((ROOT / "engineering" / "suspension" / "kinematics.json").read_text(encoding="utf-8"))
RC = json.loads((ROOT / "engineering" / "chassis" / "rolling_chassis.json").read_text(encoding="utf-8"))

EXTERIOR_BLEND = ROOT / "blender" / "production" / "STRATOS_EXTERIOR.blend"
SOURCE_BLEND = (OUT_DIR / "STRATOS_MECHANICAL_SOURCE.blend") if STAGE_MODE else (ROOT / "blender" / "master" / "STRATOS_MECHANICAL_SOURCE.blend")
PROD_BLEND = (OUT_DIR / "STRATOS_MECHANICAL.blend") if STAGE_MODE else (ROOT / "blender" / "production" / "STRATOS_MECHANICAL.blend")
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DAE_PATH = (OUT_DIR / "stratos_mechanical.dae") if STAGE_MODE else (MOD_DIR / "stratos_mechanical.dae")
RENDERS_DIR = (OUT_DIR / "renders") if STAGE_MODE else (ROOT / "renders" / "mechanical")
REPORT_PATH = (OUT_DIR / "mechanical_mesh.json") if STAGE_MODE else (ROOT / "tests" / "validation" / "mechanical_mesh.json")

Y_EXPORT_OFFSET = float(SPEC["coordinate_systems"]["beamng_export_offset_m"][1])  # -1.60 m
WB = float(VSPEC["wheelbase"])
MID_Y = float(VSPEC["length"]) / 2.0 - float(VSPEC["front_overhang"])
WHEEL_X = float(RC["wheels_and_tires"]["wheel_center_x_m"])
WHEEL_Z = float(RC["wheels_and_tires"]["wheel_center_z_m"])
TIRE_R = float(RC["wheels_and_tires"]["tire_radius_m"])
TIRE_W = float(RC["wheels_and_tires"]["tire_width_m"])
HUB_R = float(RC["wheels_and_tires"]["hub_radius_m"])
HUB_W = float(RC["wheels_and_tires"]["hub_width_m"])
CASTER_DY = float(RC["alignment_and_steering"]["upper_ball_aft_offset_m"])
SH_OFF = HP["shock_offsets"]

# Animated BeamNG props exported in local pivot space + Collada node transform matrix
PROP_MESH_NAMES = {
    "stratos_mech_pulley_crank",
    "stratos_mech_pulley_sc",
    "stratos_mech_pulley_alt",
    "stratos_mech_pulley_wp",
    "stratos_mech_fan_L",
    "stratos_mech_fan_R",
    "stratos_mech_driveshaft_F_spin",
}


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
    for i, (name, cfg) in enumerate(SPEC["materials"].items()):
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
                bsdf.inputs["Coat Roughness"].default_value = float(cfg.get("clearCoatRoughnessFactor", 0.12))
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
    segs: int = 12,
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
        @ Matrix.Rotation(rot_euler[0], 4, "X")
        @ Matrix.Rotation(rot_euler[1], 4, "Y")
        @ Matrix.Rotation(rot_euler[2], 4, "Z")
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


def add_hex_bolt_bm(
    bm: bmesh.types.BMesh,
    base_pos: Vector,
    normal_dir: Vector,
    head_r: float = 0.0075,
    head_h: float = 0.006,
    washer_r: float | None = None,
    mat_idx: int = 0,
) -> None:
    """Closed-manifold flanged hex bolt head (washer + 6-sided hex head)."""
    n = normal_dir.normalized()
    if washer_r is None:
        washer_r = head_r * 1.28
    wh = head_h * 0.28
    add_cylinder_bm(bm, base_pos, base_pos + n * wh, washer_r, washer_r, segs=8, mat_idx=mat_idx)
    add_cylinder_bm(bm, base_pos + n * wh, base_pos + n * (wh + head_h), head_r, head_r, segs=6, mat_idx=mat_idx)


def add_hollow_tube_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    r_out: float,
    r_in: float,
    segs: int = 16,
    mat_idx: int = 0,
    mat_inner: int | None = None,
) -> None:
    """Watertight closed-manifold annular cylinder (e.g. hollow exhaust tip, recessed rim lip, collar)."""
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

    ring0_o, ring0_i, ring1_o, ring1_i = [], [], [], []
    for k in range(segs):
        ang = 2.0 * math.pi * k / segs
        rad = x_axis * math.cos(ang) + y_axis * math.sin(ang)
        ring0_o.append(bm.verts.new(p0 + rad * r_out))
        ring0_i.append(bm.verts.new(p0 + rad * r_in))
        ring1_o.append(bm.verts.new(p1 + rad * r_out))
        ring1_i.append(bm.verts.new(p1 + rad * r_in))
    for k in range(segs):
        k1 = (k + 1) % segs
        f_out = bm.faces.new((ring0_o[k], ring0_o[k1], ring1_o[k1], ring1_o[k]))
        f_out.material_index = mat_idx
        f_in = bm.faces.new((ring0_i[k1], ring0_i[k], ring1_i[k], ring1_i[k1]))
        f_in.material_index = mat_inner
        f_cap0 = bm.faces.new((ring0_i[k], ring0_i[k1], ring0_o[k1], ring0_o[k]))
        f_cap0.material_index = mat_idx
        f_cap1 = bm.faces.new((ring1_o[k], ring1_o[k1], ring1_i[k1], ring1_i[k]))
        f_cap1.material_index = mat_idx


def add_convoluted_boot_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    r0: float,
    r1: float,
    ribs: int = 5,
    rib_depth: float = 0.008,
    segs: int = 14,
    mat_idx: int = 0,
    clamp_mat_idx: int | None = None,
) -> None:
    """Watertight ribbed neoprene CV / steering dust boot with optional stainless band clamps."""
    vec = p1 - p0
    length = vec.length
    if length < 1e-5:
        return
    z_axis = vec.normalized()
    ref = Vector((0, 0, 1)) if abs(z_axis.z) < 0.95 else Vector((1, 0, 0))
    x_axis = ref.cross(z_axis).normalized()
    y_axis = z_axis.cross(x_axis).normalized()

    stations = ribs * 2 + 1
    rings = []
    for i in range(stations):
        t = i / (stations - 1)
        r_base = r0 * (1.0 - t) + r1 * t
        r_cur = r_base + (rib_depth if (i % 2 == 1) else 0.0)
        c = p0 + z_axis * (t * length)
        ring = []
        for k in range(segs):
            ang = 2.0 * math.pi * k / segs
            ring.append(bm.verts.new(c + (x_axis * math.cos(ang) + y_axis * math.sin(ang)) * r_cur))
        rings.append(ring)

    for i in range(stations - 1):
        for k in range(segs):
            k1 = (k + 1) % segs
            f = bm.faces.new((rings[i][k], rings[i][k1], rings[i + 1][k1], rings[i + 1][k]))
            f.material_index = mat_idx
    # End caps (closed manifold)
    c0 = bm.verts.new(p0)
    c1 = bm.verts.new(p1)
    for k in range(segs):
        k1 = (k + 1) % segs
        f0 = bm.faces.new((rings[0][k1], rings[0][k], c0))
        f0.material_index = mat_idx
        f1 = bm.faces.new((rings[-1][k], rings[-1][k1], c1))
        f1.material_index = mat_idx

    if clamp_mat_idx is not None:
        add_cylinder_bm(bm, p0, p0 + z_axis * 0.009, r0 + 0.0025, r0 + 0.0025, segs=segs, mat_idx=clamp_mat_idx)
        add_cylinder_bm(bm, p1 - z_axis * 0.009, p1, r1 + 0.0025, r1 + 0.0025, segs=segs, mat_idx=clamp_mat_idx)


def add_swept_pipe_bm(
    bm: bmesh.types.BMesh,
    pts: list[Vector],
    radius: float,
    segs: int = 10,
    mat_idx: int = 0,
    cap_ends: bool = True,
    smooth_corners: bool = True,
) -> None:
    """Watertight continuous swept tubular pipe (optionally fillets sharp corners for smooth exhaust/hoses)."""
    if len(pts) < 2:
        return
    work_pts = [Vector(p) for p in pts]
    if smooth_corners and len(work_pts) >= 3:
        filleted = [work_pts[0]]
        for i in range(1, len(work_pts) - 1):
            p_prev, p_cur, p_next = work_pts[i - 1], work_pts[i], work_pts[i + 1]
            v1 = p_prev - p_cur
            v2 = p_next - p_cur
            l1, l2 = v1.length, v2.length
            cut = min(radius * 1.4, l1 * 0.35, l2 * 0.35)
            if cut > 1e-4:
                pa = p_cur + v1.normalized() * cut
                pb = p_cur + v2.normalized() * cut
                pm = pa * 0.25 + p_cur * 0.5 + pb * 0.25
                filleted.extend((pa, pm, pb))
            else:
                filleted.append(p_cur)
        filleted.append(work_pts[-1])
        work_pts = filleted

    # Deduplicate adjacent near-zero segments
    clean = [work_pts[0]]
    for p in work_pts[1:]:
        if (p - clean[-1]).length > 1e-4:
            clean.append(p)
    if len(clean) < 2:
        return

    # Parallel-transport framing along polyline
    tangents = []
    for i in range(len(clean)):
        if i == 0:
            t = (clean[1] - clean[0]).normalized()
        elif i == len(clean) - 1:
            t = (clean[-1] - clean[-2]).normalized()
        else:
            t1 = (clean[i] - clean[i - 1]).normalized()
            t2 = (clean[i + 1] - clean[i]).normalized()
            t = t1 + t2
            t = t.normalized() if t.length > 1e-5 else t1
        tangents.append(t)

    ref = Vector((0, 0, 1)) if abs(tangents[0].z) < 0.92 else Vector((1, 0, 0))
    n_cur = ref.cross(tangents[0]).normalized()
    b_cur = tangents[0].cross(n_cur).normalized()

    rings = []
    for i, (pt, tan) in enumerate(zip(clean, tangents)):
        if i > 0:
            prev_t = tangents[i - 1]
            axis = prev_t.cross(tan)
            if axis.length > 1e-6:
                ang = prev_t.angle(tan)
                q = Matrix.Rotation(ang, 3, axis.normalized())
                n_cur = (q @ n_cur).normalized()
                b_cur = tan.cross(n_cur).normalized()
        ring = []
        for k in range(segs):
            ang = 2.0 * math.pi * k / segs
            offset = (n_cur * math.cos(ang) + b_cur * math.sin(ang)) * radius
            ring.append(bm.verts.new(pt + offset))
        rings.append(ring)

    for i in range(len(rings) - 1):
        for k in range(segs):
            k1 = (k + 1) % segs
            f = bm.faces.new((rings[i][k], rings[i][k1], rings[i + 1][k1], rings[i + 1][k]))
            f.material_index = mat_idx

    if cap_ends:
        c0 = bm.verts.new(clean[0])
        c1 = bm.verts.new(clean[-1])
        for k in range(segs):
            k1 = (k + 1) % segs
            f0 = bm.faces.new((rings[0][k1], rings[0][k], c0))
            f0.material_index = mat_idx
            f1 = bm.faces.new((rings[-1][k], rings[-1][k1], c1))
            f1.material_index = mat_idx


def add_coil_spring_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    coil_r: float,
    wire_r: float,
    turns: float = 8.0,
    steps_per_turn: int = 8,
    mat_idx: int = 0,
    handedness: int = 1,
) -> None:
    vec = p1 - p0
    length = vec.length
    if length < 1e-4:
        return
    z_axis = vec.normalized()
    # Mirror-symmetric transverse basis so L/R coils are exact X-mirror twins (0.0% UV asymmetry!)
    x_raw = Vector((float(handedness), 0.0, 0.0))
    x_axis = (x_raw - z_axis * x_raw.dot(z_axis)).normalized()
    y_axis = z_axis.cross(x_axis).normalized() * float(handedness)
    steps = max(12, int(round(turns * steps_per_turn)))
    pts = []
    for i in range(steps + 1):
        t = i / steps
        ang = t * turns * 2.0 * math.pi
        pts.append(p0 + z_axis * (t * length) + (x_axis * math.cos(ang) + y_axis * math.sin(ang)) * coil_r)
    add_swept_pipe_bm(bm, pts, wire_r, segs=6, mat_idx=mat_idx, cap_ends=True, smooth_corners=False)


def add_pulley_bm(
    bm: bmesh.types.BMesh,
    radius: float,
    width: float,
    mat_rim: int,
    mat_hub: int,
    mat_bolt: int,
    bolts: int = 6,
) -> None:
    """Build a ribbed billet pulley centered at local (0,0,0) with spin axis along local +Y."""
    hw = width * 0.5
    # Outer flanged lip fore & aft
    add_cylinder_bm(bm, Vector((0, -hw, 0)), Vector((0, -hw + 0.005, 0)), radius * 1.06, radius * 1.06, segs=20, mat_idx=mat_rim)
    add_cylinder_bm(bm, Vector((0, hw - 0.005, 0)), Vector((0, hw, 0)), radius * 1.06, radius * 1.06, segs=20, mat_idx=mat_rim)
    # Main grooved belt track
    add_cylinder_bm(bm, Vector((0, -hw + 0.005, 0)), Vector((0, hw - 0.005, 0)), radius, radius, segs=20, mat_idx=mat_rim)
    # Recessed anodized hub & 6 lightening pockets / bolts on aft face (+Y)
    add_cylinder_bm(bm, Vector((0, -hw - 0.003, 0)), Vector((0, hw + 0.004, 0)), radius * 0.58, radius * 0.58, segs=16, mat_idx=mat_hub)
    add_cylinder_bm(bm, Vector((0, -hw - 0.005, 0)), Vector((0, hw + 0.008, 0)), radius * 0.24, radius * 0.24, segs=12, mat_idx=mat_bolt)
    for k in range(bolts):
        ang = 2.0 * math.pi * k / bolts
        bp = Vector((math.cos(ang) * radius * 0.42, hw + 0.004, math.sin(ang) * radius * 0.42))
        add_hex_bolt_bm(bm, bp, Vector((0, 1, 0)), head_r=0.0045, head_h=0.004, mat_idx=mat_bolt)


def add_fan_blades_bm(
    bm: bmesh.types.BMesh,
    radius: float,
    blade_count: int,
    mat_blade: int,
    mat_hub: int,
    mat_bolt: int,
) -> None:
    """Build a 7-blade swept electric cooling fan centered at local (0,0,0), spinning about local Y."""
    hub_r = radius * 0.28
    add_cylinder_bm(bm, Vector((0, -0.014, 0)), Vector((0, 0.014, 0)), hub_r, hub_r * 0.92, segs=16, mat_idx=mat_hub)
    add_cylinder_bm(bm, Vector((0, 0.014, 0)), Vector((0, 0.019, 0)), hub_r * 0.36, hub_r * 0.30, segs=12, mat_idx=mat_bolt)
    # Outer stabilizing ring (shrouded electric fan hoop)
    add_hollow_tube_bm(bm, Vector((0, -0.010, 0)), Vector((0, 0.010, 0)), radius, radius - 0.007, segs=24, mat_idx=mat_blade)
    # Swept airfoil blades
    for k in range(blade_count):
        ang = 2.0 * math.pi * k / blade_count
        p_in = Vector((math.cos(ang) * hub_r * 0.90, 0.0, math.sin(ang) * hub_r * 0.90))
        ang_tip = ang + 0.24
        p_out = Vector((math.cos(ang_tip) * (radius - 0.006), 0.0, math.sin(ang_tip) * (radius - 0.006)))
        # Pitched flat blade via rotated box
        mid = (p_in + p_out) * 0.5
        span = (p_out - p_in).length
        rad_dir = (p_out - p_in).normalized()
        tang_dir = Vector((-rad_dir.z, 0.0, rad_dir.x)).normalized()
        pitch = math.radians(32.0)
        chord_dir = (tang_dir * math.cos(pitch) + Vector((0, 1, 0)) * math.sin(pitch)).normalized()
        thick_dir = rad_dir.cross(chord_dir).normalized()
        rot = Matrix((rad_dir, chord_dir, thick_dir)).transposed().to_4x4()
        mat = Matrix.Translation(mid) @ rot @ Matrix.Diagonal((span, 0.044, 0.0045, 1.0))
        ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
        _tag_faces(ret["verts"], mat_blade)


def finalize_bmesh_obj(
    name: str,
    bm: bmesh.types.BMesh,
    materials: list[bpy.types.Material],
    collection: bpy.types.Collection,
    location: Vector | None = None,
    rotation_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    bevel_w: float = 0.0,
) -> bpy.types.Object:
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for m in materials:
        me.materials.append(m)
    obj = bpy.data.objects.new(name, me)
    if location is not None:
        obj.location = Vector(location)
    obj.rotation_euler = Euler(rotation_euler, "XYZ")
    collection.objects.link(obj)
    if bevel_w > 0.0:
        mod = obj.modifiers.new("Bevel", "BEVEL")
        mod.width = bevel_w
        mod.segments = 1
        mod.limit_method = "ANGLE"
        mod.angle_limit = math.radians(35.0)
    return obj


# -----------------------------------------------------------------------------
# Mechanical Subsystem Builders
# -----------------------------------------------------------------------------
def build_engine_and_charge(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("01_Engine_Charge")
    objs: list[bpy.types.Object] = []
    ec = HP["engine"]["center"]
    es = HP["engine"]["size"]
    scc = HP["supercharger"]["center"]
    scs = HP["supercharger"]["size"]
    conv_c = HP["converter"]["center"]
    pulleys = SPEC["subsystems"]["engine_and_charge"]["pulleys"]
    acc_y = float(SPEC["subsystems"]["engine_and_charge"]["accessory_face_y_m"])

    # 1. V8 Engine Block, Ribbed Skirt, Dry-Sump Oil Pan, Flywheel Adapter, Accessories & Belt
    bm_blk = bmesh.new()
    # Lower crankcase & deep skirt
    add_box_bm(bm_blk, V([0.0, ec[1], ec[2] - 0.095]), (0.38, es[1] * 0.84, 0.21), mat_idx=m["stratos_mech_cast_alu"])
    # Cast vertical crankcase stiffening ribs & freeze plugs along both sides
    for s in (1, -1):
        for dy in (-0.24, -0.12, 0.0, 0.12, 0.24):
            add_box_bm(bm_blk, V([0.196, ec[1] + dy, ec[2] - 0.10], s), (0.014, 0.018, 0.17), mat_idx=m["stratos_mech_cast_alu"])
        for dy in (-0.18, 0.0, 0.18):
            add_cylinder_bm(bm_blk, V([0.19, ec[1] + dy, ec[2] - 0.07], s), V([0.203, ec[1] + dy, ec[2] - 0.07], s), 0.018, segs=12, mat_idx=m["stratos_mech_fastener_zinc"])
    # Baffled aluminum dry-sump oil pan + perimeter bolts + scavenge AN fittings
    sump_y_mid = 0.5 * (HP["engine"]["sump_y"][0] + HP["engine"]["sump_y"][1])
    sump_len = HP["engine"]["sump_y"][1] - HP["engine"]["sump_y"][0]
    add_box_bm(bm_blk, V([0.0, sump_y_mid, ec[2] - 0.225]), (0.37, sump_len, 0.068), mat_idx=m["stratos_mech_billet_alu"])
    add_box_bm(bm_blk, V([0.0, sump_y_mid, ec[2] - 0.194]), (0.415, sump_len + 0.03, 0.014), mat_idx=m["stratos_mech_anodized_orange"])
    for s in (1, -1):
        for dy in np.linspace(-sump_len * 0.44, sump_len * 0.44, 5):
            add_hex_bolt_bm(bm_blk, V([0.196, sump_y_mid + float(dy), ec[2] - 0.201], s), Vector((0, 0, -1)), head_r=0.0055, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    # Dry-sump oil filter & scavenge pump on right lower side
    add_cylinder_bm(bm_blk, V([-0.23, ec[1] + 0.15, ec[2] - 0.18]), V([-0.23, ec[1] + 0.34, ec[2] - 0.18]), 0.044, segs=14, mat_idx=m["stratos_mech_anodized_black"])
    add_cylinder_bm(bm_blk, V([-0.23, ec[1] + 0.34, ec[2] - 0.18]), V([-0.23, ec[1] + 0.39, ec[2] - 0.18]), 0.048, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
    # Forward flywheel / converter adapter plate (flywheel forward!)
    add_cylinder_bm(bm_blk, V([0.0, conv_c[1] + 0.08, conv_c[2]]), V([0.0, conv_c[1] - 0.06, conv_c[2]]), 0.168, 0.162, segs=22, mat_idx=m["stratos_mech_cast_alu"])
    # Aft timing chain cover & front-end accessory drive plate (Y ≈ 3.04 m)
    add_box_bm(bm_blk, V([0.0, acc_y - 0.032, ec[2] - 0.02]), (0.34, 0.045, 0.34), mat_idx=m["stratos_mech_billet_alu"])
    # Alternator housing (vented billet) & water pump housing
    alt_p = pulleys["alternator"]["pos_m"]
    wp_p = pulleys["water_pump"]["pos_m"]
    add_cylinder_bm(bm_blk, V([alt_p[0], alt_p[1] - 0.145, alt_p[2]]), V([alt_p[0], alt_p[1] - 0.025, alt_p[2]]), 0.068, segs=16, mat_idx=m["stratos_mech_cast_alu"])
    add_cylinder_bm(bm_blk, V([alt_p[0], alt_p[1] - 0.095, alt_p[2]]), V([alt_p[0], alt_p[1] - 0.065, alt_p[2]]), 0.072, segs=16, mat_idx=m["stratos_mech_anodized_black"])
    add_cylinder_bm(bm_blk, V([wp_p[0], wp_p[1] - 0.105, wp_p[2]]), V([wp_p[0], wp_p[1] - 0.025, wp_p[2]]), 0.062, segs=14, mat_idx=m["stratos_mech_billet_alu"])
    # Idler/tensioner static brackets + tensioner arm
    add_cylinder_bm(bm_blk, V([0.115, acc_y - 0.015, 1.285]), V([0.115, acc_y + 0.024, 1.285]), 0.030, segs=14, mat_idx=m["stratos_mech_anodized_black"])
    add_cylinder_bm(bm_blk, V([-0.105, acc_y - 0.015, 1.325]), V([-0.105, acc_y + 0.024, 1.325]), 0.028, segs=14, mat_idx=m["stratos_mech_anodized_black"])
    # Serpentine drive belt wrapping crank -> WP -> idler -> SC -> alternator -> crank
    belt_loop = [
        V([0.0, acc_y + 0.013, 1.032 - 0.084]),
        V([-0.082, acc_y + 0.013, 1.045]),
        V([-0.145 - 0.062, acc_y + 0.013, 1.185]),
        V([-0.105, acc_y + 0.013, 1.325]),
        V([-0.052, acc_y + 0.013, 1.415]),
        V([0.0, acc_y + 0.013, 1.407 + 0.052]),
        V([0.052, acc_y + 0.013, 1.415]),
        V([0.115, acc_y + 0.013, 1.285]),
        V([0.225 + 0.044, acc_y + 0.013, 1.245]),
        V([0.225, acc_y + 0.013, 1.245 - 0.044]),
        V([0.082, acc_y + 0.013, 1.045]),
        V([0.0, acc_y + 0.013, 1.032 - 0.084]),
    ]
    for i in range(len(belt_loop) - 1):
        add_oriented_box_bm(bm_blk, belt_loop[i], belt_loop[i + 1], width=0.026, thickness=0.0055, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_mech_rubber"])
    # Billet engine mounts linking block to bearer rails
    for s in (1, -1):
        br_pts = [V(p, s) for p in HP["bearer"]]
        add_swept_pipe_bm(bm_blk, br_pts, 0.020, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        add_cylinder_bm(bm_blk, br_pts[1], br_pts[1] + Vector((0, 0, -0.055)), 0.028, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        add_hex_bolt_bm(bm_blk, br_pts[1] + Vector((0, 0, 0.018)), Vector((0, 0, 1)), head_r=0.009, head_h=0.008, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_engine_block", bm_blk, mats, col, bevel_w=0.0020))

    # 2. V8 Cylinder Heads, Billet Orange Valve Covers, 8 Coil Packs, Fuel Rails & Perimeter Bolts
    bm_hd = bmesh.new()
    bank_ang = math.radians(42.0)
    for s in (1, -1):
        # Aluminum cylinder head casting
        add_box_bm(bm_hd, V([0.205, ec[1], ec[2] + 0.085], s), (0.21, es[1] * 0.84, 0.165), mat_idx=m["stratos_mech_cast_alu"], rot_euler=(0.0, s * bank_ang, 0.0))
        # Machined billet orange valve cover + chamfered top cap
        add_box_bm(bm_hd, V([0.278, ec[1], ec[2] + 0.175], s), (0.145, es[1] * 0.80, 0.072), mat_idx=m["stratos_mech_anodized_orange"], rot_euler=(0.0, s * bank_ang, 0.0))
        add_box_bm(bm_hd, V([0.305, ec[1], ec[2] + 0.206], s), (0.095, es[1] * 0.74, 0.022), mat_idx=m["stratos_mech_anodized_black"], rot_euler=(0.0, s * bank_ang, 0.0))
        # Billet fuel rail along valley side of each head
        add_cylinder_bm(bm_hd, V([0.168, ec[1] - 0.30, ec[2] + 0.22], s), V([0.168, ec[1] + 0.30, ec[2] + 0.22], s), 0.014, segs=10, mat_idx=m["stratos_mech_anodized_red"])
        # 4 Coil-on-plug packs + 4 fuel injectors + 6 perimeter valve-cover bolts per bank
        normal_bank = Vector((s * math.sin(bank_ang), 0.0, math.cos(bank_ang))).normalized()
        for k, dy in enumerate((-0.225, -0.075, 0.075, 0.225)):
            cop_c = V([0.312, ec[1] + dy, ec[2] + 0.228], s)
            add_box_bm(bm_hd, cop_c, (0.048, 0.056, 0.036), mat_idx=m["stratos_mech_anodized_red"], rot_euler=(0.0, s * bank_ang, 0.0))
            add_cylinder_bm(bm_hd, cop_c, cop_c - normal_bank * 0.042, 0.011, segs=8, mat_idx=m["stratos_mech_rubber"])
            # Injector body between fuel rail & head
            inj_top = V([0.168, ec[1] + dy, ec[2] + 0.215], s)
            add_cylinder_bm(bm_hd, inj_top, inj_top + Vector((s * 0.022, 0.0, -0.048)), 0.009, segs=8, mat_idx=m["stratos_mech_anodized_black"])
        for dy in np.linspace(-0.29, 0.29, 6):
            bp = V([0.338, ec[1] + float(dy), ec[2] + 0.165], s)
            add_hex_bolt_bm(bm_hd, bp, normal_bank, head_r=0.0055, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
        # Billet oil filler cap on left bank forward
        if s == 1:
            cap_p = V([0.305, ec[1] - 0.27, ec[2] + 0.225], s)
            add_cylinder_bm(bm_hd, cap_p, cap_p + normal_bank * 0.028, 0.026, 0.028, segs=14, mat_idx=m["stratos_mech_billet_alu"])
    objs.append(finalize_bmesh_obj("stratos_mech_engine_heads", bm_hd, mats, col))

    # 3. 3.0L Twisted-Lobe Roots Supercharger, Intercooler Lid, Fins, Snout & 105mm Throttle Body
    bm_sc = bmesh.new()
    # Main ribbed blower rotor case
    add_box_bm(bm_sc, V([0.0, scc[1], scc[2] - 0.010]), (scs[0] * 0.92, scs[1] * 0.88, scs[2] * 0.88), mat_idx=m["stratos_mech_anodized_black"])
    for s in (1, -1):
        # Twin cylindrical rotor lobe bulges along left/right sides of blower case
        add_cylinder_bm(bm_sc, V([0.088, scc[1] - scs[1] * 0.44, scc[2] - 0.015], s), V([0.088, scc[1] + scs[1] * 0.44, scc[2] - 0.015], s), 0.068, segs=16, mat_idx=m["stratos_mech_anodized_black"])
    # Sculpted orange-anodized water-to-air intercooler charge lid + longitudinal CNC cooling fins
    lid_z = scc[2] + scs[2] * 0.56
    add_box_bm(bm_sc, V([0.0, scc[1], lid_z]), (scs[0] * 0.90, scs[1] * 0.86, 0.044), mat_idx=m["stratos_mech_anodized_orange"])
    for fx in (-0.11, -0.066, -0.022, 0.022, 0.066, 0.11):
        add_box_bm(bm_sc, V([fx, scc[1], lid_z + 0.028]), (0.012, scs[1] * 0.78, 0.016), mat_idx=m["stratos_mech_billet_alu"])
    # 12 perimeter lid flange bolts
    for s in (1, -1):
        for dy in np.linspace(-scs[1] * 0.39, scs[1] * 0.39, 6):
            add_hex_bolt_bm(bm_sc, V([scs[0] * 0.42, scc[1] + float(dy), lid_z + 0.022], s), Vector((0, 0, 1)), head_r=0.005, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    # Aft billet snout housing leading to spinning supercharger pulley at Y = 3.078 m
    add_cylinder_bm(bm_sc, V([0.0, scc[1] + scs[1] * 0.40, scc[2]]), V([0.0, acc_y - 0.010, scc[2]]), 0.044, 0.036, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    # Forward 105 mm billet throttle body & bypass actuator
    tb_y = scc[1] - scs[1] * 0.48
    add_cylinder_bm(bm_sc, V([0.0, tb_y + 0.03, scc[2] + 0.008]), V([0.0, tb_y - 0.055, scc[2] + 0.012]), 0.060, 0.056, segs=18, mat_idx=m["stratos_mech_billet_alu"])
    add_box_bm(bm_sc, V([0.075, tb_y - 0.015, scc[2] + 0.012]), (0.055, 0.052, 0.055), mat_idx=m["stratos_mech_anodized_black"])
    # Intercooler AN-10 water manifold barbs at forward lid
    for s in (1, -1):
        add_cylinder_bm(bm_sc, V([0.095, tb_y + 0.04, lid_z], s), V([0.095, tb_y - 0.035, lid_z], s), 0.014, segs=10, mat_idx=m["stratos_mech_anodized_red"])
    objs.append(finalize_bmesh_obj("stratos_mech_supercharger", bm_sc, mats, col, bevel_w=0.0020))

    # 4. Charge-Air Intake Circuit (Carbon Plenum to Roof Scoop + Intercooler Braided Lines + Front Charge HX)
    bm_ch = bmesh.new()
    # Silicone coupler + stainless T-bolt clamps at throttle body
    add_cylinder_bm(bm_ch, V([0.0, tb_y - 0.050, scc[2] + 0.012]), V([0.0, tb_y - 0.125, scc[2] + 0.025]), 0.059, 0.059, segs=16, mat_idx=m["stratos_mech_silicone_blue"])
    for dy_c in (-0.062, -0.112):
        add_cylinder_bm(bm_ch, V([0.0, tb_y + dy_c, scc[2] + 0.016]), V([0.0, tb_y + dy_c - 0.010, scc[2] + 0.018]), 0.063, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    # Carbon fiber cold-air intake tube sweeping up cleanly AFT of exterior stratos_backlight (Y >= 2.15 m!)
    intake_pts = [
        V([0.0, tb_y - 0.115, scc[2] + 0.024]),
        V([0.0, 2.21, 1.48]),
        V([0.0, 2.23, 1.62]),
        V([0.0, 2.24, 1.71]),
    ]
    add_swept_pipe_bm(bm_ch, intake_pts, 0.052, segs=14, mat_idx=m["stratos_mech_carbon"])
    # Compact carbon airbox plenum tucked cleanly behind stratos_backlight beneath rear roof deck
    add_box_bm(bm_ch, V([0.0, 2.26, 1.735]), (0.30, 0.16, 0.078), mat_idx=m["stratos_mech_carbon"])
    for s in (1, -1):
        add_hex_bolt_bm(bm_ch, V([0.12, 2.26, 1.774], s), Vector((0, 0, 1)), head_r=0.005, head_h=0.004, mat_idx=m["stratos_mech_fastener_zinc"])
    # Front Auxiliary Water-to-Air Charge-Cooler Heat Exchanger (HX) mounted forward of main radiator
    hx_c = SPEC["subsystems"]["engine_and_charge"]["intercooler_hx_center_m"]
    hx_s = SPEC["subsystems"]["engine_and_charge"]["intercooler_hx_size_m"]
    add_box_bm(bm_ch, V(hx_c), (hx_s[0] * 0.88, hx_s[1] * 0.72, hx_s[2] * 0.90), mat_idx=m["stratos_mech_radiator_core"])
    for s in (1, -1):
        add_box_bm(bm_ch, V([hx_s[0] * 0.47, hx_c[1], hx_c[2]], s), (0.036, hx_s[1], hx_s[2]), mat_idx=m["stratos_mech_billet_alu"])
        # Side mounting brackets tying HX to main radiator tanks
        add_box_bm(bm_ch, V([hx_s[0] * 0.49, hx_c[1] + 0.045, hx_c[2]], s), (0.012, 0.085, 0.042), mat_idx=m["stratos_mech_anodized_black"])
    # Braided AN-10 charge-cooler feed/return lines running cleanly inboard of coolant lines along tunnel
    for s in (1, -1):
        ic_pts = [
            V([0.095, tb_y - 0.030, lid_z], s),
            V([0.210, 2.08, 1.15], s),
            V([0.255, 1.97, 0.56], s),
            V([0.108, 1.48, 0.525], s),
            V([0.108, 0.42, 0.525], s),
            V([0.108, 0.25, 0.755], s),
            V([0.275, -0.30, 0.82], s),
            V([0.300, hx_c[1] + 0.02, hx_c[2]], s),
        ]
        add_swept_pipe_bm(bm_ch, ic_pts, 0.0115, segs=8, mat_idx=m["stratos_mech_braided_line"])
        # Red/blue AN-10 anodized fitting hex nuts at HX and supercharger ends
        add_cylinder_bm(bm_ch, ic_pts[0], ic_pts[0] + Vector((0, -0.022, 0)), 0.016, segs=6, mat_idx=m["stratos_mech_anodized_red"])
        add_cylinder_bm(bm_ch, ic_pts[-1], ic_pts[-1] + Vector((0, 0.024, 0)), 0.016, segs=6, mat_idx=m["stratos_mech_anodized_red"])
    objs.append(finalize_bmesh_obj("stratos_mech_charge_circuit", bm_ch, mats, col))

    # 5. Four Animated Spinning Pulley Props (local origin (0,0,0), spin axis local +Y, world location = pivot!)
    pulley_defs = [
        ("stratos_mech_pulley_crank", pulleys["crank"], 0.036, m["stratos_mech_anodized_black"], m["stratos_mech_billet_alu"]),
        ("stratos_mech_pulley_sc", pulleys["supercharger"], 0.032, m["stratos_mech_billet_alu"], m["stratos_mech_anodized_orange"]),
        ("stratos_mech_pulley_alt", pulleys["alternator"], 0.028, m["stratos_mech_billet_alu"], m["stratos_mech_anodized_red"]),
        ("stratos_mech_pulley_wp", pulleys["water_pump"], 0.030, m["stratos_mech_billet_alu"], m["stratos_mech_anodized_black"]),
    ]
    for pname, pcfg, pw, mat_rim, mat_hub in pulley_defs:
        bm_p = bmesh.new()
        add_pulley_bm(bm_p, float(pcfg["radius_m"]), pw, mat_rim, mat_hub, m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(pname, bm_p, mats, col, location=V(pcfg["pos_m"])))

    return objs


def build_cooling_and_fuel(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("02_Cooling_Fuel")
    objs: list[bpy.types.Object] = []
    rc_pos = HP["radiator"]["center"]
    rc_sz = HP["radiator"]["size"]
    rm = PF["frame_completion"]["radiator_mounts"]
    cf_cfg = SPEC["subsystems"]["cooling_and_fuel"]

    # 1. Front Dual-Pass Aluminum Radiator + End Tanks + Filler Cap + Oil Cooler + Shrouds + Cradle
    bm_rad = bmesh.new()
    # Louvered dark core
    add_box_bm(bm_rad, V(rc_pos), (rc_sz[0] * 0.88, rc_sz[1] * 0.46, rc_sz[2] * 0.88), mat_idx=m["stratos_mech_radiator_core"])
    # Upper & lower reinforcement channels + TIG-welded aluminum side end tanks
    add_box_bm(bm_rad, V([0.0, rc_pos[1], rc_pos[2] + rc_sz[2] * 0.47]), (rc_sz[0] * 0.90, rc_sz[1] * 0.62, 0.028), mat_idx=m["stratos_mech_billet_alu"])
    add_box_bm(bm_rad, V([0.0, rc_pos[1], rc_pos[2] - rc_sz[2] * 0.47]), (rc_sz[0] * 0.90, rc_sz[1] * 0.62, 0.028), mat_idx=m["stratos_mech_billet_alu"])
    for s in (1, -1):
        add_box_bm(bm_rad, V([rc_sz[0] * 0.465, rc_pos[1], rc_pos[2]], s), (0.052, rc_sz[1] * 0.78, rc_sz[2] * 0.96), mat_idx=m["stratos_mech_billet_alu"])
        # Frozen packaging_freeze.json CNC side brackets & lower cradle struts
        sx_mid = 0.5 * (rm["side_x_inner_m"] + rm["side_x_outer_m"])
        add_box_bm(bm_rad, V([sx_mid, rm["side_y_m"], rm["side_z_m"]], s), (rm["side_x_outer_m"] - rm["side_x_inner_m"] + 0.008, rm["side_size_yz_m"][0], rm["side_size_yz_m"][1]), mat_idx=m["stratos_mech_frame_coat"])
        add_cylinder_bm(bm_rad, V([rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]], s), V(rm["cradle_strut_top_L"], s), rm["cradle_strut_radius_m"], segs=10, mat_idx=m["stratos_mech_frame_coat"])
        add_box_bm(bm_rad, V([rm["pad_x_m"], rm["cradle_y_m"], rm["pad_z_top_m"] - 0.012], s), (0.068, 0.056, 0.024), mat_idx=m["stratos_mech_rubber"])
        # Dual contoured fan shrouds (hollow rings around spinning fans with clean axial clearance!) + 4-spoke motor spider
        fc = V(cf_cfg["fan_centers_L_m"], s)
        add_hollow_tube_bm(bm_rad, fc - Vector((0, 0.016, 0)), fc + Vector((0, 0.026, 0)), cf_cfg["fan_radius_m"] + 0.014, cf_cfg["fan_radius_m"] + 0.005, segs=22, mat_idx=m["stratos_mech_anodized_black"])
        add_cylinder_bm(bm_rad, fc + Vector((0, 0.024, 0)), fc + Vector((0, 0.042, 0)), 0.042, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        for ang_d in (45, 135, 225, 315):
            a = math.radians(ang_d)
            p_start = fc + Vector((math.cos(a) * 0.042, 0.032, math.sin(a) * 0.042))
            p_end = fc + Vector((math.cos(a) * (cf_cfg["fan_radius_m"] + 0.009), 0.032, math.sin(a) * (cf_cfg["fan_radius_m"] + 0.009)))
            add_cylinder_bm(bm_rad, p_start, p_end, 0.006, segs=6, mat_idx=m["stratos_mech_anodized_black"])
    # Lower cradle bar across radiator bottom
    add_cylinder_bm(bm_rad, V([-rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]]), V([rm["cradle_half_x_m"], rm["cradle_y_m"], rm["cradle_z_m"]]), rm["cradle_radius_m"], segs=12, mat_idx=m["stratos_mech_frame_coat"])
    # Billet filler neck & high-pressure orange radiator cap on top-right tank
    cap_base = V([-rc_sz[0] * 0.45, rc_pos[1], rc_pos[2] + rc_sz[2] * 0.48])
    add_cylinder_bm(bm_rad, cap_base, cap_base + Vector((0, 0, 0.034)), 0.024, segs=14, mat_idx=m["stratos_mech_billet_alu"])
    add_cylinder_bm(bm_rad, cap_base + Vector((0, 0, 0.034)), cap_base + Vector((0, 0, 0.046)), 0.030, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
    # Stacked lower transmission/engine oil cooler
    oc_c = cf_cfg["oil_cooler_center_m"]
    oc_s = cf_cfg["oil_cooler_size_m"]
    add_box_bm(bm_rad, V(oc_c), (oc_s[0] * 0.88, oc_s[1] * 0.78, oc_s[2] * 0.88), mat_idx=m["stratos_mech_radiator_core"])
    for s in (1, -1):
        add_box_bm(bm_rad, V([oc_s[0] * 0.46, oc_c[1], oc_c[2]], s), (0.034, oc_s[1], oc_s[2]), mat_idx=m["stratos_mech_billet_alu"])
    objs.append(finalize_bmesh_obj("stratos_mech_radiator", bm_rad, mats, col))

    # 2. Two Animated Spinning 7-Blade Electric Radiator Fans (local origin (0,0,0), spin axis local +Y)
    for s, suf in ((1, "L"), (-1, "R")):
        bm_fan = bmesh.new()
        add_fan_blades_bm(
            bm_fan,
            float(cf_cfg["fan_radius_m"]),
            int(cf_cfg["fan_blade_count"]),
            m["stratos_mech_anodized_black"],
            m["stratos_mech_anodized_orange"],
            m["stratos_mech_fastener_zinc"],
        )
        objs.append(finalize_bmesh_obj(f"stratos_mech_fan_{suf}", bm_fan, mats, col, location=V(cf_cfg["fan_centers_L_m"], s)))

    # 3. Full Coolant Circuit Hard-Lines, Silicone Couplers, Hose Clamps & Rear Expansion Tank
    bm_cool = bmesh.new()
    cool_r = float(HP["plumbing"]["coolant_radius"])
    for s in (1, -1):
        pts = [V(p, s) for p in HP["plumbing"]["coolant"]]
        add_swept_pipe_bm(bm_cool, pts, cool_r, segs=10, mat_idx=m["stratos_mech_billet_alu"])
        # Silicone couplers + stainless T-bolt hose clamps at radiator & engine ends + mid-tunnel union
        for idx_s in (0, 5, len(pts) - 2):
            p_a = pts[idx_s].lerp(pts[idx_s + 1], 0.15)
            p_b = pts[idx_s].lerp(pts[idx_s + 1], 0.65)
            if (p_b - p_a).length > 0.08:
                p_b = p_a + (p_b - p_a).normalized() * 0.075
            add_cylinder_bm(bm_cool, p_a, p_b, cool_r + 0.0045, segs=12, mat_idx=m["stratos_mech_silicone_blue"])
            for frac in (0.18, 0.82):
                pc = p_a.lerp(p_b, frac)
                dv = (p_b - p_a).normalized()
                add_cylinder_bm(bm_cool, pc - dv * 0.005, pc + dv * 0.005, cool_r + 0.0068, segs=12, mat_idx=m["stratos_mech_chrome"])
    # Rear billet aluminum coolant expansion / surge tank mounted to left rear cage rail
    et_c = V(cf_cfg["expansion_tank_center_m"])
    add_cylinder_bm(bm_cool, et_c - Vector((0, 0, 0.095)), et_c + Vector((0, 0, 0.095)), 0.056, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    add_cylinder_bm(bm_cool, et_c + Vector((0, 0, 0.095)), et_c + Vector((0, 0, 0.118)), 0.028, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
    add_swept_pipe_bm(bm_cool, [et_c - Vector((0, 0, 0.095)), V([0.33, 2.28, 1.15]), V([0.26, 2.34, 1.13])], 0.009, segs=8, mat_idx=m["stratos_mech_braided_line"])
    objs.append(finalize_bmesh_obj("stratos_mech_coolant_circuit", bm_cool, mats, col))

    # 4. Forward 47 L FIA Safety Fuel Cell, Billet 12-Bolt Access Plate, Dry-Break Neck, Straps & Braided Lines
    bm_fc = bmesh.new()
    fcc = HP["fuel_cell"]["center"]
    fcs = HP["fuel_cell"]["size"]
    # Powder-coated orange aluminum safety can with protective chamfered upper rim
    add_box_bm(bm_fc, V(fcc), (fcs[0] * 0.96, fcs[1] * 0.94, fcs[2] * 0.94), mat_idx=m["stratos_mech_anodized_orange"])
    add_box_bm(bm_fc, V([0.0, fcc[1], fcc[2] + fcs[2] * 0.48]), (fcs[0] * 0.98, fcs[1] * 0.96, 0.018), mat_idx=m["stratos_mech_billet_alu"])
    # Billet top inspection plate + 12 perimeter bolts + dry-break filler neck
    top_z = fcc[2] + fcs[2] * 0.49
    add_cylinder_bm(bm_fc, V([0.0, fcc[1], top_z]), V([0.0, fcc[1], top_z + 0.014]), 0.105, segs=18, mat_idx=m["stratos_mech_anodized_black"])
    add_cylinder_bm(bm_fc, V([0.0, fcc[1], top_z + 0.014]), V([0.0, fcc[1], top_z + 0.072]), 0.046, 0.044, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    add_cylinder_bm(bm_fc, V([0.0, fcc[1], top_z + 0.072]), V([0.0, fcc[1], top_z + 0.090]), 0.052, segs=16, mat_idx=m["stratos_mech_anodized_red"])
    for k in range(12):
        ang = 2.0 * math.pi * k / 12
        add_hex_bolt_bm(bm_fc, V([math.cos(ang) * 0.088, fcc[1] + math.sin(ang) * 0.088, top_z + 0.014]), Vector((0, 0, 1)), head_r=0.0045, head_h=0.004, mat_idx=m["stratos_mech_fastener_zinc"])
    # Dual steel retention straps with turnbuckle clevises
    for s in (1, -1):
        add_box_bm(bm_fc, V([0.175, fcc[1], fcc[2]], s), (0.036, fcs[1] * 0.99, fcs[2] * 0.99), mat_idx=m["stratos_mech_frame_coat"])
    # Braided AN-8 feed line along frozen plumbing path + billet inline fuel filter & pressure regulator
    f_pts = [V(p) for p in HP["plumbing"]["fuel"]]
    add_swept_pipe_bm(bm_fc, f_pts, float(HP["plumbing"]["fuel_radius"]) * 1.25, segs=8, mat_idx=m["stratos_mech_braided_line"])
    # Inline anodized red fuel filter at mid-tunnel
    add_cylinder_bm(bm_fc, V([0.149, 0.92, 0.553]), V([0.149, 1.07, 0.553]), 0.024, segs=14, mat_idx=m["stratos_mech_anodized_red"])
    # Billet fuel pressure regulator on rear engine firewall side
    add_cylinder_bm(bm_fc, V([0.301, 2.04, 0.92]), V([0.301, 2.04, 0.99]), 0.026, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_mech_fuelcell", bm_fc, mats, col, bevel_w=0.0020))

    return objs


def build_gearbox_and_driveline(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("03_Gearbox_Driveline")
    objs: list[bpy.types.Object] = []
    gc = HP["gearbox"]["center"]
    gs = HP["gearbox"]["size"]
    pc = HP["primary"]["center"]
    ps = HP["primary"]["size"]
    tc = HP["transfer"]["center"]
    ts = HP["transfer"]["size"]
    dc = HP["drive_section"]["dog"]["center"]
    ds = HP["drive_section"]["dog"]["size"]
    fdc = HP["front_diff"]["center"]
    fds = HP["front_diff"]["size"]

    # 1. 6-Speed Heavy-Duty Automatic Gearbox + Ribbed Case + Deep Finned Orange Pan + 12 Pan Bolts
    bm_tr = bmesh.new()
    add_cylinder_bm(bm_tr, V([gc[0], gc[1] - gs[1] * 0.48, gc[2]]), V([gc[0], gc[1] + gs[1] * 0.48, gc[2]]), 0.142, 0.108, segs=20, mat_idx=m["stratos_mech_cast_alu"])
    add_box_bm(bm_tr, V([gc[0], gc[1], gc[2] - 0.02]), (gs[0] * 0.90, gs[1] * 0.86, gs[2] * 0.72), mat_idx=m["stratos_mech_cast_alu"])
    # Cast exterior case strengthening ribs
    for dy in (-0.18, -0.09, 0.0, 0.09, 0.18):
        add_box_bm(bm_tr, V([gc[0], gc[1] + dy, gc[2] + 0.01]), (gs[0] * 0.96, 0.016, gs[2] * 0.65), mat_idx=m["stratos_mech_cast_alu"])
    # Deep finned orange billet transmission oil pan + cooling fins + 12 bolts
    pan_z = gc[2] - gs[2] * 0.45
    add_box_bm(bm_tr, V([gc[0], gc[1], pan_z]), (gs[0] * 0.84, gs[1] * 0.78, 0.052), mat_idx=m["stratos_mech_anodized_orange"])
    add_box_bm(bm_tr, V([gc[0], gc[1], pan_z + 0.026]), (gs[0] * 0.94, gs[1] * 0.86, 0.012), mat_idx=m["stratos_mech_billet_alu"])
    for fx in (-0.09, -0.045, 0.0, 0.045, 0.09):
        add_box_bm(bm_tr, V([gc[0] + fx, gc[1], pan_z - 0.030]), (0.009, gs[1] * 0.72, 0.012), mat_idx=m["stratos_mech_anodized_orange"])
    for sx in (-1, 1):
        for dy in np.linspace(-gs[1] * 0.37, gs[1] * 0.37, 6):
            add_hex_bolt_bm(bm_tr, V([gc[0] + sx * gs[0] * 0.43, gc[1] + float(dy), pan_z + 0.020]), Vector((0, 0, -1)), head_r=0.005, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    # Shift linkage lever + oil cooler AN fittings on left flank
    add_box_bm(bm_tr, V([gc[0] + gs[0] * 0.49, gc[1] - 0.06, gc[2] - 0.02]), (0.014, 0.028, 0.095), mat_idx=m["stratos_mech_billet_alu"])
    for dy_f in (-0.14, 0.08):
        add_cylinder_bm(bm_tr, V([gc[0] + gs[0] * 0.45, gc[1] + dy_f, gc[2] - 0.06]), V([gc[0] + gs[0] * 0.56, gc[1] + dy_f, gc[2] - 0.06]), 0.012, segs=8, mat_idx=m["stratos_mech_anodized_red"])
    objs.append(finalize_bmesh_obj("stratos_mech_transmission", bm_tr, mats, col, bevel_w=0.0020))

    # 2. Vertical Primary Drop-Gear Box (Machined Split Case + Perimeter Socket Fasteners)
    bm_pr = bmesh.new()
    add_box_bm(bm_pr, V(pc), (ps[0] * 0.88, ps[1] * 0.86, ps[2] * 0.88), mat_idx=m["stratos_mech_billet_alu"])
    # Split-case perimeter flange + horizontal cooling ribs + 12 perimeter bolts
    add_box_bm(bm_pr, V(pc), (ps[0] * 0.96, 0.026, ps[2] * 0.94), mat_idx=m["stratos_mech_cast_alu"])
    for dz in (-0.22, -0.11, 0.0, 0.11, 0.22):
        add_box_bm(bm_pr, V([pc[0], pc[1], pc[2] + dz]), (ps[0] * 0.92, ps[1] * 0.92, 0.014), mat_idx=m["stratos_mech_billet_alu"])
    for sx in (-1, 1):
        for dz in np.linspace(-ps[2] * 0.40, ps[2] * 0.40, 6):
            add_hex_bolt_bm(bm_pr, V([pc[0] + sx * ps[0] * 0.44, pc[1] - 0.013, pc[2] + float(dz)]), Vector((0, -1, 0)), head_r=0.0055, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_primary_drop", bm_pr, mats, col))

    # 3. Frozen-Envelope Split-Case 2WD/4WD Transfer Case (16-Bolt Collared Perimeter, Saddle & Dog Clutch!)
    bm_tc = bmesh.new()
    # Contoured dual-lobe split housing (input right-of-center + idler + negative-X output)
    add_box_bm(bm_tc, V(tc), (ts[0] * 0.92, ts[1] * 0.88, ts[2] * 0.86), mat_idx=m["stratos_mech_billet_alu"])
    # Bearing carrier boss domes on fore & aft covers (3 gear axes: input, idler, output!)
    for gx in (0.155, -0.031, -0.217):
        add_cylinder_bm(bm_tc, V([gx, tc[1] - ts[1] * 0.52, tc[2]]), V([gx, tc[1] + ts[1] * 0.52, tc[2]]), 0.072, segs=16, mat_idx=m["stratos_mech_cast_alu"])
    # Collared perimeter flange rails (upper/lower idler rails + X- output-end 6-bolt rail = 16 bolts!)
    add_box_bm(bm_tc, V([tc[0], tc[1], tc[2] + ts[2] * 0.47]), (ts[0] * 0.96, ts[1] * 0.44, 0.026), mat_idx=m["stratos_mech_billet_alu"])
    add_box_bm(bm_tc, V([tc[0], tc[1], tc[2] - ts[2] * 0.47]), (ts[0] * 0.96, ts[1] * 0.44, 0.026), mat_idx=m["stratos_mech_billet_alu"])
    add_box_bm(bm_tc, V([tc[0] - ts[0] * 0.49, tc[1], tc[2]]), (0.026, ts[1] * 0.44, ts[2] * 0.96), mat_idx=m["stratos_mech_billet_alu"])
    # 5 upper + 5 lower + 6 output-end = 16 visible M6 collared hex bolts!
    for gx in np.linspace(tc[0] - 0.22, tc[0] + 0.22, 5):
        add_hex_bolt_bm(bm_tc, V([float(gx), tc[1] - ts[1] * 0.22, tc[2] + ts[2] * 0.47]), Vector((0, -1, 0)), head_r=0.006, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
        add_hex_bolt_bm(bm_tc, V([float(gx), tc[1] - ts[1] * 0.22, tc[2] - ts[2] * 0.47]), Vector((0, -1, 0)), head_r=0.006, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
    for gz in np.linspace(tc[2] - 0.10, tc[2] + 0.10, 6):
        add_hex_bolt_bm(bm_tc, V([tc[0] - ts[0] * 0.49, tc[1] - ts[1] * 0.22, float(gz)]), Vector((0, -1, 0)), head_r=0.006, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
    # Stepped lower saddle cradle & billet orange selectable 2WD/4WD dog-clutch actuator housing
    add_box_bm(bm_tc, V([-0.19, tc[1], tc[2] - ts[2] * 0.56]), (0.16, ts[1] * 0.95, 0.024), mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_tc, V([dc[0], dc[1] - ds[1] * 0.52, dc[2]]), V([dc[0], dc[1] + ds[1] * 0.52, dc[2]]), 0.064, segs=18, mat_idx=m["stratos_mech_anodized_orange"])
    add_cylinder_bm(bm_tc, V([dc[0] - 0.06, dc[1], dc[2] + 0.068]), V([dc[0] + 0.02, dc[1], dc[2] + 0.068]), 0.024, segs=12, mat_idx=m["stratos_mech_anodized_black"])
    # Front & rear machined output companion flanges
    add_cylinder_bm(bm_tc, V(HP["front_output"]), V(HP["front_output"]) + Vector((0, -0.032, 0)), 0.056, segs=16, mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_tc, V(HP["rear_output"]), V(HP["rear_output"]) + Vector((0, 0.032, 0)), 0.058, segs=16, mat_idx=m["stratos_mech_steel_dark"])
    objs.append(finalize_bmesh_obj("stratos_mech_transfercase", bm_tc, mats, col, bevel_w=0.0018))

    # 4. Front Torsen/LSD Differential (Finned Cast Case, Orange Billet Cover, 8 Bolts, Stub Flanges)
    bm_fd = bmesh.new()
    add_box_bm(bm_fd, V(fdc), (fds[0] * 0.88, fds[1] * 0.82, fds[2] * 0.86), mat_idx=m["stratos_mech_cast_alu"])
    add_cylinder_bm(bm_fd, V([fdc[0] - 0.165, fdc[1], fdc[2]]), V([fdc[0] + 0.165, fdc[1], fdc[2]]), 0.066, segs=18, mat_idx=m["stratos_mech_cast_alu"])
    # Forward orange billet diff cover + 8 perimeter bolts
    add_cylinder_bm(bm_fd, V([fdc[0], fdc[1] - fds[1] * 0.40, fdc[2]]), V([fdc[0], fdc[1] - fds[1] * 0.50, fdc[2]]), 0.105, 0.088, segs=16, mat_idx=m["stratos_mech_anodized_orange"])
    for k in range(8):
        ang = 2.0 * math.pi * k / 8
        add_hex_bolt_bm(bm_fd, V([fdc[0] + math.cos(ang) * 0.094, fdc[1] - fds[1] * 0.46, fdc[2] + math.sin(ang) * 0.094]), Vector((0, -1, 0)), head_r=0.005, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    # Output CV flange cups on L & R sides + aft pinion snout
    for s in (1, -1):
        add_cylinder_bm(bm_fd, V([fdc[0] + s * 0.165, fdc[1], fdc[2]]), V([fdc[0] + s * 0.195, fdc[1], fdc[2]]), 0.052, segs=14, mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_fd, V([fdc[0], fdc[1] + fds[1] * 0.40, fdc[2]]), V([fdc[0], fdc[1] + fds[1] * 0.62, fdc[2]]), 0.048, 0.038, segs=14, mat_idx=m["stratos_mech_steel_dark"])
    objs.append(finalize_bmesh_obj("stratos_mech_diff_F", bm_fd, mats, col))

    # 5. Front Prop Shaft: Static Center Carrier Bearing Bracket (`flexbody`) + Spinning Shaft (`prop`)
    p_fo = V(HP["front_output"])
    p_fd = V([fdc[0], fdc[1] + fds[1] * 0.62, fdc[2]])
    p_mid = (p_fo + p_fd) * 0.5
    bm_df_static = bmesh.new()
    # Tunnel center carrier bearing pillow-block housing & frame mount
    add_hollow_tube_bm(bm_df_static, p_mid - Vector((0, 0.025, 0)), p_mid + Vector((0, 0.025, 0)), 0.056, 0.036, segs=16, mat_idx=m["stratos_mech_anodized_black"])
    add_box_bm(bm_df_static, p_mid + Vector((0, 0, -0.068)), (0.14, 0.055, 0.022), mat_idx=m["stratos_mech_frame_coat"])
    for sx in (-0.052, 0.052):
        add_hex_bolt_bm(bm_df_static, p_mid + Vector((sx, 0, -0.057)), Vector((0, 0, 1)), head_r=0.006, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_driveshaft_F", bm_df_static, mats, col))

    # Animated spinning front chromoly prop shaft (local space along local Y, origin at p_mid!)
    bm_df_spin = bmesh.new()
    shaft_len = (p_fo - p_fd).length
    hl = shaft_len * 0.5
    add_cylinder_bm(bm_df_spin, Vector((0, -hl + 0.05, 0)), Vector((0, hl - 0.05, 0)), 0.031, segs=14, mat_idx=m["stratos_mech_steel_dark"])
    # Machined orange balance collars + U-joint yokes + 4 yoke bolts at each end (makes spin visually obvious!)
    for sy in (-1, 1):
        add_cylinder_bm(bm_df_spin, Vector((0, sy * (hl - 0.08), 0)), Vector((0, sy * hl, 0)), 0.048, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        add_box_bm(bm_df_spin, Vector((0, sy * (hl - 0.045), 0)), (0.096, 0.036, 0.034), mat_idx=m["stratos_mech_billet_alu"])
        for k in range(4):
            ang = k * math.pi * 0.5 + math.pi * 0.25
            add_hex_bolt_bm(bm_df_spin, Vector((math.cos(ang) * 0.038, sy * (hl - 0.002), math.sin(ang) * 0.038)), Vector((0, sy, 0)), head_r=0.0045, head_h=0.004, mat_idx=m["stratos_mech_fastener_zinc"])
    # Export axis-aligned along local +Y in DAE (exact 2.35 deg yaw / 0.56 deg pitch applied via JBeam baseRotation!)
    objs.append(finalize_bmesh_obj("stratos_mech_driveshaft_F_spin", bm_df_spin, mats, col, location=p_mid, rotation_euler=(0.0, 0.0, 0.0)))

    # 6. Rear Heavy-Duty Slip-Yoke CV Driveshaft (650 mm articulating flexbody with convoluted CV boots!)
    bm_dr = bmesh.new()
    p_ro = V(HP["rear_output"])
    p_pin = V(HP["pinion"])
    # Main thick-wall chromoly tube + splined orange slip-yoke collar
    add_cylinder_bm(bm_dr, p_ro.lerp(p_pin, 0.16), p_ro.lerp(p_pin, 0.84), 0.038, segs=16, mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_dr, p_ro.lerp(p_pin, 0.42), p_ro.lerp(p_pin, 0.58), 0.048, segs=16, mat_idx=m["stratos_mech_anodized_orange"])
    # High-angle 40-deg convoluted neoprene CV boots & 6-bolt flanges at transfer output and rear pinion
    add_convoluted_boot_bm(bm_dr, p_ro.lerp(p_pin, 0.04), p_ro.lerp(p_pin, 0.22), 0.062, 0.040, ribs=4, rib_depth=0.008, segs=16, mat_idx=m["stratos_mech_rubber"], clamp_mat_idx=m["stratos_mech_chrome"])
    add_convoluted_boot_bm(bm_dr, p_pin.lerp(p_ro, 0.04), p_pin.lerp(p_ro, 0.22), 0.062, 0.040, ribs=4, rib_depth=0.008, segs=16, mat_idx=m["stratos_mech_rubber"], clamp_mat_idx=m["stratos_mech_chrome"])
    add_cylinder_bm(bm_dr, p_ro, p_ro.lerp(p_pin, 0.045), 0.064, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    add_cylinder_bm(bm_dr, p_pin, p_pin.lerp(p_ro, 0.045), 0.064, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    objs.append(finalize_bmesh_obj("stratos_mech_driveshaft_R", bm_dr, mats, col))

    # 7. Front 300M Long-Travel CV Halfshafts (FL/FR) with 6-Rib Plunging & Bell CV Boots + Clamps
    cv_in_l = HP["front"]["cv_inner"]
    cv_out_l = HP["front"]["cv_outer"]
    for s, suf in ((1, "L"), (-1, "R")):
        bm_hs = bmesh.new()
        p_in = V(cv_in_l, s)
        p_out = V(cv_out_l, s)
        add_cylinder_bm(bm_hs, p_in.lerp(p_out, 0.14), p_in.lerp(p_out, 0.86), 0.020, segs=14, mat_idx=m["stratos_mech_steel_dark"])
        # Inner plunging tripod/CV housing + convoluted boot
        add_cylinder_bm(bm_hs, p_in, p_in.lerp(p_out, 0.08), 0.054, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        add_convoluted_boot_bm(bm_hs, p_in.lerp(p_out, 0.07), p_in.lerp(p_out, 0.27), 0.052, 0.024, ribs=5, rib_depth=0.007, segs=14, mat_idx=m["stratos_mech_rubber"], clamp_mat_idx=m["stratos_mech_chrome"])
        # Outer Rzeppa bell CV housing + convoluted boot
        add_cylinder_bm(bm_hs, p_out, p_out.lerp(p_in, 0.08), 0.056, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        add_convoluted_boot_bm(bm_hs, p_out.lerp(p_in, 0.07), p_out.lerp(p_in, 0.27), 0.054, 0.024, ribs=5, rib_depth=0.007, segs=14, mat_idx=m["stratos_mech_rubber"], clamp_mat_idx=m["stratos_mech_chrome"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_halfshaft_F{suf}", bm_hs, mats, col))

    return objs


def build_suspension_and_travel_limits(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("04_Suspension_TravelLimits")
    objs: list[bpy.types.Object] = []
    ft = HP["front"]
    rt = HP["rear"]
    ub_l = [ft["upperBall"][0], ft["upperBall"][1] + CASTER_DY, ft["upperBall"][2]]

    # 1. Front Double Wishbones, Hubs, Tie Rods, Coilovers, 5-Tube Bypasses, Air-Bumps, Limit Straps
    for s, suf in ((1, "L"), (-1, "R")):
        # Boxed/tubular Front Lower A-Arm + Shock/Bypass Double-Shear Clevises + Lower Limit-Strap Clevis
        bm_la = bmesh.new()
        p_la, p_lb, p_lball = V(ft["lowerA"], s), V(ft["lowerB"], s), V(ft["lowerBall"], s)
        add_swept_pipe_bm(bm_la, [p_la, p_lball, p_lb], 0.034, segs=12, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_la, p_la, p_lb, 0.024, segs=10, mat_idx=m["stratos_mech_billet_alu"])
        # Welded center reinforcement web plate + dimple gusset
        p_web_mid = (p_la + p_lb) * 0.5
        add_oriented_box_bm(bm_la, p_web_mid.lerp(p_lball, 0.12), p_web_mid.lerp(p_lball, 0.85), width=0.19, thickness=0.026, mat_idx=m["stratos_mech_cast_alu"])
        # Uniball cup at outer ball joint + pivot sleeves at inner mounts
        add_cylinder_bm(bm_la, p_lball - Vector((0, 0, 0.032)), p_lball + Vector((0, 0, 0.032)), 0.044, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        for p_piv in (p_la, p_lb):
            add_cylinder_bm(bm_la, p_piv - Vector((0, 0.036, 0)), p_piv + Vector((0, 0.036, 0)), 0.034, segs=12, mat_idx=m["stratos_mech_steel_dark"])
        # Double-shear shock & bypass tabs on lower arm
        for off_y in SH_OFF:
            sf = V([ft["shockFoot"][0], ft["shockFoot"][1] + off_y, ft["shockFoot"][2]], s)
            for dx_t in (-0.028, 0.028):
                add_box_bm(bm_la, sf + Vector((dx_t, 0, 0.015)), (0.008, 0.052, 0.068), mat_idx=m["stratos_mech_steel_dark"])
            add_hex_bolt_bm(bm_la, sf + Vector((s * 0.032, 0, 0.018)), Vector((s, 0, 0)), head_r=0.008, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        # Lower limit-strap clevis bracket & Grade-8 bolt
        ls_f = KIN["travel_limits"]["front_limit_strap"]
        la_root = V([ft["lowerA"][i] + ls_f["lower_arm_t"] * (ft["lowerBall"][i] - ft["lowerA"][i]) for i in range(3)], s)
        lp_f = V(ls_f["lower_pin_L"], s)
        add_oriented_box_bm(bm_la, la_root, lp_f, width=0.044, thickness=0.020, mat_idx=m["stratos_mech_anodized_orange"])
        add_hex_bolt_bm(bm_la, lp_f + Vector((0, -0.014, 0)), Vector((0, -1, 0)), head_r=0.0075, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_lowerarm_F{suf}", bm_la, mats, col))

        # Front Bowed Upper A-Arm (routes cleanly around Y=-0.081 coilover & Y=+0.084 5-tube bypass!) + Uniball Cup + Striker Pad
        bm_ua = bmesh.new()
        p_ua, p_ub, p_uball = V(ft["upperA"], s), V(ft["upperB"], s), V(ub_l, s)
        fore_bow = [
            p_ua,
            V([0.52, -0.215, 0.635], s),
            V([0.70, -0.185, 0.625], s),
            V([0.82, -0.075, 0.618], s),
            p_uball,
        ]
        aft_bow = [
            p_ub,
            V([0.50, 0.215, 0.635], s),
            V([0.68, 0.205, 0.626], s),
            V([0.79, 0.115, 0.619], s),
            p_uball,
        ]
        add_swept_pipe_bm(bm_ua, fore_bow, 0.022, segs=12, mat_idx=m["stratos_mech_billet_alu"])
        add_swept_pipe_bm(bm_ua, aft_bow, 0.022, segs=12, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_ua, p_uball - Vector((0, 0, 0.026)), p_uball + Vector((0, 0, 0.026)), 0.038, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        for p_piv in (p_ua, p_ub):
            add_cylinder_bm(bm_ua, p_piv - Vector((0, 0.032, 0)), p_piv + Vector((0, 0.032, 0)), 0.028, segs=12, mat_idx=m["stratos_mech_steel_dark"])
        # Hardened striker pad directly beneath front air-bump shaft (seated solidly on aft bowed leg!)
        st_f = KIN["travel_limits"]["bump_strikers"]["front"]
        add_box_bm(bm_ua, V(st_f["center_L"], s), tuple(st_f["size_m"]), mat_idx=m["stratos_mech_anodized_orange"])
        add_box_bm(bm_ua, V([st_f["center_L"][0], st_f["center_L"][1], st_f["center_L"][2] + 0.007], s), (st_f["size_m"][0] * 0.85, st_f["size_m"][1] * 0.85, 0.005), mat_idx=m["stratos_mech_chrome"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_upperarm_F{suf}", bm_ua, mats, col))

        # Forged CNC Billet Front Knuckle / Upright (NO rotor baked here; rotor spins separately!)
        bm_hub = bmesh.new()
        p_mid = V([0.925, 0.0, WHEEL_Z], s)
        add_cylinder_bm(bm_hub, p_lball, p_uball, 0.034, segs=14, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_hub, p_lball, p_mid, 0.032, segs=12, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_hub, p_uball, p_mid, 0.032, segs=12, mat_idx=m["stratos_mech_billet_alu"])
        # Central spindle / wheel-bearing snout housing
        add_cylinder_bm(bm_hub, V([0.895, 0.0, WHEEL_Z], s), V([0.960, 0.0, WHEEL_Z], s), 0.072, 0.062, segs=16, mat_idx=m["stratos_mech_steel_dark"])
        # Steering arm extending aft to outer tie-rod Heim
        p_tro = V(PF["steering"]["tie_rod_outer_L"], s)
        add_oriented_box_bm(bm_hub, p_mid + Vector((0, 0.02, -0.045)), p_tro, width=0.028, thickness=0.024, mat_idx=m["stratos_mech_billet_alu"])
        add_hex_bolt_bm(bm_hub, p_tro + Vector((0, 0, 0.016)), Vector((0, 0, 1)), head_r=0.008, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_hub_F{suf}", bm_hub, mats, col))

        # Hex-Machined 7075 Tie Rod + Heim Rod Ends + Jam Nuts
        bm_tr = bmesh.new()
        p_tri = V(PF["steering"]["rack_inner_L"], s)
        add_cylinder_bm(bm_tr, p_tri.lerp(p_tro, 0.08), p_tri.lerp(p_tro, 0.92), 0.015, segs=6, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_tr, p_tri, p_tri.lerp(p_tro, 0.09), 0.020, segs=10, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_tr, p_tro, p_tro.lerp(p_tri, 0.09), 0.020, segs=10, mat_idx=m["stratos_mech_anodized_orange"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_tierod_F{suf}", bm_tr, mats, col))

        # Front 3.0" Dual-Rate Coilover (Threaded Body + Helper/Main Coils + Crossover Ring + Reservoir)
        bm_cf = bmesh.new()
        p_bot = V([ft["shockFoot"][0], ft["shockFoot"][1] + SH_OFF[0], ft["shockFoot"][2]], s)
        p_top = V([ft["shockTop"][0], ft["shockTop"][1] + SH_OFF[0], ft["shockTop"][2] - 0.026], s)
        # Hard-chrome piston shaft & anodized threaded body
        add_cylinder_bm(bm_cf, p_bot, p_bot.lerp(p_top, 0.55), 0.016, segs=12, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_cf, p_bot.lerp(p_top, 0.44), p_top, 0.040, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        # Top/bottom billet clevis eyelets + preload collar + dual-rate crossover slider ring
        add_cylinder_bm(bm_cf, p_top - Vector((0.024, 0, 0)), p_top + Vector((0.024, 0, 0)), 0.028, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_cf, p_bot - Vector((0.024, 0, 0)), p_bot + Vector((0.024, 0, 0)), 0.026, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_cf, p_bot.lerp(p_top, 0.87), p_bot.lerp(p_top, 0.91), 0.068, segs=16, mat_idx=m["stratos_mech_anodized_black"])
        add_cylinder_bm(bm_cf, p_bot.lerp(p_top, 0.62), p_bot.lerp(p_top, 0.66), 0.066, segs=16, mat_idx=m["stratos_mech_anodized_red"])
        add_cylinder_bm(bm_cf, p_bot.lerp(p_top, 0.14), p_bot.lerp(p_top, 0.17), 0.068, segs=16, mat_idx=m["stratos_mech_anodized_black"])
        # Lower main spring (orange, 8 turns) + upper helper spring (dark steel, 4 turns)
        add_coil_spring_bm(bm_cf, p_bot.lerp(p_top, 0.17), p_bot.lerp(p_top, 0.62), 0.060, 0.0095, turns=7.5, mat_idx=m["stratos_mech_anodized_orange"], handedness=s)
        add_coil_spring_bm(bm_cf, p_bot.lerp(p_top, 0.66), p_bot.lerp(p_top, 0.87), 0.060, 0.0085, turns=4.0, mat_idx=m["stratos_mech_steel_dark"], handedness=s)
        # Remote finned piggyback nitrogen reservoir mounted aft-inboard of top cap
        res_b = p_bot.lerp(p_top, 0.68) + Vector((-s * 0.068, -0.042, 0))
        res_t = p_bot.lerp(p_top, 0.96) + Vector((-s * 0.068, -0.042, 0))
        add_cylinder_bm(bm_cf, res_b, res_t, 0.028, segs=14, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_cf, res_t, res_t + Vector((0, 0, 0.016)), 0.030, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        add_swept_pipe_bm(bm_cf, [p_top + Vector((-s * 0.03, -0.01, -0.02)), res_t + Vector((0, 0, -0.01))], 0.007, segs=8, mat_idx=m["stratos_mech_braided_line"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_coilover_F{suf}", bm_cf, mats, col))

        # Front 3.5" 5-Tube External Bypass Shock (3 Compression + 2 Rebound Red Tubes + Clickers!)
        bm_bf = bmesh.new()
        p_bot = V([ft["shockFoot"][0], ft["shockFoot"][1] + SH_OFF[1], ft["shockFoot"][2]], s)
        p_top = V([ft["shockTop"][0], ft["shockTop"][1] + SH_OFF[1], ft["shockTop"][2] - 0.026], s)
        add_cylinder_bm(bm_bf, p_bot, p_bot.lerp(p_top, 0.54), 0.017, segs=12, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_bf, p_bot.lerp(p_top, 0.42), p_top, 0.045, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_bf, p_top - Vector((0.024, 0, 0)), p_top + Vector((0.024, 0, 0)), 0.028, segs=12, mat_idx=m["stratos_mech_anodized_red"])
        add_cylinder_bm(bm_bf, p_bot - Vector((0.024, 0, 0)), p_bot + Vector((0.024, 0, 0)), 0.026, segs=12, mat_idx=m["stratos_mech_anodized_red"])
        # 5 External Red Anodized Bypass Tubes arranged cleanly around outboard/aft arc (clear of coilover!)
        tube_angles_deg = (-48, -18, 12, 42, 72)
        for ti, deg in enumerate(tube_angles_deg):
            a = math.radians(deg)
            off_v = Vector((s * math.cos(a) * 0.056, math.sin(a) * 0.056, 0.0))
            t0 = p_bot.lerp(p_top, 0.45 + 0.02 * (ti % 2)) + off_v
            t1 = p_bot.lerp(p_top, 0.94 - 0.03 * (ti % 3)) + off_v
            add_cylinder_bm(bm_bf, t0, t1, 0.0095, segs=10, mat_idx=m["stratos_mech_anodized_red"])
            # Clicker adjuster hex cap at top of each bypass tube
            add_hex_bolt_bm(bm_bf, t1, Vector((0, 0, 1)), head_r=0.008, head_h=0.012, mat_idx=m["stratos_mech_billet_alu"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_bypass_F{suf}", bm_bf, mats, col))

        # Front 2.5" Hydraulic Air-Bump (Finned Orange Nitrogen Canister + Pinch Clamp + Chrome Shaft + Delrin Pad)
        bm_abf = bmesh.new()
        bs_f = PF["bump_stops"]["front"]
        p_can_b = V([bs_f["x_m"], bs_f["y_m"], bs_f["z_bottom_m"]], s)
        p_can_t = V([bs_f["x_m"], bs_f["y_m"], bs_f["z_top_m"]], s)
        add_cylinder_bm(bm_abf, p_can_b, p_can_t, bs_f["canister_radius_m"], segs=16, mat_idx=m["stratos_mech_anodized_orange"])
        # Pinch-clamp frame mount collar + mounting bracket to main longeron + 2 clamp bolts
        p_cl = V([bs_f["x_m"], bs_f["y_m"], bs_f["bracket_z_m"]], s)
        add_cylinder_bm(bm_abf, p_cl - Vector((0, 0, 0.024)), p_cl + Vector((0, 0, 0.024)), bs_f["canister_radius_m"] + 0.009, segs=16, mat_idx=m["stratos_mech_frame_coat"])
        add_oriented_box_bm(bm_abf, V([bs_f["bracket_rail_x_m"], bs_f["y_m"], bs_f["bracket_z_m"]], s), p_cl, width=0.052, thickness=0.042, mat_idx=m["stratos_mech_frame_coat"])
        add_hex_bolt_bm(bm_abf, p_cl + Vector((0, 0.040, 0.010)), Vector((0, 1, 0)), head_r=0.0055, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
        # Hard-chrome shaft & Delrin strike pad
        p_sh_b = p_can_b - Vector((0, 0, bs_f["shaft_length_m"]))
        add_cylinder_bm(bm_abf, p_sh_b + Vector((0, 0, 0.016)), p_can_b, bs_f["shaft_radius_m"], segs=14, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_abf, p_sh_b, p_sh_b + Vector((0, 0, 0.018)), bs_f["shaft_radius_m"] * 1.35, segs=14, mat_idx=m["stratos_mech_anodized_black"])
        add_cylinder_bm(bm_abf, p_can_t, p_can_t + Vector((0, 0, 0.016)), 0.012, segs=10, mat_idx=m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_airbump_F{suf}", bm_abf, mats, col))

        # Front Quad-Wrap Nylon Webbing Limit Strap + Stitched Steel Eyelets (continuous seat into eyelets!)
        bm_lsf = bmesh.new()
        ls_f = KIN["travel_limits"]["front_limit_strap"]
        p_up = V(ls_f["upper_pin_L"], s)
        p_lo = V(ls_f["lower_pin_L"], s)
        add_oriented_box_bm(bm_lsf, p_up.lerp(p_lo, 0.01), p_up.lerp(p_lo, 0.99), width=ls_f["strap_width_m"], thickness=ls_f["strap_thickness_m"] * 1.25, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_mech_webbing"])
        for p_end in (p_up, p_lo):
            add_cylinder_bm(bm_lsf, p_end - Vector((0, 0.012, 0)), p_end + Vector((0, 0.012, 0)), 0.022, segs=12, mat_idx=m["stratos_mech_steel_dark"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_limitstrap_F{suf}", bm_lsf, mats, col))

    # 2. Rear-Steer Billet Rack & Pinion Housing + Pinion Tower + Intermediate Steering Shaft + Pedestals + Boots
    bm_rack = bmesh.new()
    rc_p = PF["steering"]["rack_center"]
    add_cylinder_bm(bm_rack, V([-0.33, rc_p[1], rc_p[2]]), V([0.33, rc_p[1], rc_p[2]]), 0.028, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    # Finned center rack clamp & orange billet pinion gearbox tower
    add_box_bm(bm_rack, V([PF["steering"]["pinion_x_m"], rc_p[1], rc_p[2] + 0.030]), (0.064, 0.068, 0.078), mat_idx=m["stratos_mech_anodized_orange"])
    # Intermediate steering shaft & U-joint heading from pinion toward cockpit steering column
    p_pin_top = V([PF["steering"]["pinion_x_m"], rc_p[1], rc_p[2] + 0.068])
    p_col_fw = V([0.38, 0.72, 0.92])
    add_cylinder_bm(bm_rack, p_pin_top, p_pin_top.lerp(p_col_fw, 0.14), 0.020, segs=10, mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_rack, p_pin_top.lerp(p_col_fw, 0.12), p_col_fw, 0.013, segs=10, mat_idx=m["stratos_mech_steel_dark"])
    # Left/right convoluted rack boots, chassis pedestals & lateral brace tubes
    for s in (1, -1):
        add_convoluted_boot_bm(bm_rack, V([0.21, rc_p[1], rc_p[2]], s), V([0.34, rc_p[1], rc_p[2]], s), 0.032, 0.020, ribs=4, rib_depth=0.005, segs=14, mat_idx=m["stratos_mech_rubber"], clamp_mat_idx=m["stratos_mech_chrome"])
        ped_x = float(PF["steering"]["pedestal_x_m"])
        ped_z0 = float(PF["steering"]["pedestal_z_base_m"])
        add_box_bm(bm_rack, V([ped_x, rc_p[1], 0.5 * (ped_z0 + rc_p[2])], s), (0.044, 0.052, rc_p[2] - ped_z0), mat_idx=m["stratos_mech_frame_coat"])
        add_cylinder_bm(bm_rack, V([ped_x, rc_p[1], rc_p[2] - 0.02], s), V(PF["steering"]["brace_rail_target_L"], s), float(PF["steering"]["brace_radius_m"]), segs=10, mat_idx=m["stratos_mech_frame_coat"])
    objs.append(finalize_bmesh_obj("stratos_mech_rack_body", bm_rack, mats, col))

    # 3. Fabricated Diamond-Truss 10" Rear Live Axle Housing (NO rotors baked here!)
    bm_ax = bmesh.new()
    # Main seamless chromoly axle tube
    add_cylinder_bm(bm_ax, V([-0.94, WB, WHEEL_Z]), V([0.94, WB, WHEEL_Z]), 0.068, segs=18, mat_idx=m["stratos_mech_steel_dark"])
    # Welded boxed diamond truss top & bottom gussets spanning left-to-right
    for s in (1, -1):
        add_oriented_box_bm(bm_ax, V([0.16, WB, WHEEL_Z + 0.145], s), V([0.82, WB, WHEEL_Z + 0.062], s), width=0.088, thickness=0.032, mat_idx=m["stratos_mech_frame_coat"])
        add_oriented_box_bm(bm_ax, V([0.16, WB, WHEEL_Z - 0.135], s), V([0.82, WB, WHEEL_Z - 0.062], s), width=0.072, thickness=0.026, mat_idx=m["stratos_mech_frame_coat"])
        # Upper-link axle truss towers & lower trailing-arm double-shear pockets
        add_oriented_box_bm(bm_ax, V([0.259, WB, WHEEL_Z + 0.04], s), V(rt["upperAxle"], s), width=0.068, thickness=0.054, mat_idx=m["stratos_mech_frame_coat"])
        add_box_bm(bm_ax, V(rt["lowerAxle"], s), (0.092, 0.11, 0.095), mat_idx=m["stratos_mech_frame_coat"])
        # Hardened rear air-bump striker pad on top of axle tube
        st_r = KIN["travel_limits"]["bump_strikers"]["rear"]
        add_box_bm(bm_ax, V(st_r["center_L"], s), tuple(st_r["size_m"]), mat_idx=m["stratos_mech_anodized_orange"])
        add_box_bm(bm_ax, V([st_r["center_L"][0], st_r["center_L"][1], st_r["center_L"][2] + 0.007], s), (st_r["size_m"][0] * 0.85, st_r["size_m"][1] * 0.85, 0.005), mat_idx=m["stratos_mech_chrome"])
        # Forged axle-end hub snouts
        add_cylinder_bm(bm_ax, V([0.89, WB, WHEEL_Z], s), V([0.96, WB, WHEEL_Z], s), 0.074, 0.064, segs=16, mat_idx=m["stratos_mech_billet_alu"])
    # Center fabricated 10" pumpkin + pinion snout + finned orange billet rear diff cover + 12 bolts
    add_cylinder_bm(bm_ax, V([0.0, WB - 0.185, WHEEL_Z]), V([0.0, WB + 0.115, WHEEL_Z]), 0.164, 0.156, segs=20, mat_idx=m["stratos_mech_steel_dark"])
    add_cylinder_bm(bm_ax, V([0.0, WB + 0.115, WHEEL_Z]), V([0.0, WB + 0.155, WHEEL_Z]), 0.148, 0.125, segs=18, mat_idx=m["stratos_mech_anodized_orange"])
    for fz in (-0.06, -0.02, 0.02, 0.06):
        add_box_bm(bm_ax, V([0.0, WB + 0.158, WHEEL_Z + fz]), (0.20, 0.014, 0.012), mat_idx=m["stratos_mech_anodized_orange"])
    for k in range(12):
        ang = 2.0 * math.pi * k / 12
        add_hex_bolt_bm(bm_ax, V([math.cos(ang) * 0.136, WB + 0.125, WHEEL_Z + math.sin(ang) * 0.136]), Vector((0, 1, 0)), head_r=0.006, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_axle_R", bm_ax, mats, col))

    # 4. Rear Trailing Arms, Upper Links, Coilovers, 5-Tube Bypasses, Air-Bumps, Limit Straps
    for s, suf in ((1, "L"), (-1, "R")):
        # Boxed Trophy-Truck Trailing Arm + Shock Pocket + Lower Limit-Strap Clevis
        bm_ta = bmesh.new()
        p_lf, p_la = V(rt["lowerFrame"], s), V(rt["lowerAxle"], s)
        add_oriented_box_bm(bm_ta, p_lf, p_la, width=0.088, thickness=0.115, mat_idx=m["stratos_mech_billet_alu"])
        # Dimple-die recessed weight-reduction plates along outer side of trailing arm
        for frac in (0.22, 0.40, 0.58, 0.76):
            dp = p_lf.lerp(p_la, frac)
            add_cylinder_bm(bm_ta, dp + Vector((s * 0.040, 0, 0)), dp + Vector((s * 0.048, 0, 0)), 0.032, 0.026, segs=12, mat_idx=m["stratos_mech_anodized_black"])
        # Forward Heim pivot joint + lower limit-strap clevis
        add_cylinder_bm(bm_ta, p_lf - Vector((0.048, 0, 0)), p_lf + Vector((0.048, 0, 0)), 0.044, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
        ls_r = KIN["travel_limits"]["rear_limit_strap"]
        ta_root = V([rt["lowerFrame"][i] + ls_r["trailing_arm_t"] * (rt["lowerAxle"][i] - rt["lowerFrame"][i]) for i in range(3)], s)
        add_oriented_box_bm(bm_ta, ta_root, V(ls_r["lower_pin_L"], s), width=0.048, thickness=0.024, mat_idx=m["stratos_mech_anodized_orange"])
        add_hex_bolt_bm(bm_ta, V(ls_r["lower_pin_L"], s) + Vector((s * 0.026, 0, 0)), Vector((s, 0, 0)), head_r=0.008, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_trailingarm_R{suf}", bm_ta, mats, col))

        # Heavy-Duty Chromoly Rear Upper Link + Heim Joints (tube seated solidly into both Heim collars!)
        bm_ul = bmesh.new()
        p_uf, p_ua = V(rt["upperFrame"], s), V(rt["upperAxle"], s)
        add_cylinder_bm(bm_ul, p_uf.lerp(p_ua, 0.018), p_uf.lerp(p_ua, 0.982), 0.030, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        for p_end in (p_uf, p_ua):
            add_cylinder_bm(bm_ul, p_end - Vector((0.036, 0, 0)), p_end + Vector((0.036, 0, 0)), 0.034, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_upperlink_R{suf}", bm_ul, mats, col))

        # Rear 3.0" Dual-Rate Coilover
        bm_cr = bmesh.new()
        p_bot = V([rt["shockFoot"][0], rt["shockFoot"][1] + SH_OFF[0], rt["shockFoot"][2]], s)
        p_top = V([rt["shockTop"][0], rt["shockTop"][1] + SH_OFF[0], rt["shockTop"][2] - 0.028], s)
        add_cylinder_bm(bm_cr, p_bot, p_bot.lerp(p_top, 0.55), 0.018, segs=12, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_cr, p_bot.lerp(p_top, 0.44), p_top, 0.044, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_cr, p_top - Vector((0.026, 0, 0)), p_top + Vector((0.026, 0, 0)), 0.030, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_cr, p_bot - Vector((0.026, 0, 0)), p_bot + Vector((0.026, 0, 0)), 0.028, segs=12, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_cr, p_bot.lerp(p_top, 0.87), p_bot.lerp(p_top, 0.91), 0.072, segs=16, mat_idx=m["stratos_mech_anodized_black"])
        add_cylinder_bm(bm_cr, p_bot.lerp(p_top, 0.62), p_bot.lerp(p_top, 0.66), 0.070, segs=16, mat_idx=m["stratos_mech_anodized_red"])
        add_cylinder_bm(bm_cr, p_bot.lerp(p_top, 0.14), p_bot.lerp(p_top, 0.17), 0.072, segs=16, mat_idx=m["stratos_mech_anodized_black"])
        add_coil_spring_bm(bm_cr, p_bot.lerp(p_top, 0.17), p_bot.lerp(p_top, 0.62), 0.064, 0.0105, turns=8.5, mat_idx=m["stratos_mech_anodized_orange"], handedness=s)
        add_coil_spring_bm(bm_cr, p_bot.lerp(p_top, 0.66), p_bot.lerp(p_top, 0.87), 0.064, 0.0095, turns=4.5, mat_idx=m["stratos_mech_steel_dark"], handedness=s)
        objs.append(finalize_bmesh_obj(f"stratos_mech_coilover_R{suf}", bm_cr, mats, col))

        # Rear 3.5" 5-Tube External Bypass Shock
        bm_br = bmesh.new()
        p_bot = V([rt["shockFoot"][0], rt["shockFoot"][1] + SH_OFF[1], rt["shockFoot"][2]], s)
        p_top = V([rt["shockTop"][0], rt["shockTop"][1] + SH_OFF[1], rt["shockTop"][2] - 0.028], s)
        add_cylinder_bm(bm_br, p_bot, p_bot.lerp(p_top, 0.54), 0.019, segs=12, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_br, p_bot.lerp(p_top, 0.42), p_top, 0.048, segs=16, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_br, p_top - Vector((0.026, 0, 0)), p_top + Vector((0.026, 0, 0)), 0.030, segs=12, mat_idx=m["stratos_mech_anodized_red"])
        add_cylinder_bm(bm_br, p_bot - Vector((0.026, 0, 0)), p_bot + Vector((0.026, 0, 0)), 0.028, segs=12, mat_idx=m["stratos_mech_anodized_red"])
        for ti, deg in enumerate((-48, -18, 12, 42, 72)):
            a = math.radians(deg)
            off_v = Vector((s * math.cos(a) * 0.060, math.sin(a) * 0.060, 0.0))
            t0 = p_bot.lerp(p_top, 0.44 + 0.02 * (ti % 2)) + off_v
            t1 = p_bot.lerp(p_top, 0.94 - 0.03 * (ti % 3)) + off_v
            add_cylinder_bm(bm_br, t0, t1, 0.010, segs=10, mat_idx=m["stratos_mech_anodized_red"])
            add_hex_bolt_bm(bm_br, t1, Vector((0, 0, 1)), head_r=0.0085, head_h=0.013, mat_idx=m["stratos_mech_billet_alu"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_bypass_R{suf}", bm_br, mats, col))

        # Rear 2.5" Hydraulic Air-Bump Canister + Chrome Shaft + Delrin Pad
        bm_abr = bmesh.new()
        bs_r = PF["bump_stops"]["rear"]
        p_can_b = V([bs_r["x_m"], bs_r["y_m"], bs_r["z_bottom_m"]], s)
        p_can_t = V([bs_r["x_m"], bs_r["y_m"], bs_r["z_top_m"]], s)
        add_cylinder_bm(bm_abr, p_can_b, p_can_t, bs_r["canister_radius_m"], segs=16, mat_idx=m["stratos_mech_anodized_orange"])
        add_cylinder_bm(bm_abr, p_can_b.lerp(p_can_t, 0.55), p_can_b.lerp(p_can_t, 0.85), bs_r["canister_radius_m"] + 0.009, segs=16, mat_idx=m["stratos_mech_frame_coat"])
        p_sh_b = p_can_b - Vector((0, 0, bs_r["shaft_length_m"]))
        add_cylinder_bm(bm_abr, p_sh_b + Vector((0, 0, 0.018)), p_can_b, bs_r["shaft_radius_m"], segs=14, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_abr, p_sh_b, p_sh_b + Vector((0, 0, 0.018)), bs_r["shaft_radius_m"] * 1.35, segs=14, mat_idx=m["stratos_mech_anodized_black"])
        add_cylinder_bm(bm_abr, p_can_t, p_can_t + Vector((0, 0, 0.016)), 0.012, segs=10, mat_idx=m["stratos_mech_fastener_zinc"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_airbump_R{suf}", bm_abr, mats, col))

        # Rear Quad-Wrap Nylon Webbing Limit Strap (continuous seat into steel eyelets!)
        bm_lsr = bmesh.new()
        ls_r = KIN["travel_limits"]["rear_limit_strap"]
        p_up = V(ls_r["upper_pin_L"], s)
        p_lo = V(ls_r["lower_pin_L"], s)
        add_oriented_box_bm(bm_lsr, p_up.lerp(p_lo, 0.01), p_up.lerp(p_lo, 0.99), width=ls_r["strap_width_m"], thickness=ls_r["strap_thickness_m"] * 1.25, up_hint=Vector((0, 1, 0)), mat_idx=m["stratos_mech_webbing"])
        for p_end in (p_up, p_lo):
            add_cylinder_bm(bm_lsr, p_end - Vector((0.014, 0, 0)), p_end + Vector((0.014, 0, 0)), 0.024, segs=12, mat_idx=m["stratos_mech_steel_dark"])
        objs.append(finalize_bmesh_obj(f"stratos_mech_limitstrap_R{suf}", bm_lsr, mats, col))

    # 5. Front & Rear Splined Chromoly Torsion Anti-Roll (Sway) Bars + Billet Arms + End Links
    # Front swaybar mounted cleanly BELOW coolant lines (Z = 0.640 m vs coolant Z = 0.77 m) & ABOVE front diff!
    bm_sbf = bmesh.new()
    add_cylinder_bm(bm_sbf, V([-0.44, -0.34, 0.640]), V([0.44, -0.34, 0.640]), 0.017, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
    for s in (1, -1):
        add_box_bm(bm_sbf, V([0.395, -0.34, 0.640], s), (0.040, 0.052, 0.052), mat_idx=m["stratos_mech_anodized_black"])
        add_oriented_box_bm(bm_sbf, V([0.435, -0.34, 0.640], s), V([0.545, -0.18, 0.625], s), width=0.018, thickness=0.032, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_sbf, V([0.545, -0.18, 0.625], s), V([0.545, -0.18, 0.465], s), 0.0085, segs=8, mat_idx=m["stratos_mech_chrome"])
    objs.append(finalize_bmesh_obj("stratos_mech_swaybar_F", bm_sbf, mats, col))

    # Rear swaybar mounted cleanly AFT of V8/rear axle & BELOW upright spares (Y = 3.46 m, Z = 0.665 m!)
    bm_sbr = bmesh.new()
    add_cylinder_bm(bm_sbr, V([-0.54, 3.46, 0.665]), V([0.54, 3.46, 0.665]), 0.019, segs=14, mat_idx=m["stratos_mech_anodized_orange"])
    for s in (1, -1):
        add_box_bm(bm_sbr, V([0.485, 3.46, 0.665], s), (0.044, 0.056, 0.056), mat_idx=m["stratos_mech_anodized_black"])
        add_oriented_box_bm(bm_sbr, V([0.535, 3.46, 0.665], s), V([0.695, 3.20, 0.665], s), width=0.020, thickness=0.036, mat_idx=m["stratos_mech_billet_alu"])
        add_cylinder_bm(bm_sbr, V([0.695, 3.20, 0.665], s), V([0.695, 3.20, 0.545], s), 0.0095, segs=8, mat_idx=m["stratos_mech_chrome"])
    objs.append(finalize_bmesh_obj("stratos_mech_swaybar_R", bm_sbr, mats, col))

    return objs


def _build_wheel_detail(bm: bmesh.types.BMesh, center: Vector, side: int, hub_r: float, hub_w: float, m: dict[str, int]) -> None:
    """Smooth-normal 17x9 forged 6-spoke beadlock wheel with 24 beadlock bolts + 8 lug nuts."""
    hw = hub_w * 0.5
    # Inner barrel (hollow tube so brake rotor & caliper are clearly visible through spokes!)
    add_hollow_tube_bm(
        bm,
        center + Vector((-side * hw, 0, 0)),
        center + Vector((side * (hw * 0.72), 0, 0)),
        hub_r * 0.99,
        hub_r * 0.89,
        segs=28,
        mat_idx=m["stratos_mech_anodized_black"],
    )
    # Outer hollow orange beadlock clamp ring + 24 hex beadlock bolts!
    add_hollow_tube_bm(
        bm,
        center + Vector((side * (hw * 0.68), 0, 0)),
        center + Vector((side * (hw + 0.015), 0, 0)),
        hub_r * 1.035,
        hub_r * 0.855,
        segs=28,
        mat_idx=m["stratos_mech_anodized_orange"],
    )
    n_bl = int(SPEC["subsystems"]["wheels_and_tires"]["beadlock_bolts_per_wheel"])
    for k in range(n_bl):
        ang = 2.0 * math.pi * k / n_bl
        bp = center + Vector((side * (hw + 0.015), math.cos(ang) * hub_r * 0.945, math.sin(ang) * hub_r * 0.945))
        add_hex_bolt_bm(bm, bp, Vector((side, 0, 0)), head_r=0.0055, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
    # Center billet hub flange + cap + 8 lug nuts
    add_cylinder_bm(bm, center + Vector((-side * 0.025, 0, 0)), center + Vector((side * (hw * 0.52), 0, 0)), 0.095, 0.088, segs=18, mat_idx=m["stratos_mech_anodized_black"])
    add_cylinder_bm(bm, center + Vector((side * (hw * 0.52), 0, 0)), center + Vector((side * (hw * 0.86), 0, 0)), 0.048, 0.042, segs=16, mat_idx=m["stratos_mech_anodized_orange"])
    n_lugs = int(SPEC["subsystems"]["wheels_and_tires"]["lug_nuts_per_wheel"])
    for k in range(n_lugs):
        ang = 2.0 * math.pi * k / n_lugs
        lp = center + Vector((side * (hw * 0.52), math.cos(ang) * 0.072, math.sin(ang) * 0.072))
        add_hex_bolt_bm(bm, lp, Vector((side, 0, 0)), head_r=0.0085, head_h=0.014, mat_idx=m["stratos_mech_chrome"])
    # 6 sculpted forged split-Y spokes connecting hub to outer rim lip
    for k in range(6):
        ang = k * math.pi / 3.0
        p0 = center + Vector((side * (hw * 0.44), math.cos(ang) * 0.076, math.sin(ang) * 0.076))
        p1 = center + Vector((side * (hw * 0.72), math.cos(ang) * hub_r * 0.87, math.sin(ang) * hub_r * 0.87))
        add_oriented_box_bm(bm, p0, p1, width=0.036, thickness=0.026, up_hint=Vector((side, 0, 0)), mat_idx=m["stratos_mech_anodized_black"])


def _build_tire_detail(bm: bmesh.types.BMesh, center: Vector, side: int, radius: float, width: float, rim_r: float, m: dict[str, int]) -> None:
    """Smooth-normal 39x13.5R17 Baja tire with sculpted sidewall lugs & staggered crown tread blocks."""
    segs_u = 32
    segs_v = 14
    hw = width * 0.5
    mid_r = 0.5 * (radius * 0.985 + rim_r)
    half_h = 0.5 * (radius * 0.985 - rim_r)
    profile = []
    for j in range(segs_v):
        ang = (j / segs_v) * 2.0 * math.pi
        ca, sa = math.cos(ang), math.sin(ang)
        dx = hw * 0.98 * (abs(ca) ** 0.72) * (1.0 if ca >= 0 else -1.0)
        dr = mid_r + half_h * (abs(sa) ** 0.76) * (1.0 if sa >= 0 else -1.0)
        profile.append((dx, dr))

    rings = []
    for i in range(segs_u):
        theta = (i / segs_u) * 2.0 * math.pi
        ct, st = math.cos(theta), math.sin(theta)
        rings.append([bm.verts.new((center.x + dx, center.y + dr * ct, center.z + dr * st)) for dx, dr in profile])
    for i in range(segs_u):
        r0 = rings[i]
        r1 = rings[(i + 1) % segs_u]
        for j in range(segs_v):
            j1 = (j + 1) % segs_v
            f = bm.faces.new((r0[j], r1[j], r1[j1], r0[j1]))
            f.material_index = m["stratos_mech_rubber"]

    # Staggered off-road shoulder & center tread lugs seated directly into the superellipse carcass!
    def _carcass_r_at(x_abs: float) -> float:
        u = min(0.99, abs(x_abs) / (hw * 0.98))
        ca = u ** (1.0 / 0.72)
        sa = math.sqrt(max(0.0, 1.0 - ca * ca))
        return mid_r + half_h * (sa ** 0.76)

    n_lug = int(SPEC["subsystems"]["wheels_and_tires"]["tread_blocks_around"])
    lug_x = hw * 0.58
    lug_w = hw * 0.36
    r_inner_edge = _carcass_r_at(lug_x - lug_w * 0.5)
    r_outer_edge = _carcass_r_at(lug_x + lug_w * 0.5)
    slope_ang = math.atan2(r_inner_edge - r_outer_edge, lug_w)
    r_mid_shoulder = 0.5 * (r_inner_edge + r_outer_edge)
    r_crown = _carcass_r_at(0.0)

    for k in range(n_lug):
        theta = (k / n_lug) * 2.0 * math.pi
        ct, st = math.cos(theta), math.sin(theta)
        rad_dir = Vector((0.0, ct, st))
        tan_dir = Vector((0.0, -st, ct))
        x_dir = Vector((1.0, 0.0, 0.0))
        rot = Matrix((x_dir, tan_dir, rad_dir)).transposed().to_4x4()
        # Left & right shoulder lugs tilted along exact carcass shoulder tangent & embedded 10 mm into carcass!
        for sx in (-1, 1):
            phase = 0.016 if (k % 2 == 0) else -0.016
            pos = center + Vector((sx * lug_x, 0.0, 0.0)) + rad_dir * (r_mid_shoulder - 0.002) + tan_dir * (side * sx * phase)
            tilt = Matrix.Rotation(sx * slope_ang, 4, "Y")
            mat = Matrix.Translation(pos) @ rot @ tilt @ Matrix.Diagonal((lug_w, 0.064, 0.022, 1.0))
            ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
            _tag_faces(ret["verts"], m["stratos_mech_rubber"])
        # Center alternating lug embedded smoothly into crown carcass (mirrored cleanly L/R via side!)
        pos_c = center + Vector((side * (0.020 if k % 2 == 0 else -0.020), 0.0, 0.0)) + rad_dir * (r_crown - 0.001)
        mat_c = Matrix.Translation(pos_c) @ rot @ Matrix.Diagonal((hw * 0.48, 0.056, 0.020, 1.0))
        ret_c = bmesh.ops.create_cube(bm, size=1.0, matrix=mat_c)
        _tag_faces(ret_c["verts"], m["stratos_mech_rubber"])


def build_brakes_and_wheels(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("05_Brakes_Wheels")
    objs: list[bpy.types.Object] = []
    bk = SPEC["subsystems"]["brakes"]
    rx = float(bk["rotor_x_m"])

    for axle, y_pos, diam, thick, cal_ang_deg in (
        ("F", 0.0, float(bk["front_rotor_diameter_m"]), float(bk["front_rotor_thickness_m"]), 155.0),
        ("R", WB, float(bk["rear_rotor_diameter_m"]), float(bk["rear_rotor_thickness_m"]), 28.0),
    ):
        r_out = diam * 0.5
        r_hat = r_out * 0.56
        for s, suf in ((1, "L"), (-1, "R")):
            # 1. Spinning Vented Slotted Brake Rotor (bound to wheel_FL/FR/RL/RR!)
            bm_rot = bmesh.new()
            c_rot = V([rx, y_pos, WHEEL_Z], s)
            # Outer & inner friction cheeks separated by ventilated vane gap
            add_hollow_tube_bm(bm_rot, c_rot + Vector((-s * thick * 0.5, 0, 0)), c_rot + Vector((-s * thick * 0.14, 0, 0)), r_out, r_hat, segs=28, mat_idx=m["stratos_mech_rotor_iron"])
            add_hollow_tube_bm(bm_rot, c_rot + Vector((s * thick * 0.14, 0, 0)), c_rot + Vector((s * thick * 0.5, 0, 0)), r_out, r_hat, segs=28, mat_idx=m["stratos_mech_rotor_iron"])
            # Ventilated cooling core ring between cheeks
            add_hollow_tube_bm(bm_rot, c_rot + Vector((-s * thick * 0.14, 0, 0)), c_rot + Vector((s * thick * 0.14, 0, 0)), r_out - 0.008, r_hat, segs=24, mat_idx=m["stratos_mech_steel_dark"])
            # Dark anodized billet rotor hat + 10 floating rotor bobbins
            add_cylinder_bm(bm_rot, c_rot + Vector((-s * thick * 0.35, 0, 0)), c_rot + Vector((s * (thick * 0.5 + 0.022), 0, 0)), r_hat, r_hat * 0.88, segs=20, mat_idx=m["stratos_mech_anodized_black"])
            n_bob = int(bk["floating_bobbins_per_rotor"])
            for k in range(n_bob):
                ang = 2.0 * math.pi * k / n_bob
                bp = c_rot + Vector((s * (thick * 0.5), math.cos(ang) * (r_hat + 0.004), math.sin(ang) * (r_hat + 0.004)))
                add_cylinder_bm(bm_rot, bp - Vector((s * 0.006, 0, 0)), bp + Vector((s * 0.005, 0, 0)), 0.0065, segs=8, mat_idx=m["stratos_mech_anodized_orange"])
            objs.append(finalize_bmesh_obj(f"stratos_mech_rotor_{axle}{suf}", bm_rot, mats, col))

            # 2. Fixed 6-Piston Forged Monobloc Brake Caliper (bound to hub_FL/FR front, axle_R rear!)
            bm_cal = bmesh.new()
            ang = math.radians(cal_ang_deg)
            rad_v = Vector((0.0, math.cos(ang), math.sin(ang)))
            tan_v = Vector((0.0, -math.sin(ang), math.cos(ang)))
            x_v = Vector((s, 0.0, 0.0))
            rot_m = Matrix((x_v, tan_v, rad_v)).transposed().to_4x4()
            r_cal = r_out - 0.022
            c_cal = c_rot + rad_v * r_cal
            # Outer & inner caliper halves straddling the rotor with clean 3 mm pad clearance!
            for side_c in (-1, 1):
                half_c = c_cal + Vector((side_c * (thick * 0.5 + 0.016), 0, 0))
                mat_h = Matrix.Translation(half_c) @ rot_m @ Matrix.Diagonal((0.026, 0.118, 0.056, 1.0))
                ret_h = bmesh.ops.create_cube(bm_cal, size=1.0, matrix=mat_h)
                _tag_faces(ret_h["verts"], m["stratos_mech_anodized_orange"])
            # Outer bridge over top of rotor + 3 bridge bolts + radial bracket + braided hose
            bridge_c = c_rot + rad_v * (r_out + 0.011)
            mat_b = Matrix.Translation(bridge_c) @ rot_m @ Matrix.Diagonal((thick + 0.044, 0.112, 0.016, 1.0))
            ret_b = bmesh.ops.create_cube(bm_cal, size=1.0, matrix=mat_b)
            _tag_faces(ret_b["verts"], m["stratos_mech_anodized_orange"])
            for dt in (-0.036, 0.0, 0.036):
                bp = bridge_c + tan_v * dt + rad_v * 0.008
                add_hex_bolt_bm(bm_cal, bp, rad_v, head_r=0.0045, head_h=0.004, mat_idx=m["stratos_mech_fastener_zinc"])
            # Forged radial caliper mounting bracket back to knuckle/axle (inboard of rotor cheek!)
            add_oriented_box_bm(bm_cal, c_cal + Vector((-s * (thick * 0.5 + 0.022), 0, 0)), V([0.922, y_pos, WHEEL_Z], s) + rad_v * 0.052, width=0.022, thickness=0.036, mat_idx=m["stratos_mech_billet_alu"])
            # Braided stainless brake hose stub
            add_swept_pipe_bm(bm_cal, [c_cal + Vector((-s * (thick * 0.5 + 0.026), 0, 0)), c_cal + Vector((-s * 0.085, -0.02, 0.05))], 0.0055, segs=6, mat_idx=m["stratos_mech_braided_line"])
            objs.append(finalize_bmesh_obj(f"stratos_mech_caliper_{axle}{suf}", bm_cal, mats, col, bevel_w=0.0018))

            # 3. Upgraded Smooth-Normal 17x9 Forged Beadlock Wheel + 39x13.5R17 Baja Tire
            c_wh = V([WHEEL_X, y_pos, WHEEL_Z], s)
            bm_w = bmesh.new()
            _build_wheel_detail(bm_w, c_wh, s, HUB_R, HUB_W, m)
            objs.append(finalize_bmesh_obj(f"stratos_mech_wheel_{axle}{suf}", bm_w, mats, col))

            bm_t = bmesh.new()
            _build_tire_detail(bm_t, c_wh, s, TIRE_R, TIRE_W, HUB_R, m)
            objs.append(finalize_bmesh_obj(f"stratos_mech_tire_{axle}{suf}", bm_t, mats, col))

    # 4. Paired Vertical Rear Spares (matching upgraded smooth-normal 24-bolt beadlock wheels & Baja tires!)
    bm_sp = bmesh.new()
    sp = HP["spare"]
    for s in (1, -1):
        c_sp = V([sp["x"], WB + sp["dy"], sp["z"]], s)
        _build_tire_detail(bm_sp, c_sp, s, TIRE_R * 0.98, TIRE_W * 0.95, HUB_R, m)
        _build_wheel_detail(bm_sp, c_sp, s, HUB_R, HUB_W * 0.95, m)
    objs.append(finalize_bmesh_obj("stratos_mech_spares", bm_sp, mats, col))

    return objs


def build_exhaust(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("06_Exhaust")
    objs: list[bpy.types.Object] = []
    ex_cfg = PF["exhaust"]
    ex_sp = SPEC["subsystems"]["exhaust"]
    ec = HP["engine"]["center"]

    # 1. Twin 4-into-1 Swept Tubular Stainless Headers + Port Flanges + 16 Bolts + Collectors + V-Bands
    bm_hdr = bmesh.new()
    fc_l = ex_cfg["flange_center_L"]
    fs_l = ex_cfg["flange_size_m"]
    for s in (1, -1):
        # Laser-cut stainless header port flange
        add_box_bm(bm_hdr, V(fc_l, s), tuple(fs_l), mat_idx=m["stratos_mech_steel_dark"])
        # 8 header flange bolts per bank
        for dy in np.linspace(-0.24, 0.24, 8):
            add_hex_bolt_bm(bm_hdr, V([fc_l[0] + 0.005, fc_l[1] + float(dy), fc_l[2] + 0.022], s), Vector((s, 0, 0)), head_r=0.005, head_h=0.005, mat_idx=m["stratos_mech_fastener_zinc"])
        # 4 swept primary runners per V8 bank tucked cleanly inboard of rear frame diagonal -> 4-into-1 collector!
        coll_pt = V([0.388, 3.065, 1.150], s)
        for idx_p, dy in enumerate((-0.21, -0.07, 0.07, 0.21)):
            p_port = V([fc_l[0] + 0.004, ec[1] + dy, fc_l[2]], s)
            p_out = V([0.415 + 0.006 * (idx_p % 2), ec[1] + dy + 0.06, 1.156 - 0.012 * (idx_p - 1.5)], s)
            p_turn = V([0.405, 2.97 + 0.014 * idx_p, 1.152 - 0.007 * (idx_p - 1.5)], s)
            add_swept_pipe_bm(bm_hdr, [p_port, p_out, p_turn, coll_pt], float(ex_sp["primary_radius_m"]), segs=10, mat_idx=m["stratos_mech_exhaust_ti"])
        # 4-into-1 collector cone + stainless V-band clamp + O2 sensor bung
        add_cylinder_bm(bm_hdr, V([0.392, 3.035, 1.152], s), V([0.388, 3.105, 1.150], s), 0.036, float(ex_sp["collector_radius_m"]), segs=14, mat_idx=m["stratos_mech_exhaust_ti"])
        add_cylinder_bm(bm_hdr, V([0.388, 3.095, 1.150], s), V([0.388, 3.112, 1.150], s), 0.032, segs=14, mat_idx=m["stratos_mech_chrome"])
        add_cylinder_bm(bm_hdr, V([0.388, 3.078, 1.174], s), V([0.388, 3.078, 1.210], s), 0.009, segs=8, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_exhaust_headers", bm_hdr, mats, col))

    # 2. Twin Race Mufflers, Heat-Wrapped Center-Channel Tailpipes, Billet Hangers & Hollow Slashed Tips
    bm_ex = bmesh.new()
    for s in (1, -1):
        # Swept crossover from collector -> center channel -> rear exit (exact packaging_freeze.json path!)
        path_pts = [V([0.388, 3.105, 1.150], s)] + [V(p, s) for p in ex_cfg["path_L"][3:]]
        add_swept_pipe_bm(bm_ex, path_pts, float(ex_cfg["pipe_radius_m"]), segs=12, mat_idx=m["stratos_mech_exhaust_ti"])
        # Compact high-flow cylindrical race muffler canister tucked in cross-bay ahead of spares (Y = 3.12 m)
        p_m0 = V([0.34, 3.112, 1.146], s)
        p_m1 = V([0.16, 3.138, 1.142], s)
        add_cylinder_bm(bm_ex, p_m0, p_m1, float(ex_sp["muffler_radius_m"]), segs=16, mat_idx=m["stratos_mech_exhaust_ti"])
        # Thermal titanium heat-wrap sleeve along straight center-channel section between upright spares!
        add_cylinder_bm(bm_ex, V([0.044, 3.32, 1.140], s), V([0.044, 3.88, 1.122], s), float(ex_cfg["pipe_radius_m"]) + 0.0020, segs=12, mat_idx=m["stratos_mech_heat_wrap"])
        for wy in (3.34, 3.60, 3.86):
            add_cylinder_bm(bm_ex, V([0.044, wy, 1.135], s), V([0.044, wy + 0.010, 1.135], s), float(ex_cfg["pipe_radius_m"]) + 0.0032, segs=12, mat_idx=m["stratos_mech_chrome"])
        # Billet dual-pin exhaust hanger welded from center pipe to rear bulkhead
        p_hp = V(ex_cfg["hanger_pipe_L"], s)
        p_hf = V(ex_cfg["hanger_frame_L"], s)
        add_cylinder_bm(bm_ex, p_hp, p_hf, float(ex_cfg["hanger_radius_m"]), segs=8, mat_idx=m["stratos_mech_steel_dark"])
        add_box_bm(bm_ex, p_hp.lerp(p_hf, 0.55), (0.022, 0.028, 0.046), mat_idx=m["stratos_mech_anodized_orange"])
        # Dual-wall hollow recessed exhaust tip (45 mm recessed bore!)
        p_end = path_pts[-1]
        p_prev = path_pts[-2]
        dv = (p_end - p_prev).normalized()
        add_hollow_tube_bm(
            bm_ex,
            p_end - dv * 0.085,
            p_end + dv * 0.025,
            float(ex_cfg["tip_radius_m"]) + 0.004,
            float(ex_cfg["tip_radius_m"]) - 0.005,
            segs=18,
            mat_idx=m["stratos_mech_chrome"],
            mat_inner=m["stratos_mech_anodized_black"],
        )
    objs.append(finalize_bmesh_obj("stratos_mech_exhaust_system", bm_ex, mats, col))

    return objs


def build_frame_underside_fasteners(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("07_Frame_Underside_Fasteners")
    objs: list[bpy.types.Object] = []

    # 1. Smooth-Normal Chromoly Tubular Spaceframe, Gussets, Front Tower Cross-Braces & Clevises
    bm_fr = bmesh.new()
    for s in (1, -1):
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in HP["rail"]], 0.036, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in HP["cage"]], 0.030, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in HP["front"]["tower"]], 0.030, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in HP["rear"]["tower"]], 0.030, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in [(0.755, 0.77, 0.627), (0.695, 2.269, 0.61)]], 0.028, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in [(0.586, 1.932, 1.834), (0.595, 2.344, 1.712), (0.574, 3.124, 1.507), (0.512, 3.56, 1.344), (0.5, 4.118, 1.019)]], 0.030, segs=12, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in [HP["rail"][10], (0.574, 3.124, 1.507), (0.595, 2.344, 1.712), HP["rail"][9]]], 0.028, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in [(0.49, 4.121, 0.889), (0.49, 3.906, 0.661), (0.49, 3.438, 0.661), (0.51, 3.404, 1.021)]], 0.028, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        add_swept_pipe_bm(bm_fr, [V(p, s) for p in [HP["front"]["tower"][4], (0.671, 0.658, 1.331), (0.772, 0.688, 1.366)]], 0.025, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        for letter in ("A", "B"):
            add_swept_pipe_bm(bm_fr, [V(HP["front"]["lower" + letter], s), V(HP["front"]["upper" + letter], s), V([0.416, HP["front"]["upper" + letter][1], 0.893], s)], 0.022, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        # Welded corner gusset plates at front/rear shock towers & A-pillar/roof cage junctions
        add_box_bm(bm_fr, V([0.586, 0.0, 1.245], s), (0.048, 0.34, 0.068), mat_idx=m["stratos_mech_steel_dark"])
        add_box_bm(bm_fr, V([0.580, 2.862, 1.408], s), (0.052, 0.36, 0.072), mat_idx=m["stratos_mech_steel_dark"])
        # Upper limit-strap clevis brackets on frame
        ls_f = KIN["travel_limits"]["front_limit_strap"]
        add_oriented_box_bm(bm_fr, V(ls_f["upper_frame_root_L"], s), V(ls_f["upper_pin_L"], s), width=0.042, thickness=0.022, mat_idx=m["stratos_mech_anodized_orange"])
        ls_r = KIN["travel_limits"]["rear_limit_strap"]
        rt_tw = HP["rear"]["tower"]
        r_tw_root = [rt_tw[0][i] + 0.65 * (rt_tw[1][i] - rt_tw[0][i]) for i in range(3)]
        add_oriented_box_bm(bm_fr, V(r_tw_root, s), V(ls_r["upper_pin_L"], s), width=0.046, thickness=0.024, mat_idx=m["stratos_mech_anodized_orange"])
        # Rear roof/bulkhead X-braces
        add_cylinder_bm(bm_fr, V([0.59, 2.355, 1.706], s), V([-0.565, 3.107, 1.507], s), 0.022, segs=10, mat_idx=m["stratos_mech_frame_coat"])
        add_cylinder_bm(bm_fr, V([0.587, 1.957, 1.82], s), V([-0.71, 1.975, 0.678], s), 0.024, segs=10, mat_idx=m["stratos_mech_frame_coat"])
    # Crossmembers & orange-anodized front shock-tower cross-braces
    for x, y, z in HP["rail"][:2] + HP["rail"][-1:] + HP["cage"][2:4] + [[0.595, 2.344, 1.712], [0.574, 3.124, 1.507]] + HP["crossmembers"]:
        add_cylinder_bm(bm_fr, V([-x, y, z]), V([x, y, z]), 0.028, segs=10, mat_idx=m["stratos_mech_frame_coat"])
    for br in PF["frame_completion"]["shock_tower_braces"]:
        add_cylinder_bm(bm_fr, V(br["start"]), V(br["end"]), br["radius_m"], segs=12, mat_idx=m["stratos_mech_anodized_orange"])
    objs.append(finalize_bmesh_obj("stratos_mech_frame", bm_fr, mats, col))

    # 2. Multi-Piece Underside Armor (Ribbed Aluminum Belly Skid Pan, Service Hatches, Diff Guard & Trailing-Arm Guards)
    bm_sk = bmesh.new()
    zb = float(SPEC["subsystems"]["underside_armor"]["belly_skid_z_bottom_m"])
    th = float(SPEC["subsystems"]["underside_armor"]["belly_skid_thickness_m"])
    # Main ribbed belly skid pan (Y ∈ [0.36, 2.06] m, Z_bottom = 0.382 m >= 0.380 m belly datum!)
    add_box_bm(bm_sk, V([0.0, 1.21, zb + th * 0.5]), (1.18, 1.70, th), mat_idx=m["stratos_mech_billet_alu"])
    # Longitudinal underside wear-strip skids (3 mm raised UHMW/steel slide ribs)
    for sx in (-0.48, -0.24, 0.0, 0.24, 0.48):
        add_box_bm(bm_sk, V([sx, 1.21, zb + 0.001]), (0.046, 1.62, 0.008), mat_idx=m["stratos_mech_steel_dark"])
    # Recessed oil-drain & transfer-case inspection service hatch plates on belly underside
    add_box_bm(bm_sk, V([-0.03, 1.92, zb + 0.001]), (0.34, 0.26, 0.010), mat_idx=m["stratos_mech_anodized_black"])
    add_box_bm(bm_sk, V([0.0, 0.72, zb + 0.001]), (0.28, 0.24, 0.010), mat_idx=m["stratos_mech_anodized_black"])
    # Front lower diff bash plate terminating cleanly at Y = +0.140 m behind exterior stratos_skidplate_F (Y_max = +0.116 m)!
    add_oriented_box_bm(bm_sk, V([0.0, 0.36, zb + 0.006]), V([0.0, 0.140, 0.402]), width=0.56, thickness=0.010, mat_idx=m["stratos_mech_billet_alu"])
    # Rear lower trailing-arm frame-pocket skid guards + transfer-case underside skid guard
    add_oriented_box_bm(bm_sk, V([0.0, 2.06, zb + 0.006]), V([0.0, 2.48, 0.425]), width=0.68, thickness=0.010, mat_idx=m["stratos_mech_billet_alu"])
    for s in (1, -1):
        # Lateral underside rocker rail skid plates
        add_box_bm(bm_sk, V([0.64, 1.18, 0.405], s), (0.14, 1.34, 0.012), mat_idx=m["stratos_mech_steel_dark"])
        # Trailing-arm pivot rock-slider guard
        add_box_bm(bm_sk, V([0.58, 1.84, 0.435], s), (0.14, 0.24, 0.012), mat_idx=m["stratos_mech_steel_dark"])
    # 20 countersunk underside skid-plate hex bolts along belly perimeter & hatches
    for sx in (-0.52, -0.18, 0.18, 0.52):
        for sy in (0.44, 0.82, 1.21, 1.60, 1.98):
            add_hex_bolt_bm(bm_sk, V([sx, sy, zb + 0.001]), Vector((0, 0, -1)), head_r=0.006, head_h=0.003, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_underside_skids", bm_sk, mats, col, bevel_w=0.0015))

    # 3. Contoured Tapered Thermal/Acoustic Firewall Bulkhead with lower plumbing grommet corridors (0 overlaps!)
    bm_fw = bmesh.new()
    fw_y = float(HP["firewall_y"])
    # Upper tapered hexagonal firewall above lateral plumbing pass-throughs (Z = 0.605..1.380 m)
    fw_upper = [
        (-0.56, 0.605),
        (0.56, 0.605),
        (0.61, 0.740),
        (0.61, 1.180),
        (0.51, 1.380),
        (-0.51, 1.380),
        (-0.61, 1.180),
        (-0.61, 0.740),
    ]
    v_fore = [bm_fw.verts.new(Vector((x, fw_y - 0.010, z))) for x, z in fw_upper]
    v_aft = [bm_fw.verts.new(Vector((x, fw_y + 0.010, z))) for x, z in fw_upper]
    n_p = len(fw_upper)
    f_fore = bm_fw.faces.new(list(reversed(v_fore)))
    f_fore.material_index = m["stratos_mech_billet_alu"]
    f_aft = bm_fw.faces.new(v_aft)
    f_aft.material_index = m["stratos_mech_billet_alu"]
    for i in range(n_p):
        i1 = (i + 1) % n_p
        fs = bm_fw.faces.new((v_fore[i], v_fore[i1], v_aft[i1], v_aft[i]))
        fs.material_index = m["stratos_mech_billet_alu"]
    # Lower center bulkhead plate down to belly pan (X ∈ [-0.19, +0.19], leaving clean L/R plumbing grommet bays!)
    add_box_bm(bm_fw, V([0.0, fw_y, 0.510]), (0.36, 0.020, 0.190), mat_idx=m["stratos_mech_billet_alu"])
    # Horizontal thermal corrugation ribs strictly inside tapered firewall width
    for fz, w_rib in ((0.76, 1.12), (0.94, 1.12), (1.12, 1.12), (1.28, 0.96)):
        add_box_bm(bm_fw, V([0.0, fw_y + 0.014, fz]), (w_rib, 0.008, 0.018), mat_idx=m["stratos_mech_cast_alu"])
    # Carbon center driveshaft/plumbing tunnel strictly aft of fuel cell (Y ∈ [0.68, 1.88] m) with lower side clearance for lateral plumbing exit!
    add_box_bm(bm_fw, V([0.0, 1.28, 0.658]), (0.40, 1.20, 0.016), mat_idx=m["stratos_mech_carbon"])
    for s in (1, -1):
        # Forward tunnel sidewall (Y ∈ [0.68, 1.32] m, clear of fuel cell & coolant/fuel lines inside X ∈ [-0.17, +0.17] m!)
        add_box_bm(bm_fw, V([0.195, 1.00, 0.545], s), (0.014, 0.64, 0.22), mat_idx=m["stratos_mech_carbon"])
        # Aft raised tunnel skirt (Y ∈ [1.32, 1.88] m, Z ∈ [0.585, 0.655] m -> leaves 95 mm pass-through notch for lateral plumbing!)
        add_box_bm(bm_fw, V([0.195, 1.60, 0.620], s), (0.014, 0.56, 0.072), mat_idx=m["stratos_mech_carbon"])
    objs.append(finalize_bmesh_obj("stratos_mech_firewall_shield", bm_fw, mats, col))

    # 4. Consolidated High-Visibility Chassis & Suspension Pivot Fasteners Kit
    bm_fast = bmesh.new()
    for s in (1, -1):
        # Front & rear shock-tower upper eyelet through-bolts
        for off_y in SH_OFF:
            add_hex_bolt_bm(bm_fast, V([HP["front"]["shockTop"][0] + 0.028, HP["front"]["shockTop"][1] + off_y, HP["front"]["shockTop"][2]], s), Vector((s, 0, 0)), head_r=0.009, head_h=0.008, mat_idx=m["stratos_mech_fastener_zinc"])
            add_hex_bolt_bm(bm_fast, V([HP["rear"]["shockTop"][0] + 0.030, HP["rear"]["shockTop"][1] + off_y, HP["rear"]["shockTop"][2]], s), Vector((s, 0, 0)), head_r=0.0095, head_h=0.008, mat_idx=m["stratos_mech_fastener_zinc"])
        # Wishbone inner pivot bolts (lowerA/B, upperA/B)
        for key in ("lowerA", "lowerB", "upperA", "upperB"):
            p = V(HP["front"][key], s)
            add_hex_bolt_bm(bm_fast, p + Vector((0, 0.036, 0)), Vector((0, 1, 0)), head_r=0.0085, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        # Rear 4-link frame pivot bolts
        for key in ("lowerFrame", "upperFrame"):
            p = V(HP["rear"][key], s)
            add_hex_bolt_bm(bm_fast, p + Vector((s * 0.048, 0, 0)), Vector((s, 0, 0)), head_r=0.0095, head_h=0.008, mat_idx=m["stratos_mech_fastener_zinc"])
        # Upper limit-strap clevis bolts (F & R)
        add_hex_bolt_bm(bm_fast, V(KIN["travel_limits"]["front_limit_strap"]["upper_pin_L"], s) + Vector((0, -0.015, 0)), Vector((0, -1, 0)), head_r=0.008, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        add_hex_bolt_bm(bm_fast, V(KIN["travel_limits"]["rear_limit_strap"]["upper_pin_L"], s) + Vector((s * 0.018, 0, 0)), Vector((s, 0, 0)), head_r=0.0085, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        # Front shock-tower cross-brace flange bolts + radiator side bracket bolts
        for br in PF["frame_completion"]["shock_tower_braces"]:
            add_hex_bolt_bm(bm_fast, V([0.586, br["start"][1], br["start"][2] + 0.022], s), Vector((0, 0, 1)), head_r=0.008, head_h=0.007, mat_idx=m["stratos_mech_fastener_zinc"])
        rm = PF["frame_completion"]["radiator_mounts"]
        add_hex_bolt_bm(bm_fast, V([rm["side_x_outer_m"] + 0.004, rm["side_y_m"], rm["side_z_m"]], s), Vector((s, 0, 0)), head_r=0.0075, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
        # Steering rack pedestal base bolts
        add_hex_bolt_bm(bm_fast, V([PF["steering"]["pedestal_x_m"], PF["steering"]["rack_center"][1] + 0.026, PF["steering"]["pedestal_z_base_m"] + 0.02], s), Vector((0, 1, 0)), head_r=0.007, head_h=0.006, mat_idx=m["stratos_mech_fastener_zinc"])
    objs.append(finalize_bmesh_obj("stratos_mech_fasteners_chassis", bm_fast, mats, col))

    return objs


# -----------------------------------------------------------------------------
# Bake Editable Source -> Game-Ready Production Meshes + Smooth Normals + Smart UV
# -----------------------------------------------------------------------------
def bake_and_uv_production(objs: list[bpy.types.Object]) -> dict:
    dg = bpy.context.evaluated_depsgraph_get()
    total_tris = 0
    total_verts = 0
    total_non_manifold = 0
    uv_oob = 0
    mesh_info = {}
    uv_areas = []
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

        # Clean near-duplicates, verify watertightness, and assign crisp 40-deg auto-smooth sharp edges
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

        # Canonical +X Smart UV Project for L/R paired meshes -> 0.0% L/R UV asymmetry!
        is_right_mirror = obj.name.endswith(("_R", "_FR", "_RR")) and obj.name not in ("stratos_mech_axle_R", "stratos_mech_driveshaft_R", "stratos_mech_swaybar_R", "stratos_mech_fan_R")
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
        uv_areas.append(min(1.0, area_uv))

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

    # KDTree-matched exact L->R Smart-UV transfer for all bilateral pairs -> 0.0% L/R asymmetry
    obj_by_name = {o.name: o for o in objs}
    for obj_r in objs:
        nm = obj_r.name
        nm_l = None
        if nm.endswith("_FR"):
            nm_l = nm[:-3] + "_FL"
        elif nm.endswith("_RR"):
            nm_l = nm[:-3] + "_RL"
        elif nm.endswith("_R") and nm not in ("stratos_mech_axle_R", "stratos_mech_driveshaft_R", "stratos_mech_swaybar_R"):
            nm_l = nm[:-2] + "_L"
        if not nm_l or nm_l not in obj_by_name:
            continue
        me_l = obj_by_name[nm_l].data
        me_r = obj_r.data
        uv_l = me_l.uv_layers.active.data
        uv_r = me_r.uv_layers.active.data
        # Non-mirrored identical local props (e.g. fan_R == fan_L in local space) copy UV 1:1 directly!
        if nm in PROP_MESH_NAMES and len(uv_l) == len(uv_r):
            for idx_u in range(len(uv_l)):
                uv_r[idx_u].uv = (uv_l[idx_u].uv.x, uv_l[idx_u].uv.y)
            matched = len(uv_l)
        else:
            kd = KDTree(len(me_l.polygons))
            for idx_p, pl in enumerate(me_l.polygons):
                kd.insert(pl.center, idx_p)
            kd.balance()
            matched = 0
            for pr in me_r.polygons:
                c = pr.center
                _, idx_l, dist_c = kd.find(Vector((-c.x, c.y, c.z)))
                if idx_l is None or dist_c > 0.008:
                    continue
                pl = me_l.polygons[idx_l]
                l_verts = [(me_l.vertices[me_l.loops[li].vertex_index].co, uv_l[li].uv) for li in pl.loop_indices]
                for li_r in pr.loop_indices:
                    co = me_r.vertices[me_r.loops[li_r].vertex_index].co
                    target_co = Vector((-co.x, co.y, co.z))
                    best_uv = min(l_verts, key=lambda pair: (pair[0] - target_co).length_squared)[1]
                    uv_r[li_r].uv = (best_uv.x, best_uv.y)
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

    lr_deltas = {}
    for nm, info_l in mesh_info.items():
        nm_r = None
        if nm.endswith("_FL"):
            nm_r = nm[:-3] + "_FR"
        elif nm.endswith("_RL"):
            nm_r = nm[:-3] + "_RR"
        elif nm.endswith("_L"):
            nm_r = nm[:-2] + "_R"
        if nm_r and nm_r in mesh_info:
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
        "mean_uv_coverage_fraction": round(float(np.mean(uv_areas)), 4),
        "uv_lr_max_asymmetry_pct": max(lr_deltas.values()) if lr_deltas else 0.0,
        "uv_lr_asymmetry_pct": lr_deltas,
        "meshes": mesh_info,
    }


# -----------------------------------------------------------------------------
# 3D Mechanical Clearance Audits (including cross-check vs Phase 07 Exterior!)
# -----------------------------------------------------------------------------
def _build_bvh(obj: bpy.types.Object) -> tuple[BVHTree, list[Vector]]:
    me = obj.data
    me.calc_loop_triangles()
    mw = obj.matrix_world
    verts = [mw @ v.co for v in me.vertices]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    return BVHTree.FromPolygons(verts, tris, all_triangles=True), verts


def _min_dist_mm(obj_a: bpy.types.Object, obj_b: bpy.types.Object) -> float:
    bvh_a, verts_a = _build_bvh(obj_a)
    bvh_b, verts_b = _build_bvh(obj_b)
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


def audit_mechanical_clearances(obj_map: dict[str, bpy.types.Object]) -> dict:
    # 1. Underside belly clearance across belly skids, transfer case, gearbox & front diff
    belly_parts = ["stratos_mech_underside_skids", "stratos_mech_transfercase", "stratos_mech_transmission", "stratos_mech_diff_F"]
    belly_min_z = {}
    for nm in belly_parts:
        ob = obj_map[nm]
        mw = ob.matrix_world
        belly_min_z[nm] = round(min((mw @ v.co).z for v in ob.data.vertices), 4)
    overall_belly_z = min(belly_min_z.values())

    # 2. Exhaust clearances to paired upright spares & fabricated rear axle
    ex_spares_mm = _min_dist_mm(obj_map["stratos_mech_exhaust_system"], obj_map["stratos_mech_spares"])
    ex_axle_mm = _min_dist_mm(obj_map["stratos_mech_exhaust_system"], obj_map["stratos_mech_axle_R"])

    # 3. Bilateral 4-corner brake caliper-to-wheel-barrel & caliper-to-rotor pad clearances
    brake_clearances = {}
    for corner in ("FL", "FR", "RL", "RR"):
        brake_clearances[f"caliper_{corner}_to_wheel_barrel_mm"] = _min_dist_mm(obj_map[f"stratos_mech_caliper_{corner}"], obj_map[f"stratos_mech_wheel_{corner}"])
        brake_clearances[f"caliper_{corner}_to_rotor_pad_gap_mm"] = _min_dist_mm(obj_map[f"stratos_mech_caliper_{corner}"], obj_map[f"stratos_mech_rotor_{corner}"])

    # 4. Non-mating mechanical subsystem collision screen (0 overlaps required across all pairs!)
    screen_pairs = [
        ("swaybar_F_to_coolant", "stratos_mech_swaybar_F", "stratos_mech_coolant_circuit"),
        ("swaybar_F_to_radiator", "stratos_mech_swaybar_F", "stratos_mech_radiator"),
        ("swaybar_F_to_diff_F", "stratos_mech_swaybar_F", "stratos_mech_diff_F"),
        ("swaybar_R_to_engine_block", "stratos_mech_swaybar_R", "stratos_mech_engine_block"),
        ("swaybar_R_to_exhaust", "stratos_mech_swaybar_R", "stratos_mech_exhaust_system"),
        ("swaybar_R_to_spares", "stratos_mech_swaybar_R", "stratos_mech_spares"),
        ("upperarm_FL_to_coilover_FL", "stratos_mech_upperarm_FL", "stratos_mech_coilover_FL"),
        ("upperarm_FR_to_coilover_FR", "stratos_mech_upperarm_FR", "stratos_mech_coilover_FR"),
        ("upperarm_FL_to_bypass_FL", "stratos_mech_upperarm_FL", "stratos_mech_bypass_FL"),
        ("upperarm_FR_to_bypass_FR", "stratos_mech_upperarm_FR", "stratos_mech_bypass_FR"),
        ("firewall_to_coolant", "stratos_mech_firewall_shield", "stratos_mech_coolant_circuit"),
        ("firewall_to_charge", "stratos_mech_firewall_shield", "stratos_mech_charge_circuit"),
        ("firewall_to_fuelcell", "stratos_mech_firewall_shield", "stratos_mech_fuelcell"),
        ("fan_L_to_radiator", "stratos_mech_fan_L", "stratos_mech_radiator"),
        ("fan_R_to_radiator", "stratos_mech_fan_R", "stratos_mech_radiator"),
        ("headers_to_frame", "stratos_mech_exhaust_headers", "stratos_mech_frame"),
    ]
    non_mating_mm = {}
    for label, a_nm, b_nm in screen_pairs:
        non_mating_mm[label] = _min_dist_mm(obj_map[a_nm], obj_map[b_nm])

    # 5. Cross-assembly clearance against Phase 07 Exterior (`stratos_hood`, `stratos_roof`, `stratos_backlight`, `stratos_skidplate_F`)
    ext_clearances = {}
    if EXTERIOR_BLEND.exists():
        col_tmp = ensure_collection("_TempExteriorCheck")
        want_ext = ("stratos_hood", "stratos_roof", "stratos_backlight", "stratos_skidplate_F")
        with bpy.data.libraries.load(str(EXTERIOR_BLEND), link=False) as (df, dt):
            dt.objects = [n for n in want_ext if n in df.objects]
        ext_obs = {}
        for ob in dt.objects:
            if ob is not None:
                col_tmp.objects.link(ob)
                ext_obs[ob.name] = ob
        if "stratos_roof" in ext_obs:
            ext_clearances["supercharger_to_roof_mm"] = _min_dist_mm(obj_map["stratos_mech_supercharger"], ext_obs["stratos_roof"])
            ext_clearances["charge_circuit_to_roof_mm"] = _min_dist_mm(obj_map["stratos_mech_charge_circuit"], ext_obs["stratos_roof"])
        if "stratos_backlight" in ext_obs:
            ext_clearances["charge_circuit_to_backlight_mm"] = _min_dist_mm(obj_map["stratos_mech_charge_circuit"], ext_obs["stratos_backlight"])
        if "stratos_skidplate_F" in ext_obs:
            ext_clearances["underside_skids_to_skidplate_F_mm"] = _min_dist_mm(obj_map["stratos_mech_underside_skids"], ext_obs["stratos_skidplate_F"])
        if "stratos_hood" in ext_obs:
            ext_clearances["radiator_to_hood_mm"] = _min_dist_mm(obj_map["stratos_mech_radiator"], ext_obs["stratos_hood"])
            ext_clearances["fuelcell_to_hood_mm"] = _min_dist_mm(obj_map["stratos_mech_fuelcell"], ext_obs["stratos_hood"])
            bvh_h, _ = _build_bvh(ext_obs["stratos_hood"])
            d_tw = min(bvh_h.find_nearest(V(br["start"]))[3] * 1000.0 for br in PF["frame_completion"]["shock_tower_braces"])
            ext_clearances["front_tower_brace_to_hood_mm"] = round(d_tw, 2)
        for ob in ext_obs.values():
            bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.collections.remove(col_tmp)

    overlaps = [k for k, v in non_mating_mm.items() if v <= 0.0] + [k for k, v in ext_clearances.items() if v <= 0.0]

    return {
        "belly_min_z_m": belly_min_z,
        "overall_belly_min_z_m": overall_belly_z,
        "exhaust_to_spares_mm": ex_spares_mm,
        "exhaust_to_rear_axle_mm": ex_axle_mm,
        "brakes_4corner_mm": brake_clearances,
        "caliper_FL_to_wheel_barrel_mm": brake_clearances["caliper_FL_to_wheel_barrel_mm"],
        "caliper_FR_to_wheel_barrel_mm": brake_clearances["caliper_FR_to_wheel_barrel_mm"],
        "caliper_RL_to_wheel_barrel_mm": brake_clearances["caliper_RL_to_wheel_barrel_mm"],
        "caliper_RR_to_wheel_barrel_mm": brake_clearances["caliper_RR_to_wheel_barrel_mm"],
        "caliper_FL_to_rotor_pad_gap_mm": brake_clearances["caliper_FL_to_rotor_pad_gap_mm"],
        "caliper_RL_to_rotor_pad_gap_mm": brake_clearances["caliper_RL_to_rotor_pad_gap_mm"],
        "non_mating_clearances_mm": non_mating_mm,
        "exterior_envelope_clearances_mm": ext_clearances,
        "non_mating_overlaps": overlaps,
        "non_mating_overlap_count": len(overlaps),
    }


# -----------------------------------------------------------------------------
# Smooth-Normal Collada 1.4.1 Exporter (Flexbodies + Local-Pivot Animated Props!)
# -----------------------------------------------------------------------------
def export_collada_141(objects: list[bpy.types.Object], materials: list[bpy.types.Material], out_path: Path, y_offset: float = 0.0) -> dict:
    NS = "http://www.collada.org/2005/11/COLLADASchema"
    root = ET.Element("COLLADA", {"xmlns": NS, "version": "1.4.1"})
    asset = ET.SubElement(root, "asset")
    contrib = ET.SubElement(asset, "contributor")
    ET.SubElement(contrib, "author").text = "Project Stratos"
    ET.SubElement(contrib, "authoring_tool").text = "Stratos Phase 08 Smooth-Normal Mechanical Collada Exporter (Blender 5.3.1)"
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

        # Props keep vertices in local pivot space (0,0,0) and write shifted world transform to <matrix>!
        # Flexbodies bake shifted world space directly into vertex positions with identity <matrix>!
        if is_prop:
            v_mat = Matrix.Identity(4)
            node_mat = shift_mat @ obj.matrix_world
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
            n_ids = []
            uv_ids = []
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
                ukey = (f"{u:.4f}", f"{v_c:.4f}")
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
# 12-Plate Mechanical Studio, Close-Up, Underside & Clothed Raking Renders
# -----------------------------------------------------------------------------
def render_mechanical_views(obj_map: dict[str, bpy.types.Object]) -> list[str]:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 18
    sc.cycles.max_bounces = 6
    sc.cycles.use_denoising = True
    sc.render.resolution_x = 1280
    sc.render.resolution_y = 720
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"

    world = bpy.data.worlds.new("MechStudioWorld")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.22, 0.25, 0.30, 1.0)
    bg.inputs["Strength"].default_value = 0.65

    bpy.ops.mesh.primitive_plane_add(size=36.0, location=(0.0, MID_Y, -0.002))
    ground = bpy.context.active_object
    ground.name = "StudioGround"
    gmat = bpy.data.materials.new("StudioGroundMat")
    gmat.use_nodes = True
    gmat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.18, 0.20, 0.23, 1.0)
    gmat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.72
    ground.data.materials.append(gmat)

    def add_area(name: str, loc, target, energy: float, w: float, h: float, color=(1.0, 0.96, 0.92)):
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

    tgt = Vector((0.0, MID_Y, 0.95))
    l_key = add_area("KeyLight", (4.5, MID_Y - 4.2, 4.8), tgt, 1100, 4.8, 3.2, (1.0, 0.96, 0.90))
    l_fill = add_area("FillLight", (-4.8, MID_Y + 2.2, 3.4), tgt, 680, 5.2, 2.4, (0.84, 0.91, 1.0))
    l_rim = add_area("RimLight", (1.6, MID_Y + 5.6, 3.6), tgt, 820, 4.5, 2.0, (1.0, 0.92, 0.84))
    l_under = add_area("UnderLight", (2.2, MID_Y - 1.0, -3.6), Vector((0.0, MID_Y, 0.50)), 0.0, 5.2, 3.0, (0.95, 0.97, 1.0))

    cam_d = bpy.data.cameras.new("MechCam")
    cam_o = bpy.data.objects.new("MechCam", cam_d)
    sc.collection.objects.link(cam_o)
    sc.camera = cam_o

    def aim(loc, look_at, lens=45.0, ortho=False, oscale=6.0, roll_z=0.0):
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

    # Load Phase 07 exterior hidden initially (unhidden ONLY for clothed raking shot!)
    ext_obs: list[bpy.types.Object] = []
    if EXTERIOR_BLEND.exists():
        col_ext = ensure_collection("90_Exterior_Context")
        with bpy.data.libraries.load(str(EXTERIOR_BLEND), link=False) as (df, dt):
            dt.objects = list(df.objects)
        for ob in dt.objects:
            if ob is not None:
                col_ext.objects.link(ob)
                ob.hide_render = True
                ext_obs.append(ob)

    def set_hidden(names: list[str], hide: bool):
        for n in names:
            if n in obj_map:
                obj_map[n].hide_render = hide

    shots = [
        ("hero_3q_front.png", (4.2, -2.9, 2.05), (0.0, MID_Y, 0.85), 42.0, False, 6.0, 0.0, "studio", []),
        ("hero_3q_rear.png", (-4.3, 6.2, 2.15), (0.0, MID_Y + 0.35, 0.92), 42.0, False, 6.0, 0.0, "studio", []),
        ("side_ortho.png", (7.6, MID_Y, 0.96), (0.0, MID_Y, 0.96), 50.0, True, 6.1, 0.0, "studio", []),
        ("top_ortho.png", (0.0, MID_Y, 8.2), (0.0, MID_Y, 0.85), 50.0, True, 6.2, 90.0, "studio", []),
        ("underside_ortho.png", (0.0, MID_Y, -6.2), (0.0, MID_Y, 0.45), 50.0, True, 6.1, -90.0, "underside", []),
        ("underside_3q_driveline.png", (-2.6, 0.65, -1.65), (0.0, 1.95, 0.56), 44.0, False, 4.0, 0.0, "underside", ["stratos_mech_underside_skids"]),
        ("detail_engine_charge.png", (1.65, 3.65, 1.88), (0.0, 2.68, 1.24), 48.0, False, 2.5, 0.0, "studio", ["stratos_mech_spares"]),
        ("detail_cooling_front.png", (0.48, 0.35, 1.24), (0.0, -0.46, 0.90), 40.0, False, 2.5, 0.0, "studio", ["stratos_mech_wheel_FL", "stratos_mech_tire_FL", "stratos_mech_fuelcell", "stratos_mech_coilover_FL", "stratos_mech_bypass_FL"]),
        ("detail_front_susp_brakes.png", (1.92, -0.95, 0.88), (0.72, 0.02, 0.64), 52.0, False, 2.2, 0.0, "studio", ["stratos_mech_wheel_FL", "stratos_mech_tire_FL"]),
        ("detail_rear_axle_exhaust.png", (2.15, 4.45, 1.18), (0.35, 3.12, 0.78), 46.0, False, 2.6, 0.0, "studio", ["stratos_mech_wheel_RL", "stratos_mech_tire_RL"]),
        ("detail_transfer_gearbox.png", (-0.95, 1.72, 0.52), (-0.02, 2.28, 0.64), 42.0, False, 2.0, 0.0, "studio", ["stratos_mech_underside_skids", "stratos_mech_firewall_shield", "stratos_mech_frame", "stratos_mech_fasteners_chassis", "stratos_mech_trailingarm_RR", "stratos_mech_wheel_FR", "stratos_mech_tire_FR", "stratos_mech_wheel_RR", "stratos_mech_tire_RR"]),
        ("raking_mechanical_clothed.png", (4.1, -2.8, 1.85), (0.0, MID_Y, 0.90), 44.0, False, 6.0, 0.0, "clothed_raking", []),
    ]

    rendered = []
    for fname, loc, look, lens, ortho, oscale, roll_z, mode, hide_list in shots:
        if ONLY_RENDERS is not None and fname not in ONLY_RENDERS:
            rendered.append(fname)
            continue
        ground.hide_render = (mode == "underside")
        for ob in ext_obs:
            # In clothed raking shot, hide hood & FL fender/eyebrow/tub to showcase nested mechanicals inside exterior!
            if mode == "clothed_raking":
                ob.hide_render = ob.name in ("stratos_hood", "stratos_hood_extractor", "stratos_fender_FL", "stratos_eyebrow_FL", "stratos_wheeltub_FL")
            else:
                ob.hide_render = True

        if mode == "underside":
            l_key.data.energy = 260
            l_fill.data.energy = 220
            l_rim.data.energy = 220
            l_under.data.energy = 580
            bg.inputs["Strength"].default_value = 0.50
        elif mode == "clothed_raking":
            l_key.location = Vector((5.6, MID_Y - 1.2, 1.65))
            l_key.rotation_euler = (tgt - l_key.location).to_track_quat("-Z", "Y").to_euler()
            l_key.data.energy = 1650
            l_fill.data.energy = 240
            l_rim.data.energy = 900
            l_under.data.energy = 0.0
            bg.inputs["Strength"].default_value = 0.28
        else:
            l_key.location = Vector((4.5, MID_Y - 4.2, 4.8))
            l_key.rotation_euler = (tgt - l_key.location).to_track_quat("-Z", "Y").to_euler()
            l_key.data.energy = 1100
            l_fill.data.energy = 680
            l_rim.data.energy = 820
            l_under.data.energy = 0.0
            bg.inputs["Strength"].default_value = 0.65

        set_hidden(hide_list, True)
        aim(loc, look, lens, ortho, oscale, roll_z)
        sc.render.filepath = str(RENDERS_DIR / fname)
        bpy.ops.render.render(write_still=True)
        set_hidden(hide_list, False)
        rendered.append(fname)

    return rendered


def main() -> None:
    log_path = OUT_DIR / "run.log"
    try:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        mats, m_idx = build_materials()

        all_objs: list[bpy.types.Object] = []
        all_objs.extend(build_engine_and_charge(mats, m_idx))
        all_objs.extend(build_cooling_and_fuel(mats, m_idx))
        all_objs.extend(build_gearbox_and_driveline(mats, m_idx))
        all_objs.extend(build_suspension_and_travel_limits(mats, m_idx))
        all_objs.extend(build_brakes_and_wheels(mats, m_idx))
        all_objs.extend(build_exhaust(mats, m_idx))
        all_objs.extend(build_frame_underside_fasteners(mats, m_idx))

        # 1. Save editable non-destructive source .blend (with live BEVEL modifiers preserved!)
        source_live_modifiers = sum(len(o.modifiers) for o in all_objs)
        SOURCE_BLEND.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(SOURCE_BLEND))

        # 2. Bake production meshes, assign 40-deg auto-smooth normals, Smart-UV + L/R KDTree mirror
        topo_report = bake_and_uv_production(all_objs)
        obj_map = {o.name: o for o in all_objs}

        # 3. Save baked game-ready production .blend (clean, no studio camera/lights)
        PROD_BLEND.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(PROD_BLEND))

        # 4. Run 3D clearance audits (including cross-assembly check against Phase 07 exterior!)
        clearances = audit_mechanical_clearances(obj_map)

        # 5. Export smooth-normal Collada 1.4.1 DAE (shifted Y -1.60 m; local-pivot animated props!)
        dae_info = export_collada_141(all_objs, mats, DAE_PATH, y_offset=Y_EXPORT_OFFSET)

        # 6. Render 12 visual verification plates if --render passed
        renders = render_mechanical_views(obj_map) if DO_RENDER else []

        # Bounds across full vehicle mechanicals
        all_pts = [o.matrix_world @ v.co for o in all_objs for v in o.data.vertices]
        bmin = [round(min(p[i] for p in all_pts), 4) for i in range(3)]
        bmax = [round(max(p[i] for p in all_pts), 4) for i in range(3)]

        report = {
            "phase": "08_mechanical_mesh",
            "blender_version": bpy.app.version_string.split()[0],
            "source_blend": str(SOURCE_BLEND.relative_to(ROOT)).replace("\\", "/") if SOURCE_BLEND.is_relative_to(ROOT) else str(SOURCE_BLEND),
            "source_live_modifiers_count": source_live_modifiers,
            "production_blend": str(PROD_BLEND.relative_to(ROOT)).replace("\\", "/") if PROD_BLEND.is_relative_to(ROOT) else str(PROD_BLEND),
            "bounds_m": {"min_m": bmin, "max_m": bmax, "extent_m": [round(bmax[i] - bmin[i], 4) for i in range(3)]},
            "topology_and_uv": topo_report,
            "clearances": clearances,
            "collada_export": dae_info,
            "renders": renders,
        }
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\r\n")

        summary = (
            f"OK {topo_report['mesh_count']} meshes ({topo_report['flexbody_count']} flex + {topo_report['animated_prop_count']} props), "
            f"{topo_report['total_triangles']} tris, {topo_report['total_non_manifold_edges']} non-manifold, "
            f"UV={topo_report['mean_uv_coverage_fraction']*100:.1f}% (L/R asym={topo_report['uv_lr_max_asymmetry_pct']}%), "
            f"src_mods={source_live_modifiers}, overlaps={clearances['non_mating_overlap_count']}, "
            f"belly_min_z={clearances['overall_belly_min_z_m']}m, ex_spares={clearances['exhaust_to_spares_mm']}mm, "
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
