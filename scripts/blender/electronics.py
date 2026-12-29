"""Phase 12 Stratos Electronics Blender Builder, BVH Clearance Auditor & Collada Exporter.

Builds 29 additive game-ready meshes for Phase 12 without modifying any frozen Phase 01-11
`.blend` or `.dae` assets:
- 19 per-circuit exterior LED lamp optics (L/R DRL blades, lowbeam projectors, highbeam
  boosters, front turn signals, wing-mirror repeaters, rear ruby C-guides, rear amber turn
  bars, rear white reverse lamps, forward 24-LED roof bar, rear center 12-LED CHMSL brake
  bar, and rear outer 12-LED Baja amber chase pods). Each optic sits cleanly proud
  (+1.5 to +2.5 mm) of the darkened Phase 07 lamp backing and inside the outer polycarbonate
  lens shields (zero Z-fighting).
- 4 static cockpit electronics meshes: 2 exact-fit full-UV [0,1]x[0,1] live HTML5 cockpit
  display planes (`stratos_elec_screen_cluster`, `stratos_elec_screen_nav`), 1 7-LED
  progressive RPM shift-light strip (`stratos_elec_shift_bar`), and 1 7-channel cockpit
  switch LED & start-ring indicator kit (`stratos_elec_switch_leds`).
- 6 local-pivot animated cockpit switch & steering-column stalk props:
  `stratos_elec_stalk_signal`, `stratos_elec_stalk_aux`, `stratos_elec_knob_lights`,
  `stratos_elec_knob_drivemode`, `stratos_elec_switch_lightbar`, `stratos_elec_button_hazard`.

Outputs:
- `blender/master/STRATOS_ELECTRONICS_SOURCE.blend` (editable source with live BEVEL modifiers)
- `blender/production/STRATOS_ELECTRONICS.blend` (baked production meshes)
- `mod/vehicles/stratos/stratos_electronics.dae` (angle-weighted smooth-normal Collada 1.4.1, Z_UP, Y - 1.60 m)
- `tests/validation/electronics_mesh.json` (mesh quality, UV, BVH clearance, driver-eye cluster sightline & name-collision report)
- 6 Cycles studio & diagnostic plates under `renders/electronics/`
"""
from __future__ import annotations

import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "blender"))
import exterior as ext_mod  # noqa: E402

SPEC = json.loads((ROOT / "engineering" / "electronics" / "electronics_spec.json").read_text(encoding="utf-8"))
EXT_SPEC = json.loads((ROOT / "engineering" / "exterior" / "exterior_spec.json").read_text(encoding="utf-8"))

Y_OFFSET = float(SPEC["beamng_y_offset_m"])  # -1.60 m
OUT_SOURCE = ROOT / "blender" / "master" / "STRATOS_ELECTRONICS_SOURCE.blend"
OUT_PROD = ROOT / "blender" / "production" / "STRATOS_ELECTRONICS.blend"
OUT_DAE = ROOT / "mod" / "vehicles" / "stratos" / "stratos_electronics.dae"
OUT_MESH_JSON = ROOT / "tests" / "validation" / "electronics_mesh.json"
OUT_RENDERS = ROOT / "renders" / "electronics"
LOG_PATH = ROOT / "builds" / "electronics_blender.log"


def fit_flare(p: tuple[float, float, float]) -> tuple[float, float, float]:
    return ext_mod.fit_flare(p, apply_outer=True)


def arc(a: float, b: float, n: int) -> list[float]:
    return [a + (b - a) * i / (n - 1) for i in range(n)]


def section_x(y: float) -> float:
    return float(ext_mod.section(y)[0])


def hl_lens(s: int, x: float, z: float, d: float = 0.0) -> Vector:
    return Vector(
        fit_flare(
            (
                s * (x + 0.235 * max(0.0, x - 0.49)),
                -0.827 + 0.157 * ((x - 0.48) / 0.54) ** 2 + 0.018 * (1.17 - z) - d,
                z,
            )
        )
    )


def rear_face(s: int, x: float, z: float) -> Vector:
    return Vector(fit_flare((s * x, 4.170 - 0.083 * ((x - 0.761) / 0.32) ** 2 - 0.091 * (1.40 - z), z)))


def tail_lamp(s: int, x: float, z: float, d: float = 0.028) -> Vector:
    p = rear_face(s, x, z)
    return Vector((p.x, p.y + d, p.z))


def tail_wrap(s: int, y: float, z: float, d: float = 0.012) -> Vector:
    return Vector(fit_flare((s * (section_x(y) + d - 0.038 * (1.40 - z)), y, z)))


# -----------------------------------------------------------------------------
# Materials (distinct per-circuit glowMap names; zero collision with Phase 05-11!)
# -----------------------------------------------------------------------------
MAT_DEFS: dict[str, tuple[tuple[float, float, float], float, float, tuple[float, float, float], float]] = {
    # name: (base_rgb, metallic, roughness, emissive_rgb, emissive_strength_cycles)
    "stratos_elec_hl_drl_L": ((0.92, 0.96, 1.00), 0.10, 0.12, (0.94, 0.97, 1.00), 12.0),
    "stratos_elec_hl_drl_R": ((0.92, 0.96, 1.00), 0.10, 0.12, (0.94, 0.97, 1.00), 12.0),
    "stratos_elec_hl_low_L": ((0.95, 0.97, 1.00), 0.10, 0.10, (0.96, 0.98, 1.00), 22.0),
    "stratos_elec_hl_low_R": ((0.95, 0.97, 1.00), 0.10, 0.10, (0.96, 0.98, 1.00), 22.0),
    "stratos_elec_hl_high_L": ((0.96, 0.98, 1.00), 0.10, 0.10, (1.00, 0.99, 0.98), 32.0),
    "stratos_elec_hl_high_R": ((0.96, 0.98, 1.00), 0.10, 0.10, (1.00, 0.99, 0.98), 32.0),
    "stratos_elec_hl_sig_L": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 18.0),
    "stratos_elec_hl_sig_R": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 18.0),
    "stratos_elec_mir_sig_L": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 14.0),
    "stratos_elec_mir_sig_R": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 14.0),
    "stratos_elec_tl_run_L": ((0.90, 0.04, 0.03), 0.08, 0.12, (1.00, 0.06, 0.03), 18.0),
    "stratos_elec_tl_run_R": ((0.90, 0.04, 0.03), 0.08, 0.12, (1.00, 0.06, 0.03), 18.0),
    "stratos_elec_tl_sig_L": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 16.0),
    "stratos_elec_tl_sig_R": ((1.00, 0.44, 0.03), 0.08, 0.14, (1.00, 0.42, 0.02), 16.0),
    "stratos_elec_tl_rev_L": ((0.94, 0.96, 1.00), 0.08, 0.12, (0.96, 0.98, 1.00), 14.0),
    "stratos_elec_tl_rev_R": ((0.94, 0.96, 1.00), 0.08, 0.12, (0.96, 0.98, 1.00), 14.0),
    "stratos_elec_lightbar_F_led": ((0.96, 0.98, 1.00), 0.10, 0.10, (0.98, 0.99, 1.00), 28.0),
    "stratos_elec_lightbar_R_chmsl": ((0.92, 0.04, 0.03), 0.08, 0.12, (1.00, 0.05, 0.02), 20.0),
    "stratos_elec_lightbar_R_chase": ((1.00, 0.46, 0.02), 0.08, 0.14, (1.00, 0.44, 0.02), 16.0),
    # Cockpit live HTML screens
    "stratos_gauges_screen": ((0.03, 0.05, 0.08), 0.12, 0.10, (0.14, 0.72, 0.96), 4.5),
    "stratos_nav_screen": ((0.04, 0.05, 0.06), 0.12, 0.10, (0.96, 0.52, 0.12), 4.0),
    # 7 progressive shift LEDs
    "stratos_shift_led_1": ((0.08, 0.85, 0.25), 0.05, 0.18, (0.10, 0.95, 0.28), 8.0),
    "stratos_shift_led_2": ((0.08, 0.85, 0.25), 0.05, 0.18, (0.10, 0.95, 0.28), 8.0),
    "stratos_shift_led_3": ((0.08, 0.85, 0.25), 0.05, 0.18, (0.10, 0.95, 0.28), 8.0),
    "stratos_shift_led_4": ((1.00, 0.62, 0.04), 0.05, 0.18, (1.00, 0.65, 0.04), 10.0),
    "stratos_shift_led_5": ((1.00, 0.62, 0.04), 0.05, 0.18, (1.00, 0.65, 0.04), 10.0),
    "stratos_shift_led_6": ((1.00, 0.08, 0.04), 0.05, 0.18, (1.00, 0.08, 0.04), 14.0),
    "stratos_shift_led_7": ((1.00, 0.08, 0.04), 0.05, 0.18, (1.00, 0.08, 0.04), 14.0),
    # Cockpit switch status LEDs & illuminated rings
    "stratos_sw_led_ign": ((0.10, 0.92, 0.34), 0.05, 0.18, (0.10, 0.95, 0.35), 7.0),
    "stratos_sw_led_lights": ((0.12, 0.78, 0.98), 0.05, 0.18, (0.14, 0.82, 1.00), 7.0),
    "stratos_sw_led_lightbar": ((1.00, 0.56, 0.06), 0.05, 0.18, (1.00, 0.58, 0.06), 8.0),
    "stratos_sw_led_hazard": ((1.00, 0.08, 0.05), 0.05, 0.18, (1.00, 0.08, 0.05), 9.0),
    "stratos_sw_led_4wd": ((1.00, 0.42, 0.05), 0.05, 0.18, (1.00, 0.44, 0.05), 7.0),
    "stratos_sw_led_esc": ((0.96, 0.76, 0.08), 0.05, 0.18, (0.98, 0.78, 0.08), 7.0),
    "stratos_sw_ring_start": ((1.00, 0.32, 0.04), 0.10, 0.20, (1.00, 0.34, 0.04), 6.0),
    "stratos_sw_hazard_cap": ((0.76, 0.04, 0.04), 0.05, 0.26, (0.98, 0.06, 0.04), 6.0),
    # Hardware finishes for animated stalks/knobs
    "stratos_elec_billet_dark": ((0.14, 0.15, 0.17), 0.82, 0.38, (0.0, 0.0, 0.0), 0.0),
    "stratos_elec_billet_orange": ((0.86, 0.24, 0.04), 0.65, 0.40, (0.0, 0.0, 0.0), 0.0),
    "stratos_elec_index_white": ((0.92, 0.94, 0.96), 0.05, 0.25, (0.95, 0.96, 1.00), 4.0),
}


def ensure_collection(name: str) -> bpy.types.Collection:
    if name in bpy.data.collections:
        return bpy.data.collections[name]
    col = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(col)
    return col


def build_materials() -> tuple[list[bpy.types.Material], dict[str, int]]:
    mats: list[bpy.types.Material] = []
    idx: dict[str, int] = {}
    for name, (rgb, met, rough, er, es) in MAT_DEFS.items():
        mat = bpy.data.materials.new(name=name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Base Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
        bsdf.inputs["Metallic"].default_value = met
        bsdf.inputs["Roughness"].default_value = rough
        if es > 0.0:
            bsdf.inputs["Emission Color"].default_value = (er[0], er[1], er[2], 1.0)
            bsdf.inputs["Emission Strength"].default_value = es
        idx[name] = len(mats)
        mats.append(mat)
    return mats, idx


def _tag_faces(verts, mat_idx: int) -> None:
    vset = set(verts)
    for v in verts:
        for f in v.link_faces:
            if all(fv in vset for fv in f.verts):
                f.material_index = mat_idx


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


def add_hollow_ring_bm(
    bm: bmesh.types.BMesh,
    p0: Vector,
    p1: Vector,
    r_out: float,
    r_in: float,
    segs: int = 24,
    mat_idx: int = 0,
) -> None:
    vec = p1 - p0
    if vec.length < 1e-6:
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
        for verts in (
            (r0o[k], r0o[k1], r1o[k1], r1o[k]),
            (r0i[k1], r0i[k], r1i[k], r1i[k1]),
            (r0i[k], r0i[k1], r0o[k1], r0o[k]),
            (r1o[k], r1o[k1], r1i[k1], r1i[k]),
        ):
            f = bm.faces.new(verts)
            f.material_index = mat_idx


def add_pipe_bm(
    bm: bmesh.types.BMesh,
    pts: list[Vector],
    radius: float,
    segs: int = 10,
    mat_idx: int = 0,
) -> None:
    clean = [pts[0]]
    for p in pts[1:]:
        if (p - clean[-1]).length > 1e-5:
            clean.append(p)
    if len(clean) < 2:
        return
    rings = []
    prev_x = None
    for i, pt in enumerate(clean):
        if i == 0:
            t = (clean[1] - clean[0]).normalized()
        elif i == len(clean) - 1:
            t = (clean[-1] - clean[-2]).normalized()
        else:
            t = ((clean[i] - clean[i - 1]).normalized() + (clean[i + 1] - clean[i]).normalized())
            t = t.normalized() if t.length > 1e-5 else (clean[i + 1] - clean[i]).normalized()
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
            ring.append(bm.verts.new(pt + (x_ax * math.cos(ang) + y_ax * math.sin(ang)) * radius))
        rings.append(ring)
    for i in range(len(clean) - 1):
        for k in range(segs):
            k1 = (k + 1) % segs
            f = bm.faces.new((rings[i][k], rings[i][k1], rings[i + 1][k1], rings[i + 1][k]))
            f.material_index = mat_idx
    f0 = bm.faces.new(list(reversed(rings[0])))
    f0.material_index = mat_idx
    f1 = bm.faces.new(rings[-1])
    f1.material_index = mat_idx


def add_slab_bm(bm: bmesh.types.BMesh, pts: list[Vector], offset: Vector, mat_idx: int = 0) -> None:
    va = [bm.verts.new(p) for p in pts]
    vb = [bm.verts.new(p + offset) for p in pts]
    f0 = bm.faces.new(va)
    f0.material_index = mat_idx
    f1 = bm.faces.new(list(reversed(vb)))
    f1.material_index = mat_idx
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        fs = bm.faces.new((va[i], va[j], vb[j], vb[i]))
        fs.material_index = mat_idx


def finalize_bmesh_obj(
    name: str,
    bm: bmesh.types.BMesh,
    mats: list[bpy.types.Material],
    col: bpy.types.Collection,
    pivot: Vector | None = None,
    bevel_w: float = 0.0,
) -> bpy.types.Object:
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if pivot is not None:
        bmesh.ops.translate(bm, vec=-pivot, verts=bm.verts)
    used_indices = sorted({f.material_index for f in bm.faces})
    remap = {old: new for new, old in enumerate(used_indices)}
    for f in bm.faces:
        f.material_index = remap[f.material_index]
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for oi in used_indices:
        me.materials.append(mats[oi])
    obj = bpy.data.objects.new(name, me)
    if pivot is not None:
        obj.location = pivot
    col.objects.link(obj)
    if bevel_w > 0.0:
        mod = obj.modifiers.new("Bevel", "BEVEL")
        mod.width = bevel_w
        mod.segments = 2
        mod.limit_method = "ANGLE"
        mod.angle_limit = math.radians(35.0)
        mod.harden_normals = False
    return obj


def build_exterior_optics(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("01_Exterior_LED_Optics")
    objs: list[bpy.types.Object] = []

    wm = EXT_SPEC["closures_and_hardware"]["wing_mirror_L"]

    for s, suf in ((1, "L"), (-1, "R")):
        # 1. Headlight DRL blades (proud +2.2 mm forward of static backing, behind d=0.020 glass)
        bm = bmesh.new()
        add_pipe_bm(
            bm,
            [hl_lens(s, x, z, 0.0145) for x, z in [(0.509, 1.153), (0.602, 1.102), (0.791, 1.126), (0.954, 1.151)]],
            0.0108,
            segs=10,
            mat_idx=m[f"stratos_elec_hl_drl_{suf}"],
        )
        add_pipe_bm(
            bm,
            [hl_lens(s, x, z, 0.0145) for x, z in [(0.972, 1.227), (0.954, 1.151), (0.916, 1.013), (0.886, 1.004), (0.686, 0.977)]],
            0.0118,
            segs=10,
            mat_idx=m[f"stratos_elec_hl_drl_{suf}"],
        )
        objs.append(finalize_bmesh_obj(f"stratos_elec_hl_drl_{suf}", bm, mats, col))

        # 2. Headlight Low-Beam Matrix Projectors (outer 2 cubes k=1, 2)
        bm = bmesh.new()
        for k in (1, 2):
            xk = 0.598 + 0.116 * k
            zk = 1.134 + 0.015 * k
            pts = [hl_lens(s, u, v, 0.0152) for u, v in [(xk, zk), (xk + 0.017, zk + 0.035), (xk + 0.090, zk + 0.047), (xk + 0.072, zk + 0.010)]]
            if s == -1:
                pts = list(reversed(pts))
            add_slab_bm(bm, pts, Vector((0.0, 0.008, 0.0)), mat_idx=m[f"stratos_elec_hl_low_{suf}"])
        objs.append(finalize_bmesh_obj(f"stratos_elec_hl_low_{suf}", bm, mats, col))

        # 3. Headlight High-Beam Inner Matrix Booster (inner cube k=0 + upper laser strip)
        bm = bmesh.new()
        xk = 0.598
        zk = 1.134
        pts = [hl_lens(s, u, v, 0.0152) for u, v in [(xk, zk), (xk + 0.017, zk + 0.035), (xk + 0.090, zk + 0.047), (xk + 0.072, zk + 0.010)]]
        if s == -1:
            pts = list(reversed(pts))
        add_slab_bm(bm, pts, Vector((0.0, 0.008, 0.0)), mat_idx=m[f"stratos_elec_hl_high_{suf}"])
        add_pipe_bm(
            bm,
            [hl_lens(s, x, z, 0.0148) for x, z in [(0.784, 1.043), (0.872, 1.057)]],
            0.0098,
            segs=8,
            mat_idx=m[f"stratos_elec_hl_high_{suf}"],
        )
        objs.append(finalize_bmesh_obj(f"stratos_elec_hl_high_{suf}", bm, mats, col))

        # 4. Headlight Front Amber Turn Signal (wrap-around outer amber strip + lower brow signal bar)
        bm = bmesh.new()
        add_pipe_bm(
            bm,
            [Vector(fit_flare((s * (p[0] + 0.003), p[1] - 0.002, p[2]))) for p in [(1.080, -0.660, 1.217), (1.121, -0.603, 1.247), (1.168, -0.493, 1.284)]],
            0.0072,
            segs=8,
            mat_idx=m[f"stratos_elec_hl_sig_{suf}"],
        )
        add_pipe_bm(
            bm,
            [hl_lens(s, x, z, 0.0155) for x, z in [(0.625, 1.015), (0.765, 1.028), (0.875, 1.042)]],
            0.0082,
            segs=8,
            mat_idx=m[f"stratos_elec_hl_sig_{suf}"],
        )
        objs.append(finalize_bmesh_obj(f"stratos_elec_hl_sig_{suf}", bm, mats, col))

        # 5. Wing Mirror Leading-Edge Amber Turn Repeater (attached to deformable door!)
        bm = bmesh.new()
        p_h = Vector((s * wm["housing_center"][0], wm["housing_center"][1], wm["housing_center"][2]))
        add_box_bm(
            bm,
            p_h + Vector((s * 0.022, -0.0455, 0.0)),
            (0.090, 0.007, 0.013),
            mat_idx=m[f"stratos_elec_mir_sig_{suf}"],
            rot_euler=(0.0, 0.0, -s * 0.14),
        )
        objs.append(finalize_bmesh_obj(f"stratos_elec_mir_sig_{suf}", bm, mats, col))

        # 6. Rear Taillight Ruby C-Guide & Wrap Running/Brake LED
        bm = bmesh.new()
        add_pipe_bm(
            bm,
            [tail_lamp(s, x, z, 0.055) for x, z in [(0.780, 1.352), (0.937, 1.338), (0.969, 1.315), (0.950, 1.120), (0.924, 1.086), (0.791, 1.094)]],
            0.0180,
            segs=10,
            mat_idx=m[f"stratos_elec_tl_run_{suf}"],
        )
        add_pipe_bm(
            bm,
            [tail_wrap(s, y, z, 0.035) for y, z in [(3.949, 1.331), (4.025, 1.336), (4.057, 1.294), (4.065, 1.135), (4.126, 1.115), (4.137, 1.110)]]
            + [tail_lamp(s, 0.952, 1.108, 0.055)],
            0.0110,
            segs=8,
            mat_idx=m[f"stratos_elec_tl_run_{suf}"],
        )
        objs.append(finalize_bmesh_obj(f"stratos_elec_tl_run_{suf}", bm, mats, col))

        # 7. Rear Dedicated Amber Turn-Signal Optic Bar (nested cleanly above reverse optic inside C-guide!)
        bm = bmesh.new()
        sig_p = [tail_lamp(s, u, v, 0.052) for u, v in [(0.788, 1.242), (0.916, 1.236), (0.916, 1.284), (0.788, 1.290)]]
        if s == -1:
            sig_p = list(reversed(sig_p))
        add_slab_bm(bm, sig_p, Vector((0.0, -0.014, 0.0)), mat_idx=m[f"stratos_elec_tl_sig_{suf}"])
        objs.append(finalize_bmesh_obj(f"stratos_elec_tl_sig_{suf}", bm, mats, col))

        # 8. Rear Dedicated White LED Reverse Lamp Optic
        bm = bmesh.new()
        rev_p = [tail_lamp(s, u, v, 0.052) for u, v in [(0.793, 1.166), (0.875, 1.166), (0.875, 1.219), (0.793, 1.219)]]
        if s == -1:
            rev_p = list(reversed(rev_p))
        add_slab_bm(bm, rev_p, Vector((0.0, -0.014, 0.0)), mat_idx=m[f"stratos_elec_tl_rev_{suf}"])
        objs.append(finalize_bmesh_obj(f"stratos_elec_tl_rev_{suf}", bm, mats, col))

    # 9. Roof Forward 24-LED Off-Road Lightbar Array
    bm_lbf = bmesh.new()
    y_lb, z_lb, w_lb, d_lb = 1.069, 1.884, 0.546, -1.0
    for x in arc(-w_lb + 0.024, w_lb - 0.024, 24):
        add_box_bm(
            bm_lbf,
            Vector((x, y_lb + d_lb * (0.0375 - 0.135 * x * x), z_lb - 0.056 * x * x)),
            (0.029, 0.012, 0.027),
            mat_idx=m["stratos_elec_lightbar_F_led"],
        )
    objs.append(finalize_bmesh_obj("stratos_elec_lightbar_F_led", bm_lbf, mats, col))

    # 10 & 11. Roof Rear Lightbar split into Center 12-LED CHMSL Brake Bar + Outer 6+6 Baja Amber Chase Pods
    bm_chmsl = bmesh.new()
    bm_chase = bmesh.new()
    y_lbr, z_lbr, w_lbr, d_lbr = 2.171, 1.862, 0.527, 1.0
    xs_r = arc(-w_lbr + 0.024, w_lbr - 0.024, 24)
    for i_x, x in enumerate(xs_r):
        pt = Vector((x, y_lbr + d_lbr * (0.0375 - 0.135 * x * x), z_lbr - 0.056 * x * x))
        if 6 <= i_x < 18:
            add_box_bm(bm_chmsl, pt, (0.029, 0.012, 0.027), mat_idx=m["stratos_elec_lightbar_R_chmsl"])
        else:
            add_box_bm(bm_chase, pt, (0.029, 0.012, 0.027), mat_idx=m["stratos_elec_lightbar_R_chase"])
    objs.append(finalize_bmesh_obj("stratos_elec_lightbar_R_chmsl", bm_chmsl, mats, col))
    objs.append(finalize_bmesh_obj("stratos_elec_lightbar_R_chase", bm_chase, mats, col))
    return objs


def make_display_plane(
    name: str,
    center: Vector,
    width: float,
    height: float,
    pitch_deg: float,
    yaw_deg: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
) -> bpy.types.Object:
    """Create a watertight ultra-thin (1.6 mm) display panel whose +Y aft-facing front face has exact upright [0,1]x[0,1] UVs."""
    bm = bmesh.new()
    hw, hh, ht = width * 0.5, height * 0.5, 0.0008
    rot = Euler((math.radians(pitch_deg), 0.0, math.radians(yaw_deg)), "XYZ").to_matrix().to_4x4()
    xf = Matrix.Translation(center) @ rot

    # Looking from driver (+Y looking toward -Y): driver's left is +X, driver's right is -X, up is +Z
    # So U=0 at +hw (left), U=1 at -hw (right), V=0 at -hh (bottom), V=1 at +hh (top)!
    v_bl = bm.verts.new(xf @ Vector((+hw, +ht, -hh)))
    v_br = bm.verts.new(xf @ Vector((-hw, +ht, -hh)))
    v_tr = bm.verts.new(xf @ Vector((-hw, +ht, +hh)))
    v_tl = bm.verts.new(xf @ Vector((+hw, +ht, +hh)))

    b_bl = bm.verts.new(xf @ Vector((+hw, -ht, -hh)))
    b_br = bm.verts.new(xf @ Vector((-hw, -ht, -hh)))
    b_tr = bm.verts.new(xf @ Vector((-hw, -ht, +hh)))
    b_tl = bm.verts.new(xf @ Vector((+hw, -ht, +hh)))

    f_front = bm.faces.new((v_bl, v_br, v_tr, v_tl))
    f_back = bm.faces.new((b_br, b_bl, b_tl, b_tr))
    bm.faces.new((v_bl, b_bl, b_br, v_br))
    bm.faces.new((v_tr, b_tr, b_tl, v_tl))
    bm.faces.new((v_tl, b_tl, b_bl, v_bl))
    bm.faces.new((v_br, b_br, b_tr, v_tr))

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    uv_layer = bm.loops.layers.uv.new("UVMap")
    # Map front face cleanly to exact upright [0,1] x [0,1]
    front_uvs = {v_bl: (0.0, 0.0), v_br: (1.0, 0.0), v_tr: (1.0, 1.0), v_tl: (0.0, 1.0)}
    for f in bm.faces:
        f.material_index = 0
        if f is f_front:
            for l in f.loops:
                l[uv_layer].uv = front_uvs[l.vert]
        else:
            # Tiny clean non-degenerate corner UV for thin back/rim faces so 0 collapsed UV tris
            coords = [(0.002, 0.002), (0.012, 0.002), (0.012, 0.012), (0.002, 0.012)]
            for idx_l, l in enumerate(f.loops):
                l[uv_layer].uv = coords[idx_l % 4]

    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mat)
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    return obj


def build_cockpit_displays_and_leds(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("02_Cockpit_Live_Displays_And_LEDs")
    objs: list[bpy.types.Object] = []

    dc = SPEC["displays"]["driver_cluster"]
    objs.append(
        make_display_plane(
            dc["mesh"],
            Vector(dc["center_eng_m"]),
            dc["size_m"][0],
            dc["size_m"][2],
            dc["pitch_deg"],
            dc["yaw_deg"],
            mats[m[dc["material"]]],
            col,
        )
    )
    cn = SPEC["displays"]["codriver_nav"]
    objs.append(
        make_display_plane(
            cn["mesh"],
            Vector(cn["center_eng_m"]),
            cn["size_m"][0],
            cn["size_m"][2],
            cn["pitch_deg"],
            cn["yaw_deg"],
            mats[m[cn["material"]]],
            col,
        )
    )

    # 7-LED progressive RPM shift-light strip nested cleanly in front of binnacle lip
    bm_sh = bmesh.new()
    drv_rot = (math.radians(9.0), 0.0, 0.0)
    for i_led in range(7):
        # Left-to-right from driver POV: driver's left is +X (0.481+0.090) -> right is -X (0.481-0.090)
        lx = 0.481 + 0.090 - i_led * 0.030
        add_box_bm(
            bm_sh,
            Vector((lx, 1.016, 1.366)),
            (0.021, 0.004, 0.0075),
            mat_idx=m[f"stratos_shift_led_{i_led + 1}"],
            rot_euler=drv_rot,
        )
    objs.append(finalize_bmesh_obj("stratos_elec_shift_bar", bm_sh, mats, col))

    # 6 Center-Dash Toggle Status LED Jewels (aligned cleanly along the angled (-10 deg X, +6 deg Z) switch pod face!)
    bm_sw = bmesh.new()
    pod_xf = Matrix.Translation(Vector((0.0, 0.992, 1.248))) @ Euler((math.radians(-10.0), 0.0, math.radians(6.0)), "XYZ").to_matrix().to_4x4()
    led_mats = [
        "stratos_sw_led_ign",
        "stratos_sw_led_lights",
        "stratos_sw_led_lightbar",
        "stratos_sw_led_hazard",
        "stratos_sw_led_4wd",
        "stratos_sw_led_esc",
    ]
    for idx_sw, mname in enumerate(led_mats):
        lx = 0.088 - idx_sw * 0.035  # left-to-right from driver POV
        p0 = pod_xf @ Vector((lx, 0.0220, 0.014))
        p1 = pod_xf @ Vector((lx, 0.0275, 0.014))
        add_cylinder_bm(bm_sw, p0, p1, 0.0052, 0.0045, segs=12, mat_idx=m[mname])
    # Illuminated halo ring framing the Push-To-Start button at (0.072, 1.022, 1.218)
    add_hollow_ring_bm(
        bm_sw,
        Vector((0.072, 1.0225, 1.218)),
        Vector((0.072, 1.0265, 1.218)),
        0.0172,
        0.0138,
        segs=24,
        mat_idx=m["stratos_sw_ring_start"],
    )
    objs.append(finalize_bmesh_obj("stratos_elec_switch_leds", bm_sw, mats, col))
    return objs


def build_animated_switches(mats: list, m: dict[str, int]) -> list[bpy.types.Object]:
    col = ensure_collection("03_Cockpit_Animated_Switches_And_Stalks")
    objs: list[bpy.types.Object] = []
    sw_cfg = SPEC["animated_switches"]

    # 1. Left Steering-Column Turn-Signal & High-Beam Stalk (`stratos_elec_stalk_signal`)
    p_sig = Vector(sw_cfg["stratos_elec_stalk_signal"]["pivot_eng_m"])
    bm = bmesh.new()
    add_cylinder_bm(bm, p_sig, p_sig + Vector((0.095, 0.010, 0.006)), 0.0062, 0.0052, segs=12, mat_idx=m["stratos_elec_billet_dark"])
    add_cylinder_bm(bm, p_sig + Vector((0.088, 0.009, 0.005)), p_sig + Vector((0.122, 0.013, 0.008)), 0.0085, 0.0092, segs=14, mat_idx=m["stratos_elec_billet_dark"])
    add_cylinder_bm(bm, p_sig + Vector((0.114, 0.012, 0.007)), p_sig + Vector((0.123, 0.013, 0.008)), 0.0094, 0.0080, segs=14, mat_idx=m["stratos_elec_billet_orange"])
    objs.append(finalize_bmesh_obj("stratos_elec_stalk_signal", bm, mats, col, pivot=p_sig, bevel_w=0.0008))

    # 2. Right Steering-Column Drive-Mode / Aux Stalk (`stratos_elec_stalk_aux`)
    p_aux = Vector(sw_cfg["stratos_elec_stalk_aux"]["pivot_eng_m"])
    bm = bmesh.new()
    add_cylinder_bm(bm, p_aux, p_aux + Vector((-0.085, 0.010, 0.005)), 0.0062, 0.0052, segs=12, mat_idx=m["stratos_elec_billet_dark"])
    add_cylinder_bm(bm, p_aux + Vector((-0.078, 0.009, 0.005)), p_aux + Vector((-0.110, 0.012, 0.007)), 0.0085, 0.0092, segs=14, mat_idx=m["stratos_elec_billet_dark"])
    add_cylinder_bm(bm, p_aux + Vector((-0.102, 0.011, 0.006)), p_aux + Vector((-0.111, 0.012, 0.007)), 0.0094, 0.0080, segs=14, mat_idx=m["stratos_elec_billet_orange"])
    objs.append(finalize_bmesh_obj("stratos_elec_stalk_aux", bm, mats, col, pivot=p_aux, bevel_w=0.0008))

    # 3. Headlight Rotary Knurled Pointer Cap (`stratos_elec_knob_lights`)
    p_kl = Vector(sw_cfg["stratos_elec_knob_lights"]["pivot_eng_m"])
    bm = bmesh.new()
    add_cylinder_bm(bm, p_kl - Vector((0, 0.003, 0)), p_kl + Vector((0, 0.008, 0)), 0.0165, 0.0150, segs=20, mat_idx=m["stratos_elec_billet_dark"])
    add_box_bm(bm, p_kl + Vector((0, 0.0075, 0.0065)), (0.0038, 0.004, 0.011), mat_idx=m["stratos_elec_index_white"])
    objs.append(finalize_bmesh_obj("stratos_elec_knob_lights", bm, mats, col, pivot=p_kl, bevel_w=0.0006))

    # 4. Drive-Mode 5-Detent Rotary Selector Cap (`stratos_elec_knob_drivemode`)
    p_kd = Vector(sw_cfg["stratos_elec_knob_drivemode"]["pivot_eng_m"])
    bm = bmesh.new()
    add_cylinder_bm(bm, p_kd - Vector((0, 0.003, 0)), p_kd + Vector((0, 0.009, 0)), 0.0170, 0.0155, segs=20, mat_idx=m["stratos_elec_billet_dark"])
    add_box_bm(bm, p_kd + Vector((0, 0.0085, 0.0065)), (0.0042, 0.004, 0.0115), mat_idx=m["stratos_elec_billet_orange"])
    objs.append(finalize_bmesh_obj("stratos_elec_knob_drivemode", bm, mats, col, pivot=p_kd, bevel_w=0.0006))

    # 5. Console Waterfall Roof-Lightbar Rocker Switch (`stratos_elec_switch_lightbar`)
    p_lb = Vector(sw_cfg["stratos_elec_switch_lightbar"]["pivot_eng_m"])
    bm = bmesh.new()
    add_box_bm(bm, p_lb + Vector((0, 0.006, 0.006)), (0.022, 0.016, 0.028), mat_idx=m["stratos_elec_billet_dark"])
    add_box_bm(bm, p_lb + Vector((0, 0.0145, 0.013)), (0.014, 0.004, 0.006), mat_idx=m["stratos_sw_led_lightbar"])
    objs.append(finalize_bmesh_obj("stratos_elec_switch_lightbar", bm, mats, col, pivot=p_lb, bevel_w=0.0010))

    # 6. Console Waterfall Illuminated Hazard Push-Button (`stratos_elec_button_hazard`)
    p_hz = Vector(sw_cfg["stratos_elec_button_hazard"]["pivot_eng_m"])
    bm = bmesh.new()
    add_box_bm(bm, p_hz + Vector((0, 0.004, 0.006)), (0.024, 0.014, 0.024), mat_idx=m["stratos_elec_billet_dark"])
    add_box_bm(bm, p_hz + Vector((0, 0.0115, 0.006)), (0.019, 0.006, 0.019), mat_idx=m["stratos_sw_hazard_cap"])
    add_box_bm(bm, p_hz + Vector((0, 0.0150, 0.006)), (0.008, 0.002, 0.008), mat_idx=m["stratos_elec_index_white"])
    objs.append(finalize_bmesh_obj("stratos_elec_button_hazard", bm, mats, col, pivot=p_hz, bevel_w=0.0008))

    return objs


def bake_and_uv_production(objs: list[bpy.types.Object]) -> dict:
    dg = bpy.context.evaluated_depsgraph_get()
    total_tris = 0
    total_verts = 0
    total_non_manifold = 0
    oob_uv_meshes = 0
    collapsed_uv_tris = 0
    mesh_info = {}

    for obj in objs:
        # Bake modifiers cleanly
        eval_obj = obj.evaluated_get(dg)
        new_me = bpy.data.meshes.new_from_object(eval_obj)
        old_me = obj.data
        obj.modifiers.clear()
        obj.data = new_me
        new_me.name = obj.name
        if old_me.users == 0:
            bpy.data.meshes.remove(old_me)

        # Smart-UV everything EXCEPT the 2 exact [0,1]x[0,1] HTML display screens
        if obj.name not in ("stratos_elec_screen_cluster", "stratos_elec_screen_nav"):
            bpy.ops.object.select_all(action="DESELECT")
            obj.select_set(True)
            bpy.context.view_layer.objects.active = obj
            if not obj.data.uv_layers:
                obj.data.uv_layers.new(name="UVMap")
            bpy.ops.object.mode_set(mode="EDIT")
            bpy.ops.mesh.select_all(action="SELECT")
            bpy.ops.uv.smart_project(angle_limit=math.radians(66.0), island_margin=0.02)
            bpy.ops.object.mode_set(mode="OBJECT")

        # Audit watertightness, triangles, and UV quality
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        bm.to_mesh(obj.data)
        nm = sum(1 for e in bm.edges if not e.is_manifold)
        tris = len(bm.faces)
        verts = len(bm.verts)
        uv_layer = bm.loops.layers.uv.active
        oob = False
        collapsed = 0
        for f in bm.faces:
            uvs = [l[uv_layer].uv for l in f.loops]
            if any(u.x < -1e-4 or u.x > 1.0001 or u.y < -1e-4 or u.y > 1.0001 for u in uvs):
                oob = True
            area = 0.5 * abs((uvs[1].x - uvs[0].x) * (uvs[2].y - uvs[0].y) - (uvs[2].x - uvs[0].x) * (uvs[1].y - uvs[0].y))
            if area < 1e-9:
                collapsed += 1
        bm.free()

        total_tris += tris
        total_verts += verts
        total_non_manifold += nm
        if oob:
            oob_uv_meshes += 1
        collapsed_uv_tris += collapsed
        mesh_info[obj.name] = {
            "triangles": tris,
            "vertices": verts,
            "non_manifold_edges": nm,
            "uv_oob": oob,
            "collapsed_uv_triangles": collapsed,
            "materials": [mt.name for mt in obj.data.materials],
            "pivot_eng_m": [round(c, 4) for c in obj.location],
        }

    return {
        "mesh_count": len(objs),
        "total_triangles": total_tris,
        "total_vertices": total_verts,
        "non_manifold_edges": total_non_manifold,
        "oob_uv_meshes": oob_uv_meshes,
        "collapsed_uv_triangles": collapsed_uv_tris,
        "meshes": mesh_info,
    }


def _obj_bvh(obj: bpy.types.Object, xform: Matrix | None = None) -> tuple[BVHTree, list[Vector]]:
    mw = xform if xform is not None else obj.matrix_world
    verts = [mw @ v.co for v in obj.data.vertices]
    polys = [tuple(p.vertices) for p in obj.data.polygons]
    return BVHTree.FromPolygons(verts, polys), verts


def _min_dist_mm(bvh_a: BVHTree, verts_a: list[Vector], bvh_b: BVHTree, verts_b: list[Vector]) -> float:
    if bvh_a.overlap(bvh_b):
        return 0.0
    md = 1e9
    for v in verts_a:
        _, _, _, d = bvh_b.find_nearest(v)
        if d is not None and d < md:
            md = d
    for v in verts_b:
        _, _, _, d = bvh_a.find_nearest(v)
        if d is not None and d < md:
            md = d
    return round(md * 1000.0, 2)


def audit_clearances_and_prior_names(objs: list[bpy.types.Object]) -> dict:
    # Check zero Collada mesh name collisions with Phases 05-10 DAEs
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    prior_names: set[str] = set()
    for dae in (
        "stratos_rolling_chassis.dae",
        "stratos_powertrain.dae",
        "stratos_exterior.dae",
        "stratos_mechanical.dae",
        "stratos_interior.dae",
        "stratos_body.dae",
    ):
        root = ET.parse(ROOT / "mod" / "vehicles" / "stratos" / dae).getroot()
        for g in root.findall(".//c:geometry", ns):
            prior_names.add(g.attrib.get("name", ""))
    my_names = {o.name for o in objs}
    collisions = sorted(my_names & prior_names)

    # Append reference cockpit objects from STRATOS_INTERIOR.blend to audit animated switch/stalk clearances
    ref_needed = [
        "stratos_int_steering_wheel",
        "stratos_int_steering_column",
        "stratos_int_dashboard",
        "stratos_int_gauge_pod",
        "stratos_int_console",
        "stratos_int_dash_displays",
    ]
    ref_objs: dict[str, bpy.types.Object] = {}
    with bpy.data.libraries.load(str(ROOT / "blender" / "production" / "STRATOS_INTERIOR.blend"), link=False) as (df, dt):
        dt.objects = [n for n in ref_needed if n in df.objects]
    for o in dt.objects:
        if o is not None:
            ref_objs[o.name] = o

    obj_map = {o.name: o for o in objs}
    checks = {}
    overlaps = 0
    pairs = [
        ("stalk_signal_vs_steering_wheel", "stratos_elec_stalk_signal", "stratos_int_steering_wheel"),
        ("stalk_aux_vs_steering_wheel", "stratos_elec_stalk_aux", "stratos_int_steering_wheel"),
        ("stalk_aux_vs_gauge_pod", "stratos_elec_stalk_aux", "stratos_int_gauge_pod"),
        ("knob_lights_vs_dashboard", "stratos_elec_knob_lights", "stratos_int_dashboard"),
        ("knob_drivemode_vs_dashboard", "stratos_elec_knob_drivemode", "stratos_int_dashboard"),
        ("switch_lightbar_vs_console", "stratos_elec_switch_lightbar", "stratos_int_console"),
        ("button_hazard_vs_console", "stratos_elec_button_hazard", "stratos_int_console"),
        ("screen_cluster_vs_displays", "stratos_elec_screen_cluster", "stratos_int_dash_displays"),
        ("screen_nav_vs_displays", "stratos_elec_screen_nav", "stratos_int_dash_displays"),
    ]
    # Transform local-pivot steering wheel from STRATOS_INTERIOR.blend to its exact installed pose!
    sw_xform = Matrix.Translation(Vector((0.481, 1.142, 1.335))) @ Euler((math.radians(21.47), 0.0, 0.0), "XYZ").to_matrix().to_4x4()
    for label, a_name, b_name in pairs:
        oa = obj_map[a_name]
        ob = ref_objs[b_name]
        ba, va = _obj_bvh(oa)
        bb, vb = _obj_bvh(ob, xform=sw_xform if b_name == "stratos_int_steering_wheel" else None)
        d_mm = _min_dist_mm(ba, va, bb, vb)
        checks[label] = d_mm
        if d_mm <= 0.0:
            overlaps += 1

    # Driver-eye raycast sightline audit of redesigned cluster zones against steering wheel & column
    # BeamNG driver camera from stratos_interior.jbeam: (0.455, -0.045, 1.636) -> eng Y = -0.045 - (-1.60) = 1.555
    eye_eng = Vector((0.455, 1.555, 1.636))
    bvh_sw, _ = _obj_bvh(ref_objs["stratos_int_steering_wheel"], xform=sw_xform)
    bvh_col, _ = _obj_bvh(ref_objs["stratos_int_steering_column"])
    dc = SPEC["displays"]["driver_cluster"]
    dc_center = Vector(dc["center_eng_m"])
    dc_hw, dc_hh = dc["size_m"][0] * 0.5, dc["size_m"][2] * 0.5
    dc_rot = Euler((math.radians(dc["pitch_deg"]), 0.0, math.radians(dc["yaw_deg"])), "XYZ").to_matrix().to_4x4()
    dc_xf = Matrix.Translation(dc_center) @ dc_rot

    def _zone_visibility_pct(eye: Vector, x0_px: float, x1_px: float, y0_px: float, y1_px: float, nx: int = 9, ny: int = 5) -> float:
        clear = 0
        total = nx * ny
        for ix in range(nx):
            u = (x0_px + (x1_px - x0_px) * (ix + 0.5) / nx) / 1024.0
            for iy in range(ny):
                # HTML y=0 is top (+hh), y=352 is bottom (-hh); U=0 is driver left (+hw), U=1 is right (-hw)
                v_top = (y0_px + (y1_px - y0_px) * (iy + 0.5) / ny) / 352.0
                lx = dc_hw * (1.0 - 2.0 * u)
                lz = dc_hh * (1.0 - 2.0 * v_top)
                target = dc_xf @ Vector((lx, 0.0008, lz))
                ray = target - eye
                dist = ray.length
                rdir = ray.normalized()
                hit_sw = bvh_sw.ray_cast(eye, rdir, dist - 0.002)
                hit_col = bvh_col.ray_cast(eye, rdir, dist - 0.002)
                if hit_sw[0] is None and hit_col[0] is None:
                    clear += 1
        return round(100.0 * clear / total, 1)

    seated_eye_eng = Vector((0.455, 1.555, 1.540))
    cluster_sightline_pct = {
        "driver_eye_eng_m": [round(c, 4) for c in eye_eng],
        "seated_eye_eng_m": [round(c, 4) for c in seated_eye_eng],
        "header_bar": _zone_visibility_pct(eye_eng, 154, 864, 4, 40),
        "rpm_bar": _zone_visibility_pct(eye_eng, 166, 850, 48, 84),
        "digital_speed": _zone_visibility_pct(eye_eng, 166, 268, 94, 206),
        "vitals_bars": _zone_visibility_pct(eye_eng, 274, 372, 94, 206),
        "gear_card": _zone_visibility_pct(eye_eng, 648, 710, 94, 206),
        "telltales_grid": _zone_visibility_pct(eye_eng, 716, 852, 94, 208),
        "ignition_off_banner": _zone_visibility_pct(eye_eng, 200, 824, 52, 102),
        "seated_vitals_bars": _zone_visibility_pct(seated_eye_eng, 274, 372, 94, 206),
        "seated_gear_card": _zone_visibility_pct(seated_eye_eng, 648, 710, 94, 206),
        "seated_ignition_off_banner": _zone_visibility_pct(seated_eye_eng, 200, 824, 52, 102),
    }

    # Remove appended ref objects before saving production blend
    for o in ref_objs.values():
        me = o.data
        bpy.data.objects.remove(o, do_unlink=True)
        if me and me.users == 0:
            bpy.data.meshes.remove(me)

    return {
        "prior_dae_name_collisions": collisions,
        "clearance_mm": checks,
        "switch_prop_overlaps": overlaps,
        "cluster_sightline_pct": cluster_sightline_pct,
    }


def export_collada_141(objs: list[bpy.types.Object], mats: list[bpy.types.Material], out_path: Path) -> None:
    """Deterministic angle-weighted smooth-normal Collada 1.4.1 XML export (Z_UP, BeamNG Y_OFFSET = -1.60 m)."""
    cos_smooth = math.cos(math.radians(35.0))
    used_mats = []
    seen_m = set()
    for o in objs:
        for mt in o.data.materials:
            if mt.name not in seen_m:
                seen_m.add(mt.name)
                used_mats.append(mt)

    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
        "  <asset>",
        "    <contributor><author>Project Stratos Phase 12</author><authoring_tool>Blender 5.3.1</authoring_tool></contributor>",
        "    <created>2026-12-29T00:00:00Z</created>",
        "    <modified>2026-12-29T00:00:00Z</modified>",
        '    <unit name="meter" meter="1"/>',
        "    <up_axis>Z_UP</up_axis>",
        "  </asset>",
        "  <library_effects>",
    ]
    for mt in used_mats:
        rgb, _, _, _, _ = MAT_DEFS[mt.name]
        lines += [
            f'    <effect id="{mt.name}-effect">',
            "      <profile_COMMON><technique sid=\"common\"><phong>",
            f"        <diffuse><color>{rgb[0]:.4f} {rgb[1]:.4f} {rgb[2]:.4f} 1</color></diffuse>",
            "      </phong></technique></profile_COMMON>",
            "    </effect>",
        ]
    lines.append("  </library_effects>")
    lines.append("  <library_materials>")
    for mt in used_mats:
        lines.append(f'    <material id="{mt.name}-material" name="{mt.name}"><instance_effect url="#{mt.name}-effect"/></material>')
    lines.append("  </library_materials>")
    lines.append("  <library_geometries>")

    for o in objs:
        me = o.data
        uv_layer = me.uv_layers.active
        is_prop = o.name in SPEC["animated_switches"]
        rot3 = Matrix.Identity(3) if is_prop else o.matrix_world.to_3x3().normalized()
        # For static flexbodies, bake world coordinates + Y_OFFSET; for local-pivot props, keep local coords!
        pos_list = []
        for v in me.vertices:
            co = v.co if is_prop else (o.matrix_world @ v.co + Vector((0.0, Y_OFFSET, 0.0)))
            pos_list.extend((co.x, co.y, co.z))
        # Build vertex -> adjacent polygon face normals (world/local space matching positions) for 35 deg auto-smooth
        poly_normals = [(rot3 @ p.normal).normalized() for p in me.polygons]
        vert_polys: list[list[int]] = [[] for _ in range(len(me.vertices))]
        for pi, p in enumerate(me.polygons):
            for vi in p.vertices:
                vert_polys[vi].append(pi)

        norm_list = []
        uv_list = []
        mat_groups: dict[int, list[int]] = {}
        loop_idx = 0
        for pi, p in enumerate(me.polygons):
            if len(p.vertices) != 3:
                raise RuntimeError(f"Non-tri face in {o.name}")
            pn = poly_normals[pi]
            g = mat_groups.setdefault(p.material_index, [])
            for li in p.loop_indices:
                vi = me.loops[li].vertex_index
                acc = Vector((0.0, 0.0, 0.0))
                for adj_pi in vert_polys[vi]:
                    an = poly_normals[adj_pi]
                    if pn.dot(an) >= cos_smooth:
                        acc += an
                n = acc.normalized() if acc.length > 1e-6 else pn
                uv = uv_layer.data[li].uv
                norm_list.extend((n.x, n.y, n.z))
                uv_list.extend((uv.x, uv.y))
                g.extend((vi, loop_idx, loop_idx))
                loop_idx += 1

        gid = f"{o.name}-mesh"
        lines += [
            f'    <geometry id="{gid}" name="{o.name}">',
            "      <mesh>",
            f'        <source id="{gid}-positions">',
            f'          <float_array id="{gid}-positions-array" count="{len(pos_list)}">' + " ".join(f"{x:.6f}" for x in pos_list) + "</float_array>",
            f'          <technique_common><accessor source="#{gid}-positions-array" count="{len(pos_list)//3}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>',
            "        </source>",
            f'        <source id="{gid}-normals">',
            f'          <float_array id="{gid}-normals-array" count="{len(norm_list)}">' + " ".join(f"{x:.6f}" for x in norm_list) + "</float_array>",
            f'          <technique_common><accessor source="#{gid}-normals-array" count="{len(norm_list)//3}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>',
            "        </source>",
            f'        <source id="{gid}-map-0">',
            f'          <float_array id="{gid}-map-0-array" count="{len(uv_list)}">' + " ".join(f"{x:.7f}" for x in uv_list) + "</float_array>",
            f'          <technique_common><accessor source="#{gid}-map-0-array" count="{len(uv_list)//2}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common>',
            "        </source>",
            f'        <vertices id="{gid}-vertices"><input semantic="POSITION" source="#{gid}-positions"/></vertices>',
        ]
        for mi, indices in sorted(mat_groups.items()):
            mname = me.materials[mi].name
            lines += [
                f'        <triangles material="{mname}-material" count="{len(indices)//9}">',
                f'          <input semantic="VERTEX" source="#{gid}-vertices" offset="0"/>',
                f'          <input semantic="NORMAL" source="#{gid}-normals" offset="1"/>',
                f'          <input semantic="TEXCOORD" source="#{gid}-map-0" offset="2" set="0"/>',
                "          <p>" + " ".join(str(i) for i in indices) + "</p>",
                "        </triangles>",
            ]
        lines += ["      </mesh>", "    </geometry>"]

    lines += [
        "  </library_geometries>",
        "  <library_visual_scenes>",
        '    <visual_scene id="Scene" name="Scene">',
    ]
    for o in objs:
        lines += [
            f'      <node id="{o.name}" name="{o.name}" type="NODE">',
            '        <matrix sid="transform">1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>',
            f'        <instance_geometry url="#{o.name}-mesh" name="{o.name}">',
            "          <bind_material><technique_common>",
        ]
        for mt in o.data.materials:
            lines.append(f'            <instance_material symbol="{mt.name}-material" target="#{mt.name}-material"/>')
        lines += [
            "          </technique_common></bind_material>",
            "        </instance_geometry>",
            "      </node>",
        ]
    lines += [
        "    </visual_scene>",
        "  </library_visual_scenes>",
        '  <scene><instance_visual_scene url="#Scene"/></scene>',
        "</COLLADA>",
        "",
    ]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines), encoding="utf-8", newline="\n")


def render_studio_plates(objs: list[bpy.types.Object]) -> list[str]:
    """Render 6 Cycles plates showing Phase 12 electronics mounted onto frozen exterior+interior."""
    OUT_RENDERS.mkdir(parents=True, exist_ok=True)
    # Append exterior + interior + mechanical context meshes for full visual verification
    ctx_col = ensure_collection("99_Context_Render_Only")
    for rel in (
        "blender/production/STRATOS_EXTERIOR.blend",
        "blender/production/STRATOS_INTERIOR.blend",
        "blender/production/STRATOS_MECHANICAL.blend",
    ):
        with bpy.data.libraries.load(str(ROOT / rel), link=False) as (df, dt):
            dt.objects = [n for n in df.objects if n.startswith("stratos_")]
        for o in dt.objects:
            if o is not None:
                ctx_col.objects.link(o)

    # Darken static backing LEDs on context exterior so our split Phase 12 optics shine cleanly!
    for mname in ("stratos_led_white", "stratos_led_amber", "stratos_led_red"):
        mt = bpy.data.materials.get(mname)
        if mt and mt.use_nodes:
            bsdf = mt.node_tree.nodes.get("Principled BSDF")
            if bsdf:
                bsdf.inputs["Base Color"].default_value = (0.04, 0.045, 0.05, 1.0)
                bsdf.inputs["Emission Strength"].default_value = 0.0

    # Configure Cycles CPU
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"

    # Floor plane
    bpy.ops.mesh.primitive_plane_add(size=40.0, location=(0.0, 1.6, 0.0))
    floor = bpy.context.active_object
    fmat = bpy.data.materials.new("StudioFloor")
    fmat.use_nodes = True
    fmat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.045, 0.048, 0.052, 1.0)
    fmat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.42
    floor.data.materials.append(fmat)

    world = bpy.data.worlds.new("ElecWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]

    # Camera + Studio lights
    cam_data = bpy.data.cameras.new("ElecCam")
    cam = bpy.data.objects.new("ElecCam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam

    def make_area(name: str, loc, target, energy: float, size: float, color=(1.0, 1.0, 1.0)):
        ld = bpy.data.lights.new(name, "AREA")
        ld.energy = energy
        ld.size = size
        ld.color = color
        lo = bpy.data.objects.new(name, ld)
        lo.location = Vector(loc)
        lo.rotation_euler = (Vector(target) - lo.location).to_track_quat("-Z", "Y").to_euler()
        scene.collection.objects.link(lo)
        return lo

    key = make_area("Key", (3.6, -2.6, 3.2), (0.0, 1.4, 1.0), 420.0, 3.0)
    rim = make_area("Rim", (-3.8, 4.6, 2.8), (0.0, 1.6, 1.1), 280.0, 2.6, (0.85, 0.92, 1.0))
    cockpit_fill = make_area("CockpitFill", (0.2, 1.55, 1.72), (0.15, 0.95, 1.25), 14.0, 0.6)

    def aim(loc, target, lens=42.0):
        cam.location = Vector(loc)
        cam.rotation_euler = (Vector(target) - cam.location).to_track_quat("-Z", "Y").to_euler()
        cam.data.lens = lens

    rendered = []

    # 1. Night Front 3/4 (all front lamps + lightbar + mirror repeater illuminated!)
    bg.inputs["Color"].default_value = (0.010, 0.013, 0.022, 1.0)
    bg.inputs["Strength"].default_value = 0.25
    key.data.energy = 85.0
    rim.data.energy = 110.0
    cockpit_fill.data.energy = 0.0
    aim((3.35, -3.15, 1.65), (0.0, 0.80, 1.12), lens=38.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_night_lights_front3q.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_night_lights_front3q.png")

    # 2. Night Rear 3/4 (taillights, amber turn bar, reverse optic, roof CHMSL + Baja chase bar!)
    aim((-3.30, 6.25, 1.72), (0.0, 2.50, 1.18), lens=38.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_night_lights_rear3q.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_night_lights_rear3q.png")

    # 3. Daylight Front Headlamp Optic Detail
    bg.inputs["Color"].default_value = (0.20, 0.22, 0.25, 1.0)
    bg.inputs["Strength"].default_value = 0.90
    key.data.energy = 520.0
    rim.data.energy = 260.0
    aim((1.65, -1.85, 1.28), (0.76, -0.78, 1.12), lens=55.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_day_optics_detail.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_day_optics_detail.png")

    # 4. Cockpit Displays, Shift Lights & Animated Switches (Driver POV)
    bg.inputs["Color"].default_value = (0.015, 0.018, 0.028, 1.0)
    bg.inputs["Strength"].default_value = 0.25
    key.data.energy = 60.0
    rim.data.energy = 40.0
    cockpit_fill.data.energy = 16.0
    aim((0.40, 1.56, 1.52), (0.14, 0.98, 1.26), lens=26.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_cockpit_displays_switches.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_cockpit_displays_switches.png")

    # 5. Raking Close-up of Center Switch Bank, Rotary Dials, Hazard & Lightbar Rocker
    cockpit_fill.data.energy = 26.0
    aim((0.36, 1.44, 1.29), (0.0, 0.98, 1.18), lens=38.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_cockpit_raking_switches.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_cockpit_raking_switches.png")

    # 6. UV Checker on both live HTML cockpit displays (verifying upright [0,1]x[0,1] orientation!)
    img = bpy.data.images.new("UVGrid", width=512, height=512)
    img.generated_type = "COLOR_GRID"
    for mname in ("stratos_gauges_screen", "stratos_nav_screen"):
        mt = bpy.data.materials[mname]
        nt = mt.node_tree
        bsdf = nt.nodes["Principled BSDF"]
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = img
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = 2.0
    aim((0.02, 1.82, 1.38), (0.01, 1.01, 1.31), lens=21.0)
    scene.render.filepath = str(OUT_RENDERS / "studio_uv_screens_check.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("studio_uv_screens_check.png")
    return rendered


def main() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mats, m = build_materials()
    objs = []
    objs.extend(build_exterior_optics(mats, m))
    objs.extend(build_cockpit_displays_and_leds(mats, m))
    objs.extend(build_animated_switches(mats, m))

    # Save editable non-destructive source (.blend with live BEVEL modifiers)
    OUT_SOURCE.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_SOURCE))

    # Bake production meshes + UVs + audit
    mesh_report = bake_and_uv_production(objs)
    clearance_report = audit_clearances_and_prior_names(objs)
    mesh_report.update(clearance_report)

    # Save baked production .blend
    OUT_PROD.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_PROD))

    # Export Collada 1.4.1
    export_collada_141(objs, mats, OUT_DAE)

    # Render 6 studio/diagnostic plates (unless --no-render preserves existing plates)
    if "--no-render" in sys.argv:
        rendered = [
            "studio_night_lights_front3q.png",
            "studio_night_lights_rear3q.png",
            "studio_day_optics_detail.png",
            "studio_cockpit_displays_switches.png",
            "studio_cockpit_raking_switches.png",
            "studio_uv_screens_check.png",
        ]
    else:
        rendered = render_studio_plates(objs)
    mesh_report["blender_renders"] = rendered

    OUT_MESH_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_MESH_JSON.write_text(json.dumps(mesh_report, indent=2) + "\n", encoding="utf-8", newline="\r\n")
    msg = (
        f"Built Phase 12 electronics: {mesh_report['mesh_count']} meshes, "
        f"{mesh_report['total_triangles']} tris, {mesh_report['non_manifold_edges']} non-manifold, "
        f"{mesh_report['oob_uv_meshes']} OOB UV, {mesh_report['collapsed_uv_triangles']} collapsed UV, "
        f"{mesh_report['switch_prop_overlaps']} switch overlaps, "
        f"{len(mesh_report['prior_dae_name_collisions'])} name collisions.\n"
        f"Clearances (mm): {mesh_report['clearance_mm']}\n"
        f"Cluster sightline (%): {mesh_report['cluster_sightline_pct']}\n"
    )
    LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
    LOG_PATH.write_text(msg, encoding="utf-8")
    print(msg)


if __name__ == "__main__":
    import traceback
    try:
        main()
    except BaseException:
        LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
        LOG_PATH.write_text(traceback.format_exc(), encoding="utf-8")
        raise
