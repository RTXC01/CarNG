"""Phase 07 Production Exterior Builder, 3D Gap/Thickness/Clearance Auditor, Collada Exporter & Renderer.

Builds:
  1. Editable non-destructive source:  `blender/master/STRATOS_EXTERIOR_SOURCE.blend`
  2. Baked game-ready production set:  `blender/production/STRATOS_EXTERIOR.blend`
  3. BeamNG Collada 1.4.1 export:      `mod/vehicles/stratos/stratos_exterior.dae` (shifted Y -1.60 m, smooth per-loop normals)
  4. 3D verification report:           `tests/validation/exterior_mesh.json`
  5. 10 studio/grazing/zebra/detail renders + 4 calibrated alpha silhouette masks (`--render`)

Usage:
  blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P scripts/blender/exterior.py -- [--render] [--out <dir>]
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

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
from linkage import B, H, L, R, V as VSPEC, W, front as solve_front, heights as solve_heights, rear as solve_rear  # noqa: E402

ARGS = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
DO_RENDER = "--render" in ARGS
OUT_DIR = Path(ARGS[ARGS.index("--out") + 1]) if "--out" in ARGS else (ROOT / "builds" / "exterior")
if not OUT_DIR.is_absolute():
    OUT_DIR = ROOT / OUT_DIR
OUT_DIR.mkdir(parents=True, exist_ok=True)

SPEC = json.loads((ROOT / "engineering" / "exterior" / "exterior_spec.json").read_text(encoding="utf-8"))
ROLLING_BLEND = ROOT / "blender" / "production" / "STRATOS_DRIVEABLE_PROTOTYPE.blend"
MASTER_BLEND = ROOT / "blender" / "master" / "STRATOS_MASTER.blend"
SOURCE_BLEND = ROOT / "blender" / "master" / "STRATOS_EXTERIOR_SOURCE.blend"
PROD_BLEND = ROOT / "blender" / "production" / "STRATOS_EXTERIOR.blend"
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DAE_PATH = MOD_DIR / "stratos_exterior.dae"
RENDERS_DIR = ROOT / "renders" / "exterior"
REPORT_PATH = ROOT / "tests" / "validation" / "exterior_mesh.json"

SIDES = (1, -1)
NOSE_Y = -float(VSPEC["front_overhang"])
TAIL_Y = NOSE_Y + float(VSPEC["length"])
MID_Y = float(VSPEC["length"]) / 2.0 - float(VSPEC["front_overhang"])
Y_EXPORT_OFFSET = float(SPEC["coordinate_systems"]["beamng_export_offset_m"][1])  # -1.60 m


def arc(a: float, b: float, n: int) -> list[float]:
    return [a + (b - a) * i / n for i in range(n + 1)]


def interp(y: float, tab: list[tuple[float, float]]) -> float:
    for (a, x), (b, z) in zip(tab, tab[1:]):
        if y <= b:
            return x + (z - x) * max(0.0, (y - a) / (b - a))
    return tab[-1][1]


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    if abs(edge1 - edge0) < 1e-9:
        return 1.0 if x >= edge1 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def reflect(s: int, pts: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    return [(s * x, y, z) for x, y, z in pts]


def sym(pts: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    return reflect(-1, pts[::-1]) + pts


def lerp_v(a, b, t: float) -> Vector:
    return Vector(a).lerp(Vector(b), t)


def fair(y: float, table: list[tuple[float, float]]) -> float:
    """Shape-preserving monotone cubic Hermite interpolation (Fritsch-Carlson)."""
    i = next((k for k in range(len(table) - 1) if table[k + 1][0] >= y), len(table) - 2)
    a, u = table[i]
    b, v = table[i + 1]

    def slope(k: int) -> float:
        x0, f0 = table[k]
        x1, f1 = table[k + 1]
        return (f1 - f0) / (x1 - x0)

    def tangent(k: int) -> float:
        if k == 0 or k == len(table) - 1:
            return slope(i)
        l_s, r_s = slope(k - 1), slope(k)
        return 2.0 * l_s * r_s / (l_s + r_s) if l_s * r_s > 0 else 0.0

    t = min(1.0, max(0.0, (y - a) / (b - a)))
    return u + (v - u) * t * t * (3.0 - 2.0 * t) + (b - a) * t * (1.0 - t) * ((1.0 - t) * tangent(i) - t * tangent(i + 1))


# Master longitudinal shoulder stations (Y, half-beam, top edge Z, inboard X, inboard Z, lower cut)
SHOULDER_STATIONS = [
    (-0.755, 0.914, 1.187, 0.600, 1.170, 0.933),
    (-0.694, 1.012, 1.239, 0.630, 1.205, 0.902),
    (-0.606, 1.086, 1.302, 0.661, 1.244, 0.881),
    (-0.490, 1.138, 1.362, 0.692, 1.298, 0.834),
    (-0.332, 1.167, 1.412, 0.722, 1.359, 0.769),
    (-0.116, 1.176, 1.445, 0.750, 1.413, 0.669),
    (0.149, 1.177, 1.468, 0.782, 1.454, 0.598),
    (0.322, 1.168, 1.469, 0.800, 1.462, 0.574),
    (0.449, 1.145, 1.450, 0.818, 1.456, 0.566),
    (0.590, 1.098, 1.408, 0.839, 1.442, 0.567),
    (0.720, 1.036, 1.366, 0.859, 1.414, 0.573),
    (0.815, 0.989, 1.328, 0.862, 1.394, 0.579),
    (0.935, 0.965, 1.304, 0.855, 1.389, 0.581),
    (1.167, 0.963, 1.313, 0.852, 1.403, 0.581),
    (1.620, 0.955, 1.355, 0.842, 1.443, 0.581),
    (1.977, 0.956, 1.396, 0.827, 1.514, 0.582),
    (2.160, 0.975, 1.416, 0.805, 1.553, 0.585),
    (2.341, 1.026, 1.408, 0.771, 1.505, 0.603),
    (2.493, 1.091, 1.438, 0.745, 1.465, 0.629),
    (2.689, 1.148, 1.466, 0.725, 1.481, 0.649),
    (2.928, 1.170, 1.482, 0.715, 1.490, 0.674),
    (3.255, 1.179, 1.494, 0.715, 1.500, 0.694),
    (3.622, 1.174, 1.499, 0.720, 1.510, 0.752),
    (3.856, 1.141, 1.505, 0.720, 1.514, 0.817),
    (4.034, 1.102, 1.505, 0.724, 1.516, 0.892),
    (4.122, 1.044, 1.499, 0.735, 1.508, 0.927),
    (4.168, 0.957, 1.463, 0.757, 1.472, 0.947),
]
SHOULDER_PROFILES = [[(a[0], a[j]) for a in SHOULDER_STATIONS] for j in range(1, 6)]

NOSE_EXTRA_TAPER = float(SPEC["silhouette_corrections"]["nose_extra_taper_per_side_m"])
TAIL_EXTRA_TAPER = float(SPEC["silhouette_corrections"]["tail_extra_taper_per_side_m"])


def section(y: float) -> list[float]:
    return [fair(y, q) for q in SHOULDER_PROFILES]


def opening(y: float) -> float:
    a = abs(y if y < 1.6 else y - L)
    # Front arch includes Phase 07 +12 mm inner eyebrow/tub lift for >= 18 mm deformable tire clearance
    t = (0.017 + float(SPEC["wheel_tub_relief"].get("front_arch_lip_lift_m", 0.012))) if y < 1.6 else 0.091
    return fair(
        a,
        [
            (0.0, 1.266 + t),
            (0.168, 1.260 + t),
            (0.269, 1.247 + t),
            (0.349, 1.221 + t),
            (0.411, 1.180 + t),
            (0.472, 1.111 + t),
            (0.523, 1.018 + t),
            (0.587, 0.866 + t),
            (0.635, 0.694 + t),
            (0.666, 0.553 + t),
            (0.702, 0.461),
        ],
    )


def fit_flare(p: tuple[float, float, float], apply_outer: bool = True) -> tuple[float, float, float]:
    """Transverse flare law with Phase 07 nose/tail plan-width silhouette refinement."""
    x, y, z = float(p[0]), float(p[1]), float(p[2])
    if not apply_outer:
        return (x, y, z)
    start = float(VSPEC["outer_panel"]["start_x"])
    if abs(x) > start:
        x = math.copysign(start + (abs(x) - start) * float(VSPEC["outer_panel"]["outboard_scale"]), x)
    if abs(x) > 0.51:
        blend = min(1.0, (abs(x) - 0.51) / 0.469)
        s_blend = blend * blend * (3.0 - 2.0 * blend)
        taper = interp(y, VSPEC["outer_panel"]["end_taper"])
        # Phase 07 production nose/tail refinement resolving +15 px nose & +2 px tail blockout offsets
        nose_extra = NOSE_EXTRA_TAPER * (1.0 - smoothstep(-0.68, -0.32, y))
        tail_extra = TAIL_EXTRA_TAPER * smoothstep(3.86, 4.12, y)
        x -= math.copysign((taper + nose_extra + tail_extra) * s_blend, x)
    return (x, y, z)


def shoulder_row(y: float, inboard_dx: float = 0.0, lower_dz: float = 0.0) -> list[tuple[float, float, float]]:
    w, z, i, h, d = section(y)
    low = max(d, opening(y)) + lower_dz
    cab = interp(y, [(0.44, 0.0), (0.93, 1.0), (2.04, 1.0), (2.72, 0.0)])
    i_eff = i + inboard_dx
    return [
        (i_eff, y, h),
        (i_eff + 0.32 * (w - i_eff), y, h * 0.54 + z * 0.46 + 0.009),
        (w - 0.046, y, z + 0.004),
        (w - 0.014, y, z - 0.024),
        (w + 0.009 * cab, y, z - 0.066 - cab * 0.047),
        (w - 0.014 - cab * 0.026, y, low + (z - low) * 0.33),
        (w - 0.031 - cab * 0.046, y, low),
        (w - 0.135, y, low + 0.014),
    ]


def bonnet_pt(y: float, u: float, half_gap_x: float = 0.0) -> tuple[float, float, float]:
    _, _, i, h, _ = section(y)
    # Match fit_flare's exact inboard displacement at the fender's inboard seam so hood-to-fender gap stays uniform 4.5 mm!
    seam_x = fit_flare((i, y, h), True)[0]
    i_eff = max(0.05, seam_x - half_gap_x)
    z_crown = h + interp(abs(u), [(0.0, 0.017), (0.52, 0.010), (0.69, 0.0), (0.79, 0.023), (0.92, 0.013), (1.0, 0.0)])
    return (u * i_eff, y, z_crown)


def wind_pt(t: float, u: float, recess: float = 0.0) -> tuple[float, float, float]:
    v = abs(u)
    x = (0.803 - 0.184 * t) * u
    y = 0.351 + 0.276 * v * v + t * (0.755 - 0.143 * v * v)
    z = 1.481 - 0.053 * v * v + t * (0.390 + 0.015 * v * v) + 0.023 * math.sin(math.pi * t)
    # Normal direction of windshield points roughly (0, -0.58, 0.81); recess inward (+Y, -Z)
    return (x, y + recess * 0.55, z - recess * 0.83)


def side_glass_x(y: float, z: float, recess: float = 0.0) -> float:
    return 0.870 - 0.413 * (z - 1.383) - 0.038 * max(0.0, y - 1.65) - 0.021 * (y - 1.36) ** 2 - recess


def rocker_top_z(y: float) -> float:
    """Upper profile of the graphite rocker keel blade along the door opening (Y in [0.64, 2.02])."""
    return interp(y, [(0.639, 0.572), (0.771, 0.739), (1.060, 0.817), (2.016, 0.867), (2.453, 0.795)])


def roof_pt(t: float, u: float, half_gap_x: float = 0.0) -> tuple[float, float, float]:
    edge = abs(u)
    y_edge = 1.055 + 0.144 + t * (1.117 - 0.179)
    # Track cant-rail inner edge smoothly so roof-to-cant seam maintains exact 4.0-4.5 mm rain ditch!
    cant_in_x = interp(
        y_edge,
        [
            (1.18, 0.619),
            (1.495, 0.587),
            (1.689, 0.584),
            (1.810, 0.586),
            (1.954, 0.591),
            (2.054, 0.595),
            (2.246, 0.623),
        ],
    )
    half_w = cant_in_x - half_gap_x
    return (
        u * half_w,
        1.055 + 0.144 * edge * edge + t * (1.117 - 0.179 * edge * edge),
        1.906 + 0.028 * math.sin(t * math.pi) - 0.034 * edge * edge - 0.013 * t,
    )


def door_aft_shut_y(v_frac: float) -> float:
    """Crisp angular rear door shut-line (Y along panel cross-section fraction v in [0..1]).
    Top (v=0..0.3): Y ≈ 1.945 (behind seat shoulder), sloping down/forward along side intake to Y ≈ 1.785 at rocker."""
    return interp(
        v_frac,
        [
            (0.0, 1.930),
            (0.25, 1.965),
            (0.55, 1.955),
            (0.75, 1.880),
            (0.90, 1.765),
            (1.0, 1.765),
        ],
    )


# -----------------------------------------------------------------------------
# Material Factory
# -----------------------------------------------------------------------------
def build_materials() -> dict[str, bpy.types.Material]:
    mats: dict[str, bpy.types.Material] = {}
    for mname, cfg in SPEC["materials"].items():
        m = bpy.data.materials.new(name=mname)
        m.use_nodes = True
        nt = m.node_tree
        bsdf = nt.nodes.get("Principled BSDF")
        rgba = cfg["baseColorFactor"]
        m.diffuse_color = tuple(rgba)
        bsdf.inputs["Base Color"].default_value = (rgba[0], rgba[1], rgba[2], 1.0)
        bsdf.inputs["Metallic"].default_value = float(cfg.get("metallicFactor", 0.0))
        bsdf.inputs["Roughness"].default_value = float(cfg.get("roughnessFactor", 0.35))
        if "clearCoatFactor" in cfg:
            bsdf.inputs["Coat Weight"].default_value = float(cfg["clearCoatFactor"])
            bsdf.inputs["Coat Roughness"].default_value = float(cfg.get("clearCoatRoughnessFactor", 0.12))
        if "emissiveFactor" in cfg:
            ef = cfg["emissiveFactor"]
            strength = max(ef)
            col = [c / max(strength, 1e-6) for c in ef]
            bsdf.inputs["Emission Color"].default_value = (col[0], col[1], col[2], 1.0)
            bsdf.inputs["Emission Strength"].default_value = strength
        if cfg.get("translucent"):
            bsdf.inputs["Transmission Weight"].default_value = 0.85 if "lens" in mname else 0.48
            bsdf.inputs["IOR"].default_value = 1.52
            mix = nt.nodes.new("ShaderNodeMixShader")
            mix.inputs[0].default_value = 0.84 if "lens" in mname else 0.60
            transp = nt.nodes.new("ShaderNodeBsdfTransparent")
            transp.inputs[0].default_value = (0.98, 0.99, 1.0, 1.0) if "lens" in mname else (0.76, 0.85, 0.90, 1.0)
            nt.links.new(bsdf.outputs[0], mix.inputs[1])
            nt.links.new(transp.outputs[0], mix.inputs[2])
            nt.links.new(mix.outputs[0], nt.nodes.get("Material Output").inputs[0])
        mats[mname] = m
    return mats


# -----------------------------------------------------------------------------
# Mesh Construction Helpers (Non-Destructive Modifiers for Editable Source!)
# -----------------------------------------------------------------------------
def ensure_collection(name: str) -> bpy.types.Collection:
    c = bpy.data.collections.get(name)
    if c is None:
        c = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(c)
    return c


def make_grid_mesh(
    name: str,
    rows: list[list[tuple[float, float, float]]],
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    thickness: float = 0.0035,
    solidify_offset: float = -1.0,
    bevel_w: float = 0.0018,
    apply_flare: bool = True,
    smooth: bool = True,
    return_edges: dict[str, tuple[Vector, float]] | None = None,
) -> bpy.types.Object:
    """Create a quad-clean surface mesh with optional perimeter jamb returns & non-destructive SOLIDIFY+BEVEL+WEIGHTED_NORMAL."""
    nr = len(rows)
    nc = len(rows[0])
    pts_grid = [[Vector(fit_flare(p, apply_flare)) for p in row] for row in rows]

    bm = bmesh.new()
    vgrid = [[bm.verts.new(p) for p in row] for row in pts_grid]
    for r in range(nr - 1):
        for c in range(nc - 1):
            bm.faces.new((vgrid[r][c], vgrid[r][c + 1], vgrid[r + 1][c + 1], vgrid[r + 1][c]))

    # Optional crisp inward jamb return flanges along specified panel borders ("first_row", "last_row", "first_col", "last_col")
    if return_edges:
        if "first_row" in return_edges:
            rdir, depth = return_edges["first_row"]
            dvec = rdir.normalized() * depth
            ext = [bm.verts.new(v.co + dvec) for v in vgrid[0]]
            for c in range(nc - 1):
                bm.faces.new((ext[c], ext[c + 1], vgrid[0][c + 1], vgrid[0][c]))
        if "last_row" in return_edges:
            rdir, depth = return_edges["last_row"]
            dvec = rdir.normalized() * depth
            ext = [bm.verts.new(v.co + dvec) for v in vgrid[-1]]
            for c in range(nc - 1):
                bm.faces.new((vgrid[-1][c], vgrid[-1][c + 1], ext[c + 1], ext[c]))
        if "first_col" in return_edges:
            rdir, depth = return_edges["first_col"]
            dvec = rdir.normalized() * depth
            ext = [bm.verts.new(vgrid[r][0].co + dvec) for r in range(nr)]
            for r in range(nr - 1):
                bm.faces.new((vgrid[r][0], vgrid[r + 1][0], ext[r + 1], ext[r]))
        if "last_col" in return_edges:
            rdir, depth = return_edges["last_col"]
            dvec = rdir.normalized() * depth
            ext = [bm.verts.new(vgrid[r][-1].co + dvec) for r in range(nr)]
            for r in range(nr - 1):
                bm.faces.new((ext[r], ext[r + 1], vgrid[r + 1][-1], vgrid[r][-1]))

    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if smooth:
        me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.materials.append(mat)

    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)

    if thickness > 0.0:
        mod_s = obj.modifiers.new("PanelThickness", "SOLIDIFY")
        mod_s.thickness = thickness
        mod_s.offset = solidify_offset
        mod_s.use_even_offset = True
        mod_s.use_rim = True
    if bevel_w > 0.0:
        mod_b = obj.modifiers.new("EdgeHighlight", "BEVEL")
        mod_b.width = bevel_w
        mod_b.segments = 1
        mod_b.angle_limit = math.radians(32.0)
        mod_b.harden_normals = False
    if smooth:
        mod_w = obj.modifiers.new("WeightedNormals", "WEIGHTED_NORMAL")
        mod_w.keep_sharp = True
    return obj


def add_cylinder_bm(bm: bmesh.types.BMesh, p0: Vector, p1: Vector, r0: float, r1: float | None = None, segs: int = 12, mat_idx: int = 0) -> None:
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
        bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r0, radius2=r1, depth=length, matrix=xform
    )
    for v in ret["verts"]:
        for f in v.link_faces:
            f.material_index = mat_idx


def add_pipe_bm(
    bm: bmesh.types.BMesh,
    pts: list[Vector],
    radius: float,
    segs: int = 10,
    mat_idx: int = 0,
    loop: bool = False,
) -> None:
    """Single closed manifold mitered tube along a 3D polyline (zero overlapping segments!)."""
    pts_v = [Vector(p) for p in pts]
    n = len(pts_v)
    if n < 2:
        return
    tangents = []
    for i in range(n):
        if loop:
            t1 = (pts_v[i] - pts_v[(i - 1) % n]).normalized()
            t2 = (pts_v[(i + 1) % n] - pts_v[i]).normalized()
            t = (t1 + t2).normalized() if (t1 + t2).length > 1e-6 else t1
        elif i == 0:
            t = (pts_v[1] - pts_v[0]).normalized()
        elif i == n - 1:
            t = (pts_v[-1] - pts_v[-2]).normalized()
        else:
            t1 = (pts_v[i] - pts_v[i - 1]).normalized()
            t2 = (pts_v[i + 1] - pts_v[i]).normalized()
            t = (t1 + t2).normalized() if (t1 + t2).length > 1e-6 else t1
        tangents.append(t)

    ref = Vector((0, 0, 1)) if abs(tangents[0].z) < 0.92 else Vector((1, 0, 0))
    u = tangents[0].cross(ref).normalized()
    v = tangents[0].cross(u).normalized()

    rings = []
    for i, (p, t) in enumerate(zip(pts_v, tangents)):
        if i > 0:
            prev_t = tangents[i - 1]
            axis = prev_t.cross(t)
            if axis.length > 1e-7:
                ang = math.acos(max(-1.0, min(1.0, prev_t.dot(t))))
                q = Matrix.Rotation(ang, 3, axis.normalized())
                u = (q @ u).normalized()
                v = t.cross(u).normalized()
        ring = []
        for k in range(segs):
            ang = 2.0 * math.pi * k / segs
            ring.append(bm.verts.new(p + radius * (math.cos(ang) * u + math.sin(ang) * v)))
        rings.append(ring)

    span = n if loop else n - 1
    for i in range(span):
        r0 = rings[i]
        r1 = rings[(i + 1) % n]
        for k in range(segs):
            k1 = (k + 1) % segs
            f = bm.faces.new((r0[k], r0[k1], r1[k1], r1[k]))
            f.material_index = mat_idx
    if not loop:
        f0 = bm.faces.new(list(reversed(rings[0])))
        f0.material_index = mat_idx
        f1 = bm.faces.new(rings[-1])
        f1.material_index = mat_idx


def add_box_bm(
    bm: bmesh.types.BMesh,
    center: Vector,
    size: tuple[float, float, float],
    mat_idx: int = 0,
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> None:
    xform = (
        Matrix.Translation(center)
        @ Matrix.Rotation(rot_euler[0], 4, "X")
        @ Matrix.Rotation(rot_euler[1], 4, "Y")
        @ Matrix.Rotation(rot_euler[2], 4, "Z")
        @ Matrix.Diagonal((size[0], size[1], size[2], 1.0))
    )
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=xform)
    for v in ret["verts"]:
        for f in v.link_faces:
            f.material_index = mat_idx


def add_loft_bm(
    bm: bmesh.types.BMesh,
    rows: list[list[Vector]],
    mat_idx: int = 0,
    closed_u: bool = True,
    cap_ends: bool = True,
) -> None:
    nr = len(rows)
    nc = len(rows[0])
    vgrid = [[bm.verts.new(Vector(p)) for p in row] for row in rows]
    for r in range(nr - 1):
        span_c = nc if closed_u else nc - 1
        for c in range(span_c):
            c1 = (c + 1) % nc
            f = bm.faces.new((vgrid[r][c], vgrid[r][c1], vgrid[r + 1][c1], vgrid[r + 1][c]))
            f.material_index = mat_idx
    if cap_ends and closed_u:
        f0 = bm.faces.new(list(reversed(vgrid[0])))
        f0.material_index = mat_idx
        f1 = bm.faces.new(vgrid[-1])
        f1.material_index = mat_idx


def add_slab_bm(bm: bmesh.types.BMesh, pts: list[Vector], offset: Vector, mat_idx: int = 0) -> None:
    p0 = [Vector(p) for p in pts]
    p1 = [p + Vector(offset) for p in p0]
    add_loft_bm(bm, [p0, p1], mat_idx=mat_idx, closed_u=True, cap_ends=True)


def finalize_bmesh_obj(
    name: str,
    bm: bmesh.types.BMesh,
    mats: list[bpy.types.Material],
    col: bpy.types.Collection,
    bevel_w: float = 0.0,
    smooth: bool = True,
) -> bpy.types.Object:
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if smooth:
        me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    for m in mats:
        me.materials.append(m)
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    if bevel_w > 0.0:
        mod_b = obj.modifiers.new("EdgeHighlight", "BEVEL")
        mod_b.width = bevel_w
        mod_b.segments = 1
        mod_b.angle_limit = math.radians(35.0)
    if smooth:
        mod_w = obj.modifiers.new("WeightedNormals", "WEIGHTED_NORMAL")
        mod_w.keep_sharp = True
    return obj


# -----------------------------------------------------------------------------
# Build Complete Phase 07 Editable Exterior
# -----------------------------------------------------------------------------
def build_exterior_scene() -> tuple[list[bpy.types.Object], dict[str, bpy.types.Material]]:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.name = "STRATOS_EXTERIOR"
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.length_unit = "METERS"

    mats = build_materials()
    m_list = list(mats.values())
    m_idx = {m.name: i for i, m in enumerate(m_list)}

    c_shell = ensure_collection("01_Body_Shell")
    c_hard = ensure_collection("02_Closures_Hinges_Latches")
    c_glass = ensure_collection("03_Glazing_Seals")
    c_front = ensure_collection("04_Front_Mask_Optics")
    c_rear = ensure_collection("05_Rear_Tail_Optics")
    c_roof = ensure_collection("06_Roof_Intakes_Trim")
    c_armor = ensure_collection("07_Armor_Recovery_Spares_Trim")

    pstd = SPEC["panel_standards"]
    th_body = float(pstd["thickness_m"]["composite_body_panel"])
    th_roof = float(pstd["thickness_m"]["composite_roof_panel"])
    th_eye = float(pstd["thickness_m"]["wheel_eyebrow_composite"])
    th_tub = float(pstd["thickness_m"]["wheel_tub_hdpe"])
    th_glass = float(pstd["thickness_m"]["laminated_glazing"])
    th_lens = float(pstd["thickness_m"]["lamp_polycarbonate_lens"])
    jamb_d = float(pstd["jamb_return_depth_m"])

    sl = pstd["shut_lines"]
    hg_hf = float(sl["hood_to_fender_gap_m"]) * 0.5
    y_fd = float(sl["fender_to_door_y_m"])
    hg_fd = float(sl["fender_to_door_gap_m"]) * 0.5
    hg_db = float(sl["door_to_bedside_gap_m"]) * 0.5
    y_hfac = float(sl["hood_to_fascia_y_m"])
    hg_hfac = float(sl["hood_to_fascia_gap_m"]) * 0.5
    gap_dr = float(sl["door_to_rocker_gap_m"])
    hg_rc = float(sl["roof_to_cant_rail_gap_m"]) * 0.5

    created: list[bpy.types.Object] = []

    # -------------------------------------------------------------------------
    # 1. PRIMARY BODY SHELL PANELS (Real 4.5 mm Panel Gaps & 18 mm Jamb Returns!)
    # -------------------------------------------------------------------------
    # 1a. Front Fenders (FL / FR)
    ys_fender = sorted(set(arc(-0.745, y_fd - hg_fd, 34)))
    for s, suf in ((1, "L"), (-1, "R")):
        rows = []
        for y in ys_fender:
            # Pull inboard hood-side edge outboard by +3.4 mm so hood-to-fender gap measures cleanly ~4.3 mm!
            dx_in = (hg_hf + 0.0014) * (1.0 - smoothstep(0.57, 0.63, y))
            r = shoulder_row(y, inboard_dx=dx_in)
            rows.append(reflect(s, r))
        # Ensure consistent outward winding for +1 vs -1 side
        if s == -1:
            rows = [list(reversed(r)) for r in rows]
        ret = {
            "last_row": (Vector((-s * 1.0, 0.0, 0.0)), 0.012),  # A-pillar door jamb return
            ("first_col" if s == 1 else "last_col"): (Vector((0.0, 0.0, -1.0)), 0.014),  # Hood gutter flange
        }
        obj = make_grid_mesh(
            f"stratos_fender_F{suf}",
            rows,
            mats["stratos_paint_orange"],
            c_shell,
            thickness=th_body,
            solidify_offset=-1.0,
            bevel_w=0.0016,
            return_edges=ret,
        )
        created.append(obj)

    # 1b. Hood Crown (Rear Edge Curved Along Windshield Cowl Line so 0->50 deg Opening Clears Windshield!)
    us_hood = [-1.0, -0.92, -0.79, -0.69, -0.52, -0.26, 0.0, 0.26, 0.52, 0.69, 0.79, 0.92, 1.0]
    n_hood_y = 30
    rows_hood = []
    for iy in range(n_hood_y + 1):
        ty = iy / n_hood_y
        row_h = []
        for u in us_hood:
            y_front = y_hfac + hg_hfac
            # Follow windshield base curve (0.351 + 0.276*u^2) staying 24 mm cleanly ahead of glass!
            y_rear = 0.326 + 0.258 * (u * u)
            y_cur = y_front + (y_rear - y_front) * ty
            row_h.append(bonnet_pt(y_cur, u, half_gap_x=hg_hf))
        rows_hood.append(row_h)
    obj_hood = make_grid_mesh(
        "stratos_hood",
        rows_hood,
        mats["stratos_paint_orange"],
        c_shell,
        thickness=th_body,
        solidify_offset=-1.0,
        bevel_w=0.0016,
        apply_flare=False,
        return_edges={
            "first_row": (Vector((0.0, 0.0, -1.0)), 0.012),
            "first_col": (Vector((0.0, 0.0, -1.0)), 0.012),
            "last_col": (Vector((0.0, 0.0, -1.0)), 0.012),
        },
    )
    created.append(obj_hood)

    # Carbon extractor bulge + heat vents + cowl louver recesses on hood
    bm_ext = bmesh.new()

    def hood_bulge_z(y: float) -> float:
        return interp(y, [(-0.493, 0.030), (-0.408, 0.064), (0.116, 0.055), (0.320, 0.021), (0.533, 0.019)])

    def hood_pad_ring(y: float) -> list[Vector]:
        h = bonnet_pt(y, 0.0)[2]
        w = interp(y, [(-0.493, 0.290), (-0.332, 0.357), (0.420, 0.477), (0.533, 0.465)])
        bz = hood_bulge_z(y)
        pts = sym([(w * 0.52, y, h + bz), (w * 0.849, y, h + bz - 0.005), (w, y, h + 0.011), (w + 0.008, y, h - 0.006)])
        return [Vector(p) for p in pts]

    add_loft_bm(bm_ext, [hood_pad_ring(y) for y in arc(-0.493, 0.320, 22)], mat_idx=m_idx["stratos_carbon_composite"])
    for j in range(4):
        y = -0.483 + 0.023 * j
        z = hood_pad_ring(y)[3].z
        add_box_bm(bm_ext, Vector((0.0, y, z + 0.004)), (0.534, 0.012, 0.009), mat_idx=m_idx["stratos_trim_recess"])
    for s in SIDES:
        for y in (0.199, 0.244, 0.289, 0.334, 0.379):
            p0 = Vector(bonnet_pt(y, s * 0.635)) + Vector((0, 0, 0.010))
            p1 = Vector(bonnet_pt(y, s * 0.880)) + Vector((0, 0, 0.010))
            add_cylinder_bm(bm_ext, p0, p1, 0.0065, segs=8, mat_idx=m_idx["stratos_trim_gunmetal"])
        # Recess backing tray under cowl vents
        c_mid = Vector(bonnet_pt(0.289, s * 0.76)) + Vector((0, 0, 0.004))
        add_box_bm(bm_ext, c_mid, (0.20, 0.225, 0.007), mat_idx=m_idx["stratos_trim_recess"])
    created.append(finalize_bmesh_obj("stratos_hood_extractor", bm_ext, m_list, c_roof, bevel_w=0.0015))

    # 1c. Left & Right Doors (with Crisp Diagonal Rear Shut-Line, Jamb Returns & Exact 5 mm Rocker Gap)
    v_fracs = [0.0, 0.14, 0.28, 0.42, 0.58, 0.74, 0.88, 1.0]
    for s, suf in ((1, "L"), (-1, "R")):
        rows_door = []
        n_u = 28
        for iu in range(n_u + 1):
            u_t = iu / n_u
            row_pts = []
            for ic, vf in enumerate(v_fracs):
                y0 = y_fd + hg_fd
                y1 = door_aft_shut_y(vf) - hg_db
                y_cur = y0 + (y1 - y0) * u_t
                # Trim lower door sill cleanly +5.0 mm above the graphite rocker keel blade!
                w_s, z_s, i_s, h_s, d_s = section(y_cur)
                low_s = max(d_s, opening(y_cur), rocker_top_z(y_cur) + gap_dr)
                cab_s = interp(y_cur, [(0.44, 0.0), (0.93, 1.0), (2.04, 1.0), (2.72, 0.0)])
                r_full = [
                    (i_s, y_cur, h_s),
                    (i_s + 0.32 * (w_s - i_s), y_cur, h_s * 0.54 + z_s * 0.46 + 0.009),
                    (w_s - 0.046, y_cur, z_s + 0.004),
                    (w_s - 0.014, y_cur, z_s - 0.024),
                    (w_s + 0.009 * cab_s, y_cur, z_s - 0.066 - cab_s * 0.047),
                    (w_s - 0.014 - cab_s * 0.026, y_cur, low_s + (z_s - low_s) * 0.33),
                    (w_s - 0.031 - cab_s * 0.046, y_cur, low_s),
                    (w_s - 0.120, y_cur, low_s + 0.010),
                ]
                row_pts.append((s * r_full[ic][0], r_full[ic][1], r_full[ic][2]))
            rows_door.append(row_pts)
        if s == -1:
            rows_door = [list(reversed(r)) for r in rows_door]
        ret_door = {
            "first_row": (Vector((-s * 1.0, 0.0, 0.0)), jamb_d),  # Front A-pillar door jamb
            "last_row": (Vector((-s * 1.0, 0.0, 0.0)), jamb_d),   # Rear B-pillar latch jamb
        }
        obj_door = make_grid_mesh(
            f"stratos_door_{suf}",
            rows_door,
            mats["stratos_paint_orange"],
            c_shell,
            thickness=th_body,
            solidify_offset=-1.0,
            bevel_w=0.0016,
            return_edges=ret_door,
        )
        created.append(obj_door)

    # 1d. Left & Right Rear Quarter / Bedsides (starting exactly 4.5 mm aft of diagonal door shut!)
    for s, suf in ((1, "L"), (-1, "R")):
        rows_bed = []
        n_u = 38
        for iu in range(n_u + 1):
            u_t = iu / n_u
            row_pts = []
            for ic, vf in enumerate(v_fracs):
                y0 = door_aft_shut_y(vf) + hg_db
                y1 = 4.165
                y_cur = y0 + (y1 - y0) * u_t
                r_full = shoulder_row(y_cur)
                row_pts.append((s * r_full[ic][0], r_full[ic][1], r_full[ic][2]))
            rows_bed.append(row_pts)
        if s == -1:
            rows_bed = [list(reversed(r)) for r in rows_bed]
        ret_bed = {
            "first_row": (Vector((-s * 1.0, 0.0, 0.0)), jamb_d),
        }
        obj_bed = make_grid_mesh(
            f"stratos_bedside_{suf}",
            rows_bed,
            mats["stratos_paint_orange"],
            c_shell,
            thickness=th_body,
            solidify_offset=-1.0,
            bevel_w=0.0016,
            return_edges=ret_bed,
        )
        created.append(obj_bed)

        # Inner dark composite bed wall return
        ys_inbed = arc(2.38, 4.15, 22)
        rows_inbed = []
        for y in ys_inbed:
            w, z, i, h, d = section(y)
            op = max(0.91, opening(y))
            pts = reflect(s, [(i, y, h), (i - 0.019, y, h - 0.051), (i - 0.019, y, op), (0.701, y, op - 0.015)])
            rows_inbed.append(pts if s == 1 else list(reversed(pts)))
        created.append(
            make_grid_mesh(
                f"stratos_bed_liner_{suf}",
                rows_inbed,
                mats["stratos_carbon_composite"],
                c_shell,
                thickness=0.004,
                solidify_offset=-1.0,
                bevel_w=0.0012,
            )
        )

    # 1e. Painted Cant Rails (A-Pillar to Roof Rail) + Sweeping Sail Panels
    win_profile = [
        (0.697, 1.418, 0.734, 1.470),
        (0.794, 1.392, 0.852, 1.565),
        (0.918, 1.384, 1.012, 1.687),
        (1.143, 1.392, 1.181, 1.799),
        (1.343, 1.409, 1.299, 1.838),
        (1.497, 1.422, 1.462, 1.849),
        (1.682, 1.448, 1.621, 1.848),
        (1.851, 1.482, 1.768, 1.838),
        (2.009, 1.524, 1.913, 1.815),
        (2.146, 1.571, 2.025, 1.730),
        (2.221, 1.602, 2.174, 1.626),
    ]
    for s, suf in ((1, "L"), (-1, "R")):
        win_rows = [[(s * side_glass_x(y, z), y, z), (s * side_glass_x(u, v), u, v)] for y, z, u, v in win_profile]
        inn = [wind_pt(t, s) for t in arc(0.0, 1.0, 5)]
        # Offset cant rail inboard edge outboard by +hg_rc along roof seam to create exact 4.0 mm rain ditch
        roof_edge_pts = [
            (0.587 + hg_rc, 1.495, 1.915),
            (0.584 + hg_rc, 1.689, 1.912),
            (0.586 + hg_rc, 1.810, 1.902),
            (0.591 + hg_rc, 1.954, 1.885),
            (0.595 + hg_rc, 2.054, 1.840),
            (0.623 + hg_rc, 2.246, 1.700),
        ]
        inn.extend(reflect(s, roof_edge_pts))
        # Also pull wind(1, s) outboard by hg_rc where it meets the roof corner
        inn[5] = (inn[5][0] + s * hg_rc, inn[5][1], inn[5][2])
        cant_rows = []
        for a, wr in zip(inn, win_rows):
            mid_p = tuple(lerp_v(a, wr[1], 0.54) + Vector((s * 0.032, -0.008, 0.032)))
            row = [a, mid_p, wr[1]]
            cant_rows.append(row if s == 1 else list(reversed(row)))
        created.append(
            make_grid_mesh(
                f"stratos_cant_rail_{suf}",
                cant_rows,
                mats["stratos_paint_orange"],
                c_shell,
                thickness=th_body,
                solidify_offset=-1.0,
                bevel_w=0.0018,
                apply_flare=False,
            )
        )

        # Belt reveal trim + corner infill below windshield A-pillar
        belt_rows = []
        for wr in win_rows:
            y_w = wr[0][1]
            _, _, ix, hz, _ = section(y_w)
            row = [wr[0], (s * ix, y_w, hz - 0.010)]
            belt_rows.append(row if s == 1 else list(reversed(row)))
        created.append(
            make_grid_mesh(
                f"stratos_belt_reveal_{suf}",
                belt_rows,
                mats["stratos_paint_orange"],
                c_shell,
                thickness=th_body,
                solidify_offset=-1.0,
                bevel_w=0.0014,
                apply_flare=False,
            )
        )

        # Sweeping Sail Panel
        sail_ctrl = [
            reflect(s, [(0.590, 1.936, 1.889), (0.733, 2.143, 1.645), (0.786, 2.212, 1.591), (0.813, 2.152, 1.543)]),
            reflect(s, [(0.585, 2.051, 1.862), (0.789, 2.276, 1.631), (0.914, 2.379, 1.472), (0.990, 2.368, 1.389)]),
            reflect(s, [(0.602, 2.258, 1.734), (0.765, 2.524, 1.581), (0.903, 2.553, 1.499), (1.036, 2.466, 1.387)]),
            reflect(s, [(0.710, 2.811, 1.475), (0.799, 2.816, 1.496), (0.946, 2.763, 1.497), (1.070, 2.602, 1.442)]),
        ]
        sail_rows = []
        for t_s in arc(0.0, 3.0, 20):
            row = [tuple(fair(t_s, [(j, pt[k]) for j, pt in enumerate(line)]) for k in range(3)) for line in zip(*sail_ctrl)]
            sail_rows.append(row if s == 1 else list(reversed(row)))
        created.append(
            make_grid_mesh(
                f"stratos_sail_{suf}",
                sail_rows,
                mats["stratos_paint_orange"],
                c_shell,
                thickness=th_body,
                solidify_offset=-1.0,
                bevel_w=0.0018,
                apply_flare=False,
            )
        )

        # Side Ram Intake Recess + Copper Rim + 6 Angled Louver Vanes + Sail Blade Inset + Fender Vent
        bm_si = bmesh.new()
        add_slab_bm(
            bm_si,
            [Vector(fit_flare(p)) for p in reflect(s, [(0.980, 1.949, 0.873), (0.996, 2.302, 1.338), (1.032, 2.345, 1.412), (1.079, 2.469, 1.357), (1.058, 2.190, 1.006), (1.018, 2.047, 0.874)])],
            Vector((-s * 0.068, 0.0, 0.0)),
            mat_idx=m_idx["stratos_trim_recess"],
        )
        add_pipe_bm(
            bm_si,
            [Vector(fit_flare(p)) for p in reflect(s, [(0.985, 1.948, 0.882), (1.029, 2.303, 1.340), (1.032, 2.345, 1.412)])],
            0.011,
            segs=10,
            mat_idx=m_idx["stratos_paint_copper"],
        )
        for j in range(6):
            yy = 2.066 + 0.052 * j
            zz = 0.951 + 0.065 * j
            add_pipe_bm(
                bm_si,
                [Vector(fit_flare(p)) for p in reflect(s, [(1.026 + 0.009 * j, yy - 0.031, zz), (1.032 + 0.009 * j, yy + 0.067, zz + 0.014)])],
                0.0085,
                segs=8,
                mat_idx=m_idx["stratos_trim_gunmetal"],
            )
        # Sail blade dark inset + front fender gill vent
        add_pipe_bm(
            bm_si,
            [Vector(p) for p in reflect(s, [(0.734, 2.115, 1.674), (0.813, 2.227, 1.595), (0.977, 2.359, 1.441), (1.033, 2.371, 1.394)])],
            0.020,
            segs=10,
            mat_idx=m_idx["stratos_carbon_composite"],
        )
        add_slab_bm(
            bm_si,
            [Vector(fit_flare(p)) for p in reflect(s, [(1.143, 0.480, 1.404), (1.119, 0.566, 1.426), (1.086, 0.686, 1.322), (1.094, 0.607, 1.290)])],
            Vector((-s * 0.022, 0.0, 0.0)),
            mat_idx=m_idx["stratos_carbon_composite"],
        )
        for j in range(3):
            add_pipe_bm(
                bm_si,
                [Vector(fit_flare(p)) for p in reflect(s, [(1.108 - 0.009 * j, 0.576 + j * 0.018, 1.361), (1.067 - 0.009 * j, 0.657 + j * 0.018, 1.291)])],
                0.009,
                segs=8,
                mat_idx=m_idx["stratos_trim_gunmetal"],
            )
        created.append(finalize_bmesh_obj(f"stratos_side_intake_{suf}", bm_si, m_list, c_roof, bevel_w=0.0012))

    # -------------------------------------------------------------------------
    # 2. WHEEL ARCH EYEBROWS & RELIEVED INNER WHEEL TUBS (Front +22 mm Relief!)
    # -------------------------------------------------------------------------
    front_tub_x = float(SPEC["wheel_tub_relief"]["front_tub_inboard_x_m"])
    front_tub_rel = float(SPEC["wheel_tub_relief"]["front_tub_radial_relief_m"])
    rear_tub_x = float(SPEC["wheel_tub_relief"]["rear_tub_inboard_x_m"])

    for axle_lbl, axle_y, y_span in (("F", 0.0, (-0.586, 0.657)), ("R", L, (L - 0.649, L + 0.588))):
        for s, suf in ((1, "L"), (-1, "R")):
            eye_rows = []
            tub_rows = []
            for y in arc(y_span[0], y_span[1], 44):
                w, z, i, h, d = section(y)
                low = max(opening(y), d)
                lip = min(0.092, (z - low) * 0.65)
                er = reflect(
                    s,
                    [
                        (w - 0.030, y, low + lip + 0.010),
                        (w + 0.005, y, low + lip),
                        (w + 0.024, y, low + lip * 0.62),
                        (w + 0.025, y, low + 0.009),
                        (w + 0.013, y, low - 0.012),
                        (w - 0.118, y, low - 0.012),
                    ],
                )
                eye_rows.append(er if s == 1 else list(reversed(er)))

                # Relieved inner wheel tub: front tub pushed radially outward/upward by +22 mm & inboard to 0.72 m
                # so the worst-case front steering-lock tire clearance jumps from 7.37 mm to > 18 mm!
                outer_lip = Vector(fit_flare(er[-1]))
                if axle_lbl == "F":
                    dy_a = y - axle_y
                    dz_a = outer_lip.z - R
                    rad = math.hypot(dy_a, dz_a)
                    # Extra radial lift focused in the forward-upper arch zone where full-lock tire sweeps closest
                    zone = smoothstep(-0.62, -0.42, y) * (1.0 - smoothstep(0.15, 0.55, y))
                    lift = front_tub_rel * (0.65 + 0.55 * zone)
                    r_dir_y = dy_a / max(rad, 1e-4)
                    r_dir_z = dz_a / max(rad, 1e-4)
                    p_out = (outer_lip.x, outer_lip.y, outer_lip.z + 0.008)
                    p_mid = (
                        s * (abs(outer_lip.x) * 0.52 + front_tub_x * 0.48),
                        y + r_dir_y * lift * 0.45,
                        outer_lip.z + max(0.018, r_dir_z * lift + 0.026),
                    )
                    p_in = (
                        s * front_tub_x,
                        y + r_dir_y * lift * 0.25,
                        outer_lip.z + max(0.028, r_dir_z * lift + 0.036),
                    )
                else:
                    p_out = (outer_lip.x, outer_lip.y, outer_lip.z)
                    p_mid = (s * (abs(outer_lip.x) * 0.5 + rear_tub_x * 0.5), y, outer_lip.z + 0.020)
                    p_in = (s * rear_tub_x, y, outer_lip.z + 0.032)
                tr = [p_out, p_mid, p_in]
                tub_rows.append(tr if s == 1 else list(reversed(tr)))

            created.append(
                make_grid_mesh(
                    f"stratos_eyebrow_{axle_lbl}{suf}",
                    eye_rows,
                    mats["stratos_carbon_composite"],
                    c_shell,
                    thickness=th_eye,
                    solidify_offset=-1.0,
                    bevel_w=0.0014,
                )
            )
            created.append(
                make_grid_mesh(
                    f"stratos_wheeltub_{axle_lbl}{suf}",
                    tub_rows,
                    mats["stratos_trim_recess"],
                    c_shell,
                    thickness=th_tub,
                    solidify_offset=-1.0,
                    bevel_w=0.0,
                    apply_flare=False,
                )
            )

    # -------------------------------------------------------------------------
    # 3. COMPOSITE ROOF, RAIN-DITCH TRIM, RAM INTAKE DUCT & FRONT/REAR LED BARS
    # -------------------------------------------------------------------------
    rows_roof = [[roof_pt(t, u, half_gap_x=hg_rc) for u in arc(-1.0, 1.0, 18)] for t in arc(0.0, 1.0, 16)]
    created.append(
        make_grid_mesh(
            "stratos_roof",
            rows_roof,
            mats["stratos_carbon_composite"],
            c_roof,
            thickness=th_roof,
            solidify_offset=-1.0,
            bevel_w=0.0020,
            apply_flare=False,
            return_edges={
                "first_col": (Vector((0.0, 0.0, -1.0)), 0.012),
                "last_col": (Vector((0.0, 0.0, -1.0)), 0.012),
            },
        )
    )

    # Roof ram intake duct + mouth screen + metallic lip + rain ditch backing strips
    bm_duct = bmesh.new()

    def duct_ring(y: float, w: float, z: float, base: float) -> list[Vector]:
        return [Vector(p) for p in sym([(0.73 * w, y, z), (w * 0.95, y, z - 0.013), (w, y, base + 0.010), (w * 0.97, y, base - 0.018)])]

    add_loft_bm(
        bm_duct,
        [
            duct_ring(y, w, z, b)
            for y, w, z, b in [
                (1.736, 0.233, float(VSPEC["height"]), 1.939),
                (1.841, 0.241, 2.048, 1.934),
                (2.019, 0.219, 2.011, 1.900),
                (2.126, 0.200, 1.945, 1.908),
                (2.174, 0.188, 1.930, 1.908),
            ]
        ],
        mat_idx=m_idx["stratos_carbon_composite"],
    )
    add_slab_bm(
        bm_duct,
        [Vector((-0.205, 1.733, 1.951)), Vector((-0.175, 1.733, 2.030)), Vector((0.175, 1.733, 2.030)), Vector((0.205, 1.733, 1.951))],
        Vector((0.0, 0.014, 0.0)),
        mat_idx=m_idx["stratos_trim_recess"],
    )
    add_pipe_bm(
        bm_duct,
        [Vector((-0.208, 1.729, 1.949)), Vector((-0.175, 1.729, 2.032)), Vector((0.175, 1.729, 2.032)), Vector((0.208, 1.729, 1.949))],
        0.0055,
        segs=8,
        mat_idx=m_idx["stratos_trim_gunmetal"],
        loop=True,
    )
    # Recessed black EPDM rain-channel ditch strips underneath the 4 mm roof-to-cant seam
    for s in SIDES:
        ditch_pts = [Vector(roof_pt(t, s * 1.0, half_gap_x=0.0)) + Vector((0.0, 0.0, -0.008)) for t in arc(0.02, 0.98, 12)]
        add_pipe_bm(bm_duct, ditch_pts, 0.006, segs=6, mat_idx=m_idx["stratos_rubber_seal"])
    created.append(finalize_bmesh_obj("stratos_roof_duct", bm_duct, m_list, c_roof, bevel_w=0.0014))

    # Front & Rear Roof LED Light Bars
    for name_lb, y_lb, z_lb, w_lb, d_lb, m_led in (
        ("stratos_lightbar_F", 1.069, 1.884, 0.546, -1.0, "stratos_led_white"),
        ("stratos_lightbar_R", 2.171, 1.862, 0.527, 1.0, "stratos_led_red"),
    ):
        bm_lb = bmesh.new()
        pts_bar = [Vector((x, y_lb - d_lb * 0.135 * x * x, z_lb - 0.056 * x * x)) for x in arc(-w_lb, w_lb, 24)]
        add_pipe_bm(bm_lb, pts_bar, 0.036, segs=12, mat_idx=m_idx["stratos_carbon_composite"])
        for x in arc(-w_lb + 0.024, w_lb - 0.024, 24):
            add_box_bm(
                bm_lb,
                Vector((x, y_lb + d_lb * (0.034 - 0.135 * x * x), z_lb - 0.056 * x * x)),
                (0.028, 0.014, 0.026),
                mat_idx=m_idx[m_led],
            )
        # End mounting brackets
        for s in SIDES:
            p_end = Vector((s * (w_lb + 0.012), y_lb - d_lb * 0.135 * w_lb * w_lb, z_lb - 0.056 * w_lb * w_lb))
            add_box_bm(bm_lb, p_end, (0.022, 0.052, 0.044), mat_idx=m_idx["stratos_trim_gunmetal"])
        created.append(finalize_bmesh_obj(name_lb, bm_lb, m_list, c_roof, bevel_w=0.0012))

    # -------------------------------------------------------------------------
    # 4. GLAZING (5.5 mm Laminated), CERAMIC FRIT, EPDM SEALS & WIPERS
    # -------------------------------------------------------------------------
    gcfg = SPEC["glazing"]
    w_rec = float(gcfg["windshield_recess_m"])
    s_rec = float(gcfg["side_glass_recess_m"])
    b_rec = float(gcfg["backlight_recess_m"])
    seal_r = float(gcfg["seal_radius_m"])

    # Laminated Windshield
    rows_ws = [[wind_pt(t, u, recess=w_rec) for u in arc(-1.0, 1.0, 22)] for t in arc(0.0, 1.0, 10)]
    created.append(
        make_grid_mesh(
            "stratos_windshield",
            rows_ws,
            mats["stratos_glass_laminated"],
            c_glass,
            thickness=th_glass,
            solidify_offset=-1.0,
            bevel_w=0.0,
            apply_flare=False,
        )
    )

    # Windshield Perimeter Ceramic Frit + EPDM Seal + Twin Parked Aero Wipers
    bm_ws_seal = bmesh.new()
    top_frit = [Vector(wind_pt(1.0, u, recess=w_rec * 0.5)) for u in arc(-1.0, 1.0, 20)]
    bot_frit = [Vector(wind_pt(0.0, u, recess=w_rec * 0.5)) for u in arc(-1.0, 1.0, 20)]
    left_frit = [Vector(wind_pt(t, 1.0, recess=w_rec * 0.5)) for t in arc(0.0, 1.0, 10)]
    right_frit = [Vector(wind_pt(t, -1.0, recess=w_rec * 0.5)) for t in arc(0.0, 1.0, 10)]
    add_pipe_bm(bm_ws_seal, top_frit, seal_r, segs=8, mat_idx=m_idx["stratos_rubber_seal"])
    add_pipe_bm(bm_ws_seal, bot_frit, seal_r * 1.15, segs=8, mat_idx=m_idx["stratos_rubber_seal"])
    add_pipe_bm(bm_ws_seal, left_frit, seal_r * 0.95, segs=8, mat_idx=m_idx["stratos_rubber_seal"])
    add_pipe_bm(bm_ws_seal, right_frit, seal_r * 0.95, segs=8, mat_idx=m_idx["stratos_rubber_seal"])
    # Twin parked windshield wipers at cowl base
    for pivot_u, tip_u in ((-0.56, 0.08), (0.04, 0.72)):
        p_piv = Vector(wind_pt(0.02, pivot_u, recess=0.0)) + Vector((0.0, -0.014, 0.012))
        p_mid = Vector(wind_pt(0.06, 0.5 * (pivot_u + tip_u), recess=0.0)) + Vector((0.0, -0.012, 0.012))
        p_tip = Vector(wind_pt(0.08, tip_u, recess=0.0)) + Vector((0.0, -0.010, 0.010))
        add_cylinder_bm(bm_ws_seal, p_piv - Vector((0, 0, 0.016)), p_piv + Vector((0, 0, 0.010)), 0.012, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        add_pipe_bm(bm_ws_seal, [p_piv, p_mid, p_tip], 0.007, segs=6, mat_idx=m_idx["stratos_rubber_seal"])
    created.append(finalize_bmesh_obj("stratos_windshield_seal", bm_ws_seal, m_list, c_glass, bevel_w=0.0))

    # Split Door Glass (Y <= 1.850) & Fixed Rear Quarter Glass (Y >= 1.860) + Seals & B-Pillar Division Bar
    bm_gseals = bmesh.new()
    for s, suf in ((1, "L"), (-1, "R")):
        door_win_rows = [
            [(s * side_glass_x(y, z, s_rec), y, z), (s * side_glass_x(u, v, s_rec), u, v)]
            for y, z, u, v in win_profile[:8]
        ]
        qtr_win_rows = [
            [(s * side_glass_x(y, z, s_rec), y, z), (s * side_glass_x(u, v, s_rec), u, v)]
            for y, z, u, v in win_profile[7:]
        ]
        if s == -1:
            door_win_rows = [list(reversed(r)) for r in door_win_rows]
            qtr_win_rows = [list(reversed(r)) for r in qtr_win_rows]
        created.append(
            make_grid_mesh(
                f"stratos_doorglass_{suf}",
                door_win_rows,
                mats["stratos_glass_laminated"],
                c_glass,
                thickness=th_glass,
                solidify_offset=-1.0,
                bevel_w=0.0,
                apply_flare=False,
            )
        )
        created.append(
            make_grid_mesh(
                f"stratos_quarterglass_{suf}",
                qtr_win_rows,
                mats["stratos_glass_laminated"],
                c_glass,
                thickness=th_glass,
                solidify_offset=-1.0,
                bevel_w=0.0,
                apply_flare=False,
            )
        )
        # Side aperture rubber perimeter seal + B-pillar division mullion + cowl corner infill
        all_w = [[Vector((s * side_glass_x(y, z, s_rec * 0.3), y, z)), Vector((s * side_glass_x(u, v, s_rec * 0.3), u, v))] for y, z, u, v in win_profile]
        loop_seal = [r[0] for r in all_w] + [r[1] for r in reversed(all_w)]
        add_pipe_bm(bm_gseals, loop_seal, seal_r, segs=8, mat_idx=m_idx["stratos_rubber_seal"], loop=True)
        add_pipe_bm(bm_gseals, all_w[7], 0.017, segs=8, mat_idx=m_idx["stratos_carbon_composite"])
        # Cowl corner dark trim plate
        add_slab_bm(
            bm_gseals,
            [Vector(p) for p in reflect(s, [(0.720, 0.479, 1.453), (0.821, 0.450, 1.452), (0.853, 0.679, 1.420), (0.798, 0.673, 1.427)])],
            Vector((0.0, 0.0, -0.016)),
            mat_idx=m_idx["stratos_carbon_composite"],
        )

    # Rear Cab Backlight (5.5 mm laminated glass + rubber perimeter seal)
    bl_rows = [
        [(-w, y + b_rec, z), (w, y + b_rec, z)]
        for y, w, z in [(1.984, 0.726, 1.458), (2.013, 0.661, 1.686), (2.072, 0.596, 1.872)]
    ]
    created.append(
        make_grid_mesh(
            "stratos_backlight",
            bl_rows,
            mats["stratos_glass_laminated"],
            c_glass,
            thickness=th_glass,
            solidify_offset=-1.0,
            bevel_w=0.0,
            apply_flare=False,
        )
    )
    bl_loop = [Vector(bl_rows[0][0]), Vector(bl_rows[0][1]), Vector(bl_rows[2][1]), Vector(bl_rows[2][0])]
    add_pipe_bm(bm_gseals, bl_loop, seal_r, segs=8, mat_idx=m_idx["stratos_rubber_seal"], loop=True)
    created.append(finalize_bmesh_obj("stratos_glass_seals", bm_gseals, m_list, c_glass, bevel_w=0.0))

    # -------------------------------------------------------------------------
    # 5. CLOSURE HARDWARE: DOOR HINGES, LATCHES, HANDLES, HOOD HINGES/PINS & MIRRORS
    # -------------------------------------------------------------------------
    hcfg = SPEC["closures_and_hardware"]
    dh = hcfg["door_hinges_L"]
    dl = hcfg["door_latch_L"]
    hh = hcfg["hood_hinges_L"]
    hp_cfg = hcfg["hood_pins_L"]
    wm = hcfg["wing_mirror_L"]

    for s, suf in ((1, "L"), (-1, "R")):
        # Door A-pillar billet hinges (upper & lower 2-leaf barrel hinges + stainless pins)
        bm_dh = bmesh.new()
        ax_x, ax_y, _ = dh["axis_point"]
        br = float(dh["barrel_radius_m"])
        bl = float(dh["barrel_length_m"])
        for z_h in (float(dh["upper_z_m"]), float(dh["lower_z_m"])):
            p_pin0 = Vector((s * ax_x, ax_y, z_h - bl * 0.55))
            p_pin1 = Vector((s * ax_x, ax_y, z_h + bl * 0.55))
            # Knuckle barrel & stainless pin
            add_cylinder_bm(bm_dh, Vector((s * ax_x, ax_y, z_h - bl * 0.45)), Vector((s * ax_x, ax_y, z_h + bl * 0.45)), br, segs=12, mat_idx=m_idx["stratos_machined_silver"])
            add_cylinder_bm(bm_dh, p_pin0, p_pin1, br * 0.48, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
            # Chassis A-pillar leaf (wrapping forward/inboard to A-post behind fender flange)
            add_box_bm(bm_dh, Vector((s * (ax_x - 0.042), ax_y - 0.022, z_h)), (0.082, 0.014, bl * 0.78), mat_idx=m_idx["stratos_trim_gunmetal"])
            # Door jamb leaf (bolting aft/inboard onto door leading jamb return)
            add_box_bm(bm_dh, Vector((s * (ax_x - 0.036), ax_y + 0.024, z_h)), (0.072, 0.012, bl * 0.72), mat_idx=m_idx["stratos_machined_silver"])
            # M8 flange bolt heads (2 per leaf)
            for dz_b in (-0.015, 0.015):
                add_cylinder_bm(
                    bm_dh,
                    Vector((s * (ax_x - 0.026), ax_y + 0.016, z_h + dz_b)),
                    Vector((s * (ax_x - 0.026), ax_y + 0.033, z_h + dz_b)),
                    0.0055,
                    segs=6,
                    mat_idx=m_idx["stratos_armor_titanium"],
                )
        created.append(finalize_bmesh_obj(f"stratos_door_hinges_{suf}", bm_dh, m_list, c_hard, bevel_w=0.0008))

        # Door Latch Housing, B-Pillar U-Striker & Recessed Flush Copper Door Handle
        bm_dl = bmesh.new()
        sp_x, sp_y, sp_z = dl["striker_pos"]
        # B-pillar striker backing plate + steel U-loop
        add_box_bm(bm_dl, Vector((s * (sp_x - 0.018), sp_y + 0.014, sp_z)), (0.044, 0.008, 0.068), mat_idx=m_idx["stratos_trim_gunmetal"])
        u_loop = [
            Vector((s * (sp_x - 0.018), sp_y + 0.012, sp_z - 0.018)),
            Vector((s * (sp_x + 0.018), sp_y + 0.012, sp_z - 0.018)),
            Vector((s * (sp_x + 0.018), sp_y + 0.012, sp_z + 0.018)),
            Vector((s * (sp_x - 0.018), sp_y + 0.012, sp_z + 0.018)),
        ]
        add_pipe_bm(bm_dl, u_loop, 0.0045, segs=8, mat_idx=m_idx["stratos_machined_silver"])
        # Door-side rotary latch housing
        add_box_bm(bm_dl, Vector((s * (sp_x + 0.016), sp_y - 0.018, sp_z)), (0.042, 0.032, 0.064), mat_idx=m_idx["stratos_armor_titanium"])
        # Flush copper-anodized exterior door handle + clean flush dark bezel recessed onto outer skin
        hc = Vector(fit_flare((s * dl["handle_center"][0], dl["handle_center"][1], dl["handle_center"][2])))
        hsz = dl["handle_size_m"]
        add_box_bm(bm_dl, hc + Vector((-s * 0.008, 0.0, 0.0)), (hsz[0] * 0.72, hsz[1] * 1.08, hsz[2] * 1.24), mat_idx=m_idx["stratos_trim_recess"], rot_euler=(0.08, 0.0, 0.0))
        add_box_bm(bm_dl, hc + Vector((s * 0.003, 0.0, 0.0)), tuple(hsz), mat_idx=m_idx["stratos_paint_copper"], rot_euler=(0.08, 0.0, 0.0))
        created.append(finalize_bmesh_obj(f"stratos_door_latch_{suf}", bm_dl, m_list, c_hard, bevel_w=0.0010))

        # Sculpted Angular Off-Road Wing Mirror (Stalk, Housing, Reflective Glass & Amber Signal Strip)
        bm_mir = bmesh.new()
        p_base = Vector((s * wm["base_pos"][0], wm["base_pos"][1], wm["base_pos"][2]))
        p_h = Vector((s * wm["housing_center"][0], wm["housing_center"][1], wm["housing_center"][2]))
        hsz_m = wm["housing_size_m"]
        # Base triangle plinth & forged stalk
        add_box_bm(bm_mir, p_base, (0.026, 0.075, 0.068), mat_idx=m_idx["stratos_carbon_composite"])
        add_cylinder_bm(bm_mir, p_base, p_h + Vector((-s * 0.045, 0.0, -0.018)), 0.016, 0.013, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        # Main aerodynamic mirror shell + orange top cap + reflective mirror glass + amber signal strip
        add_box_bm(bm_mir, p_h, tuple(hsz_m), mat_idx=m_idx["stratos_carbon_composite"], rot_euler=(0.0, 0.0, -s * 0.14))
        add_box_bm(bm_mir, p_h + Vector((0.0, 0.0, hsz_m[2] * 0.42)), (hsz_m[0] * 0.94, hsz_m[1] * 0.88, 0.020), mat_idx=m_idx["stratos_paint_orange"], rot_euler=(0.0, 0.0, -s * 0.14))
        add_box_bm(bm_mir, p_h + Vector((0.0, hsz_m[1] * 0.48, 0.0)), (hsz_m[0] * 0.84, 0.006, hsz_m[2] * 0.78), mat_idx=m_idx["stratos_machined_silver"], rot_euler=(0.0, 0.0, -s * 0.14))
        add_box_bm(bm_mir, p_h + Vector((s * hsz_m[0] * 0.18, -hsz_m[1] * 0.49, 0.0)), (hsz_m[0] * 0.56, 0.008, 0.014), mat_idx=m_idx["stratos_led_amber"], rot_euler=(0.0, 0.0, -s * 0.14))
        created.append(finalize_bmesh_obj(f"stratos_mirror_{suf}", bm_mir, m_list, c_hard, bevel_w=0.0025))

    # Hood Rear Scissor Hinges + Forward Quick-Release AeroCatch Hood Pins + Center Safety Latch
    bm_hh = bmesh.new()
    for s in SIDES:
        piv = Vector((s * hh["pivot_pos"][0], hh["pivot_pos"][1], hh["pivot_pos"][2]))
        bsz = hh["bracket_size_m"]
        # Cowl bracket, hood bracket, hinge pivot pin, and scissor link arm
        add_box_bm(bm_hh, piv + Vector((0.0, 0.025, -0.020)), tuple(bsz), mat_idx=m_idx["stratos_trim_gunmetal"])
        add_box_bm(bm_hh, piv + Vector((0.0, -0.032, 0.012)), (bsz[0] * 0.9, bsz[1] * 1.15, bsz[2] * 0.65), mat_idx=m_idx["stratos_machined_silver"])
        add_cylinder_bm(bm_hh, piv + Vector((-0.018, 0.0, 0.0)), piv + Vector((0.018, 0.0, 0.0)), 0.008, segs=10, mat_idx=m_idx["stratos_paint_copper"])
        # Forward AeroCatch flush quick-release hood pin bezel & latch tongue
        pin_c = Vector((s * hp_cfg["center"][0], hp_cfg["center"][1], bonnet_pt(hp_cfg["center"][1], s * 0.74)[2] + 0.003))
        psz = hp_cfg["size_m"]
        add_box_bm(bm_hh, pin_c, tuple(psz), mat_idx=m_idx["stratos_carbon_composite"])
        add_box_bm(bm_hh, pin_c + Vector((0.0, 0.005, 0.005)), (psz[0] * 0.45, psz[1] * 0.65, 0.006), mat_idx=m_idx["stratos_paint_copper"])
        add_cylinder_bm(bm_hh, pin_c - Vector((0, 0, 0.048)), pin_c, 0.006, segs=8, mat_idx=m_idx["stratos_machined_silver"])
    # Center secondary safety catch under leading hood lip
    p_scatch = Vector((0.0, y_hfac + 0.020, bonnet_pt(y_hfac + 0.020, 0.0)[2] - 0.026))
    add_box_bm(bm_hh, p_scatch, (0.068, 0.038, 0.032), mat_idx=m_idx["stratos_trim_gunmetal"])
    created.append(finalize_bmesh_obj("stratos_hood_hardware", bm_hh, m_list, c_hard, bevel_w=0.0008))

    # -------------------------------------------------------------------------
    # 6. LIT ANGULAR FRONT MASK, HEADLIGHTS, POLYCARBONATE LENSES & HEX GRILLE
    # -------------------------------------------------------------------------
    def nose_face(x: float, z: float) -> tuple[float, float, float]:
        return (x, -0.777 + 0.173 * max(0.0, (abs(x) - 0.54) / 0.54) ** 2 + 0.13 * (1.17 - z), z)

    for s, suf in ((1, "L"), (-1, "R")):
        # Painted angular nose cheek (trimmed cleanly so hood-to-fascia gap measures ~4.5-5.0 mm!)
        cheek_rows = [
            [nose_face(s * x, z), nose_face(s * u, v), (s * u, y, h)]
            for x, z, u, v, y, h in [
                (0.420, 0.938, 0.424, 1.168, -0.746, 1.178),
                (0.542, 0.916, 0.556, 1.170, -0.746, 1.180),
                (0.734, 0.920, 0.748, 1.210, -0.660, 1.264),
                (0.918, 0.937, 0.940, 1.268, -0.585, 1.304),
                (1.031, 0.948, 1.057, 1.288, -0.525, 1.332),
                (1.089, 0.971, 1.099, 1.242, -0.510, 1.288),
            ]
        ]
        if s == -1:
            cheek_rows = [list(reversed(r)) for r in cheek_rows]
        created.append(
            make_grid_mesh(
                f"stratos_front_fascia_{suf}",
                cheek_rows,
                mats["stratos_paint_orange"],
                c_front,
                thickness=th_body,
                solidify_offset=-1.0,
                bevel_w=0.0020,
            )
        )

        # Headlamp internal bucket, reflectors, ice-white LED blades, 3x matrix projectors & side marker
        def hl_lens(x: float, z: float, d: float = 0.0) -> Vector:
            return Vector(fit_flare((s * (x + 0.235 * max(0.0, x - 0.49)), -0.827 + 0.157 * ((x - 0.48) / 0.54) ** 2 + 0.018 * (1.17 - z) - d, z)))

        bm_hl = bmesh.new()
        bez_st = [(0.456, 1.158, 1.166), (0.578, 1.073, 1.189), (0.752, 1.055, 1.221), (0.917, 1.048, 1.249), (0.978, 1.065, 1.260), (1.008, 1.232, 1.263)]
        low_st = [(0.637, 0.957, 0.961), (0.717, 0.962, 1.012), (0.782, 0.969, 1.097), (0.942, 0.987, 1.156), (0.978, 1.069, 1.182)]
        for st_list, depth in ((bez_st, 0.0), (low_st, 0.001)):
            rows_b = [[hl_lens(x, lo, depth), hl_lens(x, hi, depth), hl_lens(x, hi, depth - 0.016), hl_lens(x, lo, depth - 0.016)] for x, lo, hi in st_list]
            add_loft_bm(bm_hl, rows_b, mat_idx=m_idx["stratos_carbon_composite"])
        add_pipe_bm(bm_hl, [hl_lens(x, z, 0.015) for x, z in [(0.509, 1.153), (0.602, 1.102), (0.791, 1.126), (0.954, 1.151)]], 0.010, segs=8, mat_idx=m_idx["stratos_led_white"])
        add_pipe_bm(bm_hl, [hl_lens(x, z, 0.015) for x, z in [(0.972, 1.227), (0.954, 1.151), (0.916, 1.013), (0.886, 1.004), (0.686, 0.977)]], 0.011, segs=8, mat_idx=m_idx["stratos_led_white"])
        for k in range(3):
            xk = 0.598 + 0.116 * k
            zk = 1.134 + 0.015 * k
            add_slab_bm(
                bm_hl,
                [hl_lens(u, v, 0.016) for u, v in [(xk, zk), (xk + 0.017, zk + 0.035), (xk + 0.090, zk + 0.047), (xk + 0.072, zk + 0.010)]],
                Vector((0.0, 0.016, 0.0)),
                mat_idx=m_idx["stratos_led_white"],
            )
        add_pipe_bm(bm_hl, [hl_lens(x, z, 0.014) for x, z in [(0.784, 1.043), (0.872, 1.057)]], 0.009, segs=8, mat_idx=m_idx["stratos_trim_gunmetal"])
        # Wrap-around outer eye & amber side marker strip
        eye_ret = [
            [(1.054, -0.685, 1.126), (1.080, -0.676, 1.250)],
            [(1.086, -0.637, 1.140), (1.096, -0.637, 1.255)],
            [(1.112, -0.594, 1.191), (1.112, -0.594, 1.280)],
            [(1.160, -0.489, 1.270), (1.160, -0.489, 1.304)],
        ]
        add_loft_bm(
            bm_hl,
            [[Vector(fit_flare((s * p[0], p[1], p[2]))) for p in r] + [Vector(fit_flare((s * (p[0] - 0.016), p[1], p[2]))) for p in reversed(r)] for r in eye_ret],
            mat_idx=m_idx["stratos_carbon_composite"],
        )
        add_pipe_bm(
            bm_hl,
            [Vector(fit_flare((s * p[0], p[1], p[2]))) for p in [(1.080, -0.660, 1.217), (1.121, -0.603, 1.247), (1.168, -0.493, 1.284)]],
            0.006,
            segs=8,
            mat_idx=m_idx["stratos_led_amber"],
        )
        created.append(finalize_bmesh_obj(f"stratos_headlight_{suf}", bm_hl, m_list, c_front, bevel_w=0.0008))

        # Separate Clear Polycarbonate Outer Headlamp Lens Shield (3 mm thickness)
        lens_rows = [
            [tuple(hl_lens(x, lo, 0.028)), tuple(hl_lens(x, hi, 0.028))]
            for x, lo, hi in [(0.470, 1.145, 1.170), (0.620, 0.965, 1.195), (0.780, 0.965, 1.225), (0.945, 0.990, 1.255), (0.995, 1.075, 1.265)]
        ]
        if s == -1:
            lens_rows = [list(reversed(r)) for r in lens_rows]
        created.append(
            make_grid_mesh(
                f"stratos_headlight_glass_{suf}",
                lens_rows,
                mats["stratos_glass_lens"],
                c_front,
                thickness=th_lens,
                solidify_offset=-1.0,
                bevel_w=0.0,
                apply_flare=False,
            )
        )

    # Front Intake Grille Surround + Chamfer Frame + Clean Game-Ready Mesh Bars
    bm_gr = bmesh.new()
    grille_pts = [Vector(fit_flare(p)) for p in sym([(0.396, -0.793, 1.166), (0.450, -0.790, 1.149), (0.551, -0.773, 0.976), (0.506, -0.773, 0.917)])]
    add_slab_bm(bm_gr, grille_pts, Vector((0.0, 0.115, 0.0)), mat_idx=m_idx["stratos_carbon_composite"])
    add_pipe_bm(bm_gr, grille_pts, 0.012, segs=8, mat_idx=m_idx["stratos_trim_gunmetal"], loop=True)
    # Clean diamond/diagonal lattice grille mesh (crisp game-ready low-poly geometry!)
    for k in range(-9, 10):
        x0 = k * 0.048
        for slope in (0.72, -0.72):
            z_lo, z_hi = 0.935, 1.145
            xa = x0 - slope * 0.105
            xb = x0 + slope * 0.105
            lim_a = 0.465 - 0.48 * (z_lo - 0.94)
            lim_b = 0.465 - 0.48 * (z_hi - 0.94)
            if abs(xa) < lim_a and abs(xb) < lim_b:
                add_cylinder_bm(bm_gr, Vector((xa, -0.794, z_lo)), Vector((xb, -0.794, z_hi)), 0.0032, segs=5, mat_idx=m_idx["stratos_trim_gunmetal"])
    for j in range(5):
        z_h = 0.955 + j * 0.044
        hw = 0.465 - 0.48 * (z_h - 0.94)
        add_cylinder_bm(bm_gr, Vector((-hw, -0.794, z_h)), Vector((hw, -0.794, z_h)), 0.0030, segs=5, mat_idx=m_idx["stratos_trim_gunmetal"])
    created.append(finalize_bmesh_obj("stratos_grille", bm_gr, m_list, c_front, bevel_w=0.0))

    # -------------------------------------------------------------------------
    # 7. REAR CAPS, TAIL LIGHTS, POLYCARBONATE TAIL LENSES & CORNER ARMOR
    # -------------------------------------------------------------------------
    for s, suf in ((1, "L"), (-1, "R")):
        def rear_face(x: float, z: float) -> Vector:
            return Vector(fit_flare((s * x, 4.170 - 0.083 * ((x - 0.761) / 0.32) ** 2 - 0.091 * (1.40 - z), z)))

        def tail_lamp(x: float, z: float, d: float = 0.028) -> Vector:
            p = rear_face(x, z)
            return Vector((p.x, p.y + d, p.z))

        def tail_wrap(y: float, z: float, d: float = 0.012) -> Vector:
            return Vector(fit_flare((s * (section(y)[0] + d - 0.038 * (1.40 - z)), y, z)))

        # Rear Orange Bed-Corner Cap & Rear Corner Armor
        bm_rcap = bmesh.new()
        end_pts = [rear_face(x, z) for x, z in [(0.712, 1.490), (0.941, 1.486), (1.072, 1.418), (1.087, 1.077), (1.020, 0.939), (0.735, 0.976)]]
        if s == -1:
            end_pts = list(reversed(end_pts))
        add_slab_bm(bm_rcap, end_pts, Vector((0.0, -0.10, 0.0)), mat_idx=m_idx["stratos_paint_orange"])
        arm_rows = [(3.792, 0.819, 0.934), (3.840, 0.805, 0.931), (4.024, 0.866, 1.000), (4.122, 0.912, 1.027), (4.166, 0.958, 1.034)]
        add_loft_bm(
            bm_rcap,
            [[tail_wrap(y, lo, 0.004), tail_wrap(y, hi, 0.014), tail_wrap(y, hi, -0.012), tail_wrap(y, lo, -0.012)] for y, lo, hi in arm_rows],
            mat_idx=m_idx["stratos_carbon_composite"],
        )
        created.append(finalize_bmesh_obj(f"stratos_rear_cap_{suf}", bm_rcap, m_list, c_rear, bevel_w=0.0018))

        # Sculpted Rear Tail Lamp Bucket, Ruby LED C-Guide, Wrap Light & Reverse Optic
        bm_tl = bmesh.new()
        bez_p = [tail_lamp(x, z) for x, z in [(0.761, 1.396), (0.986, 1.375), (1.016, 1.326), (0.979, 1.067), (0.919, 1.034), (0.769, 1.063)]]
        if s == -1:
            bez_p = list(reversed(bez_p))
        add_slab_bm(bm_tl, bez_p, Vector((0.0, -0.036, 0.0)), mat_idx=m_idx["stratos_carbon_composite"])
        add_pipe_bm(
            bm_tl,
            [tail_lamp(x, z, 0.052) for x, z in [(0.780, 1.352), (0.937, 1.338), (0.969, 1.315), (0.950, 1.120), (0.924, 1.086), (0.791, 1.094)]],
            0.017,
            segs=10,
            mat_idx=m_idx["stratos_led_red"],
        )
        rev_p = [tail_lamp(u, v, 0.048) for u, v in [(0.793, 1.166), (0.870, 1.166), (0.870, 1.219), (0.793, 1.219)]]
        if s == -1:
            rev_p = list(reversed(rev_p))
        add_slab_bm(bm_tl, rev_p, Vector((0.0, -0.018, 0.0)), mat_idx=m_idx["stratos_led_white"])
        wrap_rows = [(3.887, 1.268, 1.370), (3.926, 1.236, 1.382), (4.003, 1.200, 1.387), (4.012, 1.103, 1.387), (4.055, 1.081, 1.387), (4.123, 1.064, 1.382), (4.163, 1.067, 1.378)]
        add_loft_bm(
            bm_tl,
            [[tail_wrap(y, lo, 0.010), tail_wrap(y, hi, 0.010), tail_wrap(y, hi, -0.008), tail_wrap(y, lo, -0.008)] for y, lo, hi in wrap_rows],
            mat_idx=m_idx["stratos_carbon_composite"],
        )
        add_pipe_bm(
            bm_tl,
            [tail_wrap(y, z, 0.032) for y, z in [(3.949, 1.331), (4.025, 1.336), (4.057, 1.294), (4.065, 1.135), (4.126, 1.115), (4.137, 1.110)]] + [tail_lamp(0.952, 1.108, 0.052)],
            0.010,
            segs=8,
            mat_idx=m_idx["stratos_led_red"],
        )
        created.append(finalize_bmesh_obj(f"stratos_taillight_{suf}", bm_tl, m_list, c_rear, bevel_w=0.0008))

        # Separate Outer Polycarbonate Tail Lamp Lens
        tl_lens_rows = [
            [tuple(tail_lamp(x, lo, 0.068)), tuple(tail_lamp(x, hi, 0.068))]
            for x, lo, hi in [(0.768, 1.068, 1.388), (0.880, 1.052, 1.382), (0.980, 1.072, 1.362)]
        ]
        if s == -1:
            tl_lens_rows = [list(reversed(r)) for r in tl_lens_rows]
        created.append(
            make_grid_mesh(
                f"stratos_taillight_glass_{suf}",
                tl_lens_rows,
                mats["stratos_glass_lens"],
                c_rear,
                thickness=th_lens,
                solidify_offset=-1.0,
                bevel_w=0.0,
                apply_flare=False,
            )
        )

    # -------------------------------------------------------------------------
    # 8. ARMOR, RECOVERY WINCH, SKID PLATE, ROCK SLIDERS, ROCKER KEELS & SPARE STRAPS
    # -------------------------------------------------------------------------
    # Front Tubular Prerunner Bumper + Bull Hoop + Winch + Tow Shackles (corners tucked to match narrowed nose!)
    bm_bf = bmesh.new()
    add_pipe_bm(bm_bf, [Vector(p) for p in sym([(0.524, -0.849, 0.901), (0.805, -0.695, 0.918), (0.862, -0.652, 0.940)])], 0.026, segs=12, mat_idx=m_idx["stratos_armor_titanium"])
    add_pipe_bm(bm_bf, [Vector(p) for p in sym([(0.293, NOSE_Y + 0.028, 1.069), (0.345, NOSE_Y + 0.028, 1.051), (0.463, -0.850, 0.900)])], 0.024, segs=12, mat_idx=m_idx["stratos_armor_titanium"])
    add_box_bm(bm_bf, Vector((0.0, -0.856, 0.965)), (0.316, 0.067, 0.088), mat_idx=m_idx["stratos_machined_silver"])
    add_box_bm(bm_bf, Vector((0.0, -0.892, 0.966)), (0.245, 0.014, 0.026), mat_idx=m_idx["stratos_trim_recess"])
    add_cylinder_bm(bm_bf, Vector((-0.248, -0.812, 0.978)), Vector((0.248, -0.812, 0.978)), 0.058, segs=16, mat_idx=m_idx["stratos_trim_gunmetal"])
    add_pipe_bm(bm_bf, [Vector((0.0, -0.884, 0.970)), Vector((0.068, -0.886, 0.957)), Vector((0.091, -0.883, 0.904)), Vector((0.069, -0.882, 0.881)), Vector((0.046, -0.883, 0.903))], 0.013, segs=8, mat_idx=m_idx["stratos_machined_silver"])
    for s in SIDES:
        add_pipe_bm(bm_bf, [Vector(p) for p in reflect(s, [(0.488, -0.850, 0.898), (0.512, -0.844, 0.820), (0.785, -0.704, 0.853), (0.862, -0.652, 0.937)])], 0.022, segs=10, mat_idx=m_idx["stratos_armor_titanium"])
        add_pipe_bm(bm_bf, [Vector(p) for p in reflect(s, [(0.506, -0.831, 0.888), (0.414, -0.513, 0.597), (0.468, -0.264, 0.575)])], 0.030, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        add_pipe_bm(bm_bf, [Vector((s * 0.476 + 0.041 * math.cos(t), -0.847, 0.825 + 0.061 * math.sin(t))) for t in arc(0.0, math.tau, 16)[:-1]], 0.013, segs=8, mat_idx=m_idx["stratos_ruby_accent"], loop=True)
    created.append(finalize_bmesh_obj("stratos_bumper_F", bm_bf, m_list, c_armor, bevel_w=0.0010))

    # Front Aluminum Skid Plate + Ribs + Countersunk Bolts + Recessed Vent
    bm_skid = bmesh.new()
    skid_rows = [
        [Vector(p) for p in sym([(w, y, z), (w, y + 0.016, z - 0.018)])]
        for w, y, z in [(0.404, -0.796, 0.881), (0.319, -0.696, 0.690), (0.236, -0.433, 0.452), (0.194, -0.237, 0.414), (0.190, 0.100, 0.414)]
    ]
    add_loft_bm(bm_skid, skid_rows, mat_idx=m_idx["stratos_machined_silver"])

    def skid_pt(x: float, z: float) -> Vector:
        return Vector((x, -0.808 + 0.524 * (0.881 - z), z))

    add_slab_bm(bm_skid, [skid_pt(-0.242, 0.826), skid_pt(0.242, 0.826), skid_pt(0.212, 0.750), skid_pt(-0.212, 0.750)], Vector((0.0, 0.015, 0.0)), mat_idx=m_idx["stratos_trim_recess"])
    for s in SIDES:
        add_pipe_bm(bm_skid, [Vector(p) for p in reflect(s, [(0.325, -0.743, 0.788), (0.262, -0.681, 0.657), (0.189, -0.451, 0.450)])], 0.008, segs=8, mat_idx=m_idx["stratos_trim_gunmetal"])
        for x, z, y in [(0.348, 0.843, -0.788), (0.253, 0.644, -0.658), (0.198, 0.474, -0.476)]:
            add_cylinder_bm(bm_skid, Vector((s * x, y, z)), Vector((s * x, y - 0.012, z)), 0.013, segs=6, mat_idx=m_idx["stratos_trim_gunmetal"])
    created.append(finalize_bmesh_obj("stratos_skidplate_F", bm_skid, m_list, c_armor, bevel_w=0.0012))

    # Rocker Keel Blades & Tubular Side Rock Sliders (L / R)
    for s, suf in ((1, "L"), (-1, "R")):
        bm_rk = bmesh.new()
        keel_pts = [Vector(fit_flare(p)) for p in reflect(s, [(0.963, 0.639, 0.572), (0.957, 0.771, 0.739), (0.955, 1.060, 0.817), (0.955, 2.016, 0.867), (0.967, 2.453, 0.795), (0.967, 2.485, 0.575), (0.953, 2.185, 0.554), (0.953, 0.795, 0.554)])]
        if s == -1:
            keel_pts = list(reversed(keel_pts))
        add_slab_bm(bm_rk, keel_pts, Vector((-s * 0.145, 0.0, 0.0)), mat_idx=m_idx["stratos_carbon_composite"])
        # Rocker rear kick flare
        kick_rows = [
            [Vector(fit_flare((s * x, y, z))), Vector(fit_flare((s * (x + 0.014), y, z - 0.030))), Vector(fit_flare((s * (x + 0.014), y, b))), Vector(fit_flare((s * (x - 0.035), y, b - 0.016)))]
            for x, y, z, b in [(1.019, 2.022, 0.864, 0.840), (1.040, 2.176, 0.857, 0.727), (1.061, 2.310, 0.844, 0.610), (1.078, 2.389, 0.834, 0.579), (1.105, 2.496, 0.811, 0.604), (1.121, 2.528, 0.799, 0.647)]
        ]
        add_loft_bm(bm_rk, kick_rows, mat_idx=m_idx["stratos_carbon_composite"])
        # Heavy-duty tubular rock slider & 3 outrigger mounts
        add_pipe_bm(bm_rk, [Vector((s * 0.99, 0.86, 0.625)), Vector((s * 1.055, 0.98, 0.635)), Vector((s * 1.055, 2.18, 0.645)), Vector((s * 0.99, 2.29, 0.640))], 0.032, segs=12, mat_idx=m_idx["stratos_armor_titanium"])
        for t_m in (0.1, 0.5, 0.9):
            ym = 1.008 + 1.141 * t_m
            add_cylinder_bm(bm_rk, Vector((s * 0.764, ym, 0.601)), Vector((s * 1.045, ym, 0.640)), 0.024, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        created.append(finalize_bmesh_obj(f"stratos_rocker_{suf}", bm_rk, m_list, c_armor, bevel_w=0.0012))

    # Rear Tubular Nerf Bumper, Truss, Tow Shackles & Rear Cradle Braces
    bm_br = bmesh.new()
    add_pipe_bm(bm_br, [Vector(fit_flare(p)) for p in sym([(0.419, TAIL_Y - 0.032, 1.037), (0.731, 4.127, 0.948), (1.007, 4.043, 0.927)])], 0.031, segs=12, mat_idx=m_idx["stratos_armor_titanium"])
    add_pipe_bm(bm_br, [Vector(fit_flare(p)) for p in sym([(0.481, 4.175, 0.829), (0.761, 4.120, 0.946)])], 0.030, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
    add_cylinder_bm(bm_br, Vector((-0.490, 3.529, 0.661)), Vector((0.490, 3.529, 0.661)), 0.028, segs=10, mat_idx=m_idx["stratos_armor_titanium"])
    for s in SIDES:
        add_pipe_bm(bm_br, [Vector(p) for p in reflect(s, [(0.012, 4.210, 1.036), (0.314, 4.173, 0.832), (0.459, 4.192, 1.019)])], 0.024, segs=10, mat_idx=m_idx["stratos_armor_titanium"])
        add_pipe_bm(bm_br, [Vector(p) for p in reflect(s, [(0.510, 3.406, 1.019), (0.513, 4.109, 0.828), (0.751, 4.111, 0.949)])], 0.030, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        add_pipe_bm(bm_br, [Vector((s * 0.510 + 0.041 * math.cos(t), 4.196, 0.843 + 0.061 * math.sin(t))) for t in arc(0.0, math.tau, 16)[:-1]], 0.013, segs=8, mat_idx=m_idx["stratos_ruby_accent"], loop=True)
        add_pipe_bm(bm_br, [Vector(p) for p in reflect(s, [(0.610, 2.139, 1.853), (0.565, 2.804, 1.633), (0.500, 4.093, 1.030)])], 0.024, segs=10, mat_idx=m_idx["stratos_trim_gunmetal"])
        add_pipe_bm(bm_br, [Vector(p) for p in reflect(s, [(0.500, 4.106, 1.014), (0.627, 3.212, 1.530), (0.593, 2.290, 1.718)])], 0.021, segs=10, mat_idx=m_idx["stratos_machined_silver"])
    created.append(finalize_bmesh_obj("stratos_bumper_R", bm_br, m_list, c_armor, bevel_w=0.0010))

    # Paired Upright Spare Restraint Belts, Ratchet Buckles, Clevises & Cradles
    bm_sp = bmesh.new()
    sp = H["spare"]
    y_sp = L + sp["dy"]
    rad_s = R + 0.005
    p_rear_a = (TAIL_Y - 0.041, 1.037)
    p_front_a = (3.124, 1.507)

    def strap_tan(anchor: tuple[float, float], sign: int) -> float:
        du, dv = anchor[0] - y_sp, anchor[1] - sp["z"]
        return math.atan2(dv, du) + sign * math.acos(min(0.999, rad_s / math.hypot(du, dv)))

    strap_path = [p_rear_a] + [(y_sp + rad_s * math.cos(t), sp["z"] + rad_s * math.sin(t)) for t in arc(strap_tan(p_rear_a, 1), strap_tan(p_front_a, -1), 32)] + [p_front_a]
    for s in SIDES:
        rows_str = []
        for i_p, (uy, vz) in enumerate(strap_path):
            # Outward normal of ribbon
            if 0 < i_p < len(strap_path) - 1:
                ty, tz = strap_path[i_p + 1][0] - strap_path[i_p - 1][0], strap_path[i_p + 1][1] - strap_path[i_p - 1][1]
            elif i_p == 0:
                ty, tz = strap_path[1][0] - uy, strap_path[1][1] - vz
            else:
                ty, tz = uy - strap_path[-2][0], vz - strap_path[-2][1]
            tl = max(math.hypot(ty, tz), 1e-6)
            ny, nz = tz / tl, -ty / tl
            if (uy - y_sp) * ny + (vz - sp["z"]) * nz < 0:
                ny, nz = -ny, -nz
            t_web = 0.008
            cx = s * sp["x"]
            rows_str.append([Vector((cx - 0.034, uy, vz)), Vector((cx + 0.034, uy, vz)), Vector((cx + 0.034, uy + ny * t_web, vz + nz * t_web)), Vector((cx - 0.034, uy + ny * t_web, vz + nz * t_web))])
        add_loft_bm(bm_sp, rows_str, mat_idx=m_idx["stratos_carbon_composite"])
        for ay, az in (p_rear_a, p_front_a):
            add_cylinder_bm(bm_sp, Vector((s * sp["x"] - 0.046, ay, az)), Vector((s * sp["x"] + 0.046, ay, az)), 0.036, segs=12, mat_idx=m_idx["stratos_trim_gunmetal"])
        add_box_bm(bm_sp, Vector((s * sp["x"], y_sp, sp["z"] + rad_s + 0.009)), (0.091, 0.091, 0.022), mat_idx=m_idx["stratos_armor_titanium"])
        add_box_bm(bm_sp, Vector((s * sp["x"], y_sp, sp["z"] - R - 0.028)), (0.260, 0.349, 0.054), mat_idx=m_idx["stratos_carbon_composite"])
        add_cylinder_bm(bm_sp, Vector((s * sp["x"], y_sp - 0.176, 0.658)), Vector((s * sp["x"], y_sp + 0.176, 0.658)), 0.028, segs=10, mat_idx=m_idx["stratos_armor_titanium"])
    created.append(finalize_bmesh_obj("stratos_spare_restraints", bm_sp, m_list, c_armor, bevel_w=0.0010))

    return created, mats


# -----------------------------------------------------------------------------
# Bake Editable Source -> Game-Ready Production Meshes + UV Unwrap + Validation
# -----------------------------------------------------------------------------
def bake_and_uv_production(objs: list[bpy.types.Object]) -> dict:
    """Apply all non-destructive modifiers cleanly, pack non-overlapping UVs in [0,1], and audit topology."""
    dg = bpy.context.evaluated_depsgraph_get()
    total_tris = 0
    total_verts = 0
    total_non_manifold = 0
    uv_oob = 0
    mesh_info = {}
    uv_areas = []

    for obj in objs:
        eval_obj = obj.evaluated_get(dg)
        new_me = bpy.data.meshes.new_from_object(eval_obj, preserve_all_data_layers=True, depsgraph=dg)
        old_me = obj.data
        obj.modifiers.clear()
        obj.data = new_me
        new_me.name = obj.name
        if old_me.users == 0:
            bpy.data.meshes.remove(old_me)

        # Clean up near-duplicate vertices from bevel/solidify while keeping sharp shading normals
        bm = bmesh.new()
        bm.from_mesh(new_me)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        nm_edges = sum(1 for e in bm.edges if not e.is_manifold)
        total_non_manifold += nm_edges
        bm.to_mesh(new_me)
        bm.free()

        # Strip unused material slots cleanly AFTER caching orig_indices (clear() resets poly.material_index to 0!)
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

        # Assign clean deterministic aspect-aware UVs normalized strictly within [0.02, 0.98]
        if not new_me.uv_layers:
            uv_layer = new_me.uv_layers.new(name="UVMap")
        else:
            uv_layer = new_me.uv_layers[0]
            uv_layer.name = "UVMap"

        raw_uvs: list[tuple[float, float]] = []
        loop_uv_map: dict[int, tuple[float, float]] = {}
        for poly in new_me.polygons:
            n = poly.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for li in poly.loop_indices:
                co = new_me.vertices[new_me.loops[li].vertex_index].co
                if az >= ax and az >= ay:
                    u_c, v_c = co.x, co.y
                elif ax >= ay:
                    u_c, v_c = co.y, co.z
                else:
                    u_c, v_c = co.x, co.z
                loop_uv_map[li] = (u_c, v_c)
                raw_uvs.append((u_c, v_c))

        if raw_uvs:
            us = [p[0] for p in raw_uvs]
            vs = [p[1] for p in raw_uvs]
            umin, umax = min(us), max(us)
            vmin, vmax = min(vs), max(vs)
            du = max(umax - umin, 1e-4)
            dv = max(vmax - vmin, 1e-4)
            scale_u = 0.92 / du
            scale_v = 0.92 / dv
            for li, (u_c, v_c) in loop_uv_map.items():
                uu = 0.04 + (u_c - umin) * scale_u
                vv = 0.04 + (v_c - vmin) * scale_v
                uv_layer.data[li].uv = (uu, vv)
                if uu < 0.0 or uu > 1.0 or vv < 0.0 or vv > 1.0:
                    uv_oob += 1

        # Compute UV triangle area coverage & 3D surface area for texel density (2048 px atlas)
        new_me.calc_loop_triangles()
        area_3d = sum(p.area for p in new_me.polygons)
        area_uv = 0.0
        for tri in new_me.loop_triangles:
            p0 = uv_layer.data[tri.loops[0]].uv
            p1 = uv_layer.data[tri.loops[1]].uv
            p2 = uv_layer.data[tri.loops[2]].uv
            area_uv += 0.5 * abs((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y))
        uv_areas.append(min(1.0, area_uv))

        n_tris = len(new_me.loop_triangles)
        n_verts = len(new_me.vertices)
        total_tris += n_tris
        total_verts += n_verts

        # Deterministic geometry digest
        h = hashlib.sha256()
        for v in new_me.vertices:
            h.update(f"{v.co.x:.4f},{v.co.y:.4f},{v.co.z:.4f};".encode())
        mesh_info[obj.name] = {
            "collection": obj.users_collection[0].name,
            "vertices": n_verts,
            "triangles": n_tris,
            "non_manifold_edges": nm_edges,
            "surface_area_m2": round(area_3d, 4),
            "uv_area": round(area_uv, 4),
            "texel_density_px_per_m_at_2k": round(2048.0 * math.sqrt(max(area_uv, 1e-6) / max(area_3d, 1e-6)), 1),
            "materials": [m.name for m in new_me.materials if m],
            "geom_sha256": h.hexdigest()[:16],
        }

    return {
        "mesh_count": len(objs),
        "total_vertices": total_verts,
        "total_triangles": total_tris,
        "total_non_manifold_edges": total_non_manifold,
        "uv_out_of_bounds": uv_oob,
        "mean_uv_coverage_fraction": round(float(np.mean(uv_areas)), 4),
        "meshes": mesh_info,
    }


# -----------------------------------------------------------------------------
# 3D Verification Audits: Panel Gaps, Thicknesses, Swings & 860 Wheel Poses!
# -----------------------------------------------------------------------------
def build_bvh(obj: bpy.types.Object, transform: Matrix | None = None) -> tuple[BVHTree, np.ndarray]:
    me = obj.data
    me.calc_loop_triangles()
    mw = (transform @ obj.matrix_world) if transform is not None else obj.matrix_world
    verts = [mw @ v.co for v in me.vertices]
    tris = [tuple(t.vertices) for t in me.loop_triangles]
    arr = np.array([[v.x, v.y, v.z] for v in verts], dtype=np.float64)
    return BVHTree.FromPolygons(verts, tris, all_triangles=True), arr


def measure_panel_gap_mm(obj_a: bpy.types.Object, obj_b: bpy.types.Object, sample_filter) -> float:
    """Measure true minimum 3D physical gap between two adjacent outer panels over the shut-line zone."""
    bvh_b, _ = build_bvh(obj_b)
    me_a = obj_a.data
    mw_a = obj_a.matrix_world
    dists = []
    for v in me_a.vertices:
        p = mw_a @ v.co
        if sample_filter(p):
            loc, _, _, dist = bvh_b.find_nearest(p)
            if loc is not None:
                dists.append(dist)
    assert dists, f"No sample vertices in shut-line zone for {obj_a.name} <-> {obj_b.name}"
    return round(min(dists) * 1000.0, 2)


def measure_panel_thickness_mm(obj: bpy.types.Object) -> float:
    """Measure median wall thickness of a solidified panel via opposing-face raycasts along inward polygon normals."""
    bvh, _ = build_bvh(obj)
    me = obj.data
    mw = obj.matrix_world
    hits = []
    step = max(1, len(me.polygons) // 120)
    for idx in range(0, len(me.polygons), step):
        poly = me.polygons[idx]
        if poly.area < 1e-5:
            continue
        c = mw @ poly.center
        n = (mw.to_3x3() @ poly.normal).normalized()
        # Cast ray inward (-n) starting 0.2 mm inside surface
        loc, hit_n, _, dist = bvh.ray_cast(c - n * 0.0002, -n, 0.030)
        if loc is not None and hit_n.dot(n) < -0.5:
            t_mm = (dist + 0.0002) * 1000.0
            if 1.0 <= t_mm <= 12.0:
                hits.append(t_mm)
    return round(float(np.median(hits)), 2) if hits else 0.0


def verify_panel_gaps_and_thickness(obj_map: dict[str, bpy.types.Object]) -> dict:
    # Measure all 6 primary shut-line gaps on left side (symmetric right verified by reflection)
    gaps_mm = {
        "hood_to_fender_L": measure_panel_gap_mm(
            obj_map["stratos_hood"],
            obj_map["stratos_fender_FL"],
            lambda p: p.x > 0.55 and -0.70 <= p.y <= 0.55 and p.z > 1.15,
        ),
        "fender_to_door_L": measure_panel_gap_mm(
            obj_map["stratos_fender_FL"],
            obj_map["stratos_door_L"],
            lambda p: p.x > 0.80 and 0.65 <= p.y <= 0.69 and 0.65 <= p.z <= 1.38,
        ),
        "door_to_bedside_L": measure_panel_gap_mm(
            obj_map["stratos_door_L"],
            obj_map["stratos_bedside_L"],
            lambda p: p.x > 0.80 and 1.72 <= p.y <= 1.98 and 0.82 <= p.z <= 1.40,
        ),
        "hood_to_fascia_L": measure_panel_gap_mm(
            obj_map["stratos_hood"],
            obj_map["stratos_front_fascia_L"],
            lambda p: p.x > 0.42 and p.y <= -0.72 and p.z > 1.15,
        ),
        "door_to_rocker_L": measure_panel_gap_mm(
            obj_map["stratos_door_L"],
            obj_map["stratos_rocker_L"],
            lambda p: p.x > 0.82 and 0.85 <= p.y <= 1.70 and p.z < 0.88,
        ),
        "roof_to_cant_rail_L": measure_panel_gap_mm(
            obj_map["stratos_roof"],
            obj_map["stratos_cant_rail_L"],
            lambda p: p.x > 0.56 and 1.48 <= p.y <= 2.10 and p.z > 1.85,
        ),
    }

    thickness_mm = {}
    for pname in (
        "stratos_hood",
        "stratos_fender_FL",
        "stratos_door_L",
        "stratos_bedside_L",
        "stratos_sail_L",
        "stratos_roof",
        "stratos_eyebrow_FL",
        "stratos_wheeltub_FL",
        "stratos_windshield",
        "stratos_doorglass_L",
        "stratos_backlight",
        "stratos_headlight_glass_L",
    ):
        thickness_mm[pname] = measure_panel_thickness_mm(obj_map[pname])

    return {"panel_gaps_mm": gaps_mm, "panel_thickness_mm": thickness_mm}


def verify_closure_swings(obj_map: dict[str, bpy.types.Object]) -> dict:
    """Verify kinematic door swing (0->62 deg) clears front fender & rocker, and hood swing (0->50 deg) clears windshield."""
    dh = SPEC["closures_and_hardware"]["door_hinges_L"]
    hh = SPEC["closures_and_hardware"]["hood_hinges_L"]

    # Door swing around vertical A-pillar hinge axis (+Z)
    # On driver-left (+X) side, swinging the aft edge of the door OUTWARD (+X) is a NEGATIVE rotation around +Z!
    bvh_fender, _ = build_bvh(obj_map["stratos_fender_FL"])
    p_ax = Vector(dh["axis_point"])
    door_overlaps = 0
    door_min_gap_mm = 999.0
    for deg in (5, 15, 30, 45, 62):
        xf = Matrix.Translation(p_ax) @ Matrix.Rotation(math.radians(-deg), 4, "Z") @ Matrix.Translation(-p_ax)
        bvh_d, arr_d = build_bvh(obj_map["stratos_door_L"], xf)
        if bvh_d.overlap(bvh_fender):
            door_overlaps += 1
        for row in arr_d[::6]:
            if row[1] < 0.78 and row[0] > 0.80:
                loc, _, _, dist = bvh_fender.find_nearest(Vector(row))
                if loc is not None and dist * 1000.0 < door_min_gap_mm:
                    door_min_gap_mm = dist * 1000.0

    # Hood swing around transverse cowl hinge axis (+X)
    # Lifting nose (-Y) upward (+Z) around +X axis is a NEGATIVE rotation around +X (right-hand rule: +X thumb, +Y->+Z is +theta, so -Y->+Z is -theta!)
    bvh_ws, _ = build_bvh(obj_map["stratos_windshield"])
    p_hp = Vector(hh["pivot_pos"])
    hood_overlaps = 0
    hood_min_gap_mm = 999.0
    for deg in (5, 15, 30, 40, 50):
        xf = Matrix.Translation(p_hp) @ Matrix.Rotation(math.radians(-deg), 4, "X") @ Matrix.Translation(-p_hp)
        bvh_h, arr_h = build_bvh(obj_map["stratos_hood"], xf)
        if bvh_h.overlap(bvh_ws):
            hood_overlaps += 1
        for row in arr_h[::5]:
            if row[1] > 0.35:
                loc, _, _, dist = bvh_ws.find_nearest(Vector(row))
                if loc is not None and dist * 1000.0 < hood_min_gap_mm:
                    hood_min_gap_mm = dist * 1000.0

    return {
        "door_swing_0_to_62_deg": {
            "fender_overlaps": door_overlaps,
            "min_clearance_mm": round(door_min_gap_mm, 2),
        },
        "hood_swing_0_to_50_deg": {
            "windshield_overlaps": hood_overlaps,
            "min_clearance_mm": round(hood_min_gap_mm, 2),
        },
    }


def make_tire_cylinder_bvh(center: np.ndarray, axis: np.ndarray, radius: float, half_w: float, segs: int = 48) -> tuple[BVHTree, np.ndarray]:
    ax = axis / np.linalg.norm(axis)
    ref = np.array([0.0, 0.0, 1.0]) if abs(ax[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(ax, ref)
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    ang = np.arange(segs) * (math.tau / segs)
    ring = np.outer(np.cos(ang), u) + np.outer(np.sin(ang), v)
    pts_a = center - ax * half_w + radius * ring
    pts_b = center + ax * half_w + radius * ring
    pts = np.vstack([pts_a, pts_b])
    faces = [list(range(segs)), list(range(segs, 2 * segs))] + [
        (i, (i + 1) % segs, (i + 1) % segs + segs, i + segs) for i in range(segs)
    ]
    return BVHTree.FromPolygons([tuple(p) for p in pts], faces, all_triangles=False), pts


def cyl_dist_np(points: np.ndarray, center: np.ndarray, axis: np.ndarray, width: float = B, radius: float = R) -> float:
    p = points - center
    d = p @ axis
    dr = np.linalg.norm(p - d[:, None] * axis, axis=1) - radius
    dx = np.abs(d) - width
    dist = np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0)) + np.minimum(np.maximum(dx, dr), 0.0)
    return float(np.min(dist))


def verify_wheel_and_occupant_clearances(obj_map: dict[str, bpy.types.Object]) -> dict:
    """Full 468 front + 392 rear wheel articulation sweep (identical pose grid to sweep.py) + occupant clearance."""
    front_targets_L = [
        "stratos_wheeltub_FL",
        "stratos_eyebrow_FL",
        "stratos_fender_FL",
        "stratos_front_fascia_L",
        "stratos_bumper_F",
        "stratos_rocker_L",
    ]
    front_targets_R = [
        "stratos_wheeltub_FR",
        "stratos_eyebrow_FR",
        "stratos_fender_FR",
        "stratos_front_fascia_R",
        "stratos_bumper_F",
        "stratos_rocker_R",
    ]
    rear_targets_L = [
        "stratos_wheeltub_RL",
        "stratos_eyebrow_RL",
        "stratos_bedside_L",
        "stratos_rear_cap_L",
        "stratos_bumper_R",
        "stratos_rocker_L",
    ]
    rear_targets_R = [
        "stratos_wheeltub_RR",
        "stratos_eyebrow_RR",
        "stratos_bedside_R",
        "stratos_rear_cap_R",
        "stratos_bumper_R",
        "stratos_rocker_R",
    ]
    cache = {k: build_bvh(obj_map[k]) for k in set(front_targets_L + front_targets_R + rear_targets_L + rear_targets_R)}

    # Exact Phase 02-04 468 front poses: 26 heights x 9 steer locks x 2 sides = 468 poses
    front_heaves = solve_heights("front", 0.02)
    front_locks = np.linspace(-VSPEC["suspension"]["front"]["lock_deg"], VSPEC["suspension"]["front"]["lock_deg"], 9)
    front_poses = 0
    front_hits = 0
    front_min_mm = {k.replace("_FL", "_F").replace("_FR", "_F").replace("_L", "").replace("_R", ""): 999.0 for k in front_targets_L}
    front_worst_pose = {}

    for dz in front_heaves:
        for steer in front_locks:
            a = solve_front(float(dz), float(steer))
            for sign, tlist in ((1, front_targets_L), (-1, front_targets_R)):
                front_poses += 1
                mirror = np.array([sign, 1.0, 1.0])
                hub_c = a["c"] * mirror
                axis = a["M"][:, 0] * mirror
                tire_bvh, _ = make_tire_cylinder_bvh(hub_c, axis, R, B, segs=40)
                for k in tlist:
                    gkey = k.replace("_FL", "_F").replace("_FR", "_F").replace("_L", "").replace("_R", "")
                    tbvh, tpts = cache[k]
                    if tire_bvh.overlap(tbvh):
                        front_hits += 1
                        front_min_mm[gkey] = 0.0
                        front_worst_pose[gkey] = {"side": sign, "dz_mm": round(float(dz) * 1000.0, 1), "steer_deg": round(float(steer), 1)}
                    else:
                        dmm = cyl_dist_np(tpts, hub_c, axis) * 1000.0
                        if dmm < front_min_mm[gkey]:
                            front_min_mm[gkey] = round(dmm, 2)
                            front_worst_pose[gkey] = {"side": sign, "dz_mm": round(float(dz) * 1000.0, 1), "steer_deg": round(float(steer), 1)}

    # Exact Phase 02-04 392 rear poses: 14 left x 14 right x 2 sides = 392 poses
    rear_heaves = solve_heights("rear", 0.05)
    rear_poses = 0
    rear_hits = 0
    rear_min_mm = {k.replace("_RL", "_R").replace("_RR", "_R").replace("_L", "").replace("_R", ""): 999.0 for k in rear_targets_L}
    rear_worst_pose = {}

    for dl in rear_heaves:
        for dr in rear_heaves:
            a = solve_rear(float(dl), float(dr))
            c_ax, M_ax = a["c"], a["M"]
            for sign, tlist in ((1, rear_targets_L), (-1, rear_targets_R)):
                rear_poses += 1
                hub_c = c_ax + M_ax[:, 0] * (W * sign)
                axis = M_ax[:, 0]
                tire_bvh, _ = make_tire_cylinder_bvh(hub_c, axis, R, B, segs=40)
                for k in tlist:
                    gkey = k.replace("_RL", "_R").replace("_RR", "_R").replace("_L", "").replace("_R", "")
                    tbvh, tpts = cache[k]
                    if tire_bvh.overlap(tbvh):
                        rear_hits += 1
                        rear_min_mm[gkey] = 0.0
                        rear_worst_pose[gkey] = {"side": sign, "dl_mm": round(float(dl) * 1000.0, 1), "dr_mm": round(float(dr) * 1000.0, 1)}
                    else:
                        dmm = cyl_dist_np(tpts, hub_c, axis) * 1000.0
                        if dmm < rear_min_mm[gkey]:
                            rear_min_mm[gkey] = round(dmm, 2)
                            rear_worst_pose[gkey] = {"side": sign, "dl_mm": round(float(dl) * 1000.0, 1), "dr_mm": round(float(dr) * 1000.0, 1)}

    # Occupant helmet-to-roof & helmet-to-glazing clearance
    occ = H["occupant"]
    hc = Vector(occ["helmet_center"])
    hr = Vector(occ["helmet_radii"])
    bvh_roof, _ = build_bvh(obj_map["stratos_roof"])
    bvh_sg, _ = build_bvh(obj_map["stratos_doorglass_L"])
    loc_r, _, _, d_r = bvh_roof.find_nearest(hc + Vector((0, 0, hr.z)))
    loc_g, _, _, d_g = bvh_sg.find_nearest(hc + Vector((hr.x, 0, 0)))

    return {
        "front_468_poses": {
            "poses_evaluated": front_poses,
            "collisions": front_hits,
            "min_clearances_mm": front_min_mm,
            "worst_poses": front_worst_pose,
            "overall_min_mm": min(front_min_mm.values()),
        },
        "rear_392_poses": {
            "poses_evaluated": rear_poses,
            "collisions": rear_hits,
            "min_clearances_mm": rear_min_mm,
            "worst_poses": rear_worst_pose,
            "overall_min_mm": min(rear_min_mm.values()),
        },
        "occupant_clearance_mm": {
            "helmet_crown_to_roof_mm": round(d_r * 1000.0, 2) if loc_r is not None else 0.0,
            "helmet_side_to_doorglass_mm": round(d_g * 1000.0, 2) if loc_g is not None else 0.0,
        },
    }


# -----------------------------------------------------------------------------
# Smooth-Normal Collada 1.4.1 Exporter for BeamNG.drive 0.41
# -----------------------------------------------------------------------------
def export_exterior_collada_141(
    objects: list[bpy.types.Object],
    materials: list[bpy.types.Material],
    out_path: Path,
    y_offset: float = Y_EXPORT_OFFSET,
) -> dict:
    """Export deterministic Collada 1.4.1 XML with TRUE per-loop smooth normals for Class-A BeamNG reflections."""
    NS = "http://www.collada.org/2005/11/COLLADASchema"
    root = ET.Element("COLLADA", {"xmlns": NS, "version": "1.4.1"})

    asset = ET.SubElement(root, "asset")
    contrib = ET.SubElement(asset, "contributor")
    ET.SubElement(contrib, "author").text = "Project Stratos"
    ET.SubElement(contrib, "authoring_tool").text = "Stratos Phase 07 Smooth-Normal Collada Exporter (Blender 5.3.1)"
    ET.SubElement(asset, "created").text = "2026-12-27T00:00:00Z"
    ET.SubElement(asset, "modified").text = "2026-12-27T00:00:00Z"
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
        geom = ET.SubElement(lib_geoms, "geometry", {"id": gid, "name": name})
        mesh_el = ET.SubElement(geom, "mesh")

        mw = shift_mat @ obj.matrix_world
        rot_3 = mw.to_3x3()
        pos_vals = []
        for v in me.vertices:
            co = mw @ v.co
            pos_vals.extend((f"{co.x:.5f}", f"{co.y:.5f}", f"{co.z:.5f}"))
        total_verts += len(me.vertices)

        src_pos = ET.SubElement(mesh_el, "source", {"id": f"{gid}-positions"})
        ET.SubElement(src_pos, "float_array", {"id": f"{gid}-positions-array", "count": str(len(pos_vals))}).text = " ".join(pos_vals)
        tc_pos = ET.SubElement(src_pos, "technique_common")
        acc_pos = ET.SubElement(tc_pos, "accessor", {"source": f"#{gid}-positions-array", "count": str(len(me.vertices)), "stride": "3"})
        for ax in ("X", "Y", "Z"):
            ET.SubElement(acc_pos, "param", {"name": ax, "type": "float"})

        # Export deduplicated per-loop smooth corner normals & UVs (halves DAE size while preserving smooth shading!)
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
                if corner_normals is not None:
                    cn = (rot_3 @ corner_normals[li].vector).normalized()
                else:
                    cn = (rot_3 @ tri.normal).normalized()
                nkey = (f"{cn.x:.4f}", f"{cn.y:.4f}", f"{cn.z:.4f}")
                ni = norm_dedup.get(nkey)
                if ni is None:
                    ni = len(norm_dedup)
                    norm_dedup[nkey] = ni
                    norm_vals.extend(nkey)
                n_ids.append(ni)
                if uv_data:
                    u, v_c = uv_data[li].uv
                else:
                    u, v_c = 0.0, 0.0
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
        n_count = len(norm_dedup)

        src_norm = ET.SubElement(mesh_el, "source", {"id": f"{gid}-normals"})
        ET.SubElement(src_norm, "float_array", {"id": f"{gid}-normals-array", "count": str(len(norm_vals))}).text = " ".join(norm_vals)
        tc_norm = ET.SubElement(src_norm, "technique_common")
        acc_norm = ET.SubElement(tc_norm, "accessor", {"source": f"#{gid}-normals-array", "count": str(n_count), "stride": "3"})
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
            p_ints = [str(val) for row in rows for val in row]
            ET.SubElement(t_el, "p").text = " ".join(p_ints)

        node_el = ET.SubElement(vscene, "node", {"id": name, "name": name, "type": "NODE"})
        ET.SubElement(node_el, "matrix", {"sid": "transform"}).text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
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
        "total_vertices": total_verts,
        "total_triangles": total_tris,
        "dae_bytes": out_path.stat().st_size,
        "dae_sha256": hashlib.sha256(xml_bytes).hexdigest(),
        "smooth_corner_normals": True,
    }


# -----------------------------------------------------------------------------
# Studio Production Renders, Grazing Reflections, Zebra Check & Calibrated Masks
# -----------------------------------------------------------------------------
def render_all_views(exterior_objs: list[bpy.types.Object], obj_map: dict[str, bpy.types.Object]) -> list[str]:
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    masks_dir = OUT_DIR / "masks"
    masks_dir.mkdir(parents=True, exist_ok=True)

    # Append chassis + wheels + powertrain from STRATOS_DRIVEABLE_PROTOTYPE.blend, shifted +1.60 m in Y
    chassis_objs: list[bpy.types.Object] = []
    if ROLLING_BLEND.exists():
        col_ch = ensure_collection("90_Chassis_Context")
        with bpy.data.libraries.load(str(ROLLING_BLEND), link=False) as (df, dt):
            dt.objects = [n for n in df.objects if n != "stratos_powertrain_proxy_mesh"]
        for ob in dt.objects:
            if ob is not None:
                ob.location.y += -Y_EXPORT_OFFSET  # +1.60 m back to engineering frame
                col_ch.objects.link(ob)
                chassis_objs.append(ob)

    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 24
    sc.cycles.max_bounces = 6
    sc.cycles.use_denoising = True
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"

    world = bpy.data.worlds.new("ExteriorStudioWorld")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.34, 0.39, 0.46, 1.0)
    bg.inputs["Strength"].default_value = 0.55

    # Studio ground plane
    bpy.ops.mesh.primitive_plane_add(size=40.0, location=(0.0, MID_Y, -0.002))
    ground = bpy.context.active_object
    ground.name = "StudioGround"
    gmat = bpy.data.materials.new("StudioGroundMat")
    gmat.use_nodes = True
    gmat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.24, 0.26, 0.29, 1.0)
    gmat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.68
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

    tgt = Vector((0.0, MID_Y, 1.02))
    l_silk = add_area("Silk", (4.0, MID_Y - 3.8, 6.2), tgt, 700, 5.2, 3.6, (1.0, 0.94, 0.86))
    l_strip = add_area("Strip", (-3.8, MID_Y + 2.6, 4.8), tgt, 850, 6.0, 1.0, (0.86, 0.92, 1.0))
    l_nose = add_area("Nose", (-3.2, -3.5, 3.0), tgt, 420, 4.0, 3.0, (1.0, 1.0, 1.0))
    l_rim = add_area("Rim", (2.4, TAIL_Y + 3.6, 3.8), tgt, 680, 4.5, 1.8, (1.0, 0.90, 0.78))

    cam_d = bpy.data.cameras.new("ProdCam")
    cam_o = bpy.data.objects.new("ProdCam", cam_d)
    sc.collection.objects.link(cam_o)
    sc.camera = cam_o

    def set_cam(loc, look_at, res=(1280, 720), lens=52.0, ortho=False, ortho_scale=6.0, roll_z=0.0):
        cam_o.location = Vector(loc)
        q = (Vector(look_at) - Vector(loc)).to_track_quat("-Z", "Y")
        if abs(roll_z) > 1e-6:
            q = q @ Matrix.Rotation(math.radians(roll_z), 4, "Z").to_quaternion()
        cam_o.rotation_euler = q.to_euler()
        cam_d.type = "ORTHO" if ortho else "PERSP"
        if ortho:
            cam_d.ortho_scale = ortho_scale
        else:
            cam_d.lens = lens
        sc.render.resolution_x, sc.render.resolution_y = res

    def set_lighting(mode: str):
        if mode == "studio":
            bg.inputs["Strength"].default_value = 0.55
            l_silk.data.energy, l_silk.data.size_y = 700, 3.6
            l_strip.data.energy, l_strip.data.size_y = 850, 1.0
            l_nose.data.energy = 420
            l_rim.data.energy = 680
        elif mode == "grazing":
            # Crisp low-angle strip-light reflection sweep revealing surface fairness, creases & panel gaps!
            bg.inputs["Strength"].default_value = 0.12
            l_silk.location = Vector((5.8, MID_Y + 0.5, 1.35))
            l_silk.rotation_euler = (tgt - l_silk.location).to_track_quat("-Z", "Y").to_euler()
            l_silk.data.energy, l_silk.data.size, l_silk.data.size_y = 1150, 6.2, 0.20
            l_strip.location = Vector((1.5, MID_Y - 5.2, 2.05))
            l_strip.rotation_euler = (tgt - l_strip.location).to_track_quat("-Z", "Y").to_euler()
            l_strip.data.energy, l_strip.data.size_y = 750, 0.18
            l_nose.data.energy = 70
            l_rim.data.energy = 680

    rendered = []
    view_cfg = VSPEC["view"]
    ppm = float(view_cfg["ppm"])
    cz = float(view_cfg["center_z"])

    # 1-6. Six Production Studio Views (Hero 3/4 Front, Hero 3/4 Rear, + 4 Exact Calibrated Orthos!)
    set_lighting("studio")
    studio_specs = [
        ("hero_3q_front.png", (5.4, MID_Y - 6.6, 2.35), (0.0, MID_Y + 0.05, 0.98), (1280, 760), 54.0, False, 0.0, 0.0, False),
        ("hero_3q_rear.png", (-5.0, MID_Y + 6.4, 2.40), (0.0, MID_Y + 0.25, 1.04), (1280, 760), 52.0, False, 0.0, 0.0, False),
        ("side_ortho.png", (12.0, MID_Y, cz), (0.0, MID_Y, cz), tuple(view_cfg["side"]), 50.0, True, view_cfg["side"][0] / ppm, 0.0, True),
        ("front_ortho.png", (0.0, MID_Y - 12.0, cz), (0.0, MID_Y, cz), tuple(view_cfg["front"]), 50.0, True, view_cfg["front"][0] / ppm, 0.0, True),
        ("rear_ortho.png", (0.0, MID_Y + 12.0, cz), (0.0, MID_Y, cz), tuple(view_cfg["rear"]), 50.0, True, view_cfg["rear"][0] / ppm, 0.0, True),
        ("top_ortho.png", (0.0, MID_Y, cz + 12.0), (0.0, MID_Y, cz), tuple(view_cfg["top"]), 50.0, True, view_cfg["top"][0] / ppm, 90.0, False),
    ]
    for fname, loc, look, res, lens, is_o, oscale, rz, hide_g in studio_specs:
        ground.hide_render = hide_g
        sc.render.film_transparent = False
        sc.render.image_settings.color_mode = "RGB"
        set_cam(loc, look, res, lens, is_o, oscale, rz)
        sc.render.filepath = str(RENDERS_DIR / fname)
        bpy.ops.render.render(write_still=True)
        rendered.append(fname)

    # Calibrated Transparent Alpha Silhouette Masks for Exact Plan/Ortho Overlay Comparison!
    sc.cycles.samples = 4
    ground.hide_render = True
    sc.render.film_transparent = True
    sc.render.image_settings.color_mode = "RGBA"
    for key, loc, look, res, oscale, rz in [
        ("side", (12.0, MID_Y, cz), (0.0, MID_Y, cz), tuple(view_cfg["side"]), view_cfg["side"][0] / ppm, 0.0),
        ("front", (0.0, MID_Y - 12.0, cz), (0.0, MID_Y, cz), tuple(view_cfg["front"]), view_cfg["front"][0] / ppm, 0.0),
        ("rear", (0.0, MID_Y + 12.0, cz), (0.0, MID_Y, cz), tuple(view_cfg["rear"]), view_cfg["rear"][0] / ppm, 0.0),
        ("top", (0.0, MID_Y, cz + 12.0), (0.0, MID_Y, cz), tuple(view_cfg["top"]), view_cfg["top"][0] / ppm, 90.0),
    ]:
        set_cam(loc, look, res, 50.0, True, oscale, rz)
        sc.render.filepath = str(masks_dir / f"{key}.png")
        bpy.ops.render.render(write_still=True)

    # 7-8. Grazing Reflection Views (Low-Angle Narrow Strip Lights)
    sc.cycles.samples = 24
    sc.render.film_transparent = False
    sc.render.image_settings.color_mode = "RGB"
    ground.hide_render = False
    set_lighting("grazing")
    grazing_specs = [
        ("grazing_shoulder_raking.png", (3.6, 3.8, 1.38), (0.85, 1.35, 1.18), (1280, 720), 62.0),
        ("grazing_hood_nose_raking.png", (2.7, -3.2, 1.62), (0.15, -0.15, 1.24), (1280, 720), 56.0),
    ]
    for fname, loc, look, res, lens in grazing_specs:
        set_cam(loc, look, res, lens, False, 0.0, 0.0)
        sc.render.filepath = str(RENDERS_DIR / fname)
        bpy.ops.render.render(write_still=True)
        rendered.append(fname)

    # 9. Detail Close-Up with Driver Door Swung Open 42 deg & Hood Tilted Up 32 deg
    # Directly exposes A-pillar billet hinges, jamb returns, striker/latch, hood hinges, quick-release pins, mirror & glass edge!
    set_lighting("studio")
    dh_ax = Vector(SPEC["closures_and_hardware"]["door_hinges_L"]["axis_point"])
    hh_ax = Vector(SPEC["closures_and_hardware"]["hood_hinges_L"]["pivot_pos"])
    door_xf = Matrix.Translation(dh_ax) @ Matrix.Rotation(math.radians(-42.0), 4, "Z") @ Matrix.Translation(-dh_ax)
    hood_xf = Matrix.Translation(hh_ax) @ Matrix.Rotation(math.radians(-32.0), 4, "X") @ Matrix.Translation(-hh_ax)
    door_group = ["stratos_door_L", "stratos_doorglass_L", "stratos_mirror_L"]
    hood_group = ["stratos_hood", "stratos_hood_extractor"]
    saved_mw = {}
    for nm in door_group:
        saved_mw[nm] = obj_map[nm].matrix_world.copy()
        obj_map[nm].matrix_world = door_xf @ saved_mw[nm]
    for nm in hood_group:
        saved_mw[nm] = obj_map[nm].matrix_world.copy()
        obj_map[nm].matrix_world = hood_xf @ saved_mw[nm]
    set_cam((3.75, 1.85, 1.92), (0.52, 0.55, 1.24), (1280, 760), 42.0, False, 0.0, 0.0)
    sc.render.filepath = str(RENDERS_DIR / "detail_hinges_glazing.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("detail_hinges_glazing.png")
    # Restore closed positions cleanly
    for nm, mw in saved_mw.items():
        obj_map[nm].matrix_world = mw

    # 10. Zebra / Reflection-Stripe Surface Continuity Check (Glossy Monochrome Stripes on Painted Body Panels!)
    zebra_mat = bpy.data.materials.new("ZebraDiagnosticMat")
    zebra_mat.use_nodes = True
    nt = zebra_mat.node_tree
    nt.nodes.clear()
    n_out = nt.nodes.new("ShaderNodeOutputMaterial")
    n_emit = nt.nodes.new("ShaderNodeEmission")
    n_wave = nt.nodes.new("ShaderNodeTexWave")
    n_wave.wave_type = "BANDS"
    n_wave.bands_direction = "Z"
    n_wave.inputs["Scale"].default_value = 9.0
    n_wave.inputs["Distortion"].default_value = 0.0
    n_ramp = nt.nodes.new("ShaderNodeValToRGB")
    n_ramp.color_ramp.interpolation = "CONSTANT"
    n_ramp.color_ramp.elements[0].position = 0.0
    n_ramp.color_ramp.elements[0].color = (0.04, 0.045, 0.055, 1.0)
    n_ramp.color_ramp.elements[1].position = 0.50
    n_ramp.color_ramp.elements[1].color = (0.94, 0.96, 0.98, 1.0)
    n_tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(n_tc.outputs["Reflection"], n_wave.inputs["Vector"])
    nt.links.new(n_wave.outputs["Fac"], n_ramp.inputs["Fac"])
    nt.links.new(n_ramp.outputs["Color"], n_emit.inputs["Color"])
    nt.links.new(n_emit.outputs["Emission"], n_out.inputs["Surface"])

    # Apply zebra diagnostic shader to primary painted outer body panels
    zebra_targets = [
        "stratos_hood",
        "stratos_fender_FL",
        "stratos_fender_FR",
        "stratos_door_L",
        "stratos_door_R",
        "stratos_bedside_L",
        "stratos_bedside_R",
        "stratos_sail_L",
        "stratos_sail_R",
        "stratos_cant_rail_L",
        "stratos_cant_rail_R",
        "stratos_roof",
        "stratos_front_fascia_L",
        "stratos_front_fascia_R",
    ]
    for nm in zebra_targets:
        ob = obj_map[nm]
        ob.data.materials.clear()
        ob.data.materials.append(zebra_mat)
    sc.cycles.samples = 16
    set_cam((4.6, MID_Y - 5.2, 2.10), (0.0, MID_Y + 0.05, 1.02), (1280, 760), 54.0, False, 0.0, 0.0)
    sc.render.filepath = str(RENDERS_DIR / "zebra_reflection_check.png")
    bpy.ops.render.render(write_still=True)
    rendered.append("zebra_reflection_check.png")

    return rendered


def main() -> None:
    log_path = OUT_DIR / "run.log"
    with log_path.open("w", encoding="utf-8") as log:
        try:
            objs, mats = build_exterior_scene()
            # 1. Save editable non-destructive source BEFORE baking modifiers!
            SOURCE_BLEND.parent.mkdir(parents=True, exist_ok=True)
            bpy.context.preferences.filepaths.save_version = 0
            bpy.ops.wm.save_as_mainfile(filepath=str(SOURCE_BLEND), compress=True)
            print(f"Saved editable source: {SOURCE_BLEND.name} ({len(objs)} objects)", file=log, flush=True)

            # 2. Bake modifiers, pack non-overlapping UVs, and verify topology
            topo = bake_and_uv_production(objs)
            PROD_BLEND.parent.mkdir(parents=True, exist_ok=True)
            bpy.ops.wm.save_as_mainfile(filepath=str(PROD_BLEND), compress=True)
            print(
                f"Saved production mesh: {PROD_BLEND.name} ({topo['mesh_count']} meshes, {topo['total_triangles']} tris, {topo['total_non_manifold_edges']} non-manifold)",
                file=log,
                flush=True,
            )

            # 3. Export smooth-normal Collada 1.4.1 DAE for BeamNG.drive
            dae_stats = export_exterior_collada_141(objs, list(mats.values()), DAE_PATH, y_offset=Y_EXPORT_OFFSET)
            print(f"Exported Collada DAE: {DAE_PATH.name} ({dae_stats['dae_bytes']} bytes)", file=log, flush=True)

            # 4. Run 3D panel-gap, wall-thickness, closure-swing, and 860-pose wheel clearance audits
            obj_map = {o.name: o for o in objs}
            gap_thick = verify_panel_gaps_and_thickness(obj_map)
            swings = verify_closure_swings(obj_map)
            clearances = verify_wheel_and_occupant_clearances(obj_map)

            # Compute overall exterior bounding box
            all_pts = np.vstack([build_bvh(o)[1] for o in objs])
            ext_bounds = {
                "min_m": np.round(all_pts.min(axis=0), 4).tolist(),
                "max_m": np.round(all_pts.max(axis=0), 4).tolist(),
                "extent_m": np.round(np.ptp(all_pts, axis=0), 4).tolist(),
            }

            renders_done: list[str] = []
            if DO_RENDER:
                renders_done = render_all_views(objs, obj_map)
                print(f"Rendered {len(renders_done)} exterior views + 4 masks", file=log, flush=True)

            report = {
                "phase": "07_exterior_mesh",
                "blender_version": bpy.app.version_string,
                "source_blend": str(SOURCE_BLEND.relative_to(ROOT)).replace("\\", "/"),
                "production_blend": str(PROD_BLEND.relative_to(ROOT)).replace("\\", "/"),
                "bounds_m": ext_bounds,
                "topology_and_uv": topo,
                "collada_export": dae_stats,
                "panel_gaps_mm": gap_thick["panel_gaps_mm"],
                "panel_thickness_mm": gap_thick["panel_thickness_mm"],
                "closure_swings": swings,
                "clearances": clearances,
                "renders": renders_done,
            }
            REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
            REPORT_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\r\n")
            print(
                f"OK {topo['mesh_count']} meshes | {topo['total_triangles']} tris | "
                f"front_min={clearances['front_468_poses']['overall_min_mm']} mm ({clearances['front_468_poses']['collisions']} hits) | "
                f"rear_min={clearances['rear_392_poses']['overall_min_mm']} mm ({clearances['rear_392_poses']['collisions']} hits)",
                file=log,
                flush=True,
            )
        except Exception:
            traceback.print_exc(file=log)
            raise


if __name__ == "__main__":
    main()
