"""Build game-ready Phase 05 Rolling Chassis Blender asset, Collada (.dae) export, and 6 verification renders.

Generates all 37 named BeamNG flexbody meshes cleanly from frozen engineering specs
(`vehicle_spec.json`, `hardpoints.json`, `packaging_freeze.json`, `kinematics.json`,
`rolling_chassis.json`), shifted by `Y_OFFSET = -1.60 m` to align 1:1 with the Stratos
JBeam nodes, writes deterministic Collada 1.4.1 XML to
`mod/vehicles/stratos/stratos_rolling_chassis.dae`, saves
`blender/production/STRATOS_ROLLING_CHASSIS.blend`, and renders 6 studio/raking inspection
views to `renders/rolling_chassis/` (when `--render` is passed).
"""

from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
PROD_BLEND = ROOT / "blender" / "production" / "STRATOS_ROLLING_CHASSIS.blend"
RENDERS_DIR = ROOT / "renders" / "rolling_chassis"
REPORT_PATH = ROOT / "tests" / "validation" / "rolling_chassis_mesh.json"


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_material(name: str, rgba: tuple[float, float, float, float], metallic: float, roughness: float):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
    return mat


def add_cylinder_bm(bm: bmesh.types.BMesh, p0: Vector, p1: Vector, r0: float, r1: float | None = None, segs: int = 10, mat_idx: int = 0) -> None:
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
    mid = (p0 + p1) * 0.5
    xform = Matrix.Translation(mid) @ rot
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
    for v in ret["verts"]:
        for f in v.link_faces:
            f.material_index = mat_idx


def add_box_bm(bm: bmesh.types.BMesh, center: Vector, size: tuple[float, float, float], mat_idx: int = 0, rot_euler: tuple[float, float, float] = (0, 0, 0)) -> None:
    mat = Matrix.Translation(center) @ Matrix.Rotation(rot_euler[0], 4, "X") @ Matrix.Rotation(rot_euler[1], 4, "Y") @ Matrix.Rotation(rot_euler[2], 4, "Z") @ Matrix.Diagonal((size[0], size[1], size[2], 1.0))
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    for v in ret["verts"]:
        for f in v.link_faces:
            f.material_index = mat_idx


def add_pipe_bm(bm: bmesh.types.BMesh, pts: list[Vector], radius: float, segs: int = 10, mat_idx: int = 0) -> None:
    for i in range(len(pts) - 1):
        add_cylinder_bm(bm, pts[i], pts[i + 1], radius, radius, segs=segs, mat_idx=mat_idx)
        # Joint sphere cap at intermediate vertices for smooth tubular bends
        if 0 < i < len(pts) - 1:
            ret = bmesh.ops.create_icosphere(bm, subdivisions=1, radius=radius * 1.02, matrix=Matrix.Translation(pts[i]))
            for v in ret["verts"]:
                for f in v.link_faces:
                    f.material_index = mat_idx


def add_coil_spring_bm(bm: bmesh.types.BMesh, p0: Vector, p1: Vector, coil_r: float, wire_r: float, turns: int = 9, mat_idx: int = 1) -> None:
    vec = p1 - p0
    length = vec.length
    if length < 1e-4:
        return
    z_axis = vec.normalized()
    ref = Vector((0, 0, 1)) if abs(z_axis.z) < 0.95 else Vector((1, 0, 0))
    x_axis = ref.cross(z_axis).normalized()
    y_axis = z_axis.cross(x_axis).normalized()
    steps = turns * 8
    pts = []
    for i in range(steps + 1):
        t = i / steps
        ang = t * turns * 2.0 * math.pi
        pos = p0 + z_axis * (t * length) + (x_axis * math.cos(ang) + y_axis * math.sin(ang)) * coil_r
        pts.append(pos)
    for i in range(len(pts) - 1):
        add_cylinder_bm(bm, pts[i], pts[i + 1], wire_r, wire_r, segs=6, mat_idx=mat_idx)


def build_wheel_mesh(bm: bmesh.types.BMesh, center: Vector, side: int, hub_r: float, hub_w: float, mat_rim: int, mat_ring: int) -> None:
    """Build clean low-poly 17x9 forged 6-spoke beadlock wheel with open spokes & hollow orange beadlock ring."""
    hw = hub_w * 0.5
    # Inner dark wheel barrel (recessed behind spokes so spokes & dish are clearly visible!)
    p_in = center + Vector((-side * hw, 0, 0))
    p_dish = center + Vector((side * (hw * 0.15), 0, 0))
    add_cylinder_bm(bm, p_in, p_dish, hub_r * 0.96, hub_r * 0.96, segs=24, mat_idx=mat_rim)

    # Outer hollow rim lip + hollow orange beadlock clamp ring (24-segment octagonal torus)
    segs = 24
    r_inner_ring = hub_r * 0.84
    r_outer_ring = hub_r * 1.03
    x_back = center.x + side * (hw * 0.65)
    x_front = center.x + side * (hw + 0.012)
    ring_verts = []
    for i in range(segs):
        ang = (i / segs) * 2.0 * math.pi
        ca, sa = math.cos(ang), math.sin(ang)
        v_bi = bm.verts.new((x_back, center.y + r_inner_ring * ca, center.z + r_inner_ring * sa))
        v_bo = bm.verts.new((x_back, center.y + r_outer_ring * ca, center.z + r_outer_ring * sa))
        v_fo = bm.verts.new((x_front, center.y + r_outer_ring * ca, center.z + r_outer_ring * sa))
        v_fi = bm.verts.new((x_front, center.y + r_inner_ring * ca, center.z + r_inner_ring * sa))
        ring_verts.append((v_bi, v_bo, v_fo, v_fi))
    for i in range(segs):
        a = ring_verts[i]
        b = ring_verts[(i + 1) % segs]
        for k in range(4):
            k1 = (k + 1) % 4
            f = bm.faces.new((a[k], b[k], b[k1], a[k1]))
            f.material_index = mat_ring if k == 2 else mat_rim

    # Center billet hub cap & 6 deep-dish forged spokes
    add_cylinder_bm(
        bm,
        center + Vector((-side * 0.02, 0, 0)),
        center + Vector((side * (hw * 0.92), 0, 0)),
        0.068,
        0.056,
        segs=16,
        mat_idx=mat_rim,
    )
    for k in range(6):
        ang = k * math.pi / 3.0
        spoke_start = center + Vector((side * (hw * 0.58), math.cos(ang) * 0.052, math.sin(ang) * 0.052))
        spoke_end = center + Vector((side * (hw * 0.80), math.cos(ang) * hub_r * 0.88, math.sin(ang) * hub_r * 0.88))
        add_cylinder_bm(bm, spoke_start, spoke_end, 0.022, 0.028, segs=8, mat_idx=mat_rim)


def build_tire_mesh(bm: bmesh.types.BMesh, center: Vector, radius: float, width: float, rim_r: float, mat_tire: int) -> None:
    """Build clean game-ready ~800-tri 39x13.5R17 off-road tire torus + shoulder lugs."""
    segs_u = 28  # around circumference
    segs_v = 12  # around cross-section
    hw = width * 0.5
    # Profile around cross-section in (dx_width, dr_radial) relative to wheel axis
    profile = []
    for j in range(segs_v):
        ang = (j / segs_v) * 2.0 * math.pi
        # Flat-crowned off-road tire profile between rim_r and radius
        mid_r = 0.5 * (radius + rim_r)
        half_h = 0.5 * (radius - rim_r)
        ca, sa = math.cos(ang), math.sin(ang)
        # Superellipse-like squaring for realistic mud/desert tire shoulder
        dx = hw * (abs(ca) ** 0.72) * (1.0 if ca >= 0 else -1.0)
        dr = mid_r + half_h * (abs(sa) ** 0.75) * (1.0 if sa >= 0 else -1.0)
        profile.append((dx, dr))

    rings = []
    for i in range(segs_u):
        theta = (i / segs_u) * 2.0 * math.pi
        ct, st = math.cos(theta), math.sin(theta)
        ring = []
        for dx, dr in profile:
            v = bm.verts.new((center.x + dx, center.y + dr * ct, center.z + dr * st))
            ring.append(v)
        rings.append(ring)

    for i in range(segs_u):
        r0 = rings[i]
        r1 = rings[(i + 1) % segs_u]
        for j in range(segs_v):
            j1 = (j + 1) % segs_v
            f = bm.faces.new((r0[j], r1[j], r1[j1], r0[j1]))
            f.material_index = mat_tire


def finalize_mesh_obj(name: str, bm: bmesh.types.BMesh, materials: list, collection) -> bpy.types.Object:
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    # Simple planar/box UV map so BeamNG never warns on missing UVs
    uv_layer = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        n = poly.normal
        ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
        for li in poly.loop_indices:
            co = mesh.vertices[mesh.loops[li].vertex_index].co
            if az >= ax and az >= ay:
                uv = (co.x * 0.5 + 0.5, co.y * 0.5 + 0.5)
            elif ax >= ay:
                uv = (co.y * 0.5 + 0.5, co.z * 0.5 + 0.5)
            else:
                uv = (co.x * 0.5 + 0.5, co.z * 0.5 + 0.5)
            uv_layer.data[li].uv = uv
    for m in materials:
        mesh.materials.append(m)
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def export_collada_141(objects: list[bpy.types.Object], materials: list[bpy.types.Material], out_path: Path) -> dict:
    """Deterministic Collada 1.4.1 XML exporter compatible with BeamNG.drive 0.41 Torque3D."""
    NS = "http://www.collada.org/2005/11/COLLADASchema"
    root = ET.Element("COLLADA", {"xmlns": NS, "version": "1.4.1"})

    asset = ET.SubElement(root, "asset")
    contrib = ET.SubElement(asset, "contributor")
    ET.SubElement(contrib, "author").text = "Project Stratos"
    ET.SubElement(contrib, "authoring_tool").text = "Stratos Phase 05 Deterministic Collada Exporter (Blender 5.3.1)"
    ET.SubElement(asset, "created").text = "2026-12-26T00:00:00Z"
    ET.SubElement(asset, "modified").text = "2026-12-26T00:00:00Z"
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
        bsdf = mat.node_tree.nodes.get("Principled BSDF") if mat.use_nodes else None
        rgba = bsdf.inputs["Base Color"].default_value if bsdf else (0.7, 0.7, 0.7, 1.0)
        ET.SubElement(diff, "color", {"sid": "diffuse"}).text = f"{rgba[0]:.4f} {rgba[1]:.4f} {rgba[2]:.4f} 1"

        m_el = ET.SubElement(lib_mats, "material", {"id": f"{mname}-material", "name": mname})
        ET.SubElement(m_el, "instance_effect", {"url": f"#{mname}-effect"})

    lib_geoms = ET.SubElement(root, "library_geometries")
    lib_scenes = ET.SubElement(root, "library_visual_scenes")
    vscene = ET.SubElement(lib_scenes, "visual_scene", {"id": "Scene", "name": "Scene"})

    total_tris = 0
    total_verts = 0
    mesh_stats = {}

    for obj in objects:
        me = obj.data
        me.calc_loop_triangles()
        name = obj.name
        gid = f"{name}-mesh"
        geom = ET.SubElement(lib_geoms, "geometry", {"id": gid, "name": name})
        mesh_el = ET.SubElement(geom, "mesh")

        # Positions (world space)
        mw = obj.matrix_world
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

        # Normals (per triangle corner) & UVs (per triangle corner)
        uv_data = me.uv_layers.active.data if me.uv_layers.active else None
        norm_vals = []
        uv_vals = []
        tri_groups: dict[int, list[tuple[int, int, int, int]]] = {}
        n_idx = 0
        for tri in me.loop_triangles:
            n = tri.normal
            norm_vals.extend((f"{n.x:.5f}", f"{n.y:.5f}", f"{n.z:.5f}"))
            v_ids = [tri.vertices[0], tri.vertices[1], tri.vertices[2]]
            uv_ids = []
            for li in tri.loops:
                if uv_data:
                    u, v_c = uv_data[li].uv
                else:
                    u, v_c = 0.0, 0.0
                uv_vals.extend((f"{u:.5f}", f"{v_c:.5f}"))
                uv_ids.append(len(uv_vals) // 2 - 1)
            tri_groups.setdefault(tri.material_index, []).append((v_ids[0], v_ids[1], v_ids[2], n_idx, uv_ids[0], uv_ids[1], uv_ids[2]))
            n_idx += 1

        total_tris += n_idx
        mesh_stats[name] = {"vertices": len(me.vertices), "triangles": n_idx}

        src_norm = ET.SubElement(mesh_el, "source", {"id": f"{gid}-normals"})
        ET.SubElement(src_norm, "float_array", {"id": f"{gid}-normals-array", "count": str(len(norm_vals))}).text = " ".join(norm_vals)
        tc_norm = ET.SubElement(src_norm, "technique_common")
        acc_norm = ET.SubElement(tc_norm, "accessor", {"source": f"#{gid}-normals-array", "count": str(n_idx), "stride": "3"})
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
            p_ints = []
            for v0, v1, v2, ni, u0, u1, u2 in rows:
                p_ints.extend((str(v0), str(ni), str(u0), str(v1), str(ni), str(u1), str(v2), str(ni), str(u2)))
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
        "mesh_count": len(objects),
        "total_vertices": total_verts,
        "total_triangles": total_tris,
        "dae_bytes": out_path.stat().st_size,
        "meshes": mesh_stats,
    }


def render_verification_views(out_dir: Path) -> list[str]:
    """Render 6 studio & raking inspection views in Blender Cycles/EEVEE."""
    out_dir.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"

    # Clean studio world + ground plane
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.14, 0.16, 0.19, 1.0)
        bg.inputs["Strength"].default_value = 0.8

    # Studio ground
    bpy.ops.mesh.primitive_plane_add(size=24.0, location=(0.0, 0.0, 0.0))
    ground = bpy.context.active_object
    ground.name = "StudioGround"
    gmat = make_material("StudioGroundMat", (0.18, 0.19, 0.21, 1.0), 0.05, 0.72)
    ground.data.materials.append(gmat)

    def add_light(name, ltype, loc, rot_deg, energy, size=4.0, color=(1.0, 0.98, 0.95)):
        ld = bpy.data.lights.new(name=name, type=ltype)
        ld.energy = energy
        ld.color = color
        if ltype == "AREA":
            ld.size = size
        lo = bpy.data.objects.new(name, ld)
        lo.location = loc
        lo.rotation_euler = tuple(math.radians(a) for a in rot_deg)
        scene.collection.objects.link(lo)
        return lo

    key = add_light("KeyLight", "AREA", (4.5, -4.5, 4.2), (55, 0, 45), 1400, size=4.5)
    fill = add_light("FillLight", "AREA", (-5.0, 2.0, 3.0), (65, 0, -110), 600, size=5.0, color=(0.82, 0.90, 1.0))
    rim = add_light("RimLight", "AREA", (0.0, 5.5, 3.5), (60, 0, 180), 900, size=4.0, color=(1.0, 0.92, 0.85))

    cam_data = bpy.data.cameras.new("RenderCam")
    cam_obj = bpy.data.objects.new("RenderCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    def aim_cam(loc, target, lens=42.0, ortho=False, ortho_scale=6.0, roll_z_deg=0.0):
        cam_obj.location = Vector(loc)
        direction = Vector(target) - Vector(loc)
        rot_q = direction.to_track_quat("-Z", "Y")
        if abs(roll_z_deg) > 1e-6:
            rot_q = rot_q @ Matrix.Rotation(math.radians(roll_z_deg), 4, "Z").to_quaternion()
        cam_obj.rotation_euler = rot_q.to_euler()
        cam_data.type = "ORTHO" if ortho else "PERSP"
        if ortho:
            cam_data.ortho_scale = ortho_scale
        else:
            cam_data.lens = lens

    views = [
        ("hero_3q_front.png", (4.3, -4.4, 2.0), (0.0, 0.0, 0.85), 42.0, False, 6.0, False, 0.0),
        ("hero_3q_rear.png", (-4.3, 4.6, 2.0), (0.0, 0.2, 0.90), 42.0, False, 6.0, False, 0.0),
        ("side_ortho.png", (7.5, 0.0, 0.95), (0.0, 0.0, 0.95), 50.0, True, 6.2, False, 0.0),
        ("top_ortho.png", (0.0, 0.0, 8.0), (0.0, 0.0, 0.80), 50.0, True, 6.6, False, 90.0),
        ("front_susp_detail.png", (2.1, -3.1, 1.15), (0.35, -1.55, 0.65), 50.0, False, 3.0, False, 0.0),
        ("raking_chassis.png", (4.5, -3.6, 1.35), (0.0, 0.1, 0.85), 45.0, False, 6.0, True, 0.0),
    ]
    rendered = []
    for fname, loc, tgt, lens, ortho, oscale, raking, roll_z in views:
        if raking:
            key.location = Vector((6.0, 0.2, 0.7))
            key.data.energy = 2600
            fill.data.energy = 120
            rim.data.energy = 300
        else:
            key.location = Vector((4.5, -4.5, 4.2))
            key.data.energy = 1400
            fill.data.energy = 600
            rim.data.energy = 900
        aim_cam(loc, tgt, lens, ortho, oscale, roll_z)
        scene.render.filepath = str(out_dir / fname)
        bpy.ops.render.render(write_still=True)
        rendered.append(fname)
    return rendered


def main() -> None:
    do_render = "--render" in sys.argv
    clear_scene()

    spec = load_json("engineering/vehicle_spec.json")
    hp = load_json("engineering/hardpoints.json")
    pf = load_json("engineering/chassis/packaging_freeze.json")
    kin = load_json("engineering/suspension/kinematics.json")
    rc = load_json("engineering/chassis/rolling_chassis.json")

    y_off = float(rc["coordinate_transform"]["offset_m"][1])  # -1.60 m
    caster_dy = float(rc["alignment_and_steering"]["upper_ball_aft_offset_m"])
    wheel_x = float(rc["wheels_and_tires"]["wheel_center_x_m"])
    wheel_z = float(rc["wheels_and_tires"]["wheel_center_z_m"])
    tire_r = float(rc["wheels_and_tires"]["tire_radius_m"])
    tire_w = float(rc["wheels_and_tires"]["tire_width_m"])
    hub_r = float(rc["wheels_and_tires"]["hub_radius_m"])
    hub_w = float(rc["wheels_and_tires"]["hub_width_m"])
    wb = float(spec["wheelbase"])
    sh_off = hp["shock_offsets"]

    def V(xyz, side=1) -> Vector:
        return Vector((side * xyz[0], xyz[1] + y_off, xyz[2]))

    # Materials matching main.materials.json exact mapTo names!
    mats = [
        make_material("stratos_frame_tube", (0.16, 0.18, 0.20, 1.0), 0.45, 0.42),       # 0
        make_material("stratos_orange_billet", (0.94, 0.30, 0.04, 1.0), 0.55, 0.26),    # 1
        make_material("stratos_raw_metal", (0.68, 0.70, 0.73, 1.0), 0.85, 0.32),        # 2
        make_material("stratos_machined_alu", (0.80, 0.82, 0.85, 1.0), 0.90, 0.24),     # 3
        make_material("stratos_bypass_red", (0.78, 0.10, 0.08, 1.0), 0.65, 0.28),       # 4
        make_material("stratos_rubber_tire", (0.09, 0.09, 0.10, 1.0), 0.02, 0.82),      # 5
        make_material("stratos_beadlock_rim", (0.22, 0.23, 0.25, 1.0), 0.78, 0.30),     # 6
        make_material("stratos_webbing_strap", (0.18, 0.20, 0.24, 1.0), 0.05, 0.78),    # 7
        make_material("stratos_powertrain_proxy", (0.32, 0.36, 0.40, 1.0), 0.65, 0.44), # 8
        make_material("stratos_exhaust_ss", (0.72, 0.67, 0.60, 1.0), 0.88, 0.28),       # 9
    ]

    col = bpy.data.collections.new("Stratos_Rolling_Chassis")
    bpy.context.scene.collection.children.link(col)
    exported_objs: list[bpy.types.Object] = []

    # 1. Tubular Spaceframe + Belly Pan + Shock Towers + Cross-braces + Bump Canisters
    bm_frame = bmesh.new()
    for s in (1, -1):
        add_pipe_bm(bm_frame, [V(p, s) for p in hp["rail"]], 0.038, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in hp["cage"]], 0.030, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in hp["front"]["tower"]], 0.030, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in hp["rear"]["tower"]], 0.030, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in [(0.8, 0.77, 0.627), (0.721, 2.269, 0.61)]], 0.038, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in [(0.586, 1.932, 1.834), (0.595, 2.344, 1.712), (0.574, 3.124, 1.507), (0.512, 3.56, 1.344), (0.5, 4.118, 1.019)]], 0.030, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in [hp["rail"][10], (0.574, 3.124, 1.507), (0.595, 2.344, 1.712), hp["rail"][9]]], 0.028, segs=8, mat_idx=0)
        add_pipe_bm(bm_frame, [V(p, s) for p in [(0.49, 4.121, 0.889), (0.49, 3.906, 0.661), (0.49, 3.438, 0.661), (0.51, 3.404, 1.021)]], 0.028, segs=8, mat_idx=0)
        # Front truss & suspension pickup bridges
        add_pipe_bm(bm_frame, [V(p, s) for p in [hp["front"]["tower"][4], (0.671, 0.658, 1.331), (0.772, 0.688, 1.366)]], 0.026, segs=8, mat_idx=0)
        for letter in ("A", "B"):
            add_pipe_bm(bm_frame, [V(hp["front"]["lower" + letter], s), V(hp["front"]["upper" + letter], s), V([0.416, hp["front"]["upper" + letter][1], 0.893], s)], 0.022, segs=8, mat_idx=0)
        # Front/rear air-bump canisters + upper limit-strap clevis brackets on frame
        bs_f = pf["bump_stops"]["front"]
        add_cylinder_bm(bm_frame, V([bs_f["x_m"], bs_f["y_m"], bs_f["z_bottom_m"]], s), V([bs_f["x_m"], bs_f["y_m"], bs_f["z_top_m"]], s), bs_f["canister_radius_m"], segs=12, mat_idx=1)
        bs_r = pf["bump_stops"]["rear"]
        add_cylinder_bm(bm_frame, V([bs_r["x_m"], bs_r["y_m"], bs_r["z_bottom_m"]], s), V([bs_r["x_m"], bs_r["y_m"], bs_r["z_top_m"]], s), bs_r["canister_radius_m"], segs=12, mat_idx=1)
        ls_f_cfg = kin["travel_limits"]["front_limit_strap"]
        add_cylinder_bm(bm_frame, V(ls_f_cfg["upper_frame_root_L"], s), V(ls_f_cfg["upper_pin_L"], s), 0.018, segs=8, mat_idx=1)
        ls_r_cfg = kin["travel_limits"]["rear_limit_strap"]
        rt_tw = hp["rear"]["tower"]
        r_tw_root = [rt_tw[0][i] + 0.65 * (rt_tw[1][i] - rt_tw[0][i]) for i in range(3)]
        add_cylinder_bm(bm_frame, V(r_tw_root, s), V(ls_r_cfg["upper_pin_L"], s), 0.020, segs=8, mat_idx=1)
        # Rear roof/bulkhead diagonal braces
        add_cylinder_bm(bm_frame, V([0.59, 2.355, 1.706], s), V([-0.565, 3.107, 1.507], s), 0.022, segs=8, mat_idx=0)
        add_cylinder_bm(bm_frame, V([0.587, 1.957, 1.82], s), V([-0.71, 1.975, 0.678], s), 0.024, segs=8, mat_idx=0)
    # Crossmembers & front shock-tower braces
    for x, y, z in hp["rail"][:2] + hp["rail"][-1:] + hp["cage"][2:4] + [[0.595, 2.344, 1.712], [0.574, 3.124, 1.507]] + hp["crossmembers"]:
        add_cylinder_bm(bm_frame, V([-x, y, z]), V([x, y, z]), 0.028, segs=8, mat_idx=0)
    for br in pf["frame_completion"]["shock_tower_braces"]:
        add_cylinder_bm(bm_frame, V(br["start"]), V(br["end"]), br["radius_m"], segs=10, mat_idx=1)
    # Belly skid pan & rear bulkhead
    add_box_bm(bm_frame, V([0, 1.207, spec["belly_clearance"] + 0.015]), (1.22, 1.68, 0.028), mat_idx=2)
    add_box_bm(bm_frame, V([0, hp["firewall_y"], 1.02]), (1.36, 0.045, 0.72), mat_idx=0)
    exported_objs.append(finalize_mesh_obj("stratos_frame_mesh", bm_frame, mats, col))

    # 2. Powertrain + Exhaust + Forward Fuel Cell + Radiator Proxy (bound to stratos_ballast_curb)
    bm_pt = bmesh.new()
    for key, mat_i in [("engine", 8), ("supercharger", 1), ("gearbox", 8), ("transfer", 3), ("primary", 3), ("front_diff", 2), ("radiator", 2), ("fuel_cell", 1)]:
        c = V(hp[key]["center"])
        sz = hp[key]["size"]
        add_box_bm(bm_pt, c, (sz[0] * 0.92, sz[1] * 0.92, sz[2] * 0.92), mat_idx=mat_i)
    # Twin V8 cam covers (orange billet!) & twin center-channel exhaust
    for s in (1, -1):
        add_box_bm(bm_pt, V([0.252, 2.655, 1.328], s), (0.15, 0.64, 0.11), mat_idx=1)
        add_pipe_bm(bm_pt, [V(p, s) for p in pf["exhaust"]["path_L"]], pf["exhaust"]["pipe_radius_m"], segs=8, mat_idx=9)
    # Front prop shaft
    add_cylinder_bm(bm_pt, V(hp["front_output"]), V(hp["front_diff"]["center"]), 0.030, segs=10, mat_idx=2)
    exported_objs.append(finalize_mesh_obj("stratos_powertrain_proxy_mesh", bm_pt, mats, col))

    # 3. Paired Upright Spares Proxy (bound to stratos_ballast_curb)
    bm_sp = bmesh.new()
    sp = hp["spare"]
    for s in (1, -1):
        c = V([sp["x"], wb + sp["dy"], sp["z"]], s)
        build_tire_mesh(bm_sp, c, tire_r * 0.98, tire_w * 0.95, hub_r, mat_tire=5)
        build_wheel_mesh(bm_sp, c, s, hub_r, hub_w * 0.95, mat_rim=6, mat_ring=1)
    exported_objs.append(finalize_mesh_obj("stratos_spares_proxy_mesh", bm_sp, mats, col))

    # 4. Front Suspension Arms, Knuckles, Steering Rack, Tie Rods, Coilovers, Bypasses, Limit Straps
    ft = hp["front"]
    ub_l = [ft["upperBall"][0], ft["upperBall"][1] + caster_dy, ft["upperBall"][2]]
    for s, suf in ((1, "L"), (-1, "R")):
        # Lower A-arm + lower limit-strap clevis bracket
        bm_la = bmesh.new()
        add_pipe_bm(bm_la, [V(ft["lowerA"], s), V(ft["lowerBall"], s), V(ft["lowerB"], s)], 0.036, segs=10, mat_idx=3)
        add_cylinder_bm(bm_la, V(ft["lowerA"], s), V(ft["lowerB"], s), 0.026, segs=8, mat_idx=3)
        ls_f_cfg = kin["travel_limits"]["front_limit_strap"]
        la_clev_root = [ft["lowerA"][i] + ls_f_cfg["lower_arm_t"] * (ft["lowerBall"][i] - ft["lowerA"][i]) for i in range(3)]
        add_cylinder_bm(bm_la, V(la_clev_root, s), V(ls_f_cfg["lower_pin_L"], s), 0.018, segs=8, mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_lowerarm_F{suf}", bm_la, mats, col))

        # Upper A-arm + striker pad
        bm_ua = bmesh.new()
        add_pipe_bm(bm_ua, [V(ft["upperA"], s), V(ub_l, s), V(ft["upperB"], s)], 0.026, segs=10, mat_idx=3)
        st_f = kin["travel_limits"]["bump_strikers"]["front"]
        add_box_bm(bm_ua, V(st_f["center_L"], s), tuple(st_f["size_m"]), mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_upperarm_F{suf}", bm_ua, mats, col))

        # Knuckle / Upright + Brake Rotor/Caliper
        bm_hub = bmesh.new()
        add_cylinder_bm(bm_hub, V(ft["lowerBall"], s), V(ub_l, s), 0.036, segs=10, mat_idx=2)
        add_cylinder_bm(bm_hub, V(ft["lowerBall"], s), V([0.95, 0.0, wheel_z], s), 0.034, segs=10, mat_idx=2)
        add_cylinder_bm(bm_hub, V(ub_l, s), V([0.95, 0.0, wheel_z], s), 0.034, segs=10, mat_idx=2)
        add_cylinder_bm(bm_hub, V([0.95, 0.0, wheel_z], s), V(pf["steering"]["tie_rod_outer_L"], s), 0.018, segs=8, mat_idx=2)
        # Disc brake rotor + orange caliper
        add_cylinder_bm(bm_hub, V([0.94, 0.0, wheel_z], s), V([0.975, 0.0, wheel_z], s), 0.175, segs=20, mat_idx=2)
        add_box_bm(bm_hub, V([0.96, -0.15, wheel_z + 0.02], s), (0.08, 0.14, 0.09), mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_hub_F{suf}", bm_hub, mats, col))

        # Tie rod
        bm_tr = bmesh.new()
        add_cylinder_bm(bm_tr, V(pf["steering"]["rack_inner_L"], s), V(pf["steering"]["tie_rod_outer_L"], s), 0.014, segs=8, mat_idx=3)
        exported_objs.append(finalize_mesh_obj(f"stratos_tierod_F{suf}", bm_tr, mats, col))

        # Front Coilover (with orange helical coil!)
        bm_cf = bmesh.new()
        p_bot = V([ft["shockFoot"][0], ft["shockFoot"][1] + sh_off[0], ft["shockFoot"][2]], s)
        p_top = V([ft["shockTop"][0], ft["shockTop"][1] + sh_off[0], ft["shockTop"][2]], s)
        add_cylinder_bm(bm_cf, p_bot, p_top, 0.020, segs=10, mat_idx=3)
        add_cylinder_bm(bm_cf, p_bot.lerp(p_top, 0.45), p_top, 0.044, segs=12, mat_idx=2)
        add_coil_spring_bm(bm_cf, p_bot.lerp(p_top, 0.18), p_bot.lerp(p_top, 0.88), 0.062, 0.010, turns=9, mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_coilover_F{suf}", bm_cf, mats, col))

        # Front Bypass Shock (red anodized tubes!)
        bm_bf = bmesh.new()
        p_bot = V([ft["shockFoot"][0], ft["shockFoot"][1] + sh_off[1], ft["shockFoot"][2]], s)
        p_top = V([ft["shockTop"][0], ft["shockTop"][1] + sh_off[1], ft["shockTop"][2]], s)
        add_cylinder_bm(bm_bf, p_bot, p_top, 0.020, segs=10, mat_idx=3)
        add_cylinder_bm(bm_bf, p_bot.lerp(p_top, 0.46), p_top, 0.048, segs=12, mat_idx=2)
        add_cylinder_bm(bm_bf, p_bot.lerp(p_top, 0.48) + Vector((s * 0.052, 0, 0)), p_top + Vector((s * 0.052, 0, 0)), 0.015, segs=8, mat_idx=4)
        exported_objs.append(finalize_mesh_obj(f"stratos_bypass_F{suf}", bm_bf, mats, col))

        # Front Limit Strap
        bm_lsf = bmesh.new()
        ls_f = kin["travel_limits"]["front_limit_strap"]
        add_cylinder_bm(bm_lsf, V(ls_f["upper_pin_L"], s), V(ls_f["lower_pin_L"], s), 0.016, segs=6, mat_idx=7)
        exported_objs.append(finalize_mesh_obj(f"stratos_limitstrap_F{suf}", bm_lsf, mats, col))

    # Steering rack housing body
    bm_rack = bmesh.new()
    rc_p = pf["steering"]["rack_center"]
    add_cylinder_bm(bm_rack, V([-0.36, rc_p[1], rc_p[2]]), V([0.36, rc_p[1], rc_p[2]]), 0.028, segs=12, mat_idx=3)
    add_box_bm(bm_rack, V([0.125, rc_p[1], rc_p[2] + 0.025]), (0.06, 0.07, 0.07), mat_idx=1)
    exported_objs.append(finalize_mesh_obj("stratos_rack_body", bm_rack, mats, col))

    # 5. Rear 4-Link Live Axle, Trailing Arms, Upper Links, Coilovers, Bypasses, Limit Straps
    rt = hp["rear"]
    bm_ax = bmesh.new()
    add_cylinder_bm(bm_ax, V([-0.96, wb, wheel_z]), V([0.96, wb, wheel_z]), 0.078, segs=16, mat_idx=2)
    add_cylinder_bm(bm_ax, V([0.0, wb - 0.185, wheel_z]), V([0.0, wb + 0.11, wheel_z]), 0.158, segs=16, mat_idx=2)
    for s in (1, -1):
        add_cylinder_bm(bm_ax, V([0.259, wb, wheel_z], s), V(rt["upperAxle"], s), 0.044, segs=10, mat_idx=2)
        st_r = kin["travel_limits"]["bump_strikers"]["rear"]
        add_box_bm(bm_ax, V(st_r["center_L"], s), tuple(st_r["size_m"]), mat_idx=1)
        # Rear disc brake rotors
        add_cylinder_bm(bm_ax, V([0.94, wb, wheel_z], s), V([0.975, wb, wheel_z], s), 0.170, segs=20, mat_idx=2)
    exported_objs.append(finalize_mesh_obj("stratos_axle_R", bm_ax, mats, col))

    for s, suf in ((1, "L"), (-1, "R")):
        # Trailing arm + lower rear limit-strap clevis bracket
        bm_ta = bmesh.new()
        add_cylinder_bm(bm_ta, V(rt["lowerFrame"], s), V(rt["lowerAxle"], s), 0.056, segs=10, mat_idx=3)
        ls_r_cfg = kin["travel_limits"]["rear_limit_strap"]
        ta_clev_root = [rt["lowerFrame"][i] + ls_r_cfg["trailing_arm_t"] * (rt["lowerAxle"][i] - rt["lowerFrame"][i]) for i in range(3)]
        add_cylinder_bm(bm_ta, V(ta_clev_root, s), V(ls_r_cfg["lower_pin_L"], s), 0.020, segs=8, mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_trailingarm_R{suf}", bm_ta, mats, col))

        # Upper link
        bm_ul = bmesh.new()
        add_cylinder_bm(bm_ul, V(rt["upperFrame"], s), V(rt["upperAxle"], s), 0.030, segs=10, mat_idx=0)
        exported_objs.append(finalize_mesh_obj(f"stratos_upperlink_R{suf}", bm_ul, mats, col))

        # Rear Coilover
        bm_cr = bmesh.new()
        p_bot = V([rt["shockFoot"][0], rt["shockFoot"][1] + sh_off[0], rt["shockFoot"][2]], s)
        p_top = V([rt["shockTop"][0], rt["shockTop"][1] + sh_off[0], rt["shockTop"][2]], s)
        add_cylinder_bm(bm_cr, p_bot, p_top, 0.022, segs=10, mat_idx=3)
        add_cylinder_bm(bm_cr, p_bot.lerp(p_top, 0.45), p_top, 0.046, segs=12, mat_idx=2)
        add_coil_spring_bm(bm_cr, p_bot.lerp(p_top, 0.16), p_bot.lerp(p_top, 0.88), 0.064, 0.011, turns=10, mat_idx=1)
        exported_objs.append(finalize_mesh_obj(f"stratos_coilover_R{suf}", bm_cr, mats, col))

        # Rear Bypass Shock
        bm_br = bmesh.new()
        p_bot = V([rt["shockFoot"][0], rt["shockFoot"][1] + sh_off[1], rt["shockFoot"][2]], s)
        p_top = V([rt["shockTop"][0], rt["shockTop"][1] + sh_off[1], rt["shockTop"][2]], s)
        add_cylinder_bm(bm_br, p_bot, p_top, 0.022, segs=10, mat_idx=3)
        add_cylinder_bm(bm_br, p_bot.lerp(p_top, 0.46), p_top, 0.052, segs=12, mat_idx=2)
        add_cylinder_bm(bm_br, p_bot.lerp(p_top, 0.48) + Vector((s * 0.056, 0, 0)), p_top + Vector((s * 0.056, 0, 0)), 0.016, segs=8, mat_idx=4)
        exported_objs.append(finalize_mesh_obj(f"stratos_bypass_R{suf}", bm_br, mats, col))

        # Rear Limit Strap
        bm_lsr = bmesh.new()
        ls_r = kin["travel_limits"]["rear_limit_strap"]
        add_cylinder_bm(bm_lsr, V(ls_r["upper_pin_L"], s), V(ls_r["lower_pin_L"], s), 0.018, segs=6, mat_idx=7)
        exported_objs.append(finalize_mesh_obj(f"stratos_limitstrap_R{suf}", bm_lsr, mats, col))

    # 6. Four 17x9 Beadlock Wheels + Four 39x13.5R17 Desert Tires
    for axle, y_stratos in (("F", 0.0), ("R", wb)):
        for s, suf in ((1, "L"), (-1, "R")):
            c = V([wheel_x, y_stratos, wheel_z], s)
            bm_w = bmesh.new()
            build_wheel_mesh(bm_w, c, s, hub_r, hub_w, mat_rim=6, mat_ring=1)
            exported_objs.append(finalize_mesh_obj(f"stratos_wheel_{axle}{suf}", bm_w, mats, col))

            bm_t = bmesh.new()
            build_tire_mesh(bm_t, c, tire_r, tire_w, hub_r, mat_tire=5)
            exported_objs.append(finalize_mesh_obj(f"stratos_tire_{axle}{suf}", bm_t, mats, col))

    # Export Collada 1.4.1 DAE for BeamNG
    dae_path = MOD_DIR / "stratos_rolling_chassis.dae"
    stats = export_collada_141(exported_objs, mats, dae_path)

    # Save production .blend before adding studio camera/ground/lights
    PROD_BLEND.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(PROD_BLEND))

    if do_render:
        stats["renders"] = render_verification_views(RENDERS_DIR)

    REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8", newline="\r\n")
    print(f"OK {stats['mesh_count']} meshes, {stats['total_triangles']} tris, {stats['dae_bytes']} bytes -> {dae_path}")


if __name__ == "__main__":
    main()
