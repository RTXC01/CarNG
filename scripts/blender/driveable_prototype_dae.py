"""Build game-ready Phase 06 Powertrain Collada (.dae) flexbody assembly, production .blend, and 6 verification renders.

Generates the 12 named live powertrain flexbody meshes cleanly from frozen engineering specs
(`vehicle_spec.json`, `hardpoints.json`, `packaging_freeze.json`, `rolling_chassis.json`),
shifted by `Y_OFFSET = -1.60 m` to align 1:1 with Phase 06 JBeam nodes, exports deterministic
Collada 1.4.1 XML to `mod/vehicles/stratos/stratos_powertrain.dae` (leaving Phase 05
`stratos_rolling_chassis.dae` untouched), saves the complete assembled prototype scene to
`blender/production/STRATOS_DRIVEABLE_PROTOTYPE.blend`, and renders 6 studio/raking inspection
views to `renders/driveable_prototype/` when `--render` is passed.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "blender"))
import rolling_chassis_dae as rc_dae  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
ROLLING_BLEND = ROOT / "blender" / "production" / "STRATOS_ROLLING_CHASSIS.blend"
PROD_BLEND = ROOT / "blender" / "production" / "STRATOS_DRIVEABLE_PROTOTYPE.blend"
RENDERS_DIR = ROOT / "renders" / "driveable_prototype"
REPORT_PATH = ROOT / "tests" / "validation" / "driveable_prototype_mesh.json"

add_cylinder_bm = rc_dae.add_cylinder_bm
add_box_bm = rc_dae.add_box_bm
add_pipe_bm = rc_dae.add_pipe_bm
finalize_mesh_obj = rc_dae.finalize_mesh_obj
export_collada_141 = rc_dae.export_collada_141
make_material = rc_dae.make_material
load_json = rc_dae.load_json


def render_prototype_views(out_dir: Path) -> list[str]:
    """Render 6 studio & raking inspection views of the complete assembled Phase 06 prototype."""
    out_dir.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"

    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.14, 0.16, 0.19, 1.0)
        bg.inputs["Strength"].default_value = 0.85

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
    fill = add_light("FillLight", "AREA", (-5.0, 2.0, 3.0), (65, 0, -110), 650, size=5.0, color=(0.82, 0.90, 1.0))
    rim = add_light("RimLight", "AREA", (0.0, 5.5, 3.5), (60, 0, 180), 950, size=4.0, color=(1.0, 0.92, 0.85))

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
        ("hero_3q_rear.png", (-4.3, 4.6, 2.0), (0.0, 0.3, 0.95), 42.0, False, 6.0, False, 0.0),
        ("side_ortho.png", (7.5, 0.0, 0.95), (0.0, 0.0, 0.95), 50.0, True, 6.2, False, 0.0),
        ("top_ortho.png", (0.0, 0.0, 8.0), (0.0, 0.0, 0.80), 50.0, True, 6.6, False, 90.0),
        ("powertrain_bay_detail.png", (2.3, 2.8, 1.85), (0.0, 1.0, 1.02), 45.0, False, 3.0, False, 0.0),
        ("front_cooling_driveline_raking.png", (2.5, -3.5, 1.45), (0.0, -1.55, 0.78), 46.0, False, 3.5, True, 0.0),
    ]
    rendered = []
    for fname, loc, tgt, lens, ortho, oscale, raking, roll_z in views:
        if raking:
            key.location = Vector((5.8, -0.5, 0.8))
            key.data.energy = 2600
            fill.data.energy = 140
            rim.data.energy = 320
        else:
            key.location = Vector((4.5, -4.5, 4.2))
            key.data.energy = 1400
            fill.data.energy = 650
            rim.data.energy = 950
        aim_cam(loc, tgt, lens, ortho, oscale, roll_z)
        scene.render.filepath = str(out_dir / fname)
        bpy.ops.render.render(write_still=True)
        rendered.append(fname)
    return rendered


def main() -> None:
    do_render = "--render" in sys.argv
    rc_dae.clear_scene()

    hp = load_json("engineering/hardpoints.json")
    pf = load_json("engineering/chassis/packaging_freeze.json")
    rc = load_json("engineering/chassis/rolling_chassis.json")
    y_off = float(rc["coordinate_transform"]["offset_m"][1])  # -1.60 m

    def V(xyz, side=1) -> Vector:
        return Vector((side * xyz[0], xyz[1] + y_off, xyz[2]))

    # Exact material names matching main.materials.json!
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
        make_material("stratos_radiator_core", (0.14, 0.16, 0.18, 1.0), 0.72, 0.45),    # 10
        make_material("stratos_coolant_hose", (0.06, 0.07, 0.08, 1.0), 0.05, 0.78),     # 11
    ]

    col_pt = bpy.data.collections.new("Stratos_Powertrain")
    bpy.context.scene.collection.children.link(col_pt)
    exported_objs: list[bpy.types.Object] = []

    # 1. Rear-Mid 6.2L V8 Engine Block, Sump, Cylinder Heads & Orange Billet Valve Covers
    bm_eng = bmesh.new()
    ec = hp["engine"]["center"]
    es = hp["engine"]["size"]
    # Lower dry-sump crankcase
    add_box_bm(bm_eng, V([0.0, ec[1], ec[2] - 0.12]), (0.40, es[1] * 0.86, 0.24), mat_idx=8)
    # 90-deg V8 cylinder banks & heads
    for s in (1, -1):
        add_box_bm(bm_eng, V([0.19, ec[1], ec[2] + 0.07], s), (0.22, es[1] * 0.84, 0.24), mat_idx=3, rot_euler=(0.0, s * math.radians(38), 0.0))
        add_box_bm(bm_eng, V([0.27, ec[1], ec[2] + 0.20], s), (0.14, es[1] * 0.80, 0.09), mat_idx=1, rot_euler=(0.0, s * math.radians(38), 0.0))
    # Front-facing flywheel / damper & accessory pulley stack
    add_cylinder_bm(bm_eng, V([0.0, hp["converter"]["center"][1] + 0.07, hp["converter"]["center"][2]]), V([0.0, hp["converter"]["center"][1] - 0.07, hp["converter"]["center"][2]]), 0.155, segs=20, mat_idx=2)
    add_cylinder_bm(bm_eng, V([0.0, ec[1] + es[1] * 0.44, ec[2] - 0.06]), V([0.0, ec[1] + es[1] * 0.50, ec[2] - 0.06]), 0.085, segs=16, mat_idx=0)
    exported_objs.append(finalize_mesh_obj("stratos_engine_mesh", bm_eng, mats, col_pt))

    # 2. 3.0L Twisted-Lobe Roots Supercharger + Snout + Drive Pulley + Intake Plenum
    bm_sc = bmesh.new()
    scc = hp["supercharger"]["center"]
    scs = hp["supercharger"]["size"]
    add_box_bm(bm_sc, V(scc), (scs[0] * 0.96, scs[1] * 0.90, scs[2] * 1.10), mat_idx=1)
    # Billet intercooler lid & rib accents
    add_box_bm(bm_sc, V([0.0, scc[1], scc[2] + scs[2] * 0.62]), (scs[0] * 0.82, scs[1] * 0.82, 0.036), mat_idx=3)
    # Aft snout & ribbed drive pulley
    add_cylinder_bm(bm_sc, V([0.0, scc[1] + scs[1] * 0.42, scc[2]]), V([0.0, scc[1] + scs[1] * 0.62, scc[2]]), 0.042, segs=14, mat_idx=3)
    add_cylinder_bm(bm_sc, V([0.0, scc[1] + scs[1] * 0.62, scc[2]]), V([0.0, scc[1] + scs[1] * 0.67, scc[2]]), 0.056, segs=16, mat_idx=0)
    # Forward throttle body & intake duct
    add_cylinder_bm(bm_sc, V([0.0, scc[1] - scs[1] * 0.44, scc[2]]), V([0.0, scc[1] - scs[1] * 0.62, scc[2] + 0.04]), 0.052, segs=14, mat_idx=11)
    exported_objs.append(finalize_mesh_obj("stratos_supercharger_mesh", bm_sc, mats, col_pt))

    # 3. 6-Speed Automatic Transmission Housing
    bm_tr = bmesh.new()
    gc = hp["gearbox"]["center"]
    gs = hp["gearbox"]["size"]
    add_box_bm(bm_tr, V(gc), (gs[0] * 0.96, gs[1] * 0.94, gs[2] * 0.92), mat_idx=8)
    add_cylinder_bm(bm_tr, V([gc[0], gc[1] - gs[1] * 0.48, gc[2]]), V([gc[0], gc[1] + gs[1] * 0.48, gc[2]]), 0.135, 0.105, segs=16, mat_idx=3)
    # Deep finned aluminum transmission pan
    add_box_bm(bm_tr, V([gc[0], gc[1], gc[2] - gs[2] * 0.48]), (gs[0] * 0.85, gs[1] * 0.80, 0.045), mat_idx=1)
    exported_objs.append(finalize_mesh_obj("stratos_transmission_mesh", bm_tr, mats, col_pt))

    # 4. Primary Vertical Drop Box + Split-Case 2WD/4WD Transfer Case + Dog Clutch
    bm_tc = bmesh.new()
    pc = hp["primary"]["center"]
    ps = hp["primary"]["size"]
    tc = hp["transfer"]["center"]
    ts = hp["transfer"]["size"]
    add_box_bm(bm_tc, V(pc), (ps[0] * 0.92, ps[1] * 0.92, ps[2] * 0.92), mat_idx=3)
    add_box_bm(bm_tc, V(tc), (ts[0] * 0.96, ts[1] * 0.96, ts[2] * 0.96), mat_idx=3)
    dc = hp["drive_section"]["dog"]["center"]
    ds = hp["drive_section"]["dog"]["size"]
    add_cylinder_bm(bm_tc, V([dc[0], dc[1] - ds[1] * 0.5, dc[2]]), V([dc[0], dc[1] + ds[1] * 0.5, dc[2]]), 0.062, segs=14, mat_idx=1)
    exported_objs.append(finalize_mesh_obj("stratos_transfercase_mesh", bm_tc, mats, col_pt))

    # 5. Front Differential Housing
    bm_fd = bmesh.new()
    fdc = hp["front_diff"]["center"]
    fds = hp["front_diff"]["size"]
    add_box_bm(bm_fd, V(fdc), (fds[0] * 0.94, fds[1] * 0.92, fds[2] * 0.92), mat_idx=2)
    add_cylinder_bm(bm_fd, V([fdc[0] - 0.16, fdc[1], fdc[2]]), V([fdc[0] + 0.16, fdc[1], fdc[2]]), 0.068, segs=14, mat_idx=3)
    exported_objs.append(finalize_mesh_obj("stratos_diff_F_mesh", bm_fd, mats, col_pt))

    # 6. Front Chromoly Prop Shaft
    bm_df = bmesh.new()
    p_fo = V(hp["front_output"])
    p_fd = V(hp["front_diff"]["center"])
    add_cylinder_bm(bm_df, p_fo, p_fd, 0.030, segs=12, mat_idx=2)
    add_cylinder_bm(bm_df, p_fo, p_fo.lerp(p_fd, 0.05), 0.048, segs=12, mat_idx=1)
    add_cylinder_bm(bm_df, p_fd, p_fd.lerp(p_fo, 0.05), 0.048, segs=12, mat_idx=1)
    exported_objs.append(finalize_mesh_obj("stratos_driveshaft_F_mesh", bm_df, mats, col_pt))

    # 7. Rear Slip-Yoke CV Driveshaft
    bm_dr = bmesh.new()
    p_ro = V(hp["rear_output"])
    p_pin = V(hp["pinion"])
    add_cylinder_bm(bm_dr, p_ro, p_pin, 0.036, segs=12, mat_idx=2)
    add_cylinder_bm(bm_dr, p_ro, p_ro.lerp(p_pin, 0.12), 0.056, segs=14, mat_idx=5)
    add_cylinder_bm(bm_dr, p_pin, p_pin.lerp(p_ro, 0.12), 0.056, segs=14, mat_idx=5)
    exported_objs.append(finalize_mesh_obj("stratos_driveshaft_R_mesh", bm_dr, mats, col_pt))

    # 8. Front 300M CV Halfshafts (FL / FR)
    cv_in_l = hp["front"]["cv_inner"]
    cv_out_l = hp["front"]["cv_outer"]
    for s, suf in ((1, "L"), (-1, "R")):
        bm_hs = bmesh.new()
        p_in = V(cv_in_l, s)
        p_out = V(cv_out_l, s)
        add_cylinder_bm(bm_hs, p_in, p_out, 0.019, segs=10, mat_idx=2)
        add_cylinder_bm(bm_hs, p_in, p_in.lerp(p_out, 0.16), 0.052, 0.032, segs=12, mat_idx=5)
        add_cylinder_bm(bm_hs, p_out, p_out.lerp(p_in, 0.16), 0.054, 0.034, segs=12, mat_idx=5)
        exported_objs.append(finalize_mesh_obj(f"stratos_halfshaft_F{suf}", bm_hs, mats, col_pt))

    # 9. Front High-Capacity Radiator + Dual Electric Fans + Coolant Lines
    bm_rad = bmesh.new()
    rc_pos = hp["radiator"]["center"]
    rc_sz = hp["radiator"]["size"]
    # Dark finned core + aluminum end tanks
    add_box_bm(bm_rad, V(rc_pos), (rc_sz[0] * 0.90, rc_sz[1] * 0.55, rc_sz[2] * 0.90), mat_idx=10)
    for s in (1, -1):
        add_box_bm(bm_rad, V([rc_sz[0] * 0.46, rc_pos[1], rc_pos[2]], s), (0.045, rc_sz[1] * 0.85, rc_sz[2] * 0.96), mat_idx=3)
        # Twin electric cooling fan shrouds aft of core
        fc = V([0.19, rc_pos[1] + 0.062, rc_pos[2]], s)
        add_cylinder_bm(bm_rad, fc - Vector((0, 0.018, 0)), fc + Vector((0, 0.018, 0)), 0.165, segs=16, mat_idx=0)
        add_cylinder_bm(bm_rad, fc - Vector((0, 0.022, 0)), fc + Vector((0, 0.022, 0)), 0.045, segs=12, mat_idx=1)
    # Coolant tunnel hard-lines along frozen plumbing path
    for s in (1, -1):
        add_pipe_bm(bm_rad, [V(p, s) for p in hp["plumbing"]["coolant"]], hp["plumbing"]["coolant_radius"], segs=8, mat_idx=11)
    exported_objs.append(finalize_mesh_obj("stratos_radiator_mesh", bm_rad, mats, col_pt))

    # 10. Forward 47 L FIA Safety Fuel Cell + Retention Straps + Feed Line
    bm_fc = bmesh.new()
    fcc = hp["fuel_cell"]["center"]
    fcs = hp["fuel_cell"]["size"]
    add_box_bm(bm_fc, V(fcc), (fcs[0] * 0.96, fcs[1] * 0.94, fcs[2] * 0.94), mat_idx=1)
    for s in (1, -1):
        add_box_bm(bm_fc, V([0.17, fcc[1], fcc[2]], s), (0.032, fcs[1] * 0.98, fcs[2] * 0.98), mat_idx=0)
    add_cylinder_bm(bm_fc, V([0.0, fcc[1], fcc[2] + fcs[2] * 0.45]), V([0.0, fcc[1], fcc[2] + fcs[2] * 0.62]), 0.045, segs=14, mat_idx=3)
    add_pipe_bm(bm_fc, [V(p) for p in hp["plumbing"]["fuel"]], hp["plumbing"]["fuel_radius"] * 1.3, segs=6, mat_idx=11)
    exported_objs.append(finalize_mesh_obj("stratos_fuelcell_mesh", bm_fc, mats, col_pt))

    # 11. Twin Stainless Rear-Mid V8 Headers & Center-Channel Exhaust
    bm_ex = bmesh.new()
    ex_cfg = pf["exhaust"]
    for s in (1, -1):
        add_box_bm(bm_ex, V(ex_cfg["flange_center_L"], s), tuple(ex_cfg["flange_size_m"]), mat_idx=2)
        add_pipe_bm(bm_ex, [V(p, s) for p in ex_cfg["path_L"]], ex_cfg["pipe_radius_m"], segs=10, mat_idx=9)
        p_end = V(ex_cfg["path_L"][-1], s)
        p_prev = V(ex_cfg["path_L"][-2], s)
        dir_v = (p_end - p_prev).normalized()
        add_cylinder_bm(bm_ex, p_end - dir_v * 0.09, p_end + dir_v * 0.02, ex_cfg["tip_radius_m"], segs=12, mat_idx=9)
        add_cylinder_bm(bm_ex, V(ex_cfg["hanger_pipe_L"], s), V(ex_cfg["hanger_frame_L"], s), ex_cfg["hanger_radius_m"], segs=6, mat_idx=2)
    exported_objs.append(finalize_mesh_obj("stratos_exhaust_mesh", bm_ex, mats, col_pt))

    # Export ONLY the 12 live powertrain meshes to stratos_powertrain.dae
    dae_path = MOD_DIR / "stratos_powertrain.dae"
    stats = export_collada_141(exported_objs, mats, dae_path)

    # Append rolling chassis visual geometry (excluding monolithic powertrain proxy) for full production .blend & renders
    if ROLLING_BLEND.exists():
        col_rc = bpy.data.collections.new("Stratos_Rolling_Chassis")
        bpy.context.scene.collection.children.link(col_rc)
        with bpy.data.libraries.load(str(ROLLING_BLEND), link=False) as (data_from, data_to):
            data_to.objects = [n for n in data_from.objects if n != "stratos_powertrain_proxy_mesh"]
        for obj in data_to.objects:
            if obj is not None:
                col_rc.objects.link(obj)

    PROD_BLEND.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(PROD_BLEND))

    if do_render:
        stats["renders"] = render_prototype_views(RENDERS_DIR)

    REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8", newline="\r\n")
    print(f"OK {stats['mesh_count']} powertrain meshes, {stats['total_triangles']} tris, {stats['dae_bytes']} bytes -> {dae_path}")


if __name__ == "__main__":
    main()
