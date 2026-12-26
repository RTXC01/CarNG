"""Phase 03 Packaging Freeze: independent CV, steering, clearance, and JBeam mass-ledger audit.

Usage:
  py scripts/automation/packaging_freeze_audit.py --write [--stage] [--stage-parents]
  py scripts/automation/packaging_freeze_audit.py [--stage] [--stage-parents] [--compare]
"""
from pathlib import Path
import hashlib
import json
import math
import sys
import numpy as np
from PIL import Image, ImageChops

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "scripts/automation") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts/automation"))

from linkage import front, rear, heights, H, V, W, R, B, L, norm
from contracts import shaft_margins

CFG_PATH = ROOT / "engineering/chassis/packaging_freeze.json"
RENDER_NAMES = [
    "hero_cutaway.png",
    "front_steering.png",
    "front_raking.png",
    "rear_exhaust.png",
    "rear_raking.png",
    "side_cutaway.png",
    "top_chassis.png",
    "exploded.png",
    "summary.png",
]


def sha(rel_path) -> str:
    p = ROOT / rel_path
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel_path):
    return json.loads((ROOT / rel_path).read_text(encoding="utf-8"))


def compute_cv_and_driveline(cfg, rear_shaft_saved):
    f = H["front"]
    gates = cfg["cv_and_clearance_gates"]
    lock = V["suspension"]["front"]["lock_deg"]

    worst_out = (-1.0, None)
    worst_in = (-1.0, None)
    worst_in_240 = (-1.0, None)
    worst_out_240 = (-1.0, None)
    lens = []
    sweep_curve = []
    for dz in heights("front", 0.02):
        dz_mm = round(float(dz) * 1000.0)
        row = {"dz_mm": dz_mm}
        for steer in np.linspace(-lock, lock, 9):
            a = front(dz, steer)
            outer = a["c"] + a["M"] @ (np.array(f["cv_outer"]) - [W, 0, R])
            inner = np.array(f["cv_inner"])
            drive = outer - inner
            axis = a["M"][:, 0]
            ang_out = float(math.degrees(math.acos(min(1.0, abs(float(drive @ axis)) / float(norm(drive))))))
            ang_in = float(math.degrees(math.acos(min(1.0, abs(float(drive[0])) / float(norm(drive))))))
            dlen = float(norm(drive) * 1000.0)
            lens.append(dlen)
            case = {"dz_mm": dz_mm, "steer_deg": round(float(steer), 1)}
            if ang_out > worst_out[0]:
                worst_out = (ang_out, case)
            if ang_in > worst_in[0]:
                worst_in = (ang_in, case)
            if dz >= -0.24001:
                if ang_in > worst_in_240[0]:
                    worst_in_240 = (ang_in, case)
                if ang_out > worst_out_240[0]:
                    worst_out_240 = (ang_out, case)
            if abs(steer) < 1e-6:
                row["in_straight_deg"] = round(ang_in, 3)
                row["out_straight_deg"] = round(ang_out, 3)
                row["len_straight_mm"] = round(dlen, 3)
            elif abs(steer - lock) < 1e-6:
                row["in_lock_deg"] = round(ang_in, 3)
                row["out_lock_deg"] = round(ang_out, 3)
        sweep_curve.append(row)

    plunge_mm = round(max(lens) - min(lens), 3)
    assert worst_out[0] < gates["front_outer_cv_limit_deg"], worst_out
    assert worst_in[0] < gates["front_inner_cv_limit_deg"], worst_in
    assert worst_in_240[0] < gates["front_inner_cv_strap_240_limit_deg"], worst_in_240
    assert plunge_mm < gates["front_plunge_limit_mm"], plunge_mm

    # Rear shaft verification against saved 729-pose rear_shaft.json
    margins = shaft_margins(H["joint_study"], rear_shaft_saved)
    assert margins == rear_shaft_saved["allowances"]
    assert margins["angle_margin_deg"] > 0.0
    assert margins["compression_mm"] >= gates["rear_slip_reserve_min_mm"]
    assert margins["extension_mm"] >= gates["rear_slip_reserve_min_mm"]
    max_rear_deg = max(rear_shaft_saved["max_pinion"]["pinion_deg"], rear_shaft_saved["max_transfer"]["transfer_deg"])
    assert max_rear_deg + gates["rear_cv_allowance_deg"] < gates["rear_cv_limit_deg"]

    # Rigid front prop shaft between frame-mounted transfer front_output and front_diff
    fp_start = np.array([H["front_output"][0], H["drive_section"]["dog"]["center"][1] - 0.054, H["front_output"][2]], float)
    fp_end = np.array(H["front_diff"]["center"], float)
    fp_vec = fp_end - fp_start
    fp_len_mm = round(float(norm(fp_vec) * 1000.0), 2)
    fp_ang_deg = round(float(math.degrees(math.acos(min(1.0, abs(float(fp_vec[1])) / float(norm(fp_vec)))))), 3)
    assert fp_ang_deg < gates["front_prop_angle_limit_deg"]

    return dict(
        front_cv=dict(
            max_outer_deg=round(worst_out[0], 3),
            max_outer_case=worst_out[1],
            outer_limit_deg=gates["front_outer_cv_limit_deg"],
            outer_margin_deg=round(gates["front_outer_cv_limit_deg"] - worst_out[0], 3),
            max_inner_deg=round(worst_in[0], 3),
            max_inner_case=worst_in[1],
            inner_limit_deg=gates["front_inner_cv_limit_deg"],
            max_inner_at_240mm_strap_deg=round(worst_in_240[0], 3),
            max_outer_at_240mm_strap_deg=round(worst_out_240[0], 3),
            shaft_min_mm=round(min(lens), 3),
            shaft_max_mm=round(max(lens), 3),
            plunge_mm=plunge_mm,
            plunge_limit_mm=gates["front_plunge_limit_mm"],
            curve=sweep_curve,
        ),
        rear_cv=dict(
            ride_deg=rear_shaft_saved["ride"]["pinion_deg"],
            max_pinion_deg=rear_shaft_saved["max_pinion"]["pinion_deg"],
            max_transfer_deg=rear_shaft_saved["max_transfer"]["transfer_deg"],
            limit_deg=gates["rear_cv_limit_deg"],
            angle_margin_deg=margins["angle_margin_deg"],
            length_min_mm=rear_shaft_saved["shortest"]["length_mm"],
            length_ride_mm=rear_shaft_saved["ride"]["length_mm"],
            length_max_mm=rear_shaft_saved["longest"]["length_mm"],
            sampled_slip_mm=rear_shaft_saved["sampled_span_mm"],
            compression_reserve_mm=margins["compression_mm"],
            extension_reserve_mm=margins["extension_mm"],
        ),
        front_prop=dict(
            length_mm=fp_len_mm,
            static_angle_deg=fp_ang_deg,
            limit_deg=gates["front_prop_angle_limit_deg"],
        ),
    )


def compute_steering_kinematics(cfg):
    st = cfg["steering"]
    ri = np.array(st["rack_inner_L"], float)
    to = np.array(st["tie_rod_outer_L"], float)
    L0 = float(norm(to - ri))
    lock = V["suspension"]["front"]["lock_deg"]

    def solve_toe_for_rack_x(dz, rx_val):
        lo_s, hi_s = -45.0, 45.0
        for _ in range(36):
            mid = 0.5 * (lo_s + hi_s)
            a = front(dz, mid)
            p = a["c"] + a["M"] @ (to - [W, 0, R])
            err = float(norm(p - np.array([rx_val, ri[1], ri[2]]))) - L0
            a2 = front(dz, mid + 0.05)
            p2 = a2["c"] + a2["M"] @ (to - [W, 0, R])
            slope = (float(norm(p2 - np.array([rx_val, ri[1], ri[2]]))) - float(norm(p - np.array([rx_val, ri[1], ri[2]])))) / 0.05
            if err * slope > 0:
                hi_s = mid
            else:
                lo_s = mid
        return mid

    bump_steer_curve = []
    for dz in heights("front", 0.02):
        toe = solve_toe_for_rack_x(float(dz), float(ri[0]))
        bump_steer_curve.append({"dz_mm": round(float(dz) * 1000.0), "toe_deg": round(toe, 4)})
    max_bs = max(abs(x["toe_deg"]) for x in bump_steer_curve)
    assert max_bs <= st["max_bump_steer_deg_limit"], f"Bump steer {max_bs} > limit"

    # Ackermann sweep from 4 deg to 32 deg inner lock at ride height
    ack_curve = []
    for inner_deg in [4, 8, 12, 16, 20, 24, 28, int(lock)]:
        a_in = front(0.0, float(inner_deg))
        p_in = a_in["c"] + a_in["M"] @ (to - [W, 0, R])
        dx_sq = L0**2 - (p_in[1] - ri[1]) ** 2 - (p_in[2] - ri[2]) ** 2
        assert dx_sq > 0
        shift = (float(p_in[0]) - math.sqrt(dx_sq)) - float(ri[0])
        outer_deg = -solve_toe_for_rack_x(0.0, float(ri[0]) - shift)
        ideal_outer = math.degrees(math.atan(1.0 / (1.0 / math.tan(math.radians(inner_deg)) + 2.0 * W / L)))
        ack_pct = (inner_deg - outer_deg) / (inner_deg - ideal_outer) * 100.0
        ack_curve.append({
            "inner_deg": inner_deg,
            "outer_deg": round(outer_deg, 3),
            "ideal_outer_deg": round(ideal_outer, 3),
            "ackermann_pct": round(ack_pct, 2),
            "rack_shift_mm": round(abs(shift) * 1000.0, 2),
        })

    full_lock = ack_curve[-1]
    lo_ack, hi_ack = st["ackermann_pct_bounds"]
    assert lo_ack <= full_lock["ackermann_pct"] <= hi_ack, full_lock

    return dict(
        layout=st["layout"],
        tie_rod_length_mm=round(L0 * 1000.0, 2),
        rack_half_stroke_mm=full_lock["rack_shift_mm"],
        rack_lock_to_lock_mm=round(2.0 * full_lock["rack_shift_mm"], 2),
        max_abs_bump_steer_deg=round(max_bs, 4),
        bump_steer_limit_deg=st["max_bump_steer_deg_limit"],
        full_lock_inner_deg=full_lock["inner_deg"],
        full_lock_outer_deg=full_lock["outer_deg"],
        full_lock_ideal_ackermann_outer_deg=full_lock["ideal_outer_deg"],
        full_lock_ackermann_pct=full_lock["ackermann_pct"],
        bump_steer_curve=bump_steer_curve,
        ackermann_curve=ack_curve,
    )


def compute_mass_ledger(cfg, blockout, freeze_mesh):
    mr = cfg["mass_reconciliation"]
    budget = load_json("engineering/chassis/budget.json")
    tr = load_json("tests/validation/transfer.json")
    saddle = load_json("tests/validation/saddle.json")
    collar = load_json("tests/validation/collar.json")
    ret = load_json("tests/validation/return.json")
    ec = load_json("tests/validation/end_clamp.json")
    cr = load_json("tests/validation/cover_ribs.json")
    tt2 = load_json("references/engineering/tt2.json")

    # Exact frozen transfer-case hardware sum (no double-counting stratos_shoe replaced by stepped shoe)
    tr_base_kg = float(tr["mesh"]["subtotal_kg"])
    saddle_net_kg = sum(float(v["kg"]) for k, v in saddle["parts"].items() if k != "stratos_shoe")
    return_kg = sum(float(v["kg"]) for v in ret["parts"].values())
    collar_kg = sum(float(v["kg"]) for v in collar["parts"].values())
    end_clamp_kg = sum(float(v["kg"]) for v in ec["parts"].values())
    cover_ribs_kg = sum(float(v["kg"]) for v in cr["parts"].values())
    transfer_frozen_kg = round(tr_base_kg + saddle_net_kg + return_kg + collar_kg + end_clamp_kg + cover_ribs_kg, 3)

    f_cell = H["fuel_cell"]
    fuel_L = float(np.prod(f_cell["size"]) * 1000.0 * f_cell["usable_fraction"])
    fuel_kg = fuel_L * float(f_cell["density_kg_L"])
    frame_stock = blockout["architecture"]["frame_stock"]
    frame_nom = frame_stock["nominal_2p0"]

    gmap = mr["jbeam_group_map"]
    spread_x = mr["lateral_spread_pairs_x_m"]
    unsprung_map = mr["unsprung_fractions"]

    line_items = []
    for name, (kg, p) in budget["kg_and_point"].items():
        if isinstance(p, str):
            p = H[p]["center"]
        if name in ("front wheels", "rear wheels"):
            p = [0.0, L if name.startswith("rear") else 0.0, R]
        if name.startswith("spare"):
            p = [0.0, L + H["spare"]["dy"], H["spare"]["z"]]
        actual_kg = transfer_frozen_kg if name == "splitter and housing" else float(kg)
        line_items.append((name, actual_kg, np.array(p, float), gmap[name]))
    line_items.append(("spaceframe tubes (2.0 mm steel)", float(frame_nom["mass_kg"]), np.array(frame_nom["center"], float), gmap["spaceframe tubes (2.0 mm steel)"]))
    line_items.append(("fuel (full cell)", fuel_kg, np.array(H["fuel_cell"]["center"], float), gmap["fuel (full cell)"]))

    def summarize(items):
        tot = sum(x[1] for x in items)
        cg = sum(x[1] * x[2] for x in items) / tot
        rear_kg = tot * float(cg[1]) / L
        front_kg = tot - rear_kg
        left_kg = tot * (0.5 + float(cg[0]) / (2.0 * W))
        right_kg = tot - left_kg
        # Distributed inertia tensor using symmetric +/-X spread for paired components
        # Axes: X=lateral (I_pitch about X), Y=longitudinal (I_roll about Y), Z=vertical (I_yaw about Z)
        I_pitch = 0.0
        I_roll = 0.0
        I_yaw = 0.0
        for name, m, p, _ in items:
            sx = spread_x.get(name, 0.0)
            if sx > 0.0:
                pts = [(m * 0.5, np.array([p[0] + sx, p[1], p[2]])), (m * 0.5, np.array([p[0] - sx, p[1], p[2]]))]
            else:
                pts = [(m, p)]
            for pm, pp in pts:
                dx, dy, dz = pp[0] - cg[0], pp[1] - cg[1], pp[2] - cg[2]
                I_pitch += pm * (dy * dy + dz * dz)
                I_roll += pm * (dx * dx + dz * dz)
                I_yaw += pm * (dx * dx + dy * dy)
        return dict(
            total_kg=round(tot, 2),
            over_target_kg=round(tot - mr["target_curb_kg"], 2),
            over_target_pct=round(100.0 * (tot - mr["target_curb_kg"]) / mr["target_curb_kg"], 2),
            cg_m=[round(float(x), 5) for x in cg],
            front_kg=round(front_kg, 2),
            rear_kg=round(rear_kg, 2),
            front_pct=round(100.0 * front_kg / tot, 2),
            rear_pct=round(100.0 * rear_kg / tot, 2),
            left_kg=round(left_kg, 2),
            right_kg=round(right_kg, 2),
            left_pct=round(100.0 * left_kg / tot, 2),
            right_pct=round(100.0 * right_kg / tot, 2),
            lumped_paired_x_inertia_estimate_kg_m2=dict(roll_Iyy=round(I_roll, 1), pitch_Ixx=round(I_pitch, 1), yaw_Izz=round(I_yaw, 1)),
        )

    curb = summarize(line_items)
    dry_fuel = summarize([x for x in line_items if x[0] != "fuel (full cell)"])

    # Verify mass & balance gates
    assert abs(curb["over_target_pct"]) <= mr["curb_tolerance_pct"], curb
    lo_r, hi_r = mr["rear_weight_pct_bounds"]
    assert lo_r <= curb["rear_pct"] <= hi_r, curb
    assert abs(curb["left_pct"] - 50.0) <= mr["lateral_imbalance_max_pct"], curb

    # Sprung vs unsprung split
    unsprung_f = 0.0
    unsprung_r = 0.0
    for name, m, _, _ in line_items:
        if name in unsprung_map:
            u = unsprung_map[name]
            um = m * float(u["fraction"])
            if u["axle"] == "front":
                unsprung_f += um
            elif u["axle"] == "rear":
                unsprung_r += um
            else:
                unsprung_f += 0.5 * um
                unsprung_r += 0.5 * um
    unsprung_tot = unsprung_f + unsprung_r
    sprung_tot = curb["total_kg"] - unsprung_tot

    # JBeam node-group mass allocation table
    groups = {}
    for name, m, p, grp in line_items:
        if grp not in groups:
            groups[grp] = {"mass_kg": 0.0, "moment": np.zeros(3), "items": []}
        groups[grp]["mass_kg"] += m
        groups[grp]["moment"] += m * p
        groups[grp]["items"].append(name)

    jbeam_groups = {}
    for grp in sorted(groups):
        m = groups[grp]["mass_kg"]
        c = groups[grp]["moment"] / m
        jbeam_groups[grp] = dict(
            mass_kg=round(m, 2),
            cg_m=[round(float(x), 4) for x in c],
            items=groups[grp]["items"],
        )

    # Exact conservation check across JBeam groups
    group_sum = sum(g["mass_kg"] for g in jbeam_groups.values())
    assert abs(group_sum - curb["total_kg"]) < 0.06, (group_sum, curb["total_kg"])

    # Verify ALL 4 freeze CAD hardware sub-categories stay within their budgeted JBeam groups (no double-counting!)
    cad_by_sub = {
        "steering_hardware_kg": round(sum(v["mass_kg"] for k, v in freeze_mesh["parts"].items() if any(t in k for t in ("rack", "tie_rod", "steering_arm"))), 4),
        "frame_and_rad_mounts_kg": round(sum(v["mass_kg"] for k, v in freeze_mesh["parts"].items() if any(t in k for t in ("tower_brace", "rad_"))), 4),
        "exhaust_hardware_kg": round(sum(v["mass_kg"] for k, v in freeze_mesh["parts"].items() if "exhaust" in k), 4),
        "bumpstop_hardware_kg": round(sum(v["mass_kg"] for k, v in freeze_mesh["parts"].items() if "bumpstop" in k), 4),
    }
    assert cad_by_sub["steering_hardware_kg"] < jbeam_groups["stratos_steering"]["mass_kg"]
    assert cad_by_sub["exhaust_hardware_kg"] < jbeam_groups["stratos_exhaust"]["mass_kg"]
    assert cad_by_sub["frame_and_rad_mounts_kg"] < jbeam_groups["stratos_frame"]["mass_kg"]
    assert cad_by_sub["bumpstop_hardware_kg"] < (jbeam_groups["stratos_suspension_F"]["mass_kg"] + jbeam_groups["stratos_suspension_R"]["mass_kg"])

    tt2_kg = round(float(tt2["measurement"]["mass"]), 2)
    return dict(
        transfer_case_frozen_breakdown_kg=dict(
            base_insert_25deg_and_bearings=round(tr_base_kg, 3),
            saddle_excluding_replaced_shoe=round(saddle_net_kg, 3),
            stepped_shoe_and_lower_return=round(return_kg, 3),
            collared_idler_rails=round(collar_kg, 3),
            output_end_6bolt_rail=round(end_clamp_kg, 3),
            internal_cover_ribs_and_gusset=round(cover_ribs_kg, 3),
            frozen_total_kg=transfer_frozen_kg,
            delta_vs_49kg_placeholder_kg=round(transfer_frozen_kg - 49.0, 3),
        ),
        freeze_cad_hardware_check_kg=cad_by_sub,
        curb_reconciled=curb,
        dry_fuel=dry_fuel,
        sprung_vs_unsprung=dict(
            sprung_kg=round(sprung_tot, 2),
            sprung_pct=round(100.0 * sprung_tot / curb["total_kg"], 2),
            unsprung_total_kg=round(unsprung_tot, 2),
            unsprung_pct=round(100.0 * unsprung_tot / curb["total_kg"], 2),
            unsprung_front_kg=round(unsprung_f, 2),
            unsprung_rear_kg=round(unsprung_r, 2),
        ),
        official_tt2_comparator=dict(
            tt2_live_node_mass_kg=tt2_kg,
            stratos_minus_tt2_kg=round(curb["total_kg"] - tt2_kg, 2),
            tt2_nodes=int(tt2["measurement"]["nodes"]),
            tt2_beams=int(tt2["measurement"]["beams"]),
        ),
        jbeam_node_groups=jbeam_groups,
    )


def build_report(stage=False, stage_parents=None):
    if stage_parents is None:
        stage_parents = stage
    cfg = load_json("engineering/chassis/packaging_freeze.json")
    blockout = load_json("builds/check.json" if stage_parents else "tests/validation/blockout.json")
    rear_shaft = load_json("tests/validation/rear_shaft.json")
    mesh_path = "builds/packaging_freeze/packaging_freeze_mesh.json" if stage else "tests/validation/packaging_freeze_mesh.json"
    freeze_mesh = load_json(mesh_path)

    parent_digests = {}
    for k, rel in cfg["frozen_parents"].items():
        use_rel = rel
        if stage_parents and rel == "blender/master/STRATOS_MASTER.blend":
            use_rel = "builds/STRATOS_MASTER.blend"
        parent_digests[k] = {"path": rel, "sha256": sha(use_rel)}

    assert freeze_mesh["master_sha256"] == parent_digests["master_blend"]["sha256"], "Stale freeze mesh master_sha256"
    assert not freeze_mesh["clearances"]["unintended_overlaps"], freeze_mesh["clearances"]["unintended_overlaps"]
    assert not freeze_mesh["clearances"]["steering_sweep"]["overlaps"], freeze_mesh["clearances"]["steering_sweep"]["overlaps"]
    assert not freeze_mesh["clearances"]["rear_sweep"]["exhaust_overlaps"], freeze_mesh["clearances"]["rear_sweep"]["exhaust_overlaps"]
    assert freeze_mesh["clearances"]["synthetic_intrusion_detected"] is True
    # Verify all internal freeze-part-to-freeze-part attachments (zero floating hardware)
    int_mates = freeze_mesh["clearances"]["freeze_internal_mates"]
    assert len(int_mates) == 20 and all(int_mates.values()), f"Disconnected freeze hardware: {[k for k, v in int_mates.items() if not v]}"
    # Verify front & rear bump-stop canister clearances and full-bump striker engagements
    bss = freeze_mesh["clearances"]["bump_stop_sweep"]
    assert bss["front_canister_min_clear_mm"]["mm"] >= cfg["bump_stops"]["front"]["min_canister_clear_mm"]
    assert bss["front_full_bump_striker_engagement_mm"] >= cfg["bump_stops"]["front"]["min_striker_engagement_mm"]
    assert bss["rear_canister_min_clear_mm"]["mm"] >= cfg["bump_stops"]["rear"]["min_canister_clear_mm"]
    assert bss["rear_full_bump_striker_engagement_mm"] >= cfg["bump_stops"]["rear"]["min_striker_engagement_mm"]

    # Verify clearance gates on master + freeze hardware
    gates = cfg["cv_and_clearance_gates"]
    sc = blockout["motion"]["sampled_clearances"]
    assert sc["front_tire_to_body_vertices"]["mm"] >= gates["min_tire_to_body_mm"]
    assert sc["front_arms_to_casing"]["mm"] >= gates["min_tire_to_arm_mm"]
    assert sc["rear_tire_to_body_vertices"]["mm"] >= gates["min_rear_tire_to_body_mm"]
    assert freeze_mesh["clearances"]["steering_sweep"]["min_static_clearance"]["mm"] >= cfg["steering"]["min_static_clearance_mm"]
    assert freeze_mesh["clearances"]["steering_sweep"]["min_moving_clearance"]["mm"] >= cfg["steering"]["min_moving_clearance_mm"]
    assert freeze_mesh["clearances"]["rear_sweep"]["min_axle_to_exhaust"]["mm"] >= cfg["exhaust"]["min_clearance_mm"]

    driveline = compute_cv_and_driveline(cfg, rear_shaft)
    steering = compute_steering_kinematics(cfg)
    mass = compute_mass_ledger(cfg, blockout, freeze_mesh)

    # Check exact agreement between Blender steering rack ride-height half-stroke and independent analytical solver
    assert abs(freeze_mesh["clearances"]["steering_sweep"]["ride_inner_lock_rack_shift_mm"] - steering["rack_half_stroke_mm"]) < 0.05
    # Verify required physical mates exist on all bracketed parts
    mates = freeze_mesh["clearances"]["confirmed_mates"]
    for req_part in (
        "stratos_rack_pedestal_L", "stratos_rack_pedestal_R",
        "stratos_rack_brace_L", "stratos_rack_brace_R",
        "stratos_steering_arm_L", "stratos_steering_arm_R",
        "stratos_front_tower_brace_fore", "stratos_front_tower_brace_aft",
        "stratos_rad_mount_side_L", "stratos_rad_mount_side_R",
        "stratos_rad_cradle_strut_L", "stratos_rad_cradle_strut_R",
        "stratos_rad_pad_L", "stratos_rad_pad_R",
        "stratos_exhaust_flange_L", "stratos_exhaust_flange_R",
        "stratos_exhaust_hanger_L", "stratos_exhaust_hanger_R",
        "stratos_bumpstop_mount_front_L", "stratos_bumpstop_mount_front_R",
        "stratos_bumpstop_rear_L", "stratos_bumpstop_rear_R",
    ):
        assert len(mates.get(req_part, [])) >= 1, f"Missing required mate contact on {req_part}"

    clearance_summary = dict(
        master_front_poses=blockout["motion"]["counts"]["front"],
        master_rear_poses=blockout["motion"]["counts"]["rear"],
        master_surface_overlaps=len(blockout["motion"]["surface_overlaps"]),
        front_tire_to_body_mm=sc["front_tire_to_body_vertices"],
        front_tire_body_breakdown_mm=freeze_mesh["clearances"]["front_tire_body_breakdown_mm"],
        front_arms_to_casing_mm=sc["front_arms_to_casing"],
        front_arm_casing_breakdown_mm=freeze_mesh["clearances"]["front_arm_casing_breakdown_mm"],
        rear_tire_to_body_mm=sc["rear_tire_to_body_vertices"],
        front_damper_to_rail_mm=sc["front_damper_to_rail"],
        rear_damper_to_rail_mm=sc["rear_damper_to_rail"],
        rear_axle_to_spares_mm=sc["axle_to_spares"],
        rear_shaft_to_sump_mm=sc["shaft_to_sump"],
        steering_tie_rod_static_mm=freeze_mesh["clearances"]["steering_sweep"]["min_static_clearance"],
        steering_tie_rod_moving_mm=freeze_mesh["clearances"]["steering_sweep"]["min_moving_clearance"],
        bump_stop_sweep=freeze_mesh["clearances"]["bump_stop_sweep"],
        rear_axle_to_exhaust_mm=freeze_mesh["clearances"]["rear_sweep"]["min_axle_to_exhaust"],
        rear_axle_to_bumpstop_canister_mm=freeze_mesh["clearances"]["rear_sweep"]["min_axle_to_bumpstop_canister_mm"],
        cutaway_clearances_mm=freeze_mesh["clearances"]["cutaway_clearances_mm"],
        freeze_internal_mates_verified=len(freeze_mesh["clearances"]["freeze_internal_mates"]),
        frame_segments=blockout["architecture"]["frame_stock"]["segments"],
        frame_length_m=blockout["architecture"]["frame_stock"]["length_m"],
        required_support_contacts_verified=len(blockout["architecture"]["connections"]),
        fluid_gaps_mm=blockout["architecture"]["fluid_gaps"],
    )

    return dict(
        phase="03_packaging_freeze",
        status="FROZEN_FOR_PHASE_04_KINEMATICS_AND_PHASE_05_JBEAM",
        inputs={
            "engineering/chassis/packaging_freeze.json": sha("engineering/chassis/packaging_freeze.json"),
            "scripts/automation/packaging_freeze_audit.py": sha("scripts/automation/packaging_freeze_audit.py"),
            "scripts/blender/packaging_freeze.py": sha("scripts/blender/packaging_freeze.py"),
            "packaging_freeze_mesh.json": sha(mesh_path),
        },
        frozen_parents=parent_digests,
        hardware_summary=dict(
            part_count=freeze_mesh["part_count"],
            total_triangles=freeze_mesh["total_triangles"],
            total_vertices=freeze_mesh["total_vertices"],
            total_mass_kg=freeze_mesh["total_mass_kg"],
            uv_layer=freeze_mesh["uv_layer"],
            uv_coverage_pct=freeze_mesh["uv"]["uv_coverage_pct"],
            uv_out_of_bounds=freeze_mesh["uv"]["uv_out_of_bounds"],
        ),
        driveline=driveline,
        steering=steering,
        clearances=clearance_summary,
        mass_ledger=mass,
    )


def audit(stage=False, parent=None, stage_parents=None):
    """Verify packaging freeze assets, JSON reports, and renders for evidence.py."""
    if stage_parents is None:
        stage_parents = stage
    mesh_rel = "builds/packaging_freeze/packaging_freeze_mesh.json" if stage else "tests/validation/packaging_freeze_mesh.json"
    rep_rel = "builds/packaging_freeze/packaging_freeze.json" if stage else "tests/validation/packaging_freeze.json"
    src_rel = "builds/packaging_freeze/STRATOS_PACKAGING_FREEZE_SOURCE.blend" if stage else "blender/master/STRATOS_PACKAGING_FREEZE_SOURCE.blend"
    prod_rel = "builds/packaging_freeze/STRATOS_PACKAGING_FREEZE.blend" if stage else "blender/production/STRATOS_PACKAGING_FREEZE.blend"
    ren_dir = "builds/packaging_freeze" if stage else "renders/packaging_freeze"

    mesh = load_json(mesh_rel)
    saved = load_json(rep_rel)
    recomputed = build_report(stage=stage, stage_parents=stage_parents)
    assert saved == recomputed, "Saved packaging_freeze.json differs from live recomputation"

    assert mesh["source_blend_sha256"] == sha(src_rel), "Source blend SHA mismatch"
    assert mesh["production_blend_sha256"] == sha(prod_rel), "Production blend SHA mismatch"
    if parent is not None:
        assert mesh["master_sha256"] == parent["master_sha256"], "Master SHA mismatch vs parent evidence"

    out = {
        "blender/master/STRATOS_PACKAGING_FREEZE_SOURCE.blend": sha(src_rel),
        "blender/production/STRATOS_PACKAGING_FREEZE.blend": sha(prod_rel),
        "tests/validation/packaging_freeze_mesh.json": sha(mesh_rel),
        "tests/validation/packaging_freeze.json": sha(rep_rel),
        "tests/test_packaging_freeze.py": sha("tests/test_packaging_freeze.py"),
    }
    for name in RENDER_NAMES:
        p = f"{ren_dir}/{name}"
        d = sha(p)
        if name != "summary.png":
            assert mesh["renders"].get(name) == d, f"Render hash mismatch: {name}"
        out[f"renders/packaging_freeze/{name}"] = d
    return out


def compare_builds(stage_dir: Path, saved_render_dir: Path):
    """Compare two independent builds on geometry digests and decoded RGB pixels."""
    m_stage = json.loads((stage_dir / "packaging_freeze_mesh.json").read_text(encoding="utf-8"))
    m_saved = load_json("tests/validation/packaging_freeze_mesh.json")
    assert set(m_stage["parts"]) == set(m_saved["parts"]), "Part set mismatch"
    for k in sorted(m_saved["parts"]):
        assert m_stage["parts"][k]["digest"] == m_saved["parts"][k]["digest"], f"Geometry digest mismatch: {k}"
        assert m_stage["parts"][k]["triangles"] == m_saved["parts"][k]["triangles"], f"Tri count mismatch: {k}"
    for name in RENDER_NAMES:
        im1 = Image.open(stage_dir / name).convert("RGB")
        im2 = Image.open(saved_render_dir / name).convert("RGB")
        assert im1.size == im2.size, f"Size mismatch on {name}"
        diff = ImageChops.difference(im1, im2)
        max_d = max(b for _, b in diff.getextrema())
        assert max_d == 0, f"Pixel difference {max_d} on {name}"
    print(f"Matched {len(m_saved['parts'])} part digests and {len(RENDER_NAMES)} RGB PNGs at zero pixel difference.")


if __name__ == "__main__":
    stage = "--stage" in sys.argv
    stage_parents = "--stage-parents" in sys.argv
    if "--write" in sys.argv:
        rep = build_report(stage=stage, stage_parents=stage_parents)
        dest = ROOT / ("builds/packaging_freeze/packaging_freeze.json" if stage else "tests/validation/packaging_freeze.json")
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {dest.relative_to(ROOT)} | curb={rep['mass_ledger']['curb_reconciled']['total_kg']}kg | bump_steer={rep['steering']['max_abs_bump_steer_deg']}deg | ack={rep['steering']['full_lock_ackermann_pct']}%")
    elif "--compare" in sys.argv:
        if stage:
            audit(stage=True, stage_parents=stage_parents)
        compare_builds(ROOT / "builds/packaging_freeze", ROOT / "renders/packaging_freeze")
    else:
        files = audit(stage=stage, stage_parents=stage_parents)
        print(f"Verified packaging_freeze ({len(files)} tracked artifacts).")
