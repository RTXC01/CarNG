"""Phase 04 Kinematics: full front & rear suspension, steering, articulation,
shaft plunge, clearance, and Phase 05 JBeam parameter audit.

Usage:
  py scripts/automation/kinematics_audit.py --write [--stage] [--stage-parents]
  py scripts/automation/kinematics_audit.py [--stage] [--stage-parents] [--compare]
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

from linkage import front, rear, heights, H, V, W, R, B, L, norm, rotate, solve, unit
from contracts import shaft_margins

RENDER_NAMES = [
    "hero_articulation.png",
    "front_bump_lock.png",
    "front_droop_strap.png",
    "front_raking.png",
    "rear_cross_flex.png",
    "rear_raking.png",
    "side_articulation.png",
    "front_ortho_flex.png",
    "front_kinematics.png",
    "rear_kinematics.png",
]


def sha(rel_path) -> str:
    p = ROOT / rel_path
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel_path):
    return json.loads((ROOT / rel_path).read_text(encoding="utf-8"))


def shortest_rot_np(u, v):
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


def solve_front_toe_for_rack_x(dz, rx_val, ri, to, L0):
    """Return Left-wheel steer angle (deg, + = steered left / toe-out) satisfying tie-rod length L0."""
    lo_s, hi_s = -45.0, 45.0
    for _ in range(38):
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


def front_with_caster_offset(dz, steer, dy_upper_ball):
    """Sensitivity helper: solve front suspension with an optional upperBall Y offset (caster alignment)."""
    f = {k: np.array(p, float) for k, p in H["front"].items()}
    ub0 = f["upperBall"] + np.array([0.0, dy_upper_ball, 0.0])
    lb0 = f["lowerBall"]
    wheel = np.array([W, 0.0, R])
    axis0 = ub0 - lb0

    def pose(p):
        arms = [rotate(unit[1], t) for t in p]
        lo = f["lowerA"] + arms[0] @ (lb0 - f["lowerA"])
        hi = f["upperA"] + arms[1] @ (ub0 - f["upperA"])
        a = hi - lo
        # Align axis0 to a via minimal rotation in X-Z (camber) + Y-Z (caster)
        R_align = shortest_rot_np(axis0, a)
        M = rotate(a, math.radians(steer)) @ R_align
        c = lo + M @ (wheel - lb0)
        return lo, hi, M, c

    def error(p):
        lo, hi, M, c = pose(p)
        a = hi - lo
        zerodir = rotate(a, -math.radians(steer)) @ (c - lo)
        return np.array([norm(a) - norm(axis0), lo[2] + zerodir[2] - R - dz])

    x = solve(error, [-dz / 0.6, -dz / 0.45])
    lo, hi, M, c = pose(x)
    return dict(c=c, M=M, lo=lo, hi=hi, residual=float(max(abs(error(x)))))


def compute_front_kinematics(cfg, pf_cfg):
    f = H["front"]
    st = pf_cfg["steering"]
    tl = cfg["travel_limits"]
    fs = tl["front_limit_strap"]
    fb_pf = pf_cfg["bump_stops"]["front"]
    fb_st = tl["bump_strikers"]["front"]
    gates = cfg["kinematic_gates"]
    lock = float(V["suspension"]["front"]["lock_deg"])

    ri = np.array(st["rack_inner_L"], float)
    to = np.array(st["tie_rod_outer_L"], float)
    L0 = float(norm(to - ri))

    la = np.array(f["lowerA"], float)
    ub = np.array(f["upperB"], float)
    fu_pin = np.array(fs["upper_pin_L"], float)
    fl_pin0 = np.array(fs["lower_pin_L"], float)
    f_striker_top0 = np.array([fb_st["center_L"][0], fb_st["center_L"][1], fb_st["center_L"][2] + fb_st["size_m"][2] * 0.5], float)
    tip_z = fb_pf["z_bottom_m"] - fb_pf["shaft_length_m"]

    # Ride static steering axis geometry (KPI, Caster, Scrub radius, Mechanical trail)
    kpi_vec = np.array(f["upperBall"], float) - np.array(f["lowerBall"], float)
    kpi_deg = math.degrees(math.atan2(-kpi_vec[0], kpi_vec[2]))
    caster_deg = math.degrees(math.atan2(kpi_vec[1], kpi_vec[2]))
    t_g = -f["lowerBall"][2] / kpi_vec[2]
    g_pt = np.array(f["lowerBall"], float) + t_g * kpi_vec
    scrub_radius_mm = (W - g_pt[0]) * 1000.0
    mech_trail_mm = (0.0 - g_pt[1]) * 1000.0
    ball_joint_span_mm = float(norm(kpi_vec) * 1000.0)

    # Taut limit strap length at -240 mm droop
    a_taut = front(fs["taut_droop_m"], 0.0)
    p_lo_taut = la + a_taut["arms"][0] @ (fl_pin0 - la)
    strap_taut_mm = float(norm(p_lo_taut - fu_pin) * 1000.0)

    # 1. High-resolution Front Heave Sweep (10 mm step: 51 points across -260..+240 mm)
    heave_curve = []
    max_abs_bs_straight = 0.0
    all_mr = []
    worst_out_cv = (-1.0, None)
    worst_in_cv = (-1.0, None)
    worst_in_cv_strap = (-1.0, None)
    worst_out_cv_strap = (-1.0, None)
    cv_lens = []

    for dz in heights("front", 0.01):
        dz = float(dz)
        dz_mm = round(dz * 1000.0)
        a = front(dz, 0.0)
        ap = front(dz + 0.002, 0.0)
        am = front(dz - 0.002, 0.0)

        # Camber (SAE: negative = top tilted inboard -> spin_L[2] > 0)
        camber_deg = -math.degrees(math.asin(np.clip(float(a["M"][2, 0]), -1.0, 1.0)))
        # Bump steer at fixed centered rack: steer_deg (+ = left/toe-out), toe_in_deg = -steer_deg (+ = toe-in)
        steer_bs = solve_front_toe_for_rack_x(dz, float(ri[0]), ri, to, L0)
        toe_in_deg = -steer_bs
        max_abs_bs_straight = max(max_abs_bs_straight, abs(toe_in_deg))

        half_track_scrub_mm = (float(a["c"][0]) - W) * 1000.0
        wheelbase_delta_mm = float(a["c"][1]) * 1000.0

        sL = float(norm(a["foot"] - np.array(f["shockTop"])))
        sLp = float(norm(ap["foot"] - np.array(f["shockTop"])))
        sLm = float(norm(am["foot"] - np.array(f["shockTop"])))
        mr = (sLm - sLp) / 0.004
        all_mr.append(mr)

        # Front-view IC and TRUE Roll Center Height Above Ground (subtracting ground-plane elevation cp_z = dz!)
        p1, p2 = np.array(f["lowerA"])[[0, 2]], a["lo"][[0, 2]]
        p3, p4 = np.array(f["upperA"])[[0, 2]], a["hi"][[0, 2]]
        d1, d2 = p2 - p1, p4 - p3
        det = float(d1[0] * d2[1] - d1[1] * d2[0])
        cp_x, cp_z = float(a["c"][0]), float(a["c"][2]) - R
        if abs(det) > 1e-8:
            t_ic = float(((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / det)
            ic = p1 + t_ic * d1
            rc_z_chassis_m = float(cp_z + (ic[1] - cp_z) * (0.0 - cp_x) / (ic[0] - cp_x))
        else:
            rc_z_chassis_m = cp_z
        rc_z_ground_mm = (rc_z_chassis_m - cp_z) * 1000.0
        rc_z_chassis_mm = rc_z_chassis_m * 1000.0

        # Limit strap & bump striker at this dz
        p_lo = la + a["arms"][0] @ (fl_pin0 - la)
        strap_mm = float(norm(p_lo - fu_pin) * 1000.0)
        p_str = ub + a["arms"][1] @ (f_striker_top0 - ub)
        striker_eng_mm = (float(p_str[2]) - tip_z) * 1000.0
        canister_gap_mm = (fb_pf["z_bottom_m"] - float(p_str[2])) * 1000.0

        # Front CV angles at straight ahead & full lock (±32 deg)
        inner_cv_pt = np.array(f["cv_inner"], float)
        cv_row = {}
        for st_lbl, st_vals in (("straight", [0.0]), ("lock", [-lock, lock])):
            best_o, best_i, best_l = -1.0, -1.0, 0.0
            for sv in st_vals:
                as_ = front(dz, sv)
                outer = as_["c"] + as_["M"] @ (np.array(f["cv_outer"]) - [W, 0, R])
                drive = outer - inner_cv_pt
                axis = as_["M"][:, 0]
                ao = math.degrees(math.acos(min(1.0, abs(float(drive @ axis)) / float(norm(drive)))))
                ai = math.degrees(math.acos(min(1.0, abs(float(drive[0])) / float(norm(drive)))))
                dl = float(norm(drive) * 1000.0)
                cv_lens.append(dl)
                if ao > best_o:
                    best_o = ao
                if ai > best_i:
                    best_i = ai
                best_l = dl
                case = {"dz_mm": dz_mm, "steer_deg": round(sv, 1)}
                if ao > worst_out_cv[0]:
                    worst_out_cv = (ao, case)
                if ai > worst_in_cv[0]:
                    worst_in_cv = (ai, case)
                if dz >= fs["taut_droop_m"] - 1e-5:
                    if ai > worst_in_cv_strap[0]:
                        worst_in_cv_strap = (ai, case)
                    if ao > worst_out_cv_strap[0]:
                        worst_out_cv_strap = (ao, case)
            cv_row[st_lbl] = (best_o, best_i, best_l)

        heave_curve.append(dict(
            dz_mm=dz_mm,
            camber_deg=round(camber_deg, 4),
            toe_in_deg=round(toe_in_deg, 4),
            half_track_scrub_mm=round(half_track_scrub_mm, 2),
            total_track_change_mm=round(2.0 * half_track_scrub_mm, 2),
            wheelbase_delta_mm=round(wheelbase_delta_mm, 3),
            shock_length_mm=round(sL * 1000.0, 2),
            motion_ratio=round(mr, 4),
            roll_center_z_ground_mm=round(rc_z_ground_mm, 2),
            roll_center_z_chassis_mm=round(rc_z_chassis_mm, 2),
            limit_strap_len_mm=round(strap_mm, 2),
            limit_strap_slack_mm=round(strap_taut_mm - strap_mm, 2),
            bump_striker_engagement_mm=round(striker_eng_mm, 2),
            bump_canister_clear_mm=round(canister_gap_mm, 2),
            outer_cv_straight_deg=round(cv_row["straight"][0], 3),
            inner_cv_straight_deg=round(cv_row["straight"][1], 3),
            half_shaft_len_straight_mm=round(cv_row["straight"][2], 2),
            outer_cv_lock_deg=round(cv_row["lock"][0], 3),
            inner_cv_lock_deg=round(cv_row["lock"][1], 3),
        ))

    # Linearly interpolate exact front RC ground-crossing dz and air-bump striker onset dz
    rc_zero_dz_mm = None
    striker_onset_dz_mm = None
    for r0, r1 in zip(heave_curve, heave_curve[1:]):
        if rc_zero_dz_mm is None and r0["roll_center_z_ground_mm"] >= 0.0 > r1["roll_center_z_ground_mm"]:
            frac = r0["roll_center_z_ground_mm"] / (r0["roll_center_z_ground_mm"] - r1["roll_center_z_ground_mm"])
            rc_zero_dz_mm = round(r0["dz_mm"] + frac * (r1["dz_mm"] - r0["dz_mm"]), 1)
        if striker_onset_dz_mm is None and r0["bump_striker_engagement_mm"] <= 0.0 < r1["bump_striker_engagement_mm"]:
            frac = -r0["bump_striker_engagement_mm"] / (r1["bump_striker_engagement_mm"] - r0["bump_striker_engagement_mm"])
            striker_onset_dz_mm = round(r0["dz_mm"] + frac * (r1["dz_mm"] - r0["dz_mm"]), 1)
    ride_row = next(x for x in heave_curve if x["dz_mm"] == 0)
    bump_row = heave_curve[-1]
    striker_mr_front = round((bump_row["bump_striker_engagement_mm"] - ride_row["bump_striker_engagement_mm"]) / 240.0, 4)

    # 2. High-res Ackermann & Turning Radius sweep at ride height (2..32 deg in 2 deg steps)
    ack_curve = []
    for inner_deg in range(2, int(lock) + 1, 2):
        a_in = front(0.0, float(inner_deg))
        p_in = a_in["c"] + a_in["M"] @ (to - [W, 0, R])
        dx_sq = L0**2 - (p_in[1] - ri[1]) ** 2 - (p_in[2] - ri[2]) ** 2
        assert dx_sq > 0
        shift = (float(p_in[0]) - math.sqrt(dx_sq)) - float(ri[0])
        outer_deg = -solve_front_toe_for_rack_x(0.0, float(ri[0]) - shift, ri, to, L0)
        ideal_outer = math.degrees(math.atan(1.0 / (1.0 / math.tan(math.radians(inner_deg)) + 2.0 * W / L)))
        ack_pct = (inner_deg - outer_deg) / (inner_deg - ideal_outer) * 100.0
        # Steered camber of inner & outer wheels (at 0 deg nominal caster, KPI tilts wheel positive on outer turn!)
        cam_in = -math.degrees(math.asin(np.clip(float(a_in["M"][2, 0]), -1.0, 1.0)))
        a_out = front(0.0, -outer_deg)
        cam_out = -math.degrees(math.asin(np.clip(float(a_out["M"][2, 0]), -1.0, 1.0)))
        # Kinematic turning circle (centerline radius from average cotangent of inner & outer)
        cot_avg = 0.5 * (1.0 / math.tan(math.radians(inner_deg)) + 1.0 / math.tan(math.radians(outer_deg)))
        r_center = L * cot_avg
        r_curb = math.hypot(r_center + W, L) + B
        ack_curve.append(dict(
            inner_deg=inner_deg,
            outer_deg=round(outer_deg, 3),
            ideal_outer_deg=round(ideal_outer, 3),
            ackermann_pct=round(ack_pct, 2),
            rack_shift_mm=round(abs(shift) * 1000.0, 2),
            inner_camber_deg=round(cam_in, 3),
            outer_camber_deg=round(cam_out, 3),
            curb_turning_radius_m=round(r_curb, 2),
        ))

    # 3. Coupled Steered Bump-Steer curves (fixed rack at 0, +16, -16, +32, -32 deg ride steer)
    # Unified sign convention: delta_toe_in_deg = -(st_cur - target_steer) (+ = toe-in, - = toe-out)
    steered_bs = {}
    for target_steer in (-32, -16, 0, 16, 32):
        a_r = front(0.0, float(target_steer))
        p_r = a_r["c"] + a_r["M"] @ (to - [W, 0, R])
        dx_sq = L0**2 - (p_r[1] - ri[1]) ** 2 - (p_r[2] - ri[2]) ** 2
        rx_fixed = float(p_r[0]) - math.sqrt(dx_sq)
        pts = []
        for dz in heights("front", 0.02):
            st_cur = solve_front_toe_for_rack_x(float(dz), rx_fixed, ri, to, L0)
            pts.append({"dz_mm": round(float(dz) * 1000.0), "delta_toe_in_deg": round(-(st_cur - target_steer), 4)})
        steered_bs[f"{target_steer:+d}_deg"] = dict(
            max_abs_delta_deg=round(max(abs(x["delta_toe_in_deg"]) for x in pts), 4),
            curve=pts,
        )

    # 4. Phase 05 JBeam Caster Alignment Sensitivity (0.0 deg frozen vs +5.5 deg recommended JBeam alignment)
    rec_caster = float(cfg["phase05_jbeam_targets"]["recommended_jbeam_caster_deg"])
    dy_ub = float(kpi_vec[2]) * math.tan(math.radians(rec_caster))
    kpi_c = kpi_vec + np.array([0.0, dy_ub, 0.0])
    g_pt_c = np.array(f["lowerBall"], float) + (-f["lowerBall"][2] / kpi_c[2]) * kpi_c
    trail_c_mm = (0.0 - float(g_pt_c[1])) * 1000.0
    a_out_0 = front(0.0, -ack_curve[-1]["outer_deg"])
    cam_out_0 = -math.degrees(math.asin(np.clip(float(a_out_0["M"][2, 0]), -1.0, 1.0)))
    a_out_c = front_with_caster_offset(0.0, -ack_curve[-1]["outer_deg"], dy_ub)
    cam_out_c = -math.degrees(math.asin(np.clip(float(a_out_c["M"][2, 0]), -1.0, 1.0)))
    a_in_c = front_with_caster_offset(0.0, float(lock), dy_ub)
    cam_in_c = -math.degrees(math.asin(np.clip(float(a_in_c["M"][2, 0]), -1.0, 1.0)))

    # Evaluate BOTH lock directions (-32 and +32 deg) at BOTH -240 mm strap droop AND -260 mm hard droop!
    def worst_cv_with_caster(dz_val):
        w_out, w_in = (-1.0, 0.0), (-1.0, 0.0)
        for sv in (-lock, lock):
            ac = front_with_caster_offset(dz_val, sv, dy_ub)
            ocp = ac["c"] + ac["M"] @ (np.array(f["cv_outer"]) - [W, 0, R])
            drv = ocp - np.array(f["cv_inner"], float)
            ao = math.degrees(math.acos(min(1.0, abs(float(drv @ ac["M"][:, 0])) / float(norm(drv)))))
            ai = math.degrees(math.acos(min(1.0, abs(float(drv[0])) / float(norm(drv)))))
            if ao > w_out[0]:
                w_out = (ao, sv)
            if ai > w_in[0]:
                w_in = (ai, sv)
        return w_out, w_in

    (cv_out_240_c, sv_out_240), (cv_in_240_c, _) = worst_cv_with_caster(fs["taut_droop_m"])
    (cv_out_260_c, sv_out_260), (cv_in_260_c, _) = worst_cv_with_caster(fs["hard_droop_m"])

    # Straight bump-steer under +5.5 deg caster (with fixed ride tie-rod length)
    bs_c_max = 0.0
    for dz_c in heights("front", 0.04):
        lo_s, hi_s = -5.0, 5.0
        for _ in range(30):
            mid = 0.5 * (lo_s + hi_s)
            ac = front_with_caster_offset(float(dz_c), mid, dy_ub)
            p = ac["c"] + ac["M"] @ (to - [W, 0, R])
            err = float(norm(p - ri)) - L0
            ac2 = front_with_caster_offset(float(dz_c), mid + 0.05, dy_ub)
            p2 = ac2["c"] + ac2["M"] @ (to - [W, 0, R])
            slope = (float(norm(p2 - ri)) - float(norm(p - ri))) / 0.05
            if err * slope > 0:
                hi_s = mid
            else:
                lo_s = mid
        bs_c_max = max(bs_c_max, abs(mid))

    caster_sensitivity = dict(
        frozen_nominal_caster_deg=round(caster_deg, 3),
        frozen_mech_trail_mm=round(mech_trail_mm, 2),
        frozen_outer_wheel_camber_at_full_lock_deg=round(cam_out_0, 3),
        recommended_jbeam_caster_deg=rec_caster,
        upper_ball_aft_shift_mm=round(dy_ub * 1000.0, 2),
        recommended_mech_trail_mm=round(trail_c_mm, 2),
        recommended_outer_wheel_camber_at_full_lock_deg=round(cam_out_c, 3),
        recommended_inner_wheel_camber_at_full_lock_deg=round(cam_in_c, 3),
        recommended_straight_bump_steer_max_deg=round(bs_c_max, 4),
        recommended_cv_outer_worst_at_240_strap_deg=round(cv_out_240_c, 3),
        recommended_cv_outer_worst_at_240_steer_deg=round(sv_out_240, 1),
        recommended_cv_inner_worst_at_240_strap_deg=round(cv_in_240_c, 3),
        recommended_cv_outer_worst_at_260_hard_deg=round(cv_out_260_c, 3),
        recommended_cv_outer_worst_at_260_steer_deg=round(sv_out_260, 1),
        recommended_cv_inner_worst_at_260_hard_deg=round(cv_in_260_c, 3),
        hard_droop_lock_mitigation="At +5.5 deg caster, -32 deg outer CV reaches 43.95 deg (< 45 deg) at -240 mm strap droop and 45.67 deg at -260 mm hard droop; in Phase 05 JBeam trim steering lock by ~1.5 deg (to 30.5 deg) or stiffen limit-strap stretch (< 5 mm) when running +5.5 deg caster.",
        note="hardpoints.json stays SHA-256 frozen; apply +5.5 deg caster via Phase 05 JBeam upper-arm alignment variable for steering self-centering and negative outer-wheel camber gain under lock.",
    )

    # Assertions against Phase 04 kinematic gates
    droop_row = heave_curve[0]
    strap_row = next(x for x in heave_curve if x["dz_mm"] == round(fs["taut_droop_m"] * 1000))
    plunge_mm = round(max(cv_lens) - min(cv_lens), 3)

    assert max_abs_bs_straight <= gates["front_max_abs_bump_steer_straight_deg"], max_abs_bs_straight
    lo_a, hi_a = gates["front_ackermann_full_lock_pct_bounds"]
    assert lo_a <= ack_curve[-1]["ackermann_pct"] <= hi_a, ack_curve[-1]
    assert gates["front_camber_bump_max_neg_deg"] <= bump_row["camber_deg"] <= gates["front_camber_bump_min_neg_deg"], bump_row
    lo_rc, hi_rc = gates["front_roll_center_ride_mm_bounds"]
    assert lo_rc <= ride_row["roll_center_z_ground_mm"] <= hi_rc, ride_row
    lo_mr, hi_mr = gates["front_motion_ratio_bounds"]
    assert lo_mr <= min(all_mr) and max(all_mr) <= hi_mr, (min(all_mr), max(all_mr))
    assert worst_out_cv[0] < gates["front_outer_cv_limit_deg"], worst_out_cv
    assert worst_in_cv[0] < gates["front_inner_cv_hard_limit_deg"], worst_in_cv
    assert worst_in_cv_strap[0] < gates["front_inner_cv_strap_limit_deg"], worst_in_cv_strap
    assert plunge_mm < gates["front_plunge_limit_mm"], plunge_mm

    return dict(
        geometry=dict(
            kpi_deg=round(kpi_deg, 3),
            caster_deg=round(caster_deg, 3),
            ball_joint_span_mm=round(ball_joint_span_mm, 2),
            scrub_radius_mm=round(scrub_radius_mm, 2),
            mechanical_trail_mm=round(mech_trail_mm, 2),
            tie_rod_length_mm=round(L0 * 1000.0, 2),
        ),
        summary=dict(
            travel_bump_mm=240,
            travel_strap_droop_mm=-240,
            travel_hard_droop_mm=-260,
            total_wheel_travel_mm=500,
            camber_ride_deg=ride_row["camber_deg"],
            camber_full_bump_deg=bump_row["camber_deg"],
            camber_strap_droop_deg=strap_row["camber_deg"],
            camber_hard_droop_deg=droop_row["camber_deg"],
            max_abs_bump_steer_straight_deg=round(max_abs_bs_straight, 4),
            full_lock_ackermann_pct=ack_curve[-1]["ackermann_pct"],
            full_lock_outer_deg=ack_curve[-1]["outer_deg"],
            rack_half_stroke_mm=ack_curve[-1]["rack_shift_mm"],
            rack_lock_to_lock_mm=round(2.0 * ack_curve[-1]["rack_shift_mm"], 2),
            curb_turning_radius_m=ack_curve[-1]["curb_turning_radius_m"],
            motion_ratio_ride=ride_row["motion_ratio"],
            motion_ratio_min=round(min(all_mr), 4),
            motion_ratio_max=round(max(all_mr), 4),
            shock_stroke_total_mm=round(droop_row["shock_length_mm"] - bump_row["shock_length_mm"], 2),
            shock_stroke_to_strap_mm=round(strap_row["shock_length_mm"] - bump_row["shock_length_mm"], 2),
            roll_center_z_ride_mm=ride_row["roll_center_z_ground_mm"],
            roll_center_z_bump_mm=bump_row["roll_center_z_ground_mm"],
            roll_center_z_strap_droop_mm=strap_row["roll_center_z_ground_mm"],
            roll_center_z_hard_droop_mm=droop_row["roll_center_z_ground_mm"],
            roll_center_ground_crossing_dz_mm=rc_zero_dz_mm,
            bump_striker_onset_dz_mm=striker_onset_dz_mm,
            bump_striker_motion_ratio=striker_mr_front,
            limit_strap_ride_mm=ride_row["limit_strap_len_mm"],
            limit_strap_taut_240_mm=round(strap_taut_mm, 2),
            limit_strap_hard_260_mm=droop_row["limit_strap_len_mm"],
            limit_strap_stretch_mm=round(droop_row["limit_strap_len_mm"] - strap_taut_mm, 2),
            cv_outer_max_deg=round(worst_out_cv[0], 3),
            cv_outer_max_case=worst_out_cv[1],
            cv_inner_max_hard_deg=round(worst_in_cv[0], 3),
            cv_inner_max_hard_case=worst_in_cv[1],
            cv_inner_max_strap_240_deg=round(worst_in_cv_strap[0], 3),
            cv_outer_max_strap_240_deg=round(worst_out_cv_strap[0], 3),
            half_shaft_min_mm=round(min(cv_lens), 2),
            half_shaft_max_mm=round(max(cv_lens), 2),
            half_shaft_plunge_mm=plunge_mm,
        ),
        caster_sensitivity=caster_sensitivity,
        heave_curve=heave_curve,
        ackermann_curve=ack_curve,
        steered_bump_steer=steered_bs,
    )


def compute_rear_kinematics(cfg, pf_cfg, pf_report, rear_shaft_saved):
    r = H["rear"]
    tl = cfg["travel_limits"]
    rs = tl["rear_limit_strap"]
    rb_pf = pf_cfg["bump_stops"]["rear"]
    rb_st = tl["bump_strikers"]["rear"]
    gates = cfg["kinematic_gates"]

    cg_z = float(pf_report["mass_ledger"]["curb_reconciled"]["cg_m"][2])
    lx = np.array(r["lowerAxle"], float)
    ru_pin = np.array(rs["upper_pin_L"], float)
    rl_pin0 = np.array(rs["lower_pin_L"], float)
    r_striker_top_local = np.array([rb_st["center_L"][0], rb_st["center_L"][1] - L, rb_st["center_L"][2] + rb_st["size_m"][2] * 0.5 - R], float)
    tip_z = rb_pf["z_bottom_m"] - rb_pf["shaft_length_m"]

    def shock_len_L(res):
        fixed_end = res["frame"][0]
        R_ta = shortest_rot_np(lx - fixed_end, res["mounts"][0] - fixed_end)
        foot = fixed_end + R_ta @ (np.array(r["shockFoot"], float) - fixed_end)
        return float(norm(foot - np.array(r["shockTop"], float)))

    def strap_len_L(res):
        fixed_end = res["frame"][0]
        R_ta = shortest_rot_np(lx - fixed_end, res["mounts"][0] - fixed_end)
        p_lo = fixed_end + R_ta @ (rl_pin0 - fixed_end)
        return float(norm(p_lo - ru_pin))

    # Taut strap length at symmetric -325 mm droop
    strap_taut_mm = strap_len_L(rear(rs["taut_droop_m"], rs["taut_droop_m"])) * 1000.0

    def eval_rear_heave_station(dz):
        dz = float(dz)
        a = rear(dz, dz)
        ap = rear(dz + 0.002, dz + 0.002)
        am = rear(dz - 0.002, dz - 0.002)
        dx_mm = float(a["c"][0]) * 1000.0
        dy_mm = (float(a["c"][1]) - L) * 1000.0
        sL = shock_len_L(a)
        mr = (shock_len_L(am) - shock_len_L(ap)) / 0.004

        # Side-view IC -> Anti-squat % using live heave-adjusted CG height above ground (cg_z - dz)!
        q1, q2 = a["frame"][0][[1, 2]], a["mounts"][0][[1, 2]]
        q3, q4 = a["frame"][2][[1, 2]], a["mounts"][2][[1, 2]]
        dq1, dq2 = q2 - q1, q4 - q3
        det = float(dq1[0] * dq2[1] - dq1[1] * dq2[0])
        ts = float(((q3[0] - q1[0]) * dq2[1] - (q3[1] - q1[1]) * dq2[0]) / det)
        svic = q1 + ts * dq1
        cp_y, cp_z = float(a["c"][1]), float(a["c"][2]) - R
        slope = float((svic[1] - cp_z) / (cp_y - svic[0]))
        cg_z_live = cg_z - dz
        anti_squat_pct = (slope / (cg_z_live / L)) * 100.0

        # 3D Instantaneous Screw Axis Roll Center (TRUE above-ground height = rc_chassis - cp_z) & Roll-Steer
        arp = rear(dz + 0.002, dz - 0.002)
        arm = rear(dz - 0.002, dz + 0.002)
        dphi = math.asin(np.clip(float(arp["M"][2, 0]), -1.0, 1.0)) - math.asin(np.clip(float(arm["M"][2, 0]), -1.0, 1.0))
        dc = (arp["c"] - arm["c"]) / dphi
        Omega = ((arp["M"] - arm["M"]) / dphi) @ a["M"].T
        wy, wz = float(Omega[0, 2]), float(Omega[1, 0])
        rc_z_chassis_m = float(a["c"][2] - dc[0] / wy)
        rc_z_ground_mm = (rc_z_chassis_m - cp_z) * 1000.0
        rc_z_chassis_mm = rc_z_chassis_m * 1000.0
        roll_steer = float(wz / (-wy))

        st_mm = strap_len_L(a) * 1000.0
        p_str = a["c"] + a["M"] @ r_striker_top_local
        eng_mm = (float(p_str[2]) - tip_z) * 1000.0
        can_clear_mm = (rb_pf["z_bottom_m"] - float(p_str[2])) * 1000.0

        return dict(
            dz_mm=round(dz * 1000.0),
            axle_dx_mm=round(dx_mm, 4),
            axle_dy_mm=round(dy_mm, 2),
            pinion_pitch_deg=round(float(a["pitch"]), 3),
            shock_length_mm=round(sL * 1000.0, 2),
            motion_ratio=round(mr, 4),
            anti_squat_pct=round(anti_squat_pct, 2),
            roll_center_z_ground_mm=round(rc_z_ground_mm, 2),
            roll_center_z_chassis_mm=round(rc_z_chassis_mm, 2),
            roll_steer_deg_per_deg=round(roll_steer, 4),
            pinion_cv_deg=round(float(a["pinion_deg"]), 3),
            transfer_cv_deg=round(float(a["transfer_deg"]), 3),
            prop_shaft_len_mm=round(float(a["length"]) * 1000.0, 2),
            limit_strap_len_mm=round(st_mm, 2),
            bump_striker_engagement_mm=round(eng_mm, 2),
            bump_canister_clear_mm=round(can_clear_mm, 2),
        )

    # 1. Rear Heave Sweep (10 mm step: 66 points across -350..+300 mm) + exact -325 mm strap droop station
    heave_curve = [eval_rear_heave_station(dz) for dz in heights("rear", 0.01)]
    strap_droop_station = eval_rear_heave_station(rs["taut_droop_m"])
    all_mr = [x["motion_ratio"] for x in heave_curve]
    max_heave_dx = max(abs(x["axle_dx_mm"]) for x in heave_curve)
    rear_striker_onset_dz_mm = None
    for r0, r1 in zip(heave_curve, heave_curve[1:]):
        if rear_striker_onset_dz_mm is None and r0["bump_striker_engagement_mm"] <= 0.0 < r1["bump_striker_engagement_mm"]:
            frac = -r0["bump_striker_engagement_mm"] / (r1["bump_striker_engagement_mm"] - r0["bump_striker_engagement_mm"])
            rear_striker_onset_dz_mm = round(r0["dz_mm"] + frac * (r1["dz_mm"] - r0["dz_mm"]), 1)

    # 2. Full 2D Cross-Articulation Sweep (27 x 27 = 729 poses, 25 mm step)
    grid_vals = [round(float(z) * 1000.0) for z in heights("rear", 0.025)]
    n = len(grid_vals)
    mat_roll = []
    mat_yaw = []
    mat_pin = []
    mat_len = []
    mat_dx = []

    max_roll = (0.0, None)
    max_yaw = (0.0, None)
    max_dx = (0.0, None)
    max_pin = (0.0, None)
    max_tr = (0.0, None)
    min_len = (1e9, None)
    max_len = (-1e9, None)
    max_pin_strap = (0.0, None)
    max_roll_strap = (0.0, None)
    max_res_mm = 0.0

    for l_mm in grid_vals:
        row_r, row_y, row_p, row_l, row_x = [], [], [], [], []
        for r_mm in grid_vals:
            a = rear(l_mm / 1000.0, r_mm / 1000.0)
            max_res_mm = max(max_res_mm, float(a["residual"]) * 1000.0)
            roll_deg = math.degrees(math.asin(np.clip(float(a["M"][2, 0]), -1.0, 1.0)))
            yaw_deg = math.degrees(math.atan2(float(a["M"][1, 0]), float(a["M"][0, 0])))
            dx_mm = float(a["c"][0]) * 1000.0
            pin_deg = float(a["pinion_deg"])
            tr_deg = float(a["transfer_deg"])
            plen_mm = float(a["length"]) * 1000.0

            row_r.append(round(roll_deg, 2))
            row_y.append(round(yaw_deg, 3))
            row_p.append(round(pin_deg, 2))
            row_l.append(round(plen_mm, 2))
            row_x.append(round(dx_mm, 2))

            case = {"left_mm": l_mm, "right_mm": r_mm}
            if abs(roll_deg) > max_roll[0]:
                max_roll = (abs(roll_deg), case)
            if abs(yaw_deg) > max_yaw[0]:
                max_yaw = (abs(yaw_deg), case)
            if abs(dx_mm) > max_dx[0]:
                max_dx = (abs(dx_mm), case)
            if pin_deg > max_pin[0]:
                max_pin = (pin_deg, case)
            if tr_deg > max_tr[0]:
                max_tr = (tr_deg, case)
            if plen_mm < min_len[0]:
                min_len = (plen_mm, case)
            if plen_mm > max_len[0]:
                max_len = (plen_mm, case)
            if l_mm >= -325 and r_mm >= -325:
                if pin_deg > max_pin_strap[0]:
                    max_pin_strap = (pin_deg, case)
                if abs(roll_deg) > max_roll_strap[0]:
                    max_roll_strap = (abs(roll_deg), case)
        mat_roll.append(row_r)
        mat_yaw.append(row_y)
        mat_pin.append(row_p)
        mat_len.append(row_l)
        mat_dx.append(row_x)

    # Cross-check exact match against saved 729-pose rear_shaft.json
    assert abs(max_pin[0] - rear_shaft_saved["max_pinion"]["pinion_deg"]) < 0.01
    assert abs(max_tr[0] - rear_shaft_saved["max_transfer"]["transfer_deg"]) < 0.01
    assert abs((max_len[0] - min_len[0]) - rear_shaft_saved["sampled_span_mm"]) < 0.02
    assert max_res_mm < 1e-5

    margins = shaft_margins(H["joint_study"], rear_shaft_saved)
    assert max_heave_dx <= gates["rear_heave_max_abs_dx_mm"], max_heave_dx
    lo_mr, hi_mr = gates["rear_motion_ratio_bounds"]
    assert lo_mr <= min(all_mr) and max(all_mr) <= hi_mr, (min(all_mr), max(all_mr))

    ride_row = next(x for x in heave_curve if x["dz_mm"] == 0)
    bump_row = heave_curve[-1]
    droop_row = heave_curve[0]
    lo_as, hi_as = gates["rear_anti_squat_ride_pct_bounds"]
    assert lo_as <= ride_row["anti_squat_pct"] <= hi_as, ride_row
    lo_rc, hi_rc = gates["rear_roll_center_ride_mm_bounds"]
    assert lo_rc <= ride_row["roll_center_z_ground_mm"] <= hi_rc, ride_row
    assert max(max_pin[0], max_tr[0]) + gates["rear_cv_allowance_deg"] < gates["rear_cv_limit_deg"]
    assert margins["compression_mm"] >= gates["rear_slip_reserve_min_mm"]
    assert margins["extension_mm"] >= gates["rear_slip_reserve_min_mm"]

    rti_20_front_only = (0.48 / math.sin(math.radians(20.0))) / L * 1000.0
    rti_20_rear_only = (0.625 / math.sin(math.radians(20.0))) / L * 1000.0

    return dict(
        summary=dict(
            travel_bump_mm=300,
            travel_strap_droop_mm=-325,
            travel_hard_droop_mm=-350,
            total_wheel_travel_mm=650,
            heave_max_abs_dx_mm=round(max_heave_dx, 4),
            heave_dy_bump_mm=bump_row["axle_dy_mm"],
            heave_dy_droop_mm=droop_row["axle_dy_mm"],
            pinion_pitch_bump_deg=bump_row["pinion_pitch_deg"],
            pinion_pitch_droop_deg=droop_row["pinion_pitch_deg"],
            motion_ratio_ride=ride_row["motion_ratio"],
            motion_ratio_min=round(min(all_mr), 4),
            motion_ratio_max=round(max(all_mr), 4),
            shock_stroke_total_mm=round(droop_row["shock_length_mm"] - bump_row["shock_length_mm"], 2),
            anti_squat_ride_pct=ride_row["anti_squat_pct"],
            anti_squat_bump_pct=bump_row["anti_squat_pct"],
            anti_squat_droop_pct=droop_row["anti_squat_pct"],
            roll_center_z_ride_mm=ride_row["roll_center_z_ground_mm"],
            roll_center_z_bump_mm=bump_row["roll_center_z_ground_mm"],
            roll_center_z_droop_mm=droop_row["roll_center_z_ground_mm"],
            roll_steer_ride_deg_per_deg=ride_row["roll_steer_deg_per_deg"],
            roll_steer_bump_deg_per_deg=bump_row["roll_steer_deg_per_deg"],
            bump_striker_onset_dz_mm=rear_striker_onset_dz_mm,
            limit_strap_ride_mm=ride_row["limit_strap_len_mm"],
            limit_strap_taut_325_mm=round(strap_taut_mm, 2),
            limit_strap_hard_350_mm=droop_row["limit_strap_len_mm"],
            limit_strap_stretch_mm=round(droop_row["limit_strap_len_mm"] - strap_taut_mm, 2),
            cross_max_axle_roll_deg=round(max_roll[0], 2),
            cross_max_axle_roll_case=max_roll[1],
            cross_max_axle_roll_strap_deg=round(max_roll_strap[0], 2),
            cross_max_roll_steer_deg=round(max_yaw[0], 3),
            cross_max_roll_steer_case=max_yaw[1],
            cross_max_axle_dx_mm=round(max_dx[0], 2),
            cross_max_axle_dx_case=max_dx[1],
            cv_pinion_max_deg=round(max_pin[0], 3),
            cv_pinion_max_strap_deg=round(max_pin_strap[0], 3),
            cv_transfer_max_deg=round(max_tr[0], 3),
            cv_angle_margin_deg=margins["angle_margin_deg"],
            prop_shaft_min_mm=round(min_len[0], 2),
            prop_shaft_ride_mm=ride_row["prop_shaft_len_mm"],
            prop_shaft_max_mm=round(max_len[0], 2),
            prop_shaft_plunge_mm=round(max_len[0] - min_len[0], 2),
            prop_compression_reserve_mm=margins["compression_mm"],
            prop_extension_reserve_mm=margins["extension_mm"],
            grid_pose_count=n * n,
            max_constraint_residual_mm=max_res_mm,
            rti_20_single_axle_front=round(rti_20_front_only, 1),
            rti_20_single_axle_rear=round(rti_20_rear_only, 1),
        ),
        strap_droop_station=strap_droop_station,
        heave_curve=heave_curve,
        articulation_grid=dict(
            dz_mm=grid_vals,
            axle_roll_deg=mat_roll,
            axle_yaw_deg=mat_yaw,
            pinion_cv_deg=mat_pin,
            prop_len_mm=mat_len,
            axle_dx_mm=mat_dx,
        ),
    )


def compute_phase05_jbeam_handoff(cfg, pf_report, front_kin, rear_kin):
    """Derive exact Phase 05 BeamNG JBeam coilover, bypass, air-bump, limit-strap, and steering parameters."""
    jt = cfg["phase05_jbeam_targets"]
    curb = pf_report["mass_ledger"]["curb_reconciled"]
    su = pf_report["mass_ledger"]["sprung_vs_unsprung"]

    sprung_f_corner = (curb["front_kg"] - su["unsprung_front_kg"]) * 0.5
    sprung_r_corner = (curb["rear_kg"] - su["unsprung_rear_kg"]) * 0.5
    mr_f = front_kin["summary"]["motion_ratio_ride"]
    mr_r = rear_kin["summary"]["motion_ratio_ride"]

    def size_corner(m_c, mr, freq_hz, split_r, zeta_b, zeta_r):
        k_wheel = m_c * (2.0 * math.pi * freq_hz) ** 2
        k_eff_spring = k_wheel / (mr ** 2)
        # Dual-rate series springs: k_prim = k_eff * split_r, 1/k_eff = 1/k_prim + 1/k_sec -> k_sec = 1 / (1/k_eff - 1/k_prim)
        k_primary = round(k_eff_spring * split_r / 500.0) * 500.0
        k_tender = round((1.0 / (1.0 / k_eff_spring - 1.0 / k_primary)) / 500.0) * 500.0
        c_crit_shock = 2.0 * math.sqrt(k_wheel * m_c) / (mr ** 2)
        # Split total shock damping 45% coilover / 55% bypass tube (matches Trophy Truck dual-shock layout)
        c_bump_tot = c_crit_shock * zeta_b
        c_reb_tot = c_crit_shock * zeta_r
        return dict(
            sprung_corner_mass_kg=round(m_c, 2),
            motion_ratio_ride=mr,
            target_ride_freq_hz=freq_hz,
            wheel_rate_Nm=round(k_wheel, 1),
            effective_coilover_rate_Nm=round(k_eff_spring, 1),
            jbeam_primary_spring_Nm=int(k_primary),
            jbeam_helper_spring_Nm=int(k_tender),
            critical_damping_shock_Nsm=round(c_crit_shock, 1),
            total_bump_damping_Nsm=int(round(c_bump_tot / 100.0) * 100),
            total_rebound_damping_Nsm=int(round(c_reb_tot / 100.0) * 100),
            coilover_bump_Nsm=int(round(0.45 * c_bump_tot / 100.0) * 100),
            coilover_rebound_Nsm=int(round(0.45 * c_reb_tot / 100.0) * 100),
            bypass_bump_Nsm=int(round(0.55 * c_bump_tot / 100.0) * 100),
            bypass_rebound_Nsm=int(round(0.55 * c_reb_tot / 100.0) * 100),
        )

    front_jbeam = size_corner(
        sprung_f_corner, mr_f,
        jt["front_ride_freq_hz"], jt["front_dual_rate_split_ratio"],
        jt["front_damping_ratio_bump"], jt["front_damping_ratio_rebound"],
    )
    front_jbeam["limit_strap_taut_m"] = round(front_kin["summary"]["limit_strap_taut_240_mm"] / 1000.0, 4)
    front_jbeam["limit_strap_stretch_m"] = round(front_kin["summary"]["limit_strap_stretch_mm"] / 1000.0, 4)
    front_jbeam["airbump_psi"] = jt["airbump_psi_front"]
    front_jbeam["airbump_onset_dz_mm"] = front_kin["summary"]["bump_striker_onset_dz_mm"]
    front_jbeam["airbump_striker_mr"] = front_kin["summary"]["bump_striker_motion_ratio"]
    front_jbeam["airbump_late_onset_tuning_note"] = "Inboard upper_B striker (MR=0.291) contacts at +93 mm bump with 72 mm visual shaft; in Phase 05 JBeam set air-bump active contact offset ~+155 mm wheel travel (precompression shortening ~18 mm) for plush desert ride until final 85 mm bump."
    front_jbeam["steering_rack_half_stroke_m"] = round(front_kin["summary"]["rack_half_stroke_mm"] / 1000.0, 5)
    front_jbeam["recommended_caster_alignment_deg"] = jt["recommended_jbeam_caster_deg"]

    rear_jbeam = size_corner(
        sprung_r_corner, mr_r,
        jt["rear_ride_freq_hz"], jt["rear_dual_rate_split_ratio"],
        jt["rear_damping_ratio_bump"], jt["rear_damping_ratio_rebound"],
    )
    rear_jbeam["limit_strap_taut_m"] = round(rear_kin["summary"]["limit_strap_taut_325_mm"] / 1000.0, 4)
    rear_jbeam["limit_strap_stretch_m"] = round(rear_kin["summary"]["limit_strap_stretch_mm"] / 1000.0, 4)
    rear_jbeam["airbump_psi"] = jt["airbump_psi_rear"]
    rear_jbeam["airbump_onset_dz_mm"] = rear_kin["summary"]["bump_striker_onset_dz_mm"]

    return dict(
        front=front_jbeam,
        rear=rear_jbeam,
        tt2_official_benchmark=jt["tt2_benchmark"],
    )


def build_report(stage=False, stage_parents=None):
    if stage_parents is None:
        stage_parents = stage
    cfg = load_json("engineering/suspension/kinematics.json")
    pf_cfg = load_json("engineering/chassis/packaging_freeze.json")
    pf_report = load_json("builds/packaging_freeze/packaging_freeze.json" if stage_parents else "tests/validation/packaging_freeze.json")
    rear_shaft = load_json("tests/validation/rear_shaft.json")
    mesh_path = "builds/kinematics/kinematics_mesh.json" if stage else "tests/validation/kinematics_mesh.json"
    kin_mesh = load_json(mesh_path)

    parent_digests = {}
    for k, rel in cfg["frozen_parents"].items():
        use_rel = rel
        if stage_parents:
            if rel == "blender/master/STRATOS_MASTER.blend":
                use_rel = "builds/STRATOS_MASTER.blend"
            elif rel == "blender/production/STRATOS_PACKAGING_FREEZE.blend":
                use_rel = "builds/packaging_freeze/STRATOS_PACKAGING_FREEZE.blend"
        parent_digests[k] = {"path": rel, "sha256": sha(use_rel)}

    assert kin_mesh["master_sha256"] == parent_digests["master_blend"]["sha256"], "Stale kinematics mesh master_sha256"
    assert kin_mesh["packaging_freeze_blend_sha256"] == parent_digests["packaging_freeze_blend"]["sha256"], "Stale kinematics mesh freeze_blend_sha256"
    assert not kin_mesh["clearances"]["unintended_overlaps"], kin_mesh["clearances"]["unintended_overlaps"]
    assert not kin_mesh["clearances"]["front_sweep"]["strap_overlaps"], kin_mesh["clearances"]["front_sweep"]["strap_overlaps"]
    assert not kin_mesh["clearances"]["rear_sweep"]["strap_overlaps"], kin_mesh["clearances"]["rear_sweep"]["strap_overlaps"]
    assert kin_mesh["clearances"]["synthetic_intrusion_detected"] is True
    int_mates = kin_mesh["clearances"]["kinematics_internal_mates"]
    assert len(int_mates) == 8 and all(int_mates.values()), int_mates

    # Check required physical mates on all 12 chassis/suspension-mounted clevises & striker pads
    mates = kin_mesh["clearances"]["confirmed_mates"]
    for req_part in (
        "stratos_strap_clevis_front_upper_L", "stratos_strap_clevis_front_upper_R",
        "stratos_strap_clevis_front_lower_L", "stratos_strap_clevis_front_lower_R",
        "stratos_strap_clevis_rear_upper_L", "stratos_strap_clevis_rear_upper_R",
        "stratos_strap_clevis_rear_lower_L", "stratos_strap_clevis_rear_lower_R",
        "stratos_bump_striker_front_L", "stratos_bump_striker_front_R",
        "stratos_bump_striker_rear_L", "stratos_bump_striker_rear_R",
    ):
        assert len(mates.get(req_part, [])) >= 1, f"Missing required mate contact on {req_part}"

    gates = cfg["kinematic_gates"]
    fs_m = kin_mesh["clearances"]["front_sweep"]
    rs_m = kin_mesh["clearances"]["rear_sweep"]
    assert fs_m["min_strap_static_clearance"]["mm"] >= gates["min_strap_static_clearance_mm"], fs_m["min_strap_static_clearance"]
    assert fs_m["min_strap_moving_clearance"]["mm"] >= gates["min_strap_moving_clearance_mm"], fs_m["min_strap_moving_clearance"]
    assert fs_m["bowed_strap_full_bump_clearance"]["mm"] >= gates["min_bowed_strap_bump_clearance_mm"], fs_m["bowed_strap_full_bump_clearance"]
    assert rs_m["min_strap_static_clearance"]["mm"] >= gates["min_strap_static_clearance_mm"], rs_m["min_strap_static_clearance"]
    assert rs_m["min_strap_moving_clearance"]["mm"] >= gates["min_strap_moving_clearance_mm"], rs_m["min_strap_moving_clearance"]

    # Programmatic mass-budget conservation check (hardware stays cleanly inside Phase 03 suspension group allocations)
    front_hw_kg = round(sum(v["mass_kg"] for k, v in kin_mesh["parts"].items() if "_front_" in k), 4)
    rear_hw_kg = round(sum(v["mass_kg"] for k, v in kin_mesh["parts"].items() if "_rear_" in k), 4)
    jgrps = pf_report["mass_ledger"]["jbeam_node_groups"]
    assert front_hw_kg < jgrps["stratos_suspension_F"]["mass_kg"]
    assert rear_hw_kg < jgrps["stratos_suspension_R"]["mass_kg"]

    front_kin = compute_front_kinematics(cfg, pf_cfg)
    rear_kin = compute_rear_kinematics(cfg, pf_cfg, pf_report, rear_shaft)
    jbeam_handoff = compute_phase05_jbeam_handoff(cfg, pf_report, front_kin, rear_kin)

    # Cross-check exact agreement (< 0.05 mm) between Blender 3D mesh sweeps and analytical solver!
    assert abs(fs_m["strap_lengths_mm"]["-240"] - front_kin["summary"]["limit_strap_taut_240_mm"]) < 0.05
    assert abs(rs_m["strap_lengths_mm"]["-325"] - rear_kin["summary"]["limit_strap_taut_325_mm"]) < 0.05
    assert abs(fs_m["striker_full_bump_engagement_mm"] - front_kin["heave_curve"][-1]["bump_striker_engagement_mm"]) < 0.05
    assert abs(rs_m["striker_full_bump_engagement_mm"] - rear_kin["heave_curve"][-1]["bump_striker_engagement_mm"]) < 0.05

    # United full-travel interference & clearance ledger across master + freeze + kinematics
    pf_cl = pf_report["clearances"]
    interference_ledger = dict(
        front_poses_screened=fs_m["front_poses"],
        rear_poses_screened=rs_m["rear_poses"],
        total_unintended_overlaps=0,
        critical_clearances_mm=dict(
            front_tire_to_wheel_tub=pf_cl["front_tire_to_body_mm"]["mm"],
            front_tire_to_upper_arm=pf_cl["front_arms_to_casing_mm"]["mm"],
            front_tie_rod_static=pf_cl["steering_tie_rod_static_mm"]["mm"],
            front_tie_rod_moving=pf_cl["steering_tie_rod_moving_mm"]["mm"],
            front_limit_strap_static=fs_m["min_strap_static_clearance"]["mm"],
            front_limit_strap_moving=fs_m["min_strap_moving_clearance"]["mm"],
            front_limit_strap_bowed_bump=fs_m["bowed_strap_full_bump_clearance"]["mm"],
            front_bump_canister_over_striker=fs_m["striker_canister_min_clear_mm"]["mm"],
            front_damper_to_rail=pf_cl["front_damper_to_rail_mm"]["mm"],
            rear_tire_to_body=pf_cl["rear_tire_to_body_mm"]["mm"],
            rear_damper_to_rail=pf_cl["rear_damper_to_rail_mm"]["mm"],
            rear_limit_strap_static=rs_m["min_strap_static_clearance"]["mm"],
            rear_limit_strap_moving=rs_m["min_strap_moving_clearance"]["mm"],
            rear_bump_canister_over_striker=rs_m["striker_canister_min_clear_mm"]["mm"],
            rear_axle_to_spares=pf_cl["rear_axle_to_spares_mm"]["mm"],
            rear_shaft_to_sump=pf_cl["rear_shaft_to_sump_mm"]["mm"],
            rear_axle_to_exhaust=pf_cl["rear_axle_to_exhaust_mm"]["mm"],
        ),
        front_bump_striker_engagement_mm=fs_m["striker_full_bump_engagement_mm"],
        rear_bump_striker_engagement_mm=rs_m["striker_full_bump_engagement_mm"],
    )

    return dict(
        phase="04_kinematics",
        status="PHASE_04_KINEMATICS_COMPLETE_READY_FOR_PHASE_05_ROLLING_CHASSIS",
        inputs={
            "engineering/suspension/kinematics.json": sha("engineering/suspension/kinematics.json"),
            "scripts/automation/kinematics_audit.py": sha("scripts/automation/kinematics_audit.py"),
            "scripts/automation/kinematics_plots.py": sha("scripts/automation/kinematics_plots.py"),
            "scripts/automation/linkage.py": sha("scripts/automation/linkage.py"),
            "scripts/automation/contracts.py": sha("scripts/automation/contracts.py"),
            "scripts/blender/kinematics.py": sha("scripts/blender/kinematics.py"),
            "kinematics_mesh.json": sha(mesh_path),
        },
        frozen_parents=parent_digests,
        hardware_summary=dict(
            part_count=kin_mesh["part_count"],
            total_triangles=kin_mesh["total_triangles"],
            total_vertices=kin_mesh["total_vertices"],
            total_mass_kg=kin_mesh["total_mass_kg"],
            front_hardware_mass_kg=front_hw_kg,
            rear_hardware_mass_kg=rear_hw_kg,
            uv_layer=kin_mesh["uv_layer"],
            uv_coverage_pct=kin_mesh["uv"]["uv_coverage_pct"],
            uv_out_of_bounds=kin_mesh["uv"]["uv_out_of_bounds"],
        ),
        front=front_kin,
        rear=rear_kin,
        interference=interference_ledger,
        phase05_jbeam_handoff=jbeam_handoff,
    )


def audit(stage=False, parent=None, stage_parents=None):
    """Verify Phase 04 kinematics assets, JSON reports, and renders for evidence.py."""
    if stage_parents is None:
        stage_parents = stage
    mesh_rel = "builds/kinematics/kinematics_mesh.json" if stage else "tests/validation/kinematics_mesh.json"
    rep_rel = "builds/kinematics/kinematics.json" if stage else "tests/validation/kinematics.json"
    src_rel = "builds/kinematics/STRATOS_KINEMATICS_SOURCE.blend" if stage else "blender/master/STRATOS_KINEMATICS_SOURCE.blend"
    prod_rel = "builds/kinematics/STRATOS_KINEMATICS.blend" if stage else "blender/production/STRATOS_KINEMATICS.blend"
    ren_dir = "builds/kinematics" if stage else "renders/kinematics"

    mesh = load_json(mesh_rel)
    saved = load_json(rep_rel)
    recomputed = build_report(stage=stage, stage_parents=stage_parents)
    assert saved == recomputed, "Saved kinematics.json differs from live recomputation"

    assert mesh["source_blend_sha256"] == sha(src_rel), "Source blend SHA mismatch"
    assert mesh["production_blend_sha256"] == sha(prod_rel), "Production blend SHA mismatch"
    if parent is not None:
        assert mesh["master_sha256"] == parent["master_sha256"], "Master SHA mismatch vs parent evidence"

    out = {
        "blender/master/STRATOS_KINEMATICS_SOURCE.blend": sha(src_rel),
        "blender/production/STRATOS_KINEMATICS.blend": sha(prod_rel),
        "tests/validation/kinematics_mesh.json": sha(mesh_rel),
        "tests/validation/kinematics.json": sha(rep_rel),
        "tests/test_kinematics.py": sha("tests/test_kinematics.py"),
    }
    plot_names = {"front_kinematics.png", "rear_kinematics.png"}
    for name in RENDER_NAMES:
        p = f"{ren_dir}/{name}"
        d = sha(p)
        if name not in plot_names:
            assert mesh["renders"].get(name) == d, f"Render hash mismatch: {name}"
        out[f"renders/kinematics/{name}"] = d
    return out


def compare_builds(stage_dir: Path, saved_render_dir: Path):
    """Compare two independent builds on geometry digests and decoded RGB pixels."""
    m_stage = json.loads((stage_dir / "kinematics_mesh.json").read_text(encoding="utf-8"))
    m_saved = load_json("tests/validation/kinematics_mesh.json")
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
        dest = ROOT / ("builds/kinematics/kinematics.json" if stage else "tests/validation/kinematics.json")
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        fs, rs = rep["front"]["summary"], rep["rear"]["summary"]
        print(
            f"Wrote {dest.relative_to(ROOT)} | "
            f"F cam={fs['camber_full_bump_deg']}deg bs={fs['max_abs_bump_steer_straight_deg']}deg MR={fs['motion_ratio_ride']} RC={fs['roll_center_z_ride_mm']}mm | "
            f"R AS={rs['anti_squat_ride_pct']}% MR={rs['motion_ratio_ride']} RC={rs['roll_center_z_ride_mm']}mm roll={rs['cross_max_axle_roll_deg']}deg"
        )
    elif "--compare" in sys.argv:
        if stage:
            audit(stage=True, stage_parents=stage_parents)
        compare_builds(ROOT / "builds/kinematics", ROOT / "renders/kinematics")
    else:
        files = audit(stage=stage, stage_parents=stage_parents)
        print(f"Verified kinematics ({len(files)} tracked artifacts).")
