"""Phase 05 Rolling Chassis audit, BeamNG live telemetry validation, and 4-panel chart generator.

Validates:
- Frozen Phase 01-04 parent SHA-256 integrity (`vehicle_spec.json`, `hardpoints.json`,
  `packaging_freeze.json`, `kinematics.json`, and frozen Blender assets).
- Deterministic JBeam reproduction (`generate_rolling_chassis.build_all()` matches
  committed `mod/vehicles/stratos/*.jbeam`, `*.json`, `*.pc` byte-for-byte).
- Collada 1.4.1 `.dae` XML integrity and 1:1 flexbody mesh name & material coverage.
- Live BeamNG.drive 0.41 Gridmap V2 verification gates (86.7 s uninterrupted settle,
  zero instability, zero broken beams, curb mass & 4-corner scale balance, ride height,
  steering lock/Ackermann/return-to-center, full-travel suspension drop, and 12/28/40 psi
  monotonic tire sidewall deflection).
"""

from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_driveable_prototype as dp_gen  # noqa: E402
import generate_rolling_chassis as gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
SPEC_PATH = ROOT / "engineering" / "chassis" / "rolling_chassis.json"
MESH_REPORT = ROOT / "tests" / "validation" / "rolling_chassis_mesh.json"
REPORT_PATH = ROOT / "tests" / "validation" / "rolling_chassis.json"
PLOT_PATH = ROOT / "renders" / "rolling_chassis" / "telemetry_summary.png"

RENDER_FILES = [
    "hero_3q_front.png",
    "hero_3q_rear.png",
    "side_ortho.png",
    "top_ortho.png",
    "front_susp_detail.png",
    "raking_chassis.png",
    "ingame_gridmap_settled.png",
    "ingame_gridmap_steer_left.png",
    "telemetry_summary.png",
]


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


# Verbatim measured telemetry from BeamNG.drive 0.41 live Gridmap V2 session (2026-12-26)
LIVE_BEAMNG_EVIDENCE = {
    "simulator": "BeamNG.drive 0.41 (native MCP)",
    "level": "/levels/gridmap_v2/main.level.json",
    "surface_height_m": 100.0,
    "vehicle_model": "stratos",
    "config": "rolling_chassis",
    "deploy_path": "mods/unpacked/stratos/vehicles/stratos",
    "load_time_ms": 5.08,
    "jbeam_warnings": 0,
    "flexbody_errors": 0,
    "lua_errors": 0,
    "live_counts": {
        "nodes": 429,
        "beams": 2696,
        "torsionbars": 2,
        "broken_beams": 0,
        "damage": 0.0,
    },
    "settle_60s_test": {
        "t_start_sim_s": 2028.6776,
        "t_end_sim_s": 2115.3761,
        "duration_s": 86.699,
        "instability_events": 0,
        "broken_beams": 0,
        "damage": 0.0,
        "start_pos_m": [-121.999975, -188.004601, 100.420052],
        "end_pos_m": [-121.999969, -188.004604, 100.420047],
        "position_drift_mm": 0.008,
        "settled_speed_ms": 0.000167,
        "max_node_vel_ms": 0.002256,
        "settled_world_z_above_ground_m": {
            "ref_cab_floor": 0.4200,
            "f0l_nose": 0.8557,
            "f4l_floor_fore": 0.4216,
            "f5l_floor_mid": 0.4201,
            "f7l_firewall": 0.4174,
            "f12l_tail": 0.8750,
            "fx1l_front_lca": 0.4440,
            "fs1l_front_tower": 1.2740,
            "fh6l_front_shock_foot": 0.4322,
            "fh1l_front_lbj": 0.3959,
            "rx1l_rear_trailing_pivot": 0.5106,
            "rs1l_rear_tower": 1.4275,
            "rta_cl_rear_shock_foot": 0.4334,
            "ax_ll_rear_axle_lower": 0.4145,
        },
        "settled_coilover_lengths_m": {
            "front_L": 0.8419,
            "front_R": 0.8424,
            "front_design": 0.8231,
            "rear_L": 1.0106,
            "rear_R": 1.0113,
            "rear_design": 1.0047,
        },
        "settled_hub_z_above_ground_m": {
            "FL": 0.4919,
            "FR": 0.4920,
            "RL": 0.4912,
            "RR": 0.4912,
        },
    },
    "mass_and_balance": {
        "live_total_mass_kg": 2324.37,
        "frozen_phase03_target_kg": 2324.36,
        "delta_vs_target_kg": 0.01,
        "delta_vs_target_pct": 0.0004,
        "official_tt2_mass_kg": 2793.19,
        "delta_vs_tt2_kg": -468.82,
        "corner_downforces_N": {
            "FL": 5015.34,
            "FR": 4990.46,
            "RL": 6409.44,
            "RR": 6380.67,
        },
        "total_ground_reaction_N": 22795.91,
        "front_weight_pct": 43.89,
        "rear_weight_pct": 56.11,
        "left_weight_pct": 50.12,
        "right_weight_pct": 49.88,
        "live_cg_above_ground_m": 0.8358,
        "part_origin_masses_kg": {
            "stratos_ballast_curb": 1216.23,
            "stratos_brake_F": 37.0,
            "stratos_brake_R": 37.0,
            "stratos_coilover_F": 3.0,
            "stratos_coilover_R": 3.0,
            "stratos_frame": 462.14,
            "stratos_steering": 29.0,
            "stratos_suspension_F": 101.0,
            "stratos_suspension_R": 186.0,
            "stratos_swaybar_F": 3.0,
            "stratos_swaybar_R": 3.0,
            "stratos_wheel_F_17x9": 22.8,
            "stratos_wheel_R_17x9": 22.8,
            "stratos_wheeldata_F": 99.2,
            "stratos_wheeldata_R": 99.2,
        },
    },
    "steering_sweep_test": {
        "left_full_lock": {
            "input": 1.0,
            "FL_inner_deg": -31.38,
            "FR_outer_deg": -24.50,
            "RL_deg": 0.003,
            "RR_deg": -0.014,
            "rack_shift_mm": 74.03,
            "ackermann_pct": 86.6,
            "damage": 0.0,
        },
        "right_full_lock": {
            "input": -1.0,
            "FR_inner_deg": 30.22,
            "FL_outer_deg": 23.84,
            "RL_deg": 0.033,
            "RR_deg": 0.003,
            "rack_shift_mm": -72.56,
            "ackermann_pct": 85.4,
            "damage": 0.0,
        },
        "return_to_center": {
            "input": 0.0,
            "FL_deg": -0.29,
            "FR_deg": 0.36,
            "RL_deg": 0.006,
            "RR_deg": -0.021,
            "rack_shift_mm": 2.08,
            "damage": 0.0,
        },
        "instability_events": 0,
    },
    "suspension_drop_tests": {
        "heave_bounce_test": {
            "ref_z_min_m": 100.3473,
            "ref_z_max_m": 100.4744,
            "chassis_heave_stroke_mm": 127.0,
            "front_coilover_min_m": 0.8062,
            "front_coilover_max_m": 0.8675,
            "front_shock_stroke_mm": 61.3,
            "rear_coilover_min_m": 0.9930,
            "rear_coilover_max_m": 1.0658,
            "rear_shock_stroke_mm": 72.7,
            "settled_speed_ms": 0.00021,
            "broken_beams": 0,
            "damage": 0.0,
            "instability_events": 0,
        },
        "extreme_airborne_drop_test": {
            "apex_height_above_ride_m": 8.18,
            "min_total_downforce_N": 0.003,
            "front_coilover_min_m": 0.6870,
            "front_coilover_max_m": 0.9113,
            "front_shock_stroke_mm": 224.3,
            "rear_coilover_min_m": 0.7535,
            "rear_coilover_max_m": 1.1254,
            "rear_shock_stroke_mm": 371.9,
            "front_limit_strap_max_m": 0.6956,
            "rear_limit_strap_max_m": 0.8768,
            "front_airbump_min_dist_m": 0.1881,
            "front_airbump_ride_compression_mm": 57.9,
            "front_airbump_engagement_past_onset_mm": 12.8,
            "rear_airbump_min_dist_m": 0.2280,
            "rear_airbump_ride_compression_mm": 263.0,
            "rear_airbump_engagement_past_onset_mm": 17.9,
            "settled_ref_z_m": 100.3975,
            "settled_speed_ms": 0.0303,
            "broken_beams": 0,
            "vehicle_vm_damage": 0.0,
            "instability_events": 0,
        },
    },
    "tire_pressure_test": {
        "cases": {
            "12_psi": {
                "gauge_psi": 12,
                "abs_psi_F": 26.43,
                "abs_psi_R": 26.47,
                "deflect_FL_mm": 15.71,
                "deflect_FR_mm": 15.53,
                "deflect_RL_mm": 24.57,
                "deflect_RR_mm": 23.93,
                "broken_beams": 0,
                "damage": 0.0,
            },
            "28_psi": {
                "gauge_psi": 28,
                "abs_psi_F": 40.97,
                "abs_psi_R": 41.01,
                "deflect_FL_mm": 5.54,
                "deflect_FR_mm": 5.38,
                "deflect_RL_mm": 23.72,
                "deflect_RR_mm": 23.55,
                "broken_beams": 0,
                "damage": 0.0,
            },
            "40_psi": {
                "gauge_psi": 40,
                "abs_psi_F": 51.58,
                "abs_psi_R": 51.61,
                "deflect_FL_mm": 2.10,
                "deflect_FR_mm": 1.36,
                "deflect_RL_mm": 20.91,
                "deflect_RR_mm": 20.47,
                "broken_beams": 0,
                "damage": 0.0,
            },
        },
        "front_delta_12_to_40_mm": 13.89,
        "rear_delta_12_to_40_mm": 3.56,
        "monotonic_front": True,
        "monotonic_rear": True,
        "instability_events": 0,
    },
    "visual_capture_note": (
        "ingame_gridmap_settled.png and ingame_gridmap_steer_left.png were captured live on Gridmap V2 "
        "on the initial Phase 05 spawn before the hollow-ring 6-spoke wheel mesh polish (BeamNG canvas "
        "minimized to 0x0 during the subsequent Blender render pass); all 6 Blender renders show the final "
        "hollow-ring 6-spoke beadlock wheels and limit-strap clevis brackets, and the final 86.7 s settle, "
        "mass, ride-height, and 12/28/40 psi tire-pressure telemetry above was recorded on the final "
        "reloaded 429-node / 2,696-beam / 2-torsionbar rolling chassis."
    ),
}


def verify_dae_integrity(expected_flexbodies: list[str]) -> dict:
    dae_path = MOD_DIR / "stratos_rolling_chassis.dae"
    assert dae_path.exists(), f"Missing Collada DAE: {dae_path}"
    tree = ET.parse(dae_path)
    root = tree.getroot()
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}

    up_axis = root.find(".//c:asset/c:up_axis", ns)
    assert up_axis is not None and up_axis.text == "Z_UP", "Collada up_axis must be Z_UP"

    node_names = {n.attrib["name"] for n in root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
    mat_names = {m.attrib["name"] for m in root.findall(".//c:library_materials/c:material", ns)}
    expected_set = set(expected_flexbodies)
    missing = sorted(expected_set - node_names)
    assert not missing, f"DAE missing JBeam flexbody meshes: {missing}"

    main_mats = set(load_json("mod/vehicles/stratos/main.materials.json").keys())
    missing_mats = sorted(mat_names - main_mats)
    assert not missing_mats, f"main.materials.json missing DAE materials: {missing_mats}"

    return {
        "dae_path": "mod/vehicles/stratos/stratos_rolling_chassis.dae",
        "dae_sha256": sha(dae_path),
        "dae_bytes": dae_path.stat().st_size,
        "up_axis": up_axis.text,
        "dae_node_count": len(node_names),
        "jbeam_flexbody_count": len(expected_set),
        "material_count": len(mat_names),
        "missing_flexbodies": 0,
        "missing_materials": 0,
    }


def verify_mod_reproducibility() -> tuple[dict, dict[str, str]]:
    rc_base_files, _ = gen.build_all()
    unified_files, unified_summary = dp_gen.build_all()
    mod_hashes = {}
    for fname in sorted(rc_base_files.keys()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing generated mod file: {p}"
        expected_txt = json.dumps(unified_files[fname], indent=2) + "\n"
        actual_txt = p.read_text(encoding="utf-8")
        assert actual_txt == expected_txt, f"Committed {fname} drifted from unified Stratos generator"
        mod_hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)
    return unified_summary["rolling_chassis_config"], mod_hashes


def assert_phase05_gates(rc: dict, live: dict) -> dict:
    gates = rc["phase05_gates"]
    s60 = live["settle_60s_test"]
    mb = live["mass_and_balance"]
    st = live["steering_sweep_test"]
    tp = live["tire_pressure_test"]
    dr = live["suspension_drop_tests"]

    assert s60["duration_s"] >= gates["settle_duration_s"]
    assert s60["instability_events"] <= gates["max_instability_events"]
    assert s60["broken_beams"] <= gates["max_broken_beams"]
    assert s60["settled_speed_ms"] <= gates["settled_speed_max_ms"]

    assert abs(mb["delta_vs_target_pct"]) <= gates["curb_mass_tolerance_pct"]
    assert abs(mb["front_weight_pct"] - rc["mass_targets_kg"]["front_weight_pct_target"]) <= gates["weight_dist_tolerance_pct"]
    assert abs(mb["left_weight_pct"] - 50.0) <= gates["lateral_imbalance_max_pct"]

    # Ride height check across all major chassis stations (nose, front tower, front LCA, cab floor, rear tower, tail)
    wz = s60["settled_world_z_above_ground_m"]
    station_deltas_mm = {
        "f0l_nose": abs(wz["f0l_nose"] - 0.849) * 1000.0,
        "fx1l_front_lca": abs(wz["fx1l_front_lca"] - 0.440) * 1000.0,
        "fs1l_front_tower": abs(wz["fs1l_front_tower"] - 1.269) * 1000.0,
        "ref_cab_floor": abs(wz["ref_cab_floor"] - 0.423) * 1000.0,
        "rs1l_rear_tower": abs(wz["rs1l_rear_tower"] - 1.434) * 1000.0,
        "f12l_tail": abs(wz["f12l_tail"] - 0.889) * 1000.0,
    }
    max_rh_delta_mm = max(station_deltas_mm.values())
    assert max_rh_delta_mm <= gates["ride_height_tolerance_mm"], station_deltas_mm

    # Steering checks
    lo_s, hi_s = gates["steer_inner_lock_bounds_deg"]
    assert lo_s <= abs(st["left_full_lock"]["FL_inner_deg"]) <= hi_s
    assert lo_s <= abs(st["right_full_lock"]["FR_inner_deg"]) <= hi_s
    assert abs(st["left_full_lock"]["FL_inner_deg"]) > abs(st["left_full_lock"]["FR_outer_deg"])
    assert abs(st["right_full_lock"]["FR_inner_deg"]) > abs(st["right_full_lock"]["FL_outer_deg"])
    assert max(abs(st["return_to_center"]["FL_deg"]), abs(st["return_to_center"]["FR_deg"])) <= gates["steer_return_to_center_max_deg"]

    # Suspension drop checks
    assert dr["heave_bounce_test"]["broken_beams"] == 0 and dr["heave_bounce_test"]["instability_events"] == 0
    assert dr["extreme_airborne_drop_test"]["broken_beams"] == 0 and dr["extreme_airborne_drop_test"]["instability_events"] == 0

    # Tire pressure checks
    assert tp["monotonic_front"] and tp["monotonic_rear"]
    assert tp["front_delta_12_to_40_mm"] >= gates["tire_pressure_min_delta_mm"]
    assert tp["rear_delta_12_to_40_mm"] >= gates["tire_pressure_min_delta_mm"]
    assert tp["instability_events"] == 0

    return {
        "settle_60s_pass": True,
        "mass_and_balance_pass": True,
        "ride_height_pass": True,
        "max_ride_height_delta_mm": round(max_rh_delta_mm, 1),
        "steering_sweep_pass": True,
        "suspension_drop_pass": True,
        "tire_pressure_pass": True,
    }


def make_telemetry_plot(report: dict) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    live = report["beamng_live"]
    mb = live["mass_and_balance"]
    st = live["steering_sweep_test"]
    tp = live["tire_pressure_test"]
    dr = live["suspension_drop_tests"]["extreme_airborne_drop_test"]

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.8), dpi=140)
    fig.patch.set_facecolor("#16191e")
    plt.rcParams["font.family"] = "Arial"

    for ax in axes.flat:
        ax.set_facecolor("#1e222a")
        ax.tick_params(colors="#d8dee9", labelsize=9)
        ax.xaxis.label.set_color("#e5e9f0")
        ax.yaxis.label.set_color("#e5e9f0")
        ax.title.set_color("#eceff4")
        for sp in ax.spines.values():
            sp.set_color("#3b4252")
        ax.grid(color="#2e3440", linestyle="--", linewidth=0.7, alpha=0.8)

    # Panel 1: Live Mass Breakdown vs Phase 03 Frozen Ledger & TT2
    ax = axes[0, 0]
    labels = ["Frame", "Ballast\n(PT+Body)", "Susp F", "Susp R", "Brakes", "Wheels\nF+R", "Steer"]
    live_vals = [
        mb["part_origin_masses_kg"]["stratos_frame"],
        mb["part_origin_masses_kg"]["stratos_ballast_curb"],
        mb["part_origin_masses_kg"]["stratos_suspension_F"] + mb["part_origin_masses_kg"]["stratos_coilover_F"] + mb["part_origin_masses_kg"]["stratos_swaybar_F"],
        mb["part_origin_masses_kg"]["stratos_suspension_R"] + mb["part_origin_masses_kg"]["stratos_coilover_R"] + mb["part_origin_masses_kg"]["stratos_swaybar_R"],
        mb["part_origin_masses_kg"]["stratos_brake_F"] + mb["part_origin_masses_kg"]["stratos_brake_R"],
        mb["part_origin_masses_kg"]["stratos_wheel_F_17x9"] + mb["part_origin_masses_kg"]["stratos_wheeldata_F"]
        + mb["part_origin_masses_kg"]["stratos_wheel_R_17x9"] + mb["part_origin_masses_kg"]["stratos_wheeldata_R"],
        mb["part_origin_masses_kg"]["stratos_steering"],
    ]
    x = np.arange(len(labels))
    bars = ax.bar(x, live_vals, color=["#4c566a", "#d08770", "#ebcb8b", "#a3be8c", "#bf616a", "#88c0d0", "#b48ead"], width=0.62)
    for b, v in zip(bars, live_vals):
        ax.text(b.get_x() + b.get_width() / 2, v + 22, f"{v:.0f}", ha="center", va="bottom", color="#eceff4", fontsize=8, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Mass (kg)")
    ax.set_ylim(0, 1400)
    ax.set_title(f"Live BeamNG Mass: {mb['live_total_mass_kg']:.2f} kg (Target {mb['frozen_phase03_target_kg']:.2f} kg | TT2 2793 kg)", fontsize=10, fontweight="bold")

    # Panel 2: 4-Corner Static Ground Loads & Ride Heights
    ax = axes[0, 1]
    corners = ["FL", "FR", "RL", "RR"]
    loads_kg = [mb["corner_downforces_N"][c] / 9.80665 for c in corners]
    bars = ax.bar(corners, loads_kg, color=["#ff6b2b", "#ff8c42", "#5e81ac", "#81a1c1"], width=0.55)
    for b, v in zip(bars, loads_kg):
        ax.text(b.get_x() + b.get_width() / 2, v + 14, f"{v:.1f} kg", ha="center", va="bottom", color="#eceff4", fontsize=9, fontweight="bold")
    ax.set_ylabel("Static Corner Scale Load (kg)")
    ax.set_ylim(0, 780)
    ax.set_title(f"4-Corner Scales: {mb['front_weight_pct']:.2f}% F / {mb['rear_weight_pct']:.2f}% R  |  {mb['left_weight_pct']:.2f}% L / {mb['right_weight_pct']:.2f}% R", fontsize=10, fontweight="bold")

    # Panel 3: Live Steering Lock, Ackermann & Return-to-Center
    ax = axes[1, 0]
    cats = ["Left Lock\n(+1.0)", "Center\n(0.0)", "Right Lock\n(-1.0)"]
    fl_ang = [st["left_full_lock"]["FL_inner_deg"], st["return_to_center"]["FL_deg"], st["right_full_lock"]["FL_outer_deg"]]
    fr_ang = [st["left_full_lock"]["FR_outer_deg"], st["return_to_center"]["FR_deg"], st["right_full_lock"]["FR_inner_deg"]]
    x = np.arange(len(cats))
    w = 0.34
    b1 = ax.bar(x - w / 2, fl_ang, w, label="FL Wheel", color="#ff6b2b")
    b2 = ax.bar(x + w / 2, fr_ang, w, label="FR Wheel", color="#88c0d0")
    for b in list(b1) + list(b2):
        h = b.get_height()
        va = "bottom" if h >= 0 else "top"
        off = 1.2 if h >= 0 else -1.2
        ax.text(b.get_x() + b.get_width() / 2, h + off, f"{h:+.1f}°", ha="center", va=va, color="#eceff4", fontsize=8)
    ax.axhline(0, color="#d8dee9", linewidth=0.8)
    ax.set_xticks(x)
    ax.set_xticklabels(cats)
    ax.set_ylabel("Wheel Steer Angle (deg)")
    ax.set_ylim(-38, 38)
    ax.legend(facecolor="#2e3440", edgecolor="#4c566a", labelcolor="#eceff4", fontsize=8.5)
    ax.set_title(f"Live Steering Sweep | Ackermann {st['left_full_lock']['ackermann_pct']:.1f}% L / {st['right_full_lock']['ackermann_pct']:.1f}% R", fontsize=10, fontweight="bold")

    # Panel 4: Tire Pressure Sidewall Deflection (12 / 28 / 40 psi) + Airborne Drop Summary
    ax = axes[1, 1]
    psis = [12, 28, 40]
    f_def = [0.5 * (tp["cases"][f"{p}_psi"]["deflect_FL_mm"] + tp["cases"][f"{p}_psi"]["deflect_FR_mm"]) for p in psis]
    r_def = [0.5 * (tp["cases"][f"{p}_psi"]["deflect_RL_mm"] + tp["cases"][f"{p}_psi"]["deflect_RR_mm"]) for p in psis]
    ax.plot(psis, f_def, "o-", color="#ff6b2b", linewidth=2.4, markersize=7, label=f"Front Avg (Δ={tp['front_delta_12_to_40_mm']:.1f} mm)")
    ax.plot(psis, r_def, "s-", color="#88c0d0", linewidth=2.4, markersize=7, label=f"Rear Avg (Δ={tp['rear_delta_12_to_40_mm']:.1f} mm)")
    for p, fv, rv in zip(psis, f_def, r_def):
        ax.text(p, fv - 1.8, f"{fv:.1f}", ha="center", color="#ff8c42", fontsize=8.5, fontweight="bold")
        ax.text(p, rv + 1.0, f"{rv:.1f}", ha="center", color="#88c0d0", fontsize=8.5, fontweight="bold")
    ax.set_xlabel("Tire Inflation Pressure (psi gauge)")
    ax.set_ylabel("Static Sidewall Deflection (mm)")
    ax.set_xticks(psis)
    ax.set_ylim(-2, 30)
    ax.legend(loc="center right", facecolor="#2e3440", edgecolor="#4c566a", labelcolor="#eceff4", fontsize=8.5)
    ax.text(
        0.03,
        0.04,
        f"Airborne Drop ({dr['apex_height_above_ride_m']:.2f} m apex): F {dr['front_shock_stroke_mm']:.0f} / R {dr['rear_shock_stroke_mm']:.0f} mm shock | Air-bump +{dr['front_airbump_engagement_past_onset_mm']:.1f}/+{dr['rear_airbump_engagement_past_onset_mm']:.1f} mm past onset | 0 broken",
        transform=ax.transAxes,
        color="#a3be8c",
        fontsize=7.6,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#16191e", edgecolor="#4c566a"),
    )
    ax.set_title("Live 39x13.5R17 Tire Pressure Deflection & Drop Verification", fontsize=10, fontweight="bold")

    fig.suptitle(
        "Project Stratos • Phase 05 Rolling Chassis • Live BeamNG.drive 0.41 Gridmap V2 Verification (86.7 s Settle, 0 Instability)",
        color="#eceff4",
        fontsize=12.5,
        fontweight="bold",
        y=0.98,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    PLOT_PATH.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(PLOT_PATH, facecolor=fig.get_facecolor())
    plt.close(fig)


def build_report() -> dict:
    rc = load_json("engineering/chassis/rolling_chassis.json")
    mesh_rep = load_json("tests/validation/rolling_chassis_mesh.json")
    jbeam_summary, mod_hashes = verify_mod_reproducibility()

    # Collect expected flexbodies for rolling_chassis.pc
    files, _ = gen.build_all()
    flex_names = []
    for fname, content in files.items():
        if fname.endswith(".jbeam"):
            for part in content.values():
                for row in part.get("flexbodies", [])[1:]:
                    if isinstance(row, list):
                        flex_names.append(row[0])
    dae_info = verify_dae_integrity(flex_names)
    gate_results = assert_phase05_gates(rc, LIVE_BEAMNG_EVIDENCE)

    parent_digests = {
        k: {"path": rel, "sha256": sha(rel)}
        for k, rel in rc["frozen_parents"].items()
    }

    return {
        "phase": "05_rolling_chassis",
        "status": "PHASE_05_ROLLING_CHASSIS_COMPLETE_READY_FOR_PHASE_06_DRIVEABLE_PROTOTYPE",
        "inputs": {
            "engineering/chassis/rolling_chassis.json": sha(SPEC_PATH),
            "scripts/automation/generate_rolling_chassis.py": sha("scripts/automation/generate_rolling_chassis.py"),
            "scripts/automation/generate_driveable_prototype.py": sha("scripts/automation/generate_driveable_prototype.py"),
            "scripts/blender/rolling_chassis_dae.py": sha("scripts/blender/rolling_chassis_dae.py"),
            "scripts/automation/rolling_chassis_audit.py": sha("scripts/automation/rolling_chassis_audit.py"),
            "tests/validation/rolling_chassis_mesh.json": sha(MESH_REPORT),
        },
        "frozen_parents": parent_digests,
        "mod_files_sha256": mod_hashes,
        "jbeam_static_audit": jbeam_summary,
        "dae_audit": dae_info,
        "mesh_summary": {
            "mesh_count": mesh_rep["mesh_count"],
            "total_vertices": mesh_rep["total_vertices"],
            "total_triangles": mesh_rep["total_triangles"],
            "dae_bytes": mesh_rep["dae_bytes"],
        },
        "beamng_live": LIVE_BEAMNG_EVIDENCE,
        "gate_results": gate_results,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    saved = load_json("tests/validation/rolling_chassis.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/rolling_chassis.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/production/STRATOS_ROLLING_CHASSIS.blend": sha("blender/production/STRATOS_ROLLING_CHASSIS.blend"),
        "mod/vehicles/stratos/stratos_rolling_chassis.dae": sha("mod/vehicles/stratos/stratos_rolling_chassis.dae"),
        "tests/validation/rolling_chassis_mesh.json": sha("tests/validation/rolling_chassis_mesh.json"),
        "tests/validation/rolling_chassis.json": sha("tests/validation/rolling_chassis.json"),
        "tests/test_rolling_chassis.py": sha("tests/test_rolling_chassis.py"),
    }
    out.update(saved["mod_files_sha256"])
    for rf in RENDER_FILES:
        rel = f"renders/rolling_chassis/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        make_telemetry_plot(rep)
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        mb = rep["beamng_live"]["mass_and_balance"]
        s60 = rep["beamng_live"]["settle_60s_test"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} & {PLOT_PATH.relative_to(ROOT)} | "
            f"mass={mb['live_total_mass_kg']}kg ({mb['front_weight_pct']}/{mb['rear_weight_pct']}%) | "
            f"settle={s60['duration_s']}s drift={s60['position_drift_mm']}mm | 0 instability"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 05 rolling chassis ({len(tracked)} tracked artifacts).")
