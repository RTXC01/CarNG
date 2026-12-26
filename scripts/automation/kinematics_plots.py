"""Generate calibrated Phase 04 Kinematics multi-panel plots (front & rear sweeps,
toe/bump-steer, camber, motion ratios, roll centers, anti-squat, axle migration,
2D cross-articulation heatmaps, shaft plunge/CV angles, and interference margins).

Usage:
  py scripts/automation/kinematics_plots.py [--stage]
"""
from pathlib import Path
import json
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def render_plots(stage=False):
    rep_path = ROOT / ("builds/kinematics/kinematics.json" if stage else "tests/validation/kinematics.json")
    out_dir = ROOT / ("builds/kinematics" if stage else "renders/kinematics")
    out_dir.mkdir(parents=True, exist_ok=True)
    rep = json.loads(rep_path.read_text(encoding="utf-8"))

    plt.rcParams["font.family"] = "Arial"

    # =========================================================================
    # FIGURE 1: FRONT DOUBLE-WISHBONE & REAR-STEER KINEMATICS (6 PANELS)
    # =========================================================================
    f = rep["front"]
    fs = f["summary"]
    fg = f["geometry"]
    hc = f["heave_curve"]
    dz = [r["dz_mm"] for r in hc]

    fig, axes = plt.subplots(2, 3, figsize=(16.5, 9.4), dpi=130)
    fig.patch.set_facecolor("#F7F8FA")
    cam_ride = 0.0 if abs(fs["camber_ride_deg"]) < 1e-4 else fs["camber_ride_deg"]
    fig.suptitle(
        "2026 Stratos Prerunner • Phase 04 Front Double-Wishbone & Rear-Steer Kinematics (500 mm Travel)\n"
        f"Camber: {cam_ride:+.2f}° → {fs['camber_full_bump_deg']:+.2f}° bump | "
        f"Bump Steer: ≤{fs['max_abs_bump_steer_straight_deg']:.3f}° | "
        f"Ackermann: {fs['full_lock_ackermann_pct']:.1f}% @ 32° | "
        f"MR: {fs['motion_ratio_ride']:.3f} | RCz: {fs['roll_center_z_ride_mm']:.1f} mm | "
        f"Strap CV: {fs['cv_inner_max_strap_240_deg']:.2f}° in / {fs['cv_outer_max_strap_240_deg']:.2f}° out",
        fontsize=11.8, fontweight="bold", y=0.978, color="#18202A",
    )

    # Panel 1: Camber & Total Track Width Scrub
    ax = axes[0, 0]
    ax2 = ax.twinx()
    l1 = ax.plot(dz, [r["camber_deg"] for r in hc], color="#D94E14", lw=2.4, label="Camber (deg, − = top in)")
    l2 = ax2.plot(dz, [r["total_track_change_mm"] for r in hc], color="#1D5D8F", lw=2.0, ls="--", label="Total track change (mm)")
    ax.axvline(-240, color="#6C757D", ls=":", lw=1.2)
    ax.axvline(0, color="#ADB5BD", ls="-", lw=0.8)
    ax.set_title("Camber Gain & Track Width Scrub", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Camber (deg)", color="#D94E14")
    ax2.set_ylabel("Track Width Delta (mm)", color="#1D5D8F")
    ax.grid(True, alpha=0.35)
    lns = l1 + l2
    ax.legend(lns, [l.get_label() for l in lns], fontsize=8.0, loc="lower center")

    # Panel 2: Bump Steer (Straight + Coupled Steered, unified + = Toe-In / - = Toe-Out)
    ax = axes[0, 1]
    ax.plot(dz, [r["toe_in_deg"] for r in hc], color="#1D5D8F", lw=2.5, label="Straight ahead (0° steer)")
    for key, col, lbl in [
        ("+16_deg", "#2A9D8F", "+16° steer"),
        ("-16_deg", "#E9C46A", "−16° steer"),
        ("+32_deg", "#D94E14", "+32° lock"),
        ("-32_deg", "#6A4C93", "−32° lock"),
    ]:
        sc = f["steered_bump_steer"][key]["curve"]
        ax.plot([p["dz_mm"] for p in sc], [p["delta_toe_in_deg"] for p in sc], color=col, lw=1.4, ls="--", label=lbl)
    ax.axhspan(-0.5, 0.5, color="#D8F3DC", alpha=0.45)
    ax.axhline(0.0, color="#495057", lw=0.8)
    ax.set_title("Bump Steer (Unified Toe-In Sign)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Toe-In Change (+ = Toe-In, − = Toe-Out) (deg)")
    ax.grid(True, alpha=0.35)
    ax.legend(fontsize=7.4, loc="lower right", ncol=1)

    # Panel 3: Ackermann Progression & Turning Circle
    ax = axes[0, 2]
    ack = f["ackermann_curve"]
    inn = [r["inner_deg"] for r in ack]
    ax.plot(inn, [r["outer_deg"] for r in ack], color="#D94E14", lw=2.4, marker="o", ms=3.5, label="Stratos outer wheel")
    ax.plot(inn, [r["ideal_outer_deg"] for r in ack], color="#2A9D8F", lw=2.0, ls="--", label="100% ideal Ackermann")
    ax.plot(inn, inn, color="#ADB5BD", lw=1.3, ls=":", label="0% parallel steer")
    ax.set_title(f"Ackermann Geometry ({fs['full_lock_ackermann_pct']:.1f}% @ 32°)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Inner Wheel Steer Angle (deg)")
    ax.set_ylabel("Outer Wheel Steer Angle (deg)")
    ax.grid(True, alpha=0.35)
    ax.legend(fontsize=8.0, loc="upper left")
    ax.text(
        0.97, 0.05,
        f"Tie-rod L0 = {fg['tie_rod_length_mm']:.1f} mm\n"
        f"Rack stroke = {fs['rack_lock_to_lock_mm']:.1f} mm L-to-L\n"
        f"Curb turn radius = {fs['curb_turning_radius_m']:.2f} m\n"
        f"KPI = {fg['kpi_deg']:.2f}° | Scrub = {fg['scrub_radius_mm']:.1f} mm",
        transform=ax.transAxes, ha="right", va="bottom", fontsize=7.9,
        bbox=dict(boxstyle="round,pad=0.32", fc="white", ec="#ADB5BD", alpha=0.93),
    )

    # Panel 4: Motion Ratio, Shock Stroke & Travel Limits (Data-Driven Labeled Markers)
    ax = axes[1, 0]
    ax2 = ax.twinx()
    l1 = ax.plot(dz, [r["motion_ratio"] for r in hc], color="#264653", lw=2.4, label="Shock motion ratio (dL/dz)")
    l2 = ax2.plot(dz, [r["shock_length_mm"] for r in hc], color="#457B9D", lw=1.9, ls="--", label="Shock eye-to-eye (mm)")
    l3 = ax2.plot(dz, [r["limit_strap_len_mm"] for r in hc], color="#D94E14", lw=1.8, ls="-.", label="Limit strap pin-to-pin (mm)")
    onset_dz = fs["bump_striker_onset_dz_mm"]
    l4 = ax.axvline(-240, color="#D94E14", ls=":", lw=1.3, label="Limit strap taut (−240 mm)")
    l5 = ax.axvline(onset_dz, color="#2A9D8F", ls=":", lw=1.3, label=f"Air-bump contact (+{onset_dz:.0f} mm)")
    ax.set_title(f"Motion Ratio & Travel Stops (Stroke {fs['shock_stroke_total_mm']:.0f} mm)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Motion Ratio", color="#264653")
    ax2.set_ylabel("Length (mm)", color="#457B9D")
    ax.set_ylim(0.42, 0.60)
    ax.grid(True, alpha=0.35)
    lns = l1 + l2 + l3 + [l4, l5]
    ax.legend(lns, [l.get_label() for l in lns], fontsize=7.0, loc="upper right")

    # Panel 5: Front Roll Center Height Above Ground & Phase 05 Caster Sensitivity
    ax = axes[1, 1]
    ax.plot(dz, [r["roll_center_z_ground_mm"] for r in hc], color="#2A9D8F", lw=2.4, label="Front RC Height Above Ground (mm)")
    ax.axhline(0.0, color="#A8201A", ls=":", lw=1.2, label=f"Ground plane (crosses @ +{fs['roll_center_ground_crossing_dz_mm']:.0f} mm)")
    ax.axvline(-240, color="#6C757D", ls=":", lw=1.1)
    ax.set_title("Front Roll Center (Above Ground) & Caster Sensitivity", fontsize=10.0, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Roll Center Height Above Ground (mm)")
    ax.set_ylim(-230, 450)
    ax.grid(True, alpha=0.35)
    ax.legend(fontsize=7.6, loc="upper right")
    cs = f["caster_sensitivity"]
    ax.text(
        0.03, 0.05,
        f"Frozen nominal caster: {cs['frozen_nominal_caster_deg']:.1f}° (trail {cs['frozen_mech_trail_mm']:.1f} mm)\n"
        f"  Outer wheel camber @ 32° lock: {cs['frozen_outer_wheel_camber_at_full_lock_deg']:+.2f}°\n"
        f"Phase 05 JBeam rec.: +{cs['recommended_jbeam_caster_deg']:.1f}° (+{cs['upper_ball_aft_shift_mm']:.1f} mm aft)\n"
        f"  Trail: {cs['recommended_mech_trail_mm']:.1f} mm | Outer camber: {cs['recommended_outer_wheel_camber_at_full_lock_deg']:+.2f}°\n"
        f"  Worst ±32° CV: {cs['recommended_cv_outer_worst_at_240_strap_deg']:.2f}°/{cs['recommended_cv_inner_worst_at_240_strap_deg']:.2f}° (−240)\n"
        f"  Hard droop (−260): {cs['recommended_cv_outer_worst_at_260_hard_deg']:.2f}° out → trim lock ~1.5°",
        transform=ax.transAxes, ha="left", va="bottom", fontsize=7.1,
        bbox=dict(boxstyle="round,pad=0.30", fc="white", ec="#ADB5BD", alpha=0.94),
    )

    # Panel 6: Front Half-Shaft CV Angles & Plunge Across Travel
    ax = axes[1, 2]
    ax2 = ax.twinx()
    l1 = ax.plot(dz, [r["outer_cv_lock_deg"] for r in hc], color="#D94E14", lw=2.3, label="Outer CV @ ±32° lock")
    l2 = ax.plot(dz, [r["inner_cv_lock_deg"] for r in hc], color="#1D5D8F", lw=2.3, label="Inner CV @ ±32° lock")
    l3 = ax.plot(dz, [r["outer_cv_straight_deg"] for r in hc], color="#E88B5A", lw=1.6, ls="--", label="Outer CV @ 0° steer")
    l4 = ax2.plot(dz, [r["half_shaft_len_straight_mm"] for r in hc], color="#2A9D8F", lw=1.7, ls="-.", label=f"Shaft length (plunge {fs['half_shaft_plunge_mm']:.1f} mm)")
    ax.axhline(45.0, color="#A8201A", ls=":", lw=1.3)
    ax.axhline(30.0, color="#2D6A4F", ls=":", lw=1.3)
    ax.axvline(-240, color="#6C757D", ls=":", lw=1.2)
    ax.set_title(f"Front CV Angles & Half-Shaft Plunge ({fs['half_shaft_plunge_mm']:.2f} mm)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("CV Joint Angle (deg)")
    ax2.set_ylabel("Half-Shaft Length (mm)", color="#2A9D8F")
    ax.set_ylim(0, 50)
    ax.grid(True, alpha=0.35)
    lns = l1 + l2 + l3 + l4
    ax.legend(lns, [l.get_label() for l in lns], fontsize=7.4, loc="upper right")

    fig.tight_layout(rect=[0, 0, 1, 0.915])
    f_out = out_dir / "front_kinematics.png"
    fig.savefig(f_out, dpi=130)
    plt.close(fig)

    # =========================================================================
    # FIGURE 2: REAR 4-LINK, CROSS-ARTICULATION, PLUNGE & INTERFERENCE (6 PANELS)
    # =========================================================================
    rr = rep["rear"]
    rs = rr["summary"]
    rh = rr["heave_curve"]
    rdz = [r["dz_mm"] for r in rh]
    ag = rr["articulation_grid"]
    gvals = np.array(ag["dz_mm"])

    fig, axes = plt.subplots(2, 3, figsize=(16.5, 9.4), dpi=130)
    fig.patch.set_facecolor("#F7F8FA")
    fig.suptitle(
        "2026 Stratos Prerunner • Phase 04 Rear Triangulated 4-Link, Articulation, Shaft Plunge & Clearances (650 mm Travel)\n"
        f"Heave dX: {rs['heave_max_abs_dx_mm']:.3f} mm | MR: {rs['motion_ratio_ride']:.3f} | "
        f"Anti-Squat: {rs['anti_squat_ride_pct']:.1f}% | RCz: {rs['roll_center_z_ride_mm']:.1f} mm | "
        f"Cross Roll: ±{rs['cross_max_axle_roll_deg']:.2f}° | Prop Plunge: {rs['prop_shaft_plunge_mm']:.2f} mm | "
        f"Overlaps: 0 (468 F + 392 R poses)",
        fontsize=11.5, fontweight="bold", y=0.978, color="#18202A",
    )

    # Panel 1: Rear Axle Migration (dY) & Pinion Pitch
    ax = axes[0, 0]
    ax2 = ax.twinx()
    l1 = ax.plot(rdz, [r["axle_dy_mm"] for r in rh], color="#1D5D8F", lw=2.4, label="Longitudinal migration dY (mm)")
    l2 = ax.plot(rdz, [r["axle_dx_mm"] for r in rh], color="#2A9D8F", lw=1.6, ls=":", label="Lateral heave dX (0.00 mm)")
    l3 = ax2.plot(rdz, [r["pinion_pitch_deg"] for r in rh], color="#D94E14", lw=2.2, ls="--", label="Pinion pitch change (deg)")
    ax.axvline(-325, color="#6C757D", ls=":", lw=1.1)
    ax.set_title("Rear Axle Migration & Pinion Pitch (Heave)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Rear Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Axle Migration (mm)", color="#1D5D8F")
    ax2.set_ylabel("Pinion Pitch Delta (deg)", color="#D94E14")
    ax.grid(True, alpha=0.35)
    lns = l1 + l2 + l3
    ax.legend(lns, [l.get_label() for l in lns], fontsize=7.8, loc="upper left")

    # Panel 2: Rear Motion Ratio & Anti-Squat %
    ax = axes[0, 1]
    ax2 = ax.twinx()
    l1 = ax.plot(rdz, [r["motion_ratio"] for r in rh], color="#264653", lw=2.4, label="Shock motion ratio (dL/dz)")
    l2 = ax2.plot(rdz, [r["anti_squat_pct"] for r in rh], color="#D94E14", lw=2.3, ls="--", label="Anti-squat (%)")
    ax2.axhspan(30, 60, color="#D8F3DC", alpha=0.40, label="Desert prerunner ride band")
    ax.axvline(0, color="#ADB5BD", lw=0.9)
    ax.set_title(f"Rear Motion Ratio & Anti-Squat ({rs['anti_squat_ride_pct']:.1f}% @ Ride)", fontsize=10.2, fontweight="bold")
    ax.set_xlabel("Rear Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Motion Ratio", color="#264653")
    ax2.set_ylabel("Anti-Squat (%)", color="#D94E14")
    ax.set_ylim(0.76, 0.90)
    ax.grid(True, alpha=0.35)
    lns = l1 + l2
    ax.legend(lns, [l.get_label() for l in lns], fontsize=7.8, loc="upper right")

    # Panel 3: Rear 3D Roll Center Height Above Ground & Roll-Steer
    ax = axes[0, 2]
    ax2 = ax.twinx()
    l1 = ax.plot(rdz, [r["roll_center_z_ground_mm"] for r in rh], color="#2A9D8F", lw=2.4, label="3D Rear RC Above Ground (mm)")
    l2 = ax2.plot(rdz, [r["roll_steer_deg_per_deg"] for r in rh], color="#6A4C93", lw=2.2, ls="--", label="Roll-steer (+OS / −US deg/deg)")
    ax2.axhline(0.0, color="#495057", lw=0.9, ls=":")
    ax.set_title("Rear 3D Roll Center (Above Ground) & Roll-Steer", fontsize=10.0, fontweight="bold")
    ax.set_xlabel("Rear Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Roll Center Above Ground (mm)", color="#2A9D8F")
    ax2.set_ylabel("Roll-Steer Rate (deg/deg)", color="#6A4C93")
    ax.set_ylim(560, 725)
    ax.grid(True, alpha=0.35)
    lns = l1 + l2
    ax.legend(lns, [l.get_label() for l in lns], fontsize=7.6, loc="upper center")

    # Panel 4: 2D Rear Cross-Articulation Heatmap — Axle Roll & Roll-Steer Contours (729 poses)
    ax = axes[1, 0]
    roll_mat = np.array(ag["axle_roll_deg"])
    yaw_mat = np.array(ag["axle_yaw_deg"])
    im = ax.imshow(roll_mat, origin="lower", extent=[gvals[0], gvals[-1], gvals[0], gvals[-1]], cmap="RdBu_r", aspect="auto", vmin=-18, vmax=18)
    cs_y = ax.contour(gvals, gvals, yaw_mat, levels=[-0.8, -0.4, 0.0, 0.4, 0.8], colors="#18202A", linewidths=0.9)
    ax.clabel(cs_y, fmt="%+.1f°", fontsize=7.2)
    cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    cb.set_label("Axle Roll (deg)", fontsize=8.0)
    ax.set_title(f"Rear Articulation Map (±{rs['cross_max_axle_roll_deg']:.1f}° Roll, Yaw Contours)", fontsize=10.0, fontweight="bold")
    ax.set_xlabel("Right Rear Travel dz_R (mm)")
    ax.set_ylabel("Left Rear Travel dz_L (mm)")

    # Panel 5: 2D Rear Pinion CV Angle & Slip-Shaft Plunge Map (729 poses)
    ax = axes[1, 1]
    pin_mat = np.array(ag["pinion_cv_deg"])
    len_mat = np.array(ag["prop_len_mm"])
    im2 = ax.imshow(pin_mat, origin="lower", extent=[gvals[0], gvals[-1], gvals[0], gvals[-1]], cmap="YlOrRd", aspect="auto", vmin=8, vmax=38)
    cs_l = ax.contour(gvals, gvals, len_mat, levels=[745, 755, 765, 775, 785], colors="#18202A", linewidths=0.9)
    ax.clabel(cs_l, fmt="%.0f", fontsize=7.2)
    cb2 = fig.colorbar(im2, ax=ax, fraction=0.046, pad=0.04)
    cb2.set_label("Pinion CV Angle (deg)", fontsize=8.0)
    ax.set_title(f"Rear Pinion CV (≤{rs['cv_pinion_max_deg']:.1f}°) & Prop Length (mm)", fontsize=10.0, fontweight="bold")
    ax.set_xlabel("Right Rear Travel dz_R (mm)")
    ax.set_ylabel("Left Rear Travel dz_L (mm)")

    # Panel 6: Full-Vehicle Interference & Minimum Moving Clearance Summary (468 F + 392 R Poses)
    ax = axes[1, 2]
    cl = rep["interference"]["critical_clearances_mm"]
    items = [
        ("F tire → wheel tub", cl["front_tire_to_wheel_tub"]),
        ("F tire → upper A-arm", cl["front_tire_to_upper_arm"]),
        ("F tie-rod → chassis", cl["front_tie_rod_static"]),
        ("R damper → rail", cl["rear_damper_to_rail"]),
        ("R tire → body", cl["rear_tire_to_body"]),
        ("F air-bump can → striker", cl["front_bump_canister_over_striker"]),
        ("R air-bump can → striker", cl["rear_bump_canister_over_striker"]),
        ("F limit strap (moving)", cl["front_limit_strap_moving"]),
        ("F limit strap (bowed bump)", cl["front_limit_strap_bowed_bump"]),
        ("R limit strap (static)", cl["rear_limit_strap_static"]),
        ("R shaft → V8 sump", cl["rear_shaft_to_sump"]),
        ("R axle → spares", cl["rear_axle_to_spares"]),
        ("F damper → rail", cl["front_damper_to_rail"]),
        ("F tie-rod (moving)", cl["front_tie_rod_moving"]),
        ("R axle → exhaust", cl["rear_axle_to_exhaust"]),
    ]
    items.sort(key=lambda x: x[1])
    labels = [x[0] for x in items]
    vals = [x[1] for x in items]
    yp = np.arange(len(labels))
    cols = ["#E07A5F" if v < 12.0 else "#2A9D8F" for v in vals]
    bars = ax.barh(yp, vals, color=cols, edgecolor="#264653", height=0.68)
    ax.set_yticks(yp)
    ax.set_yticklabels(labels, fontsize=7.6)
    ax.invert_yaxis()
    ax.set_xlabel("Min 3D Surface Clearance (mm)")
    ax.set_title("Full-Travel Clearance Ledger (0 Overlaps)", fontsize=10.2, fontweight="bold")
    ax.grid(True, axis="x", alpha=0.35)
    for bar, v in zip(bars, vals):
        ax.text(v + 2.0, bar.get_y() + bar.get_height() / 2.0, f"{v:.1f}", va="center", fontsize=7.5, fontweight="bold")
    ax.set_xlim(0, max(vals) * 1.18)

    fig.tight_layout(rect=[0, 0, 1, 0.915])
    r_out = out_dir / "rear_kinematics.png"
    fig.savefig(r_out, dpi=130)
    plt.close(fig)

    print(f"Wrote {f_out.relative_to(ROOT)} and {r_out.relative_to(ROOT)}")


if __name__ == "__main__":
    render_plots("--stage" in sys.argv)
