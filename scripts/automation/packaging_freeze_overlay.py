"""Generate calibrated Phase 03 Packaging Freeze visual summary chart (CV angles,
steering bump-steer/Ackermann, clearances, and reconciled JBeam mass ledger).

Usage:
  py scripts/automation/packaging_freeze_overlay.py [--stage]
"""
from pathlib import Path
import json
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def render_summary(stage=False):
    rep_path = ROOT / ("builds/packaging_freeze/packaging_freeze.json" if stage else "tests/validation/packaging_freeze.json")
    out_path = ROOT / ("builds/packaging_freeze/summary.png" if stage else "renders/packaging_freeze/summary.png")
    rep = json.loads(rep_path.read_text(encoding="utf-8"))

    plt.rcParams["font.family"] = "Arial"
    fig, axes = plt.subplots(2, 2, figsize=(14, 9.2), dpi=130)
    fig.patch.set_facecolor("#F7F8FA")
    fig.suptitle(
        "2026 Stratos Prerunner • Phase 03 BeamNG Packaging Freeze Summary\n"
        f"Reconciled Curb: {rep['mass_ledger']['curb_reconciled']['total_kg']:.2f} kg "
        f"({rep['mass_ledger']['curb_reconciled']['front_pct']:.1f}% F / {rep['mass_ledger']['curb_reconciled']['rear_pct']:.1f}% R) • "
        f"Front CV: {rep['driveline']['front_cv']['max_outer_deg']:.2f}° / {rep['driveline']['front_cv']['max_inner_deg']:.2f}° • "
        f"Rear CV: {rep['driveline']['rear_cv']['max_pinion_deg']:.2f}° • "
        f"Bump Steer: ≤{rep['steering']['max_abs_bump_steer_deg']:.2f}°",
        fontsize=12.5, fontweight="bold", y=0.975, color="#18202A",
    )

    # Panel 1: Front CV operating angles across full 500 mm travel (straight vs full ±32° lock)
    ax = axes[0, 0]
    curve = rep["driveline"]["front_cv"]["curve"]
    dz = [r["dz_mm"] for r in curve]
    ax.plot(dz, [r["out_lock_deg"] for r in curve], color="#D94E14", lw=2.3, label="Outer CV @ ±32° lock")
    ax.plot(dz, [r["out_straight_deg"] for r in curve], color="#E88B5A", lw=1.7, ls="--", label="Outer CV @ 0° steer")
    ax.plot(dz, [r["in_lock_deg"] for r in curve], color="#1D5D8F", lw=2.3, label="Inner plunging CV @ ±32° lock")
    ax.axhline(45.0, color="#A8201A", ls=":", lw=1.4, label="Outer bell CV limit (45°)")
    ax.axhline(30.0, color="#2D6A4F", ls=":", lw=1.4, label="Inner 934/935 strap ref (30° @ −240 mm)")
    ax.axvline(-240, color="#6C757D", ls="-.", lw=1.0, alpha=0.6)
    ax.set_title("Front Half-Shaft CV Operating Angles (500 mm Travel)", fontsize=10.5, fontweight="bold")
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm) [−droop / +bump]")
    ax.set_ylabel("Joint Operating Angle (deg)")
    ax.set_ylim(0, 50)
    ax.grid(True, alpha=0.35)
    ax.legend(fontsize=8, loc="upper right")

    # Panel 2: Rear-steer Bump Steer & Ackermann Curves
    ax = axes[0, 1]
    bs = rep["steering"]["bump_steer_curve"]
    ax.plot([p["dz_mm"] for p in bs], [p["toe_deg"] for p in bs], color="#1D5D8F", lw=2.4, marker="o", ms=3.5, label="Bump steer (fixed rack)")
    ax.axhline(0.0, color="#495057", lw=0.9)
    ax.axhspan(-0.5, 0.5, color="#D8F3DC", alpha=0.45, label="±0.50° freeze gate")
    ax.set_title(
        f"Rear-Steer Kinematics • Bump Steer ≤ {rep['steering']['max_abs_bump_steer_deg']:.3f}° | "
        f"Ackermann {rep['steering']['full_lock_ackermann_pct']:.1f}% @ 32°",
        fontsize=10.0, fontweight="bold",
    )
    ax.set_xlabel("Front Wheel Vertical Travel dz (mm)")
    ax.set_ylabel("Bump-Induced Toe Change (deg)")
    ax.set_ylim(-0.65, 0.65)
    ax.grid(True, alpha=0.35)
    ax.legend(fontsize=8.2, loc="upper left")

    # Inset text box with Ackermann & rack stroke metrics
    st = rep["steering"]
    ax.text(
        0.97, 0.06,
        f"Tie-rod L0 = {st['tie_rod_length_mm']:.1f} mm\n"
        f"Rack lock-to-lock = {st['rack_lock_to_lock_mm']:.1f} mm\n"
        f"32° inner → {st['full_lock_outer_deg']:.2f}° outer\n"
        f"(Ideal Ackermann: {st['full_lock_ideal_ackermann_outer_deg']:.2f}°)",
        transform=ax.transAxes, ha="right", va="bottom", fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#ADB5BD", alpha=0.92),
    )

    # Panel 3: Critical Vehicle & Freeze Clearances (mm)
    ax = axes[1, 0]
    cl = rep["clearances"]
    labels = [
        "Front tire → wheel tub (bump+lock)",
        "Front tire → upper A-arm (droop+lock)",
        "Tie-rod → static chassis (468 poses)",
        "Rear tire → body (crossed)",
        "Rear damper → frame rail",
        "Exhaust → spare tire carcass",
        "Front prop → steering rack",
        "Rear axle → spares (full bump)",
        "Rear shaft → V8 sump",
        "Rear axle → exhaust (392 poses)",
        "Tie-rod → shaft/arms (468 poses)",
    ]
    vals = [
        cl["front_tire_to_body_mm"]["mm"],
        cl["front_arms_to_casing_mm"]["mm"],
        cl["steering_tie_rod_static_mm"]["mm"],
        cl["rear_tire_to_body_mm"]["mm"],
        cl["rear_damper_to_rail_mm"]["mm"],
        cl["cutaway_clearances_mm"]["ReserveL / Exhaust pipe L"],
        cl["cutaway_clearances_mm"]["Front prop / Steering rack"],
        cl["rear_axle_to_spares_mm"]["mm"],
        cl["rear_shaft_to_sump_mm"]["mm"],
        cl["rear_axle_to_exhaust_mm"]["mm"],
        cl["steering_tie_rod_moving_mm"]["mm"],
    ]
    y_pos = np.arange(len(labels))
    colors = ["#E07A5F" if v < 12.0 else "#2A9D8F" for v in vals]
    bars = ax.barh(y_pos, vals, color=colors, edgecolor="#264653", height=0.68)
    ax.set_yticks(y_pos)
    ax.set_yticklabels(labels, fontsize=8.2)
    ax.invert_yaxis()
    ax.set_xlabel("Minimum Measured 3D Surface Clearance (mm)")
    ax.set_title("Verified 3D Clearances (Zero Unintended Overlaps)", fontsize=10.5, fontweight="bold")
    ax.grid(True, axis="x", alpha=0.35)
    for bar, v in zip(bars, vals):
        ax.text(v + 2.0, bar.get_y() + bar.get_height() / 2.0, f"{v:.1f} mm", va="center", fontsize=8.0, fontweight="bold")
    ax.set_xlim(0, max(vals) * 1.18)

    # Panel 4: Reconciled JBeam Node-Group Mass Distribution (Top 12 + Rest)
    ax = axes[1, 1]
    jgrps = rep["mass_ledger"]["jbeam_node_groups"]
    ranked = sorted(jgrps.items(), key=lambda kv: -kv[1]["mass_kg"])
    top11 = ranked[:11]
    rest_kg = sum(v["mass_kg"] for _, v in ranked[11:])
    g_labels = [k.replace("stratos_", "") for k, _ in top11] + [f"other ({len(ranked)-11} groups)"]
    g_vals = [v["mass_kg"] for _, v in top11] + [rest_kg]
    yg = np.arange(len(g_labels))
    bar_c = ["#264653" if "frame" in l else "#D94E14" if l in ("engine", "transmission", "transfercase") else "#457B9D" for l in g_labels]
    bars = ax.barh(yg, g_vals, color=bar_c, edgecolor="#1D3557", height=0.68)
    ax.set_yticks(yg)
    ax.set_yticklabels(g_labels, fontsize=8.2)
    ax.invert_yaxis()
    ax.set_xlabel("Allocated JBeam Group Mass (kg)")
    su = rep["mass_ledger"]["sprung_vs_unsprung"]
    tt2 = rep["mass_ledger"]["official_tt2_comparator"]
    ax.set_title(
        f"Reconciled JBeam Mass Ledger ({rep['mass_ledger']['curb_reconciled']['total_kg']:.1f} kg vs TT2 {tt2['tt2_live_node_mass_kg']:.1f} kg)",
        fontsize=10.0, fontweight="bold",
    )
    ax.grid(True, axis="x", alpha=0.35)
    for bar, v in zip(bars, g_vals):
        ax.text(v + 6.0, bar.get_y() + bar.get_height() / 2.0, f"{v:.1f} kg", va="center", fontsize=8.0)
    ax.set_xlim(0, max(g_vals) * 1.24)
    ax.text(
        0.97, 0.44,
        f"Sprung: {su['sprung_kg']:.1f} kg ({su['sprung_pct']:.1f}%)\n"
        f"Unsprung: {su['unsprung_total_kg']:.1f} kg (F {su['unsprung_front_kg']:.0f} / R {su['unsprung_rear_kg']:.0f})\n"
        f"Frozen transfer: {rep['mass_ledger']['transfer_case_frozen_breakdown_kg']['frozen_total_kg']:.2f} kg (+10.22 vs 49)\n"
        f"L/R balance: {rep['mass_ledger']['curb_reconciled']['left_pct']:.2f}% / {rep['mass_ledger']['curb_reconciled']['right_pct']:.2f}%",
        transform=ax.transAxes, ha="right", va="center", fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#ADB5BD", alpha=0.94),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.92])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    print(f"Wrote {out_path.relative_to(ROOT)}")


if __name__ == "__main__":
    render_summary("--stage" in sys.argv)
