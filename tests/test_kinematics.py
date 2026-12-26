"""Unit and fault-injection tests for Phase 04 Kinematics (BeamNG mod scope)."""
import copy
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = str(ROOT / "scripts/automation")
_added_path = SCRIPTS not in sys.path
if _added_path:
    sys.path.insert(0, SCRIPTS)
try:
    import kinematics_audit as ka
finally:
    if _added_path and SCRIPTS in sys.path:
        sys.path.remove(SCRIPTS)


class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = ka.load_json("engineering/suspension/kinematics.json")
        cls.pf_cfg = ka.load_json("engineering/chassis/packaging_freeze.json")
        cls.pf_report = ka.load_json("tests/validation/packaging_freeze.json")
        cls.rear_shaft = ka.load_json("tests/validation/rear_shaft.json")
        cls.mesh = ka.load_json("tests/validation/kinematics_mesh.json")
        cls.report = ka.load_json("tests/validation/kinematics.json")

    def test_live_replay_matches_saved_report(self):
        recomputed = ka.build_report(stage=False, stage_parents=False)
        self.assertEqual(recomputed, self.report)

    def test_audit_verifies_all_artifacts_and_renders(self):
        files = ka.audit(stage=False, stage_parents=False)
        self.assertIn("blender/master/STRATOS_KINEMATICS_SOURCE.blend", files)
        self.assertIn("blender/production/STRATOS_KINEMATICS.blend", files)
        self.assertIn("tests/validation/kinematics_mesh.json", files)
        self.assertIn("tests/validation/kinematics.json", files)
        for name in ka.RENDER_NAMES:
            self.assertIn(f"renders/kinematics/{name}", files)

    def test_front_kinematic_invariants(self):
        f = self.report["front"]
        fs = f["summary"]
        fg = f["geometry"]
        self.assertEqual(len(f["heave_curve"]), 51)
        self.assertEqual(len(f["ackermann_curve"]), 16)
        self.assertLessEqual(fs["camber_full_bump_deg"], -1.5)
        self.assertGreaterEqual(fs["camber_full_bump_deg"], -5.0)
        self.assertAlmostEqual(fs["camber_ride_deg"], 0.0, places=3)
        self.assertLessEqual(fs["max_abs_bump_steer_straight_deg"], 0.25)
        self.assertGreaterEqual(fs["full_lock_ackermann_pct"], 70.0)
        self.assertLessEqual(fs["full_lock_ackermann_pct"], 92.0)
        self.assertGreaterEqual(fs["roll_center_z_ride_mm"], 40.0)
        self.assertLessEqual(fs["roll_center_z_ride_mm"], 150.0)
        # True above-ground RC crosses ground in bump (~+73 mm) and reaches ~-192 mm at +240 mm bump
        self.assertLess(fs["roll_center_z_bump_mm"], 0.0)
        self.assertGreater(fs["roll_center_z_strap_droop_mm"], 300.0)
        self.assertGreater(fs["roll_center_ground_crossing_dz_mm"], 50.0)
        self.assertGreater(fs["bump_striker_onset_dz_mm"], 80.0)
        self.assertGreater(fs["motion_ratio_ride"], 0.45)
        self.assertLess(fs["motion_ratio_ride"], 0.58)
        self.assertLess(fs["cv_outer_max_deg"], 45.0)
        self.assertLess(fs["cv_inner_max_strap_240_deg"], 30.0)
        self.assertLess(fs["cv_inner_max_hard_deg"], 32.0)
        self.assertLess(fs["half_shaft_plunge_mm"], 20.0)
        self.assertGreater(fg["kpi_deg"], 4.0)
        # Caster sensitivity confirms +5.5 deg alignment across BOTH lock signs (-32 & +32 deg)
        cs = f["caster_sensitivity"]
        self.assertGreater(cs["recommended_mech_trail_mm"], 35.0)
        self.assertLess(cs["recommended_outer_wheel_camber_at_full_lock_deg"], cs["frozen_outer_wheel_camber_at_full_lock_deg"])
        self.assertEqual(cs["recommended_cv_outer_worst_at_240_steer_deg"], -32.0)
        self.assertLess(cs["recommended_cv_outer_worst_at_240_strap_deg"], 45.0)
        self.assertLess(cs["recommended_cv_inner_worst_at_240_strap_deg"], 30.0)
        self.assertGreater(cs["recommended_cv_outer_worst_at_260_hard_deg"], 45.0)
        self.assertLess(cs["recommended_straight_bump_steer_max_deg"], 0.1)

    def test_rear_kinematic_and_articulation_invariants(self):
        r = self.report["rear"]
        rs = r["summary"]
        self.assertEqual(len(r["heave_curve"]), 66)
        self.assertEqual(rs["grid_pose_count"], 729)
        self.assertLess(rs["heave_max_abs_dx_mm"], 0.01)
        self.assertGreater(rs["motion_ratio_ride"], 0.78)
        self.assertLess(rs["motion_ratio_ride"], 0.90)
        self.assertGreater(rs["anti_squat_ride_pct"], 30.0)
        self.assertLess(rs["anti_squat_ride_pct"], 60.0)
        self.assertGreater(rs["roll_center_z_ride_mm"], 500.0)
        self.assertLess(rs["roll_center_z_ride_mm"], 750.0)
        # True above-ground rear RC stays in a tight ~101 mm band (593..694 mm)
        self.assertGreater(rs["roll_center_z_droop_mm"], 550.0)
        self.assertLess(rs["roll_center_z_bump_mm"], 720.0)
        # Exact -325 mm strap droop station persisted
        self.assertEqual(r["strap_droop_station"]["dz_mm"], -325)
        # Roll steer: tiny positive oversteer at ride, transitioning to stabilizing negative understeer at bump
        self.assertLess(abs(rs["roll_steer_ride_deg_per_deg"]), 0.08)
        self.assertLess(rs["roll_steer_bump_deg_per_deg"], 0.0)
        self.assertGreater(rs["cross_max_axle_roll_deg"], 15.0)
        self.assertAlmostEqual(rs["cv_pinion_max_deg"], self.rear_shaft["max_pinion"]["pinion_deg"], places=2)
        self.assertGreater(rs["cv_angle_margin_deg"], 2.0)
        self.assertGreater(rs["prop_compression_reserve_mm"], 10.0)
        self.assertGreater(rs["prop_extension_reserve_mm"], 25.0)
        self.assertLess(rs["max_constraint_residual_mm"], 1e-5)

    def test_travel_limit_mesh_manifold_connectivity_and_sweeps(self):
        self.assertEqual(self.mesh["part_count"], 16)
        self.assertEqual(self.mesh["uv"]["uv_out_of_bounds"], 0)
        self.assertGreater(self.mesh["uv"]["min_uv_tri_area"], 0.0)
        for name, st in self.mesh["parts"].items():
            self.assertEqual(st["non_manifold_edges"], 0, name)
            self.assertGreater(st["triangles"], 0, name)
        cl = self.mesh["clearances"]
        self.assertEqual(cl["unintended_overlaps"], {})
        self.assertEqual(cl["front_sweep"]["strap_overlaps"], [])
        self.assertEqual(cl["rear_sweep"]["strap_overlaps"], [])
        self.assertTrue(cl["synthetic_intrusion_detected"])
        self.assertEqual(cl["front_sweep"]["front_poses"], 468)
        self.assertEqual(cl["rear_sweep"]["rear_poses"], 392)
        self.assertEqual(len(cl["kinematics_internal_mates"]), 8)
        self.assertTrue(all(cl["kinematics_internal_mates"].values()))
        # Bowed full-bump front strap clearance verified
        self.assertGreaterEqual(cl["front_sweep"]["bowed_strap_full_bump_clearance"]["mm"], 15.0)
        # Striker pads engage air-bump shafts cleanly while preserving >=15 mm canister clearance
        self.assertGreaterEqual(cl["front_sweep"]["striker_canister_min_clear_mm"]["mm"], 15.0)
        self.assertGreaterEqual(cl["front_sweep"]["striker_full_bump_engagement_mm"], 30.0)
        self.assertGreaterEqual(cl["rear_sweep"]["striker_canister_min_clear_mm"]["mm"], 15.0)
        self.assertGreaterEqual(cl["rear_sweep"]["striker_full_bump_engagement_mm"], 35.0)
        # Exact agreement between Blender 3D sweeps and analytical solver
        self.assertAlmostEqual(
            cl["front_sweep"]["strap_lengths_mm"]["-240"],
            self.report["front"]["summary"]["limit_strap_taut_240_mm"],
            delta=0.05,
        )
        self.assertAlmostEqual(
            cl["rear_sweep"]["strap_lengths_mm"]["-325"],
            self.report["rear"]["summary"]["limit_strap_taut_325_mm"],
            delta=0.05,
        )

    def test_phase05_jbeam_handoff_physics_consistency(self):
        jb = self.report["phase05_jbeam_handoff"]
        for end in ("front", "rear"):
            c = jb[end]
            kw_calc = c["sprung_corner_mass_kg"] * (2.0 * math.pi * c["target_ride_freq_hz"]) ** 2
            self.assertAlmostEqual(c["wheel_rate_Nm"], kw_calc, delta=2.0)
            keff_calc = c["wheel_rate_Nm"] / (c["motion_ratio_ride"] ** 2)
            self.assertAlmostEqual(c["effective_coilover_rate_Nm"], keff_calc, delta=2.0)
            # Dual-rate series spring identity: 1/k_prim + 1/k_helper ≈ 1/k_eff
            k_series = 1.0 / (1.0 / c["jbeam_primary_spring_Nm"] + 1.0 / c["jbeam_helper_spring_Nm"])
            self.assertAlmostEqual(k_series, c["effective_coilover_rate_Nm"], delta=600.0)
            self.assertAlmostEqual(c["coilover_bump_Nsm"] + c["bypass_bump_Nsm"], c["total_bump_damping_Nsm"], delta=150)
            self.assertAlmostEqual(c["coilover_rebound_Nsm"] + c["bypass_rebound_Nsm"], c["total_rebound_damping_Nsm"], delta=150)

    def test_fault_injection_rejects_bad_bump_steer_or_cv_limit(self):
        bad_pf = copy.deepcopy(self.pf_cfg)
        bad_pf["steering"]["rack_inner_L"][2] += 0.08
        with self.assertRaises(AssertionError):
            ka.compute_front_kinematics(self.cfg, bad_pf)

        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["kinematic_gates"]["front_inner_cv_strap_limit_deg"] = 25.0
        with self.assertRaises(AssertionError):
            ka.compute_front_kinematics(bad_cfg, self.pf_cfg)

    def test_fault_injection_rejects_overlap_disconnect_or_tight_strap(self):
        orig_load = ka.load_json

        # 1. Static overlap
        bad1 = copy.deepcopy(self.mesh)
        bad1["clearances"]["unintended_overlaps"] = {"stratos_limit_strap_front_L": ["upper A arm.001"]}
        with patch.object(ka, "load_json", side_effect=lambda rel: bad1 if rel.endswith("kinematics_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                ka.build_report(stage=False, stage_parents=False)

        # 2. Disconnected clevis-to-strap mate
        bad2 = copy.deepcopy(self.mesh)
        bad2["clearances"]["kinematics_internal_mates"]["stratos_limit_strap_rear_L / stratos_strap_clevis_rear_upper_L"] = False
        with patch.object(ka, "load_json", side_effect=lambda rel: bad2 if rel.endswith("kinematics_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                ka.build_report(stage=False, stage_parents=False)

        # 3. Strap clearance below gate
        bad3 = copy.deepcopy(self.mesh)
        bad3["clearances"]["front_sweep"]["min_strap_moving_clearance"]["mm"] = 8.0
        with patch.object(ka, "load_json", side_effect=lambda rel: bad3 if rel.endswith("kinematics_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                ka.build_report(stage=False, stage_parents=False)

    def test_compare_builds_detects_tampered_plot_pixel(self):
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            (tdir / "kinematics_mesh.json").write_text(json.dumps(self.mesh), encoding="utf-8")
            for name in ka.RENDER_NAMES:
                im = Image.open(ROOT / "renders/kinematics" / name).convert("RGB")
                if name == "front_kinematics.png":
                    px = im.getpixel((12, 12))
                    im.putpixel((12, 12), ((px[0] + 1) % 256, px[1], px[2]))
                im.save(tdir / name)
            with self.assertRaisesRegex(AssertionError, "Pixel difference"):
                ka.compare_builds(tdir, ROOT / "renders/kinematics")


if __name__ == "__main__":
    unittest.main()
