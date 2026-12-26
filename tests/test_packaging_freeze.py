"""Unit and fault-injection tests for Phase 03 Packaging Freeze (BeamNG scope)."""
import copy
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = str(ROOT / "scripts/automation")
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

import packaging_freeze_audit as pfa


class PackagingFreezeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = pfa.load_json("engineering/chassis/packaging_freeze.json")
        cls.blockout = pfa.load_json("tests/validation/blockout.json")
        cls.rear_shaft = pfa.load_json("tests/validation/rear_shaft.json")
        cls.mesh = pfa.load_json("tests/validation/packaging_freeze_mesh.json")
        cls.report = pfa.load_json("tests/validation/packaging_freeze.json")

    def test_live_replay_matches_saved_report(self):
        recomputed = pfa.build_report(stage=False)
        self.assertEqual(recomputed, self.report)

    def test_audit_verifies_all_artifacts_and_renders(self):
        files = pfa.audit(stage=False)
        self.assertIn("blender/master/STRATOS_PACKAGING_FREEZE_SOURCE.blend", files)
        self.assertIn("blender/production/STRATOS_PACKAGING_FREEZE.blend", files)
        self.assertIn("tests/validation/packaging_freeze.json", files)
        for name in pfa.RENDER_NAMES:
            self.assertIn(f"renders/packaging_freeze/{name}", files)

    def test_cv_and_driveline_gates(self):
        dl = self.report["driveline"]
        self.assertLess(dl["front_cv"]["max_outer_deg"], 45.0)
        self.assertAlmostEqual(dl["front_cv"]["max_outer_deg"], 43.237, places=2)
        self.assertLess(dl["front_cv"]["max_inner_deg"], 32.0)
        self.assertLess(dl["front_cv"]["max_inner_at_240mm_strap_deg"], 30.0)
        self.assertLess(dl["front_cv"]["plunge_mm"], 20.0)
        self.assertAlmostEqual(dl["rear_cv"]["max_pinion_deg"], 34.401, places=2)
        self.assertGreater(dl["rear_cv"]["angle_margin_deg"], 2.0)
        self.assertGreater(dl["rear_cv"]["compression_reserve_mm"], 10.0)
        self.assertGreater(dl["rear_cv"]["extension_reserve_mm"], 25.0)
        self.assertLess(dl["front_prop"]["static_angle_deg"], 5.0)

    def test_steering_bump_steer_and_ackermann_invariants(self):
        st = self.report["steering"]
        self.assertLessEqual(st["max_abs_bump_steer_deg"], 0.25)
        self.assertGreaterEqual(st["full_lock_ackermann_pct"], 70.0)
        self.assertLessEqual(st["full_lock_ackermann_pct"], 92.0)
        self.assertEqual(len(st["bump_steer_curve"]), 26)
        self.assertAlmostEqual(
            self.mesh["clearances"]["steering_sweep"]["ride_inner_lock_rack_shift_mm"],
            st["rack_half_stroke_mm"],
            delta=0.05,
        )

    def test_mass_ledger_conservation_and_moments(self):
        ml = self.report["mass_ledger"]
        curb = ml["curb_reconciled"]
        su = ml["sprung_vs_unsprung"]
        # Exact sum of front+rear, left+right, sprung+unsprung, and JBeam groups
        self.assertAlmostEqual(curb["front_kg"] + curb["rear_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(curb["left_kg"] + curb["right_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(su["sprung_kg"] + su["unsprung_total_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(su["unsprung_front_kg"] + su["unsprung_rear_kg"], su["unsprung_total_kg"], delta=0.02)
        group_sum = sum(g["mass_kg"] for g in ml["jbeam_node_groups"].values())
        self.assertAlmostEqual(group_sum, curb["total_kg"], delta=0.06)
        # Moment check: rear_kg * wheelbase == total_kg * cg_y
        self.assertAlmostEqual(curb["rear_kg"] * pfa.L, curb["total_kg"] * curb["cg_m"][1], delta=0.06)
        # Distributed inertia sanity (roll < yaw ~ pitch for long-wheelbase prerunner)
        inert = curb["inertia_kg_m2"]
        self.assertGreater(inert["roll_Iyy"], 600.0)
        self.assertGreater(inert["pitch_Ixx"], 3000.0)
        self.assertGreater(inert["yaw_Izz"], 3000.0)
        # No double-counting of stratos_shoe
        tb = ml["transfer_case_frozen_breakdown_kg"]
        self.assertAlmostEqual(tb["frozen_total_kg"], 59.220, delta=0.002)

    def test_mesh_manifold_and_clearances(self):
        self.assertGreaterEqual(self.mesh["part_count"], 25)
        self.assertEqual(self.mesh["uv"]["uv_out_of_bounds"], 0)
        self.assertGreater(self.mesh["uv"]["min_uv_tri_area"], 0.0)
        for name, stats in self.mesh["parts"].items():
            self.assertEqual(stats["non_manifold_edges"], 0, name)
            self.assertGreater(stats["triangles"], 0, name)
        cl = self.mesh["clearances"]
        self.assertEqual(cl["unintended_overlaps"], {})
        self.assertEqual(cl["steering_sweep"]["overlaps"], [])
        self.assertEqual(cl["rear_sweep"]["exhaust_overlaps"], [])
        self.assertTrue(cl["synthetic_intrusion_detected"])
        self.assertEqual(cl["steering_sweep"]["front_poses"], 468)
        self.assertEqual(cl["rear_sweep"]["rear_poses"], 392)

    def test_fault_injection_rejects_perturbed_steering_bump_steer(self):
        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["steering"]["rack_inner_L"][2] += 0.08  # +80 mm vertical error -> severe bump steer
        with self.assertRaises(AssertionError):
            pfa.compute_steering_kinematics(bad_cfg)

    def test_fault_injection_rejects_overlap_or_stale_master(self):
        bad_mesh = copy.deepcopy(self.mesh)
        bad_mesh["clearances"]["unintended_overlaps"] = {"stratos_steering_rack": ["Front prop"]}
        orig_load = pfa.load_json

        def fake_load(rel):
            if rel.endswith("packaging_freeze_mesh.json"):
                return bad_mesh
            return orig_load(rel)

        with patch.object(pfa, "load_json", side_effect=fake_load):
            with self.assertRaises(AssertionError):
                pfa.build_report(stage=False)

        bad_mesh2 = copy.deepcopy(self.mesh)
        bad_mesh2["master_sha256"] = "0" * 64
        with patch.object(pfa, "load_json", side_effect=lambda rel: bad_mesh2 if rel.endswith("packaging_freeze_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                pfa.build_report(stage=False)

    def test_fault_injection_rejects_excessive_cv_limit_and_mass_overrun(self):
        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["cv_and_clearance_gates"]["front_outer_cv_limit_deg"] = 40.0
        with self.assertRaises(AssertionError):
            pfa.compute_cv_and_driveline(bad_cfg, self.rear_shaft)

        bad_cfg2 = copy.deepcopy(self.cfg)
        bad_cfg2["mass_reconciliation"]["curb_tolerance_pct"] = 0.5
        with self.assertRaises(AssertionError):
            pfa.compute_mass_ledger(bad_cfg2, self.blockout, self.mesh)


if __name__ == "__main__":
    unittest.main()
