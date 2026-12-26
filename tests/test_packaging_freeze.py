"""Unit and fault-injection tests for Phase 03 Packaging Freeze (BeamNG scope)."""
import copy
import json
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
    import packaging_freeze_audit as pfa
    import packaging_freeze_overlay as pfo
finally:
    if _added_path and SCRIPTS in sys.path:
        sys.path.remove(SCRIPTS)


class PackagingFreezeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = pfa.load_json("engineering/chassis/packaging_freeze.json")
        cls.blockout = pfa.load_json("tests/validation/blockout.json")
        cls.rear_shaft = pfa.load_json("tests/validation/rear_shaft.json")
        cls.mesh = pfa.load_json("tests/validation/packaging_freeze_mesh.json")
        cls.report = pfa.load_json("tests/validation/packaging_freeze.json")

    def test_live_replay_matches_saved_report(self):
        recomputed = pfa.build_report(stage=False, stage_parents=False)
        self.assertEqual(recomputed, self.report)

    def test_audit_verifies_all_artifacts_and_renders(self):
        files = pfa.audit(stage=False, stage_parents=False)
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
        self.assertAlmostEqual(curb["front_kg"] + curb["rear_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(curb["left_kg"] + curb["right_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(su["sprung_kg"] + su["unsprung_total_kg"], curb["total_kg"], delta=0.02)
        self.assertAlmostEqual(su["unsprung_front_kg"] + su["unsprung_rear_kg"], su["unsprung_total_kg"], delta=0.02)
        group_sum = sum(g["mass_kg"] for g in ml["jbeam_node_groups"].values())
        self.assertAlmostEqual(group_sum, curb["total_kg"], delta=0.06)
        self.assertAlmostEqual(curb["rear_kg"] * pfa.L, curb["total_kg"] * curb["cg_m"][1], delta=0.06)
        inert = curb["lumped_paired_x_inertia_estimate_kg_m2"]
        self.assertGreater(inert["roll_Iyy"], 600.0)
        self.assertGreater(inert["pitch_Ixx"], 3000.0)
        self.assertGreater(inert["yaw_Izz"], 3000.0)
        tb = ml["transfer_case_frozen_breakdown_kg"]
        self.assertAlmostEqual(tb["frozen_total_kg"], 59.220, delta=0.002)

    def test_mesh_manifold_connectivity_bumpstops_and_clearances(self):
        self.assertEqual(self.mesh["part_count"], 32)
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
        # All 20 internal freeze-to-freeze attachments connected (including exhaust hangers!)
        self.assertEqual(len(cl["freeze_internal_mates"]), 20)
        self.assertTrue(all(cl["freeze_internal_mates"].values()))
        # Front & rear hydraulic bump-stops engage at full bump with positive canister clearance
        bss = cl["bump_stop_sweep"]
        self.assertGreaterEqual(bss["front_canister_min_clear_mm"]["mm"], 15.0)
        self.assertGreaterEqual(bss["front_full_bump_striker_engagement_mm"], 25.0)
        self.assertGreaterEqual(bss["rear_canister_min_clear_mm"]["mm"], 15.0)
        self.assertGreaterEqual(bss["rear_full_bump_striker_engagement_mm"], 25.0)
        # Sub-clearances persisted in JSON
        self.assertIn("Basalt wheel eyebrow", cl["front_tire_body_breakdown_mm"])
        self.assertIn("Front clamshell", cl["front_tire_body_breakdown_mm"])
        self.assertIn("upper_A", cl["front_arm_casing_breakdown_mm"])
        self.assertIn("upper_B", cl["front_arm_casing_breakdown_mm"])

    def test_fault_injection_rejects_perturbed_steering_bump_steer(self):
        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["steering"]["rack_inner_L"][2] += 0.08
        with self.assertRaises(AssertionError):
            pfa.compute_steering_kinematics(bad_cfg)

    def test_fault_injection_rejects_overlap_disconnect_or_dead_bumpstop(self):
        orig_load = pfa.load_json

        # 1. Static unintended overlap
        bad_mesh = copy.deepcopy(self.mesh)
        bad_mesh["clearances"]["unintended_overlaps"] = {"stratos_steering_rack": ["Front prop"]}
        with patch.object(pfa, "load_json", side_effect=lambda rel: bad_mesh if rel.endswith("packaging_freeze_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                pfa.build_report(stage=False, stage_parents=False)

        # 2. Disconnected exhaust hanger (internal freeze mate loss)
        bad_mesh2 = copy.deepcopy(self.mesh)
        bad_mesh2["clearances"]["freeze_internal_mates"]["stratos_exhaust_pipe_L / stratos_exhaust_hanger_L"] = False
        with patch.object(pfa, "load_json", side_effect=lambda rel: bad_mesh2 if rel.endswith("packaging_freeze_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                pfa.build_report(stage=False, stage_parents=False)

        # 3. Non-engaging bump stop
        bad_mesh3 = copy.deepcopy(self.mesh)
        bad_mesh3["clearances"]["bump_stop_sweep"]["rear_full_bump_striker_engagement_mm"] = -4.7
        with patch.object(pfa, "load_json", side_effect=lambda rel: bad_mesh3 if rel.endswith("packaging_freeze_mesh.json") else orig_load(rel)):
            with self.assertRaises(AssertionError):
                pfa.build_report(stage=False, stage_parents=False)

    def test_fault_injection_rejects_excessive_cv_limit_and_mass_overrun(self):
        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["cv_and_clearance_gates"]["front_outer_cv_limit_deg"] = 40.0
        with self.assertRaises(AssertionError):
            pfa.compute_cv_and_driveline(bad_cfg, self.rear_shaft)

        bad_cfg2 = copy.deepcopy(self.cfg)
        bad_cfg2["mass_reconciliation"]["curb_tolerance_pct"] = 0.5
        with self.assertRaises(AssertionError):
            pfa.compute_mass_ledger(bad_cfg2, self.blockout, self.mesh)

    def test_compare_builds_detects_tampered_overlay_pixel(self):
        with tempfile.TemporaryDirectory() as td:
            tdir = Path(td)
            (tdir / "packaging_freeze_mesh.json").write_text(json.dumps(self.mesh), encoding="utf-8")
            for name in pfa.RENDER_NAMES:
                im = Image.open(ROOT / "renders/packaging_freeze" / name).convert("RGB")
                if name == "summary.png":
                    px = im.getpixel((10, 10))
                    im.putpixel((10, 10), ((px[0] + 1) % 256, px[1], px[2]))
                im.save(tdir / name)
            with self.assertRaisesRegex(AssertionError, "Pixel difference"):
                pfa.compare_builds(tdir, ROOT / "renders/packaging_freeze")


if __name__ == "__main__":
    unittest.main()
