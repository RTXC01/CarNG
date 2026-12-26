"""Unit tests for Phase 05 Rolling Chassis (JBeam, Collada DAE, stability audit, and BeamNG telemetry)."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestRollingChassis(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import generate_rolling_chassis as gen
        import rolling_chassis_audit as rca

        cls.gen = gen
        cls.rca = rca
        cls.spec = json.loads((ROOT / "engineering/chassis/rolling_chassis.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/rolling_chassis.json").read_text(encoding="utf-8"))
        cls.pf_report = json.loads((ROOT / "tests/validation/packaging_freeze.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend"):
            self.assertEqual(fp[key]["sha256"], self.pf_report["frozen_parents"][key]["sha256"])

    def test_jbeam_generation_deterministic_and_valid(self) -> None:
        summary, mod_hashes = self.rca.verify_mod_reproducibility()
        self.assertEqual(len(mod_hashes), 19)
        self.assertEqual(summary["explicit_node_count"], 171)
        self.assertEqual(summary["pressure_wheel_node_count"], 256)
        self.assertEqual(summary["torsionbar_count"], 2)
        self.assertEqual(summary["flexbody_count"], 37)
        self.assertGreater(summary["min_beam_length_m"], 0.05)
        self.assertLess(summary["max_nodal_lambda_k_over_m"], 8.0e6)
        self.assertLess(summary["max_nodal_lambda_d_over_m"], 1500.0)
        self.assertAlmostEqual(summary["analytical_total_mass_kg"], 2324.37, places=1)

    def test_dae_matches_all_jbeam_flexbodies_and_materials(self) -> None:
        dae = self.report["dae_audit"]
        self.assertEqual(dae["up_axis"], "Z_UP")
        self.assertEqual(dae["dae_node_count"], 37)
        self.assertEqual(dae["jbeam_flexbody_count"], 37)
        self.assertEqual(dae["missing_flexbodies"], 0)
        self.assertEqual(dae["missing_materials"], 0)
        self.assertGreater(self.report["mesh_summary"]["total_triangles"], 10000)
        self.assertLess(self.report["mesh_summary"]["total_triangles"], 60000)

    def test_beamng_60s_settle_stability(self) -> None:
        s60 = self.report["beamng_live"]["settle_60s_test"]
        self.assertGreaterEqual(s60["duration_s"], 60.0)
        self.assertEqual(s60["instability_events"], 0)
        self.assertEqual(s60["broken_beams"], 0)
        self.assertEqual(s60["damage"], 0.0)
        self.assertLess(s60["settled_speed_ms"], 0.01)
        self.assertLess(s60["position_drift_mm"], 1.0)
        self.assertLess(self.report["gate_results"]["max_ride_height_delta_mm"], 20.0)

    def test_beamng_mass_and_corner_scales(self) -> None:
        mb = self.report["beamng_live"]["mass_and_balance"]
        self.assertAlmostEqual(mb["live_total_mass_kg"], 2324.36, delta=1.0)
        self.assertAlmostEqual(mb["front_weight_pct"] + mb["rear_weight_pct"], 100.0, places=2)
        self.assertAlmostEqual(mb["left_weight_pct"] + mb["right_weight_pct"], 100.0, places=2)
        self.assertLess(abs(mb["left_weight_pct"] - 50.0), 1.0)
        self.assertEqual(mb["part_origin_masses_kg"]["stratos_steering"], 29.0)
        self.assertEqual(mb["part_origin_masses_kg"]["stratos_brake_F"] + mb["part_origin_masses_kg"]["stratos_brake_R"], 74.0)

    def test_beamng_steering_sweep_and_ackermann(self) -> None:
        st = self.report["beamng_live"]["steering_sweep_test"]
        self.assertEqual(st["instability_events"], 0)
        self.assertTrue(28.0 <= abs(st["left_full_lock"]["FL_inner_deg"]) <= 33.0)
        self.assertTrue(28.0 <= abs(st["right_full_lock"]["FR_inner_deg"]) <= 33.0)
        self.assertGreater(st["left_full_lock"]["ackermann_pct"], 75.0)
        self.assertGreater(st["right_full_lock"]["ackermann_pct"], 75.0)
        self.assertLess(abs(st["return_to_center"]["FL_deg"]), 1.0)
        self.assertLess(abs(st["return_to_center"]["FR_deg"]), 1.0)

    def test_beamng_suspension_drop_and_travel_limits(self) -> None:
        dr = self.report["beamng_live"]["suspension_drop_tests"]
        for key in ("heave_bounce_test", "extreme_airborne_drop_test"):
            self.assertEqual(dr[key]["broken_beams"], 0)
            self.assertEqual(dr[key]["instability_events"], 0)
        air = dr["extreme_airborne_drop_test"]
        self.assertGreater(air["front_shock_stroke_mm"], 200.0)
        self.assertGreater(air["rear_shock_stroke_mm"], 300.0)
        self.assertAlmostEqual(air["front_airbump_engagement_past_onset_mm"], 12.8, places=1)
        self.assertAlmostEqual(air["rear_airbump_engagement_past_onset_mm"], 17.9, places=1)

    def test_beamng_tire_pressure_monotonic_response(self) -> None:
        tp = self.report["beamng_live"]["tire_pressure_test"]
        self.assertEqual(tp["instability_events"], 0)
        c12, c28, c40 = tp["cases"]["12_psi"], tp["cases"]["28_psi"], tp["cases"]["40_psi"]
        self.assertGreater(c12["deflect_FL_mm"], c28["deflect_FL_mm"])
        self.assertGreater(c28["deflect_FL_mm"], c40["deflect_FL_mm"])
        self.assertGreater(c12["deflect_RL_mm"], c28["deflect_RL_mm"])
        self.assertGreater(c28["deflect_RL_mm"], c40["deflect_RL_mm"])
        # Heavier rear axle deflects more than lighter front axle at every pressure
        for c in (c12, c28, c40):
            self.assertGreater(c["deflect_RL_mm"], c["deflect_FL_mm"])
        self.assertGreaterEqual(tp["front_delta_12_to_40_mm"], 10.0)
        self.assertGreaterEqual(tp["rear_delta_12_to_40_mm"], 3.0)

    def test_audit_matches_saved_report_and_renders(self) -> None:
        tracked = self.rca.audit()
        self.assertGreaterEqual(len(tracked), 30)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
