"""Unit tests for Phase 06 Driveable Prototype (powertrain JBeam, Collada DAE, BeamNG live telemetry)."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestDriveablePrototype(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import driveable_prototype_audit as dpa
        import generate_driveable_prototype as dp_gen

        cls.dpa = dpa
        cls.dp_gen = dp_gen
        cls.spec = json.loads((ROOT / "engineering/powertrain/driveable_prototype.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/driveable_prototype.json").read_text(encoding="utf-8"))
        cls.rc_report = json.loads((ROOT / "tests/validation/rolling_chassis.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend"):
            self.assertEqual(fp[key]["sha256"], self.rc_report["frozen_parents"][key]["sha256"])

    def test_jbeam_generation_deterministic_and_powertrain_graph_valid(self) -> None:
        summary, mod_hashes = self.dpa.verify_mod_reproducibility()
        self.assertEqual(len(mod_hashes), 29)
        dp_cfg = summary["driveable_prototype_config"]
        self.assertEqual(dp_cfg["explicit_node_count"], 191)
        self.assertEqual(dp_cfg["pressure_wheel_node_count"], 256)
        self.assertEqual(dp_cfg["torsionbar_count"], 2)
        self.assertEqual(dp_cfg["flexbody_count"], 48)
        self.assertEqual(dp_cfg["powertrain_device_count"], 17)
        self.assertEqual(dp_cfg["verified_container_beams"], ["fuelTank"])
        self.assertEqual(len(dp_cfg["verified_break_triggers"]), 10)
        self.assertEqual(
            dp_cfg["verified_deform_groups"],
            ["mainEngine", "mainEngine_supercharger", "oilpan_damage", "radiator_damage"],
        )
        self.assertLess(dp_cfg["max_nodal_lambda_k_over_m"], 8.0e6)
        self.assertLess(dp_cfg["max_nodal_lambda_d_over_m"], 1500.0)
        self.assertAlmostEqual(sum(dp_cfg["part_masses_kg"].values()), dp_cfg["analytical_dry_mass_kg"], places=1)
        self.assertAlmostEqual(dp_cfg["analytical_wet_mass_kg"], 2324.37, places=1)

    def test_dual_dae_matches_all_flexbodies_and_materials(self) -> None:
        dae = self.report["dae_audit"]
        self.assertEqual(dae["missing_flexbodies"], 0)
        self.assertEqual(dae["missing_materials"], 0)
        self.assertEqual(dae["daes"]["stratos_rolling_chassis.dae"]["node_count"], 37)
        self.assertEqual(dae["daes"]["stratos_powertrain.dae"]["node_count"], 12)
        self.assertEqual(dae["combined_dae_node_count"], 49)
        self.assertEqual(dae["jbeam_flexbody_count"], 48)
        self.assertGreater(self.report["powertrain_mesh_summary"]["total_triangles"], 2000)

    def test_beamng_v8_supercharged_dyno_and_mass_balance(self) -> None:
        dyno = self.report["beamng_live"]["engine_dyno"]
        mb = self.report["beamng_live"]["mass_and_balance"]
        self.assertTrue(815.0 <= dyno["peak_power_hp"] <= 885.0)
        self.assertTrue(1000.0 <= dyno["peak_torque_Nm"] <= 1105.0)
        self.assertGreater(dyno["supercharger_max_boost_psi"], 12.0)
        self.assertAlmostEqual(mb["live_total_mass_kg"], 2324.36, delta=1.0)
        self.assertLess(abs(mb["left_weight_pct"] - 50.0), 1.0)
        self.assertAlmostEqual(mb["fuel_volume_L"], 47.0, delta=0.5)

    def test_beamng_4wd_acceleration_and_top_speed(self) -> None:
        a4 = self.report["beamng_live"]["acceleration_4wd_wot"]
        self.assertEqual(a4["broken_beams"], 0)
        self.assertEqual(a4["instability_events"], 0)
        self.assertLess(a4["t_0_100_kmh_s"], 5.5)
        self.assertLess(a4["quarter_mile_s"], 13.0)
        self.assertGreater(a4["max_speed_kmh"], 220.0)
        self.assertEqual(a4["transfercase_F_mode"], "connected")

    def test_beamng_six_gears_and_manual_override(self) -> None:
        d6 = self.report["beamng_live"]["automatic_six_gear_cruise_D"]
        mo = self.report["beamng_live"]["manual_override_PRNDSM"]
        self.assertEqual(d6["gears_verified"], [1, 2, 3, 4, 5, 6])
        self.assertEqual(d6["broken_beams"], 0)
        self.assertEqual(d6["instability_events"], 0)
        self.assertEqual(mo["upshift_gears_held"], ["M1", "M2", "M3", "M4", "M5", "M6"])
        self.assertIn("M4", mo["downshift_gears_verified"])
        self.assertTrue(mo["overrev_downshift_protection_verified"])
        self.assertEqual(mo["broken_beams"], 0)
        self.assertEqual(mo["instability_events"], 0)

    def test_beamng_reverse_and_braking(self) -> None:
        rv = self.report["beamng_live"]["reverse_gear_test"]
        br = self.report["beamng_live"]["braking_100_to_0"]
        self.assertEqual(rv["gear_index"], -1)
        self.assertGreater(rv["max_reverse_kmh"], 50.0)
        self.assertEqual(rv["broken_beams"], 0)
        self.assertLessEqual(br["stop_dist_100_norm_m"], 58.0)
        self.assertGreater(br["avg_decel_g"], 0.60)
        self.assertEqual(br["broken_beams"], 0)

    def test_beamng_selectable_2wd_vs_4wd_drive_modes(self) -> None:
        a4 = self.report["beamng_live"]["acceleration_4wd_wot"]
        a2 = self.report["beamng_live"]["drive_mode_2wd_rwd"]
        self.assertEqual(a2["transfercase_F_mode"], "disconnected")
        self.assertEqual(a2["transfercase_state"], 1)
        self.assertEqual(a4["transfercase_F_mode"], "connected")
        self.assertEqual(a4["transfercase_state"], 0)
        self.assertGreater(a2["front_torque_reduction_vs_4wd_pct"], 95.0)
        self.assertLess(a4["t_0_100_kmh_s"], a2["t_0_100_kmh_s"])

    def test_beamng_normal_cooling_and_failure_paths(self) -> None:
        cn = self.report["beamng_live"]["cooling_normal_equilibrium"]
        fp = self.report["beamng_live"]["failure_paths"]
        self.assertLess(cn["max_coolant_C"], 110.0)
        self.assertLess(cn["max_cyl_wall_C"], 145.0)
        self.assertTrue(cn["electric_fan_activated"])
        self.assertFalse(cn["thermal_damage"])

        cf = fp["cooling_radiator_failure"]
        self.assertTrue(cf["radiator_leak_flag"])
        self.assertLess(cf["end_coolant_mass_kg"], 2.0)
        self.assertGreater(cf["max_cyl_wall_C"], 145.0)
        self.assertTrue(cf["piston_rings_damaged"])
        self.assertEqual(cf["instability_events"], 0)

        dl = fp["driveline_driveshaft_R_break"]
        self.assertTrue(dl["driveshaft_R_is_broken"])
        self.assertLess(dl["rwd_2wd_max_kmh"], 5.0)
        self.assertTrue(dl["switched_to_4wd_limp_home"])
        self.assertGreater(dl["awd_limp_max_kmh"], 20.0)
        self.assertEqual(dl["instability_events"], 0)

        fs = fp["fuel_starvation"]
        self.assertTrue(fs["is_stalled"])
        self.assertEqual(fs["end_rpm"], 0.0)
        self.assertEqual(fs["instability_events"], 0)

    def test_rolling_chassis_backward_compatibility(self) -> None:
        rcb = self.report["beamng_live"]["rolling_chassis_backward_compat"]
        self.assertEqual(rcb["nodes"], 429)
        self.assertEqual(rcb["beams"], 2696)
        self.assertEqual(rcb["jbeam_warnings"], 0)
        self.assertEqual(rcb["flexbody_errors"], 0)
        self.assertAlmostEqual(rcb["live_mass_kg"], 2324.36, delta=1.0)

    def test_audit_matches_saved_report_and_renders(self) -> None:
        tracked = self.dpa.audit()
        self.assertGreaterEqual(len(tracked), 40)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
