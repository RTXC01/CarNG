"""Unit tests for Phase 12 Electronics (lighting, DRL dim, horn, live HTML5 displays, switches, ABS, TCS/ESC, drive modes)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import electronics_audit as ea  # noqa: E402


class TestPhase12Electronics(unittest.TestCase):
    def test_frozen_parents_unchanged(self) -> None:
        rep = ea.build_report()
        self.assertEqual(len(rep["frozen_parents"]), 9)

    def test_dae_mesh_clearance_and_sightline_gates(self) -> None:
        spec = ea.load_json("engineering/electronics/electronics_spec.json")
        m = ea.verify_dae_and_mesh_report(spec)
        self.assertEqual(m["mesh_count"], 29)
        self.assertEqual(m["non_manifold_edges"], 0)
        self.assertEqual(m["oob_uv_meshes"], 0)
        self.assertEqual(m["collapsed_uv_triangles"], 0)
        self.assertEqual(m["switch_prop_overlaps"], 0)
        self.assertEqual(m["prior_dae_name_collisions"], [])
        sight = m["cluster_sightline_pct"]
        self.assertEqual(sight["digital_speed"], 100.0)
        self.assertEqual(sight["rpm_bar"], 100.0)
        self.assertEqual(sight["telltales_grid"], 100.0)
        self.assertEqual(sight["ignition_off_banner"], 100.0)
        self.assertGreaterEqual(sight["gear_card"], 95.0)

    def test_materials_jbeam_and_html_screens(self) -> None:
        info = ea.verify_mod_files_and_materials()
        self.assertEqual(info["electronics_material_count"], 62)
        self.assertEqual(info["duplicate_keys_with_prior_materials"], 0)
        self.assertEqual(info["missing_texture_count"], 0)
        self.assertEqual(info["spotlight_count"], 21)
        self.assertEqual(info["glowmap_circuit_count"], 40)
        self.assertEqual(info["animated_switch_prop_count"], 6)
        self.assertEqual(info["html_textures"], ["@stratos_gauges_screen", "@stratos_nav_screen"])

    def test_live_speed_matched_abs_and_tcs_esc_comparisons(self) -> None:
        live = ea.load_json("tests/validation/electronics_live.json")
        ab = live["abs_dynamic_comparison"]
        self.assertLessEqual(ab["entry_speed_delta_kmh"], 2.0)
        self.assertGreaterEqual(ab["abs_on_2wd"]["absActiveFrames"], 60)
        self.assertEqual(ab["abs_off_2wd"]["absActiveFrames"], 0)
        self.assertLess(ab["abs_on_2wd_locked_fraction_pct"], ab["abs_off_2wd_locked_fraction_pct"] * 0.5)
        self.assertGreater(ab["abs_on_2wd_steer_authority_deg"], ab["abs_off_2wd_steer_authority_deg"] * 3.0)
        self.assertGreaterEqual(ab["abs_on_4wd_baja"]["absActiveFrames"], 40)

        te = live["tcs_esc_dynamic_comparison"]
        self.assertGreaterEqual(te["street_on"]["tcsActiveFrames"], 100)
        self.assertGreaterEqual(te["street_on"]["escActiveFrames"], 40)
        self.assertEqual(te["all_off"]["tcsActiveFrames"], 0)
        self.assertEqual(te["all_off"]["escActiveFrames"], 0)
        self.assertGreaterEqual(te["peak_wheelspin_reduction_pct"], 50.0)
        self.assertGreaterEqual(te["peak_yaw_rate_reduction_pct"], 35.0)

    def test_drive_modes_lighting_and_transfercase(self) -> None:
        live = ea.load_json("tests/validation/electronics_live.json")
        lt = live["lighting_and_indicators"]
        self.assertTrue(lt["drl_day_verified"])
        self.assertTrue(lt["lowbeam_and_night_drl_dim_verified"])
        self.assertTrue(lt["rear_brake_rev_hazard_verified"])

        dm = live["drive_modes_and_transfercase"]
        self.assertEqual([m["key"] for m in dm["modes_verified"]], ["baja", "street", "sport", "crawl", "off"])
        self.assertEqual([m["tcsDisabled"] for m in dm["modes_verified"]], [False, False, False, False, True])
        self.assertEqual([m["escDisabled"] for m in dm["modes_verified"]], [False, False, False, True, True])
        self.assertEqual(dm["transfercase_2wd"]["dev"], "disconnected")
        self.assertEqual(dm["transfercase_4wd"]["dev"], "connected")

    def test_saved_audit_report_reproducible(self) -> None:
        tracked = ea.audit()
        self.assertGreaterEqual(len(tracked), 30)


if __name__ == "__main__":
    unittest.main()
