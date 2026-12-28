"""Unit tests for Phase 07 Production Exterior (Blender meshes, gaps, thickness, hinges, glazing, clearances, DAE & BeamNG)."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestExterior(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import exterior_audit as ea

        cls.ea = ea
        cls.spec = json.loads((ROOT / "engineering/exterior/exterior_spec.json").read_text(encoding="utf-8"))
        cls.mesh = json.loads((ROOT / "tests/validation/exterior_mesh.json").read_text(encoding="utf-8"))
        cls.plan = json.loads((ROOT / "tests/validation/exterior_plan.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/exterior.json").read_text(encoding="utf-8"))
        cls.dp_report = json.loads((ROOT / "tests/validation/driveable_prototype.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend"):
            self.assertEqual(fp[key]["sha256"], self.dp_report["frozen_parents"][key]["sha256"])

    def test_editable_source_and_production_blend_separate(self) -> None:
        src = self.report["blender_assets"]["source_blend"]
        prd = self.report["blender_assets"]["production_blend"]
        self.assertTrue((ROOT / src["path"]).exists())
        self.assertTrue((ROOT / prd["path"]).exists())
        self.assertNotEqual(src["sha256"], prd["sha256"])

    def test_lod0_topology_uvs_and_smooth_collada_dae(self) -> None:
        topo = self.mesh["topology_and_uv"]
        self.assertEqual(topo["mesh_count"], 67)
        self.assertGreaterEqual(topo["total_triangles"], 15000)
        self.assertLessEqual(topo["total_triangles"], 85000)
        self.assertEqual(topo["total_non_manifold_edges"], 0)
        self.assertEqual(topo["uv_out_of_bounds"], 0)
        self.assertGreaterEqual(topo["mean_uv_coverage_fraction"], 0.35)
        self.assertLessEqual(topo["uv_lr_max_asymmetry_pct"], 2.0)
        self.assertTrue(self.mesh["collada_export"]["smooth_corner_normals"])

        dae = self.ea.verify_exterior_dae_integrity()
        self.assertEqual(dae["up_axis"], "Z_UP")
        self.assertEqual(dae["node_count"], 67)
        self.assertEqual(dae["material_count"], 14)
        self.assertEqual(dae["combined_3dae_node_count"], 116)
        self.assertEqual(dae["collision_with_prior_daes"], 0)
        self.assertEqual(dae["missing_flexbodies"], 0)
        self.assertEqual(dae["missing_materials"], 0)

    def test_preview_mod_files_reproducible_and_additive(self) -> None:
        hashes = self.ea.verify_preview_mod_reproducibility()
        self.assertEqual(len(hashes), 4)
        for rel in hashes:
            self.assertTrue((ROOT / rel).exists())

    def test_panel_gaps_within_production_tolerance(self) -> None:
        gaps = self.mesh["panel_gaps_mm"]
        stats = self.mesh["panel_gap_seam_stats"]
        self.assertEqual(len(gaps), 12)
        self.assertEqual(len(stats), 12)
        for name, val in gaps.items():
            self.assertTrue(3.0 <= val <= 6.5, f"{name} gap {val} mm out of [3.0, 6.5] mm")
        for suf in ("L", "R"):
            for seam in ("hood_to_fender", "fender_to_door", "door_to_bedside", "roof_to_cant_rail"):
                self.assertLessEqual(stats[f"{seam}_{suf}"]["p95_mm"], 6.5)
            self.assertLessEqual(stats[f"door_to_rocker_{suf}"]["p95_mm"], 7.5)
            self.assertGreaterEqual(stats[f"door_to_bedside_{suf}"]["stations_sampled"], 20)

    def test_panel_wall_thicknesses_match_spec(self) -> None:
        th = self.mesh["panel_thickness_mm"]
        self.assertEqual(len(th), 20)
        for nm in (
            "stratos_hood",
            "stratos_fender_FL",
            "stratos_fender_FR",
            "stratos_door_L",
            "stratos_door_R",
            "stratos_bedside_L",
            "stratos_bedside_R",
            "stratos_sail_L",
            "stratos_sail_R",
        ):
            self.assertAlmostEqual(th[nm], 3.5, delta=0.35)
        for nm in ("stratos_roof", "stratos_eyebrow_FL", "stratos_eyebrow_FR"):
            self.assertAlmostEqual(th[nm], 4.0, delta=0.25)
        for nm in ("stratos_wheeltub_FL", "stratos_wheeltub_FR"):
            self.assertAlmostEqual(th[nm], 3.0, delta=0.25)
        for nm in ("stratos_windshield", "stratos_doorglass_L", "stratos_doorglass_R", "stratos_backlight"):
            self.assertAlmostEqual(th[nm], 5.5, delta=0.25)
        for nm in ("stratos_headlight_glass_L", "stratos_headlight_glass_R"):
            self.assertAlmostEqual(th[nm], 3.0, delta=0.25)

    def test_door_and_hood_hinge_swings_collision_free(self) -> None:
        sw = self.mesh["closure_swings"]
        dsw = sw["door_swing_0_to_62_deg"]
        hsw = sw["hood_swing_0_to_50_deg"]
        self.assertIn("stratos_door_handle_L", dsw["moving_parts"])
        self.assertIn("stratos_mirror_L", dsw["moving_parts"])
        self.assertEqual(dsw["total_overlaps"], 0)
        self.assertGreaterEqual(dsw["min_clearances_mm"]["stratos_fender_FL"], 4.0)
        self.assertGreaterEqual(dsw["min_clearances_mm"]["stratos_eyebrow_FL"], 20.0)
        self.assertGreaterEqual(dsw["min_clearances_mm"]["stratos_rocker_L"], 0.5)
        self.assertEqual(hsw["total_overlaps"], 0)
        self.assertGreaterEqual(hsw["min_clearances_mm"]["stratos_windshield"], 30.0)
        self.assertGreaterEqual(hsw["min_clearances_mm"]["stratos_windshield_seal"], 20.0)
        self.assertGreaterEqual(hsw["min_clearances_mm"]["stratos_cowl_panel"], 5.0)
        self.assertGreaterEqual(hsw["min_clearances_mm"]["stratos_fender_FL"], 3.0)
        self.assertGreaterEqual(hsw["min_clearances_mm"]["stratos_fender_FR"], 3.0)

    def test_wheel_860_pose_clearances_and_front_tub_relief(self) -> None:
        f468 = self.mesh["clearances"]["front_468_poses"]
        r392 = self.mesh["clearances"]["rear_392_poses"]
        occ = self.mesh["clearances"]["occupant_clearance_mm"]
        self.assertEqual(f468["poses_evaluated"], 468)
        self.assertEqual(f468["collisions"], 0)
        self.assertGreaterEqual(f468["overall_min_mm"], 16.0)
        self.assertGreaterEqual(f468["min_clearances_mm"]["stratos_wheeltub_F"], 18.0)
        self.assertEqual(r392["poses_evaluated"], 392)
        self.assertEqual(r392["collisions"], 0)
        self.assertGreaterEqual(r392["overall_min_mm"], 22.0)
        self.assertGreater(occ["helmet_crown_to_roof_mm"], 100.0)
        self.assertGreater(occ["helmet_side_to_doorglass_mm"], 100.0)

    def test_calibrated_plan_silhouette_offsets_resolved(self) -> None:
        # Blockout nose offset (+15 px) reduced to <= 5 px; waist and tail within tolerance
        self.assertLessEqual(abs(self.plan["102"]["phase07_width_delta_px"]), 5)
        self.assertLess(abs(self.plan["102"]["phase07_width_delta_px"]), abs(self.plan["102"]["phase02_blockout_delta_px"]))
        self.assertLessEqual(abs(self.plan["455"]["phase07_width_delta_px"]), 6)
        self.assertLessEqual(abs(self.plan["868"]["phase07_width_delta_px"]), 4)

    def test_beamng_live_visual_verification_and_audit(self) -> None:
        live = self.report["beamng_live"]
        self.assertEqual(live["jbeam_warnings"], 0)
        self.assertEqual(live["flexbody_errors"], 0)
        self.assertEqual(live["missing_materials"], 0)
        self.assertEqual(live["lua_errors"], 0)
        self.assertEqual(live["instability_events"], 0)
        self.assertEqual(live["live_counts"]["flexbodies"], 115)
        self.assertEqual(live["live_counts"]["broken_beams"], 0)
        self.assertEqual(live["driveable_prototype_backward_compat"]["jbeam_warnings"], 0)

        tracked = self.ea.audit()
        self.assertGreaterEqual(len(tracked), 24)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
