"""Unit tests for Phase 10 Body Physics (deformable panels, glazing fracture, DAE splits & live BeamNG)."""

from __future__ import annotations

import json
import sys
import unittest
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestBodyPhysics(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import body_audit as ba

        cls.ba = ba
        cls.mesh = json.loads((ROOT / "tests/validation/body_mesh.json").read_text(encoding="utf-8"))
        cls.fit = json.loads((ROOT / "tests/validation/body_fit.json").read_text(encoding="utf-8"))
        cls.live = json.loads((ROOT / "tests/validation/body_live.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/body.json").read_text(encoding="utf-8"))
        cls.int_report = json.loads((ROOT / "tests/validation/interior.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend", "mechanical_blend"):
            self.assertEqual(fp[key]["sha256"], self.int_report["frozen_parents"][key]["sha256"])
        self.assertEqual(
            fp["interior_blend"]["sha256"],
            self.int_report["blender_assets"]["production_blend"]["sha256"],
        )

    def test_body_dae_topology_uvs_and_zero_collision(self) -> None:
        self.assertEqual(self.mesh["mesh_count"], 22)
        self.assertEqual(self.mesh["total_vertices"], 4198)
        self.assertEqual(self.mesh["total_triangles"], 8160)
        self.assertEqual(self.mesh["total_non_manifold_edges"], 0)
        self.assertEqual(self.mesh["total_uv_out_of_bounds"], 0)
        self.assertTrue((ROOT / "blender/production/STRATOS_BODY.blend").exists())

        dae = self.ba.verify_body_dae_integrity()
        self.assertEqual(dae["up_axis"], "Z_UP")
        self.assertEqual(dae["node_count"], 22)
        self.assertEqual(dae["valid_uv_triangles"], 8160)
        self.assertEqual(dae["collision_with_prior_daes"], 0)
        self.assertEqual(dae["missing_bindings"], 0)
        self.assertEqual(dae["missing_materials"], 0)

    def test_body_mod_files_and_fracture_art_reproducible(self) -> None:
        hashes = self.ba.verify_body_mod_reproducibility()
        self.assertEqual(len(hashes), 6)
        for rel in hashes:
            self.assertTrue((ROOT / rel).exists())

    def test_jbeam_mass_conservation_cg_clearances_and_mirrors(self) -> None:
        jb = self.ba.verify_jbeam_structure_and_mass()
        self.assertEqual(jb["panel_count"], 10)
        self.assertEqual(jb["body_mass_kg"], 485.0)
        self.assertEqual(jb["replaced_ballast_mass_kg"], 485.0)
        self.assertLessEqual(max(abs(x) for x in jb["vehicle_cg_shift_mm"]), 15.0)
        self.assertGreaterEqual(jb["min_collision_node_to_frame_mm"], 80.0)
        self.assertEqual(jb["glass_deform_group_count"], 6)
        self.assertGreaterEqual(jb["break_group_count"], 20)

    def test_panel_fit_bounds_and_bilateral_symmetry(self) -> None:
        self.assertEqual(set(self.fit.keys()), set(self.ba.EXPECTED_PANELS))
        for panel, nodes in self.fit.items():
            self.assertLessEqual(max(nodes.values()), 45.0, panel)
        for base in ("fender", "bed", "door"):
            l_max = max(self.fit[f"stratos_bp_{base}L"].values())
            r_max = max(self.fit[f"stratos_bp_{base}R"].values())
            self.assertAlmostEqual(l_max, r_max, delta=1.0)

    def test_glazing_all_six_panes_and_deformable_door_mirrors(self) -> None:
        glass = self.live["glazing_fracture_all_6_panes"]
        self.assertEqual(set(glass["deform_group_damage"].keys()), self.ba.EXPECTED_GLASS_GROUPS)
        for dg, dmg in glass["deform_group_damage"].items():
            self.assertGreater(dmg, 0.0, f"Glass deformGroup did not trigger: {dg}")
        self.assertTrue(glass["cockpit_readable_through_cracked_windshield"])

        for side, left_m in (("L", 3.5), ("R", -3.5)):
            m = self.live["door_mirror_targets"][side]
            self.assertEqual(m["camera"], "driver")
            self.assertEqual(m["fov"], 55)
            self.assertAlmostEqual(m["rear_m"], 8.0, delta=0.1)
            self.assertAlmostEqual(m["left_m"], left_m, delta=0.1)
            self.assertTrue(m["visible"])

    def test_crash_deformation_modularity_and_compat_live_gates(self) -> None:
        self.assertEqual(self.live["instability_events"], 0)
        self.assertEqual(self.live["vehicle_errors"], [])
        self.assertEqual(self.live["static_settle"]["broken_beams"], 0)
        self.assertEqual(self.live["driving_integrity"]["broken_beams"], 0)
        self.assertGreaterEqual(self.live["driving_integrity"]["verified_speed_kmh"], 80.0)
        self.assertFalse(self.live["side_impact_pickup_50kmh"]["floating_door_trim_observed"])
        self.assertTrue(self.live["rear_impact_wall_55kmh"]["rear_rack_and_spares_intact_on_frame"])
        self.assertTrue(self.live["frontal_barrier_benchmark_50kmh"]["stratos_body_physics"]["hood_rear_hinges_held"])
        self.assertAlmostEqual(self.live["modular_panel_removal"]["measured_mass_reduction_kg"], 145.0, delta=0.2)
        self.assertEqual(self.live["backward_compat_interior_preview"]["nodes"], 449)
        self.assertEqual(self.live["backward_compat_interior_preview"]["broken_beams"], 0)

    def test_negative_control_rejects_broken_glass_or_instability(self) -> None:
        bad_live = deepcopy(self.live)
        bad_live["glazing_fracture_all_6_panes"]["deform_group_damage"]["bp_crack_windshield"] = 0.0
        with self.assertRaises(AssertionError):
            self.ba.assert_phase10_gates(self.mesh, self.fit, bad_live)

        bad_live2 = deepcopy(self.live)
        bad_live2["instability_events"] = 1
        with self.assertRaises(AssertionError):
            self.ba.assert_phase10_gates(self.mesh, self.fit, bad_live2)

    def test_evidence_audit_passes_and_tracks_all_artifacts(self) -> None:
        tracked = self.ba.audit()
        self.assertGreaterEqual(len(tracked), 32)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
