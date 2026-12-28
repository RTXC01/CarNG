"""Unit tests for Phase 08 Mechanical Geometry (Blender meshes, clearances, animated props, Collada DAE & BeamNG)."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestMechanicalGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import mechanical_audit as ma

        cls.ma = ma
        cls.spec = json.loads((ROOT / "engineering/mechanical/mechanical_spec.json").read_text(encoding="utf-8"))
        cls.mesh = json.loads((ROOT / "tests/validation/mechanical_mesh.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/mechanical.json").read_text(encoding="utf-8"))
        cls.ext_report = json.loads((ROOT / "tests/validation/exterior.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend"):
            self.assertEqual(fp[key]["sha256"], self.ext_report["frozen_parents"][key]["sha256"])

    def test_editable_source_and_production_blend_separate(self) -> None:
        src = self.report["blender_assets"]["source_blend"]
        prd = self.report["blender_assets"]["production_blend"]
        self.assertTrue((ROOT / src["path"]).exists())
        self.assertTrue((ROOT / prd["path"]).exists())
        self.assertNotEqual(src["sha256"], prd["sha256"])
        self.assertGreaterEqual(self.mesh["source_live_modifiers_count"], 10)

    def test_lod0_topology_uvs_and_smooth_collada_dae(self) -> None:
        topo = self.mesh["topology_and_uv"]
        self.assertEqual(topo["mesh_count"], 77)
        self.assertEqual(topo["flexbody_count"], 70)
        self.assertEqual(topo["animated_prop_count"], 7)
        self.assertGreaterEqual(topo["total_triangles"], 30000)
        self.assertLessEqual(topo["total_triangles"], 105000)
        self.assertEqual(topo["total_non_manifold_edges"], 0)
        self.assertEqual(topo["uv_out_of_bounds"], 0)
        self.assertGreaterEqual(topo["mean_uv_coverage_fraction"], 0.45)
        self.assertEqual(topo["uv_lr_max_asymmetry_pct"], 0.0)
        self.assertTrue(self.mesh["collada_export"]["smooth_corner_normals"])

        dae = self.ma.verify_mechanical_dae_integrity()
        self.assertEqual(dae["up_axis"], "Z_UP")
        self.assertEqual(dae["node_count"], 77)
        self.assertEqual(dae["flexbody_node_count"], 70)
        self.assertEqual(dae["animated_prop_node_count"], 7)
        self.assertEqual(dae["material_count"], 18)
        self.assertEqual(dae["combined_4dae_node_count"], 193)
        self.assertEqual(dae["collision_with_prior_daes"], 0)
        self.assertEqual(dae["missing_bindings"], 0)
        self.assertEqual(dae["missing_materials"], 0)

    def test_mechanical_mod_files_reproducible_and_additive(self) -> None:
        hashes = self.ma.verify_mechanical_mod_reproducibility()
        self.assertEqual(len(hashes), 6)
        for rel in hashes:
            self.assertTrue((ROOT / rel).exists())

    def test_underside_belly_and_exhaust_clearances(self) -> None:
        cl = self.mesh["clearances"]
        self.assertGreaterEqual(cl["overall_belly_min_z_m"], 0.380)
        self.assertGreaterEqual(cl["belly_min_z_m"]["stratos_mech_underside_skids"], 0.380)
        self.assertGreaterEqual(cl["belly_min_z_m"]["stratos_mech_transfercase"], 0.420)
        self.assertGreaterEqual(cl["exhaust_to_spares_mm"], 18.0)
        self.assertGreaterEqual(cl["exhaust_to_rear_axle_mm"], 100.0)

    def test_brakes_spinning_rotor_and_caliper_clearances(self) -> None:
        cl = self.mesh["clearances"]
        for corner in ("FL", "FR", "RL", "RR"):
            self.assertGreaterEqual(cl["brakes_4corner_mm"][f"caliper_{corner}_to_wheel_barrel_mm"], 8.0)
            self.assertGreaterEqual(cl["brakes_4corner_mm"][f"caliper_{corner}_to_rotor_pad_gap_mm"], 2.0)

        jb = json.loads((ROOT / "mod/vehicles/stratos/stratos_mechanical.jbeam").read_text(encoding="utf-8"))
        bf_flex = {row[0]: row[1] for row in jb["stratos_brake_F_mech"]["flexbodies"][1:]}
        br_flex = {row[0]: row[1] for row in jb["stratos_brake_R_mech"]["flexbodies"][1:]}
        self.assertEqual(bf_flex["stratos_mech_rotor_FL"], ["wheel_FL"])
        self.assertEqual(bf_flex["stratos_mech_caliper_FL"], ["hub_FL"])
        self.assertEqual(br_flex["stratos_mech_rotor_RL"], ["wheel_RL"])
        self.assertEqual(br_flex["stratos_mech_caliper_RL"], ["axle_R"])

    def test_non_mating_and_exterior_envelope_clearances(self) -> None:
        cl = self.mesh["clearances"]
        self.assertEqual(cl["non_mating_overlap_count"], 0)
        nm = cl["non_mating_clearances_mm"]
        self.assertGreaterEqual(nm["swaybar_F_to_coolant"], 20.0)
        self.assertGreaterEqual(nm["swaybar_R_to_engine_block"], 100.0)
        self.assertGreaterEqual(nm["upperarm_FL_to_coilover_FL"], 10.0)
        self.assertGreaterEqual(nm["upperarm_FR_to_coilover_FR"], 10.0)
        self.assertGreaterEqual(nm["upperarm_FL_to_bypass_FL"], 10.0)
        self.assertGreaterEqual(nm["upperarm_FR_to_bypass_FR"], 10.0)
        self.assertGreaterEqual(nm["fan_L_to_radiator"], 2.0)
        self.assertGreaterEqual(nm["fan_R_to_radiator"], 2.0)
        self.assertGreaterEqual(nm["firewall_to_coolant"], 10.0)
        self.assertGreaterEqual(nm["firewall_to_charge"], 10.0)
        self.assertGreaterEqual(nm["firewall_to_fuelcell"], 10.0)
        self.assertGreaterEqual(nm["headers_to_frame"], 10.0)

        ec = cl["exterior_envelope_clearances_mm"]
        self.assertGreaterEqual(ec["supercharger_to_roof_mm"], 20.0)
        self.assertGreaterEqual(ec["charge_circuit_to_backlight_mm"], 15.0)
        self.assertGreaterEqual(ec["charge_circuit_to_roof_mm"], 20.0)
        self.assertGreaterEqual(ec["underside_skids_to_skidplate_F_mm"], 10.0)
        self.assertGreaterEqual(ec["radiator_to_hood_mm"], 20.0)
        self.assertGreaterEqual(ec["fuelcell_to_hood_mm"], 100.0)
        self.assertGreaterEqual(ec["front_tower_brace_to_hood_mm"], 20.0)

    def test_animated_prop_jbeam_bindings(self) -> None:
        jb = json.loads((ROOT / "mod/vehicles/stratos/stratos_mechanical.jbeam").read_text(encoding="utf-8"))
        all_props = []
        for pdata in jb.values():
            for row in pdata.get("props", [])[1:]:
                if isinstance(row, list):
                    all_props.append((row[0], row[1], row[5], row[11]))
        self.assertEqual(len(all_props), 7)
        by_mesh = {m: (f, br, mult) for f, m, br, mult in all_props}
        self.assertEqual(by_mesh["stratos_mech_pulley_crank"], ("rpmspin", {"x": -90, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_mech_pulley_sc"], ("rpmspin", {"x": -90, "y": 0, "z": 0}, 2.0))
        self.assertEqual(by_mesh["stratos_mech_pulley_alt"], ("rpmspin", {"x": -90, "y": 0, "z": 0}, 3.0))
        self.assertEqual(by_mesh["stratos_mech_pulley_wp"], ("rpmspin", {"x": -90, "y": 0, "z": 0}, -2.0))
        self.assertEqual(by_mesh["stratos_mech_fan_L"], ("radiatorFanSpin", {"x": 0, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_mech_fan_R"], ("radiatorFanSpin", {"x": 0, "y": 0, "z": 0}, -1.0))
        self.assertEqual(by_mesh["stratos_mech_driveshaft_F_spin"], ("driveshaft_F", {"x": -89.44, "y": 0, "z": 2.35}, 1.0))

    def test_beamng_live_verification_and_evidence_audit(self) -> None:
        live = self.report["beamng_live"]
        mc = live["mechanical_chassis"]
        mp = live["mechanical_preview"]
        self.assertEqual(mc["jbeam_warnings"], 0)
        self.assertEqual(mc["flexbody_errors"], 0)
        self.assertEqual(mc["prop_errors"], 0)
        self.assertEqual(mc["instability_events"], 0)
        self.assertEqual(mc["live_counts"]["flexbodies"], 70)
        self.assertEqual(mc["live_counts"]["props"], 7)
        self.assertEqual(mp["live_counts"]["flexbodies"], 137)
        self.assertEqual(mp["live_counts"]["props"], 7)
        self.assertGreater(mp["rolling_4wd_drive_check"]["speed_peak_kmh"], 100.0)
        self.assertEqual(mp["rolling_4wd_drive_check"]["broken_beams"], 0)
        self.assertEqual(live["exterior_preview_backward_compat"]["jbeam_warnings"], 0)

        tracked = self.ma.audit()
        self.assertGreaterEqual(len(tracked), 28)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
