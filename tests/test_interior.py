"""Unit tests for Phase 09 Interior & Cockpit (Blender meshes, ergonomics, eye-line, mirrors, animations, Collada DAE & BeamNG)."""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestInteriorCockpit(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import interior_audit as ia

        cls.ia = ia
        cls.spec = json.loads((ROOT / "engineering/interior/interior_spec.json").read_text(encoding="utf-8"))
        cls.mesh = json.loads((ROOT / "tests/validation/interior_mesh.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/interior.json").read_text(encoding="utf-8"))
        cls.mech_report = json.loads((ROOT / "tests/validation/mechanical.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend"):
            self.assertEqual(fp[key]["sha256"], self.mech_report["frozen_parents"][key]["sha256"])
        self.assertEqual(
            fp["mechanical_blend"]["sha256"],
            self.mech_report["blender_assets"]["production_blend"]["sha256"],
        )

    def test_editable_source_and_production_blend_separate(self) -> None:
        src = self.report["blender_assets"]["source_blend"]
        prd = self.report["blender_assets"]["production_blend"]
        self.assertTrue((ROOT / src["path"]).exists())
        self.assertTrue((ROOT / prd["path"]).exists())
        self.assertNotEqual(src["sha256"], prd["sha256"])
        self.assertGreaterEqual(self.mesh["source_live_modifiers_count"], 10)

    def test_lod0_topology_uvs_and_smooth_collada_dae(self) -> None:
        topo = self.mesh["topology_and_uv"]
        self.assertEqual(topo["mesh_count"], 34)
        self.assertEqual(topo["flexbody_count"], 27)
        self.assertEqual(topo["animated_prop_count"], 7)
        self.assertGreaterEqual(topo["total_triangles"], 20000)
        self.assertLessEqual(topo["total_triangles"], 90000)
        self.assertEqual(topo["total_non_manifold_edges"], 0)
        self.assertEqual(topo["uv_out_of_bounds"], 0)
        self.assertGreaterEqual(topo["mean_uv_coverage_fraction"], 0.40)
        self.assertLessEqual(topo["uv_lr_max_asymmetry_pct"], 1.0)
        self.assertTrue(self.mesh["collada_export"]["smooth_corner_normals"])

        dae = self.ia.verify_interior_dae_integrity()
        self.assertEqual(dae["up_axis"], "Z_UP")
        self.assertEqual(dae["node_count"], 34)
        self.assertEqual(dae["valid_uv_triangles"], topo["total_triangles"])
        self.assertEqual(dae["flexbody_node_count"], 27)
        self.assertEqual(dae["animated_prop_node_count"], 7)
        self.assertEqual(dae["custom_material_count"], 17)
        self.assertEqual(dae["builtin_mirror_material_count"], 2)
        self.assertEqual(dae["combined_5dae_node_count"], 227)
        self.assertEqual(dae["collision_with_prior_daes"], 0)
        self.assertEqual(dae["missing_bindings"], 0)
        self.assertEqual(dae["missing_materials"], 0)

    def test_interior_mod_files_reproducible_and_additive(self) -> None:
        hashes = self.ia.verify_interior_mod_reproducibility()
        self.assertEqual(len(hashes), 6)
        for rel in hashes:
            self.assertTrue((ROOT / rel).exists())

    def test_helmet_and_knee_ergonomic_clearances(self) -> None:
        ec = self.mesh["ergonomics_and_clearances"]
        for side in ("L", "R"):
            h = ec["helmet_clearances"][side]
            self.assertEqual(h["helmet_overlap_count"], 0)
            self.assertGreaterEqual(h["helmet_to_roof_mm"], 60.0)
            self.assertGreaterEqual(h["helmet_to_cage_mm"], 40.0)
            self.assertGreaterEqual(h["helmet_to_cage_padding_mm"], 40.0)
            self.assertGreaterEqual(h["helmet_to_headrest_mm"], 10.0)
            self.assertGreaterEqual(h["helmet_to_side_glass_mm"], 40.0)
            k = ec["knee_clearances"][side]
            self.assertGreaterEqual(k["min_knee_gap_mm"], 30.0)

    def test_eyeline_and_all_three_mirror_sightlines(self) -> None:
        ec = self.mesh["ergonomics_and_clearances"]
        eye = ec["eyeline"]
        self.assertIsNone(eye["horizontal_blocker"])
        self.assertGreaterEqual(eye["first_downward_deg"], 6.0)
        self.assertGreaterEqual(eye["first_upward_clear_deg"], 12.0)

        mir = ec["mirrors"]
        for key in ("left_wing_mirror", "right_wing_mirror", "interior_rearview_mirror"):
            self.assertTrue(mir[key]["clear_sightline"], f"Mirror sightline obstructed: {key}")

    def test_cross_assembly_and_animation_sweep_clearances(self) -> None:
        ec = self.mesh["ergonomics_and_clearances"]
        self.assertEqual(ec["non_mating_overlap_count"], 0)
        self.assertEqual(ec["animation_sweep_overlap_count"], 0)
        self.assertGreaterEqual(len(ec["non_mating_clearances_mm"]), 24)
        self.assertEqual(len(ec["animation_sweeps"]), 7)
        for nm, sw in ec["animation_sweeps"].items():
            self.assertGreater(sw["min_clearance_mm"], 0.0, f"Animated control overlap: {nm}")

    def test_animated_prop_and_mirror_jbeam_bindings(self) -> None:
        jb = json.loads((ROOT / "mod/vehicles/stratos/stratos_interior.jbeam").read_text(encoding="utf-8"))
        all_props = []
        for pname, pdata in jb.items():
            if pname == "stratos_frame_interior":
                continue
            for row in pdata.get("props", [])[1:]:
                if isinstance(row, list):
                    all_props.append((row[0], row[1], row[2], row[3], row[4], row[5], row[11]))
        self.assertEqual(len(all_props), 7)
        by_mesh = {m: (f, r0, rx, ry, br, mult) for f, m, r0, rx, ry, br, mult in all_props}
        self.assertEqual(by_mesh["stratos_int_steering_wheel"], ("steering", "ref", "ref_left", "ref_up", {"x": 21.47, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_int_pedal_throttle"], ("throttle", "ref", "ref_left", "ref_up", {"x": 0, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_int_pedal_brake"], ("brake", "ref", "ref_left", "ref_up", {"x": 0, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_int_shifter_lever"], ("gear_A", "ref", "ref_left", "ref_up", {"x": 0, "y": 0, "z": 0}, 2.0))
        self.assertEqual(by_mesh["stratos_int_handbrake_lever"], ("parkingbrake", "ref", "ref_left", "ref_up", {"x": 0, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_int_tcase_lever"], ("transfercase_state", "ref", "ref_left", "ref_up", {"x": 0, "y": 0, "z": 0}, 1.0))
        self.assertEqual(by_mesh["stratos_int_tach_needle"], ("rpm", "ref", "ref_left", "ref_up", {"x": 12, "y": 0, "z": 0}, 240 / 7000))

        mirrors = jb["stratos_interior"]["mirrors"][1:] + jb["stratos_door_trim"]["mirrors"][1:]
        self.assertEqual(len(mirrors), 3)
        self.assertEqual({row[0] for row in mirrors}, {"stratos_int_rearview_mirror", "stratos_int_mirror_glass_L", "stratos_int_mirror_glass_R"})

    def test_detents_and_dial_follow_actual_prop_clamp_order(self):
        rows = self.ia.int_gen.build_interior_mod_files()["stratos_interior.jbeam"]["stratos_interior"]["props"][1:]
        def angle(func, value):
            row = next(r for r in rows if r[0] == func)
            return round((min(row[9], max(row[8], row[11]*value)) + row[10]) * sum(row[6].values()), 3)
        self.assertEqual([angle("gear_A", i/10) for i in range(11)], [14, 8.4, 2.8, -2.8, -8.4] + [-14]*6)
        self.assertEqual([angle("rpm", i) for i in (0, 3500, 7000, 8500)], [0, -120, -240, -240])

    def test_cutaway_omits_door_parts_and_clear_glazing_is_local(self):
        files = self.ia.int_gen.build_interior_mod_files()
        for key in ("stratos_mod", "stratos_door_trim"):
            self.assertTrue(files["interior_preview.pc"]["parts"][key])
            self.assertEqual(files["interior_cutaway.pc"]["parts"][key], "")
        jb = files["stratos_interior.jbeam"]
        self.assertEqual(len(jb["stratos_door_trim"]["flexbodies"][1:]), 4)
        overrides = [r for r in jb["stratos_exterior_cockpit"]["flexbodies"][1:] if len(r) == 4]
        self.assertEqual(len(overrides), 6)
        for row in overrides:
            self.assertEqual(row[3]["materialOverride"], [["stratos_glass_laminated", "stratos_int_clear_glass"]])

    def test_visibility_and_steering_regressions(self):
        from copy import deepcopy
        data = deepcopy(self.mesh)
        ec = data["ergonomics_and_clearances"]
        ec["eyeline"]["first_downward_deg"] = 2.0
        with self.assertRaises(AssertionError):
            self.ia.assert_phase09_gates(self.spec, data, self.report["beamng_live"])
        ec["eyeline"]["first_downward_deg"] = 10.0
        self.ia.assert_phase09_gates(self.spec, data, self.report["beamng_live"])
        ec["animation_sweeps"]["stratos_int_steering_wheel"]["angles_deg"] = [-450,-270,-90,0,90,270,450]
        with self.assertRaises(AssertionError):
            self.ia.assert_phase09_gates(self.spec, data, self.report["beamng_live"])

    def test_target_positions_and_distinct_wing_aim(self):
        targets = self.report["beamng_live"]["mirror_targets"]
        for side, left in (("L", 3.5), ("C", 0), ("R", -3.5)):
            self.assertEqual(targets[side]["camera"], "driver")
            self.assertEqual(targets[side]["target"], "pickup")
            self.assertAlmostEqual(targets[side]["rear"], 8.0, delta=0.1)
            self.assertAlmostEqual(targets[side]["left"], left, delta=0.1)
        m = self.spec["mirrors"]
        self.assertGreater(m["wing_yaw_deg"]["R"], m["wing_yaw_deg"]["L"])

    def test_reject_stale_input(self):
        from copy import deepcopy
        data = deepcopy(self.report["beamng_live"])
        data["samples"]["M1"]["channels"]["gear_A"]["input"] = 0.3
        with self.assertRaises(AssertionError):
            self.ia.assert_phase09_gates(self.spec, self.mesh, data)

    def test_beamng_live_verification_and_evidence_audit(self) -> None:
        live = self.report["beamng_live"]
        self.assertEqual(live["samples"]["final"]["flex"], 164)
        self.assertEqual(live["samples"]["cutaway"]["flex"], 93)
        self.assertEqual(len(live["captures"]), 9)
        tracked = self.ia.audit()
        self.assertGreaterEqual(len(tracked), 26)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
