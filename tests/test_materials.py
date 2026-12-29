"""Unit tests for Phase 11 Materials (PBR v1.5 textures, UV density, paintability, wear, anti-glare & day/night)."""
from __future__ import annotations

import json
import sys
import unittest
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))


class TestMaterials(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import materials_audit as ma

        cls.ma = ma
        cls.spec = json.loads((ROOT / "engineering/materials/materials_spec.json").read_text(encoding="utf-8"))
        cls.uv = json.loads((ROOT / "tests/validation/materials_uv.json").read_text(encoding="utf-8"))
        cls.live = json.loads((ROOT / "tests/validation/materials_live.json").read_text(encoding="utf-8"))
        cls.report = json.loads((ROOT / "tests/validation/materials.json").read_text(encoding="utf-8"))
        cls.body_report = json.loads((ROOT / "tests/validation/body.json").read_text(encoding="utf-8"))

    def test_frozen_parents_unchanged(self) -> None:
        fp = self.report["frozen_parents"]
        for key in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend", "mechanical_blend", "interior_blend"):
            self.assertEqual(fp[key]["sha256"], self.body_report["frozen_parents"][key]["sha256"])
        self.assertEqual(
            fp["body_blend"]["sha256"],
            self.body_report["blender_assets"]["production_blend"]["sha256"],
        )

    def test_textures_master_production_parity_and_zero_missing(self) -> None:
        info = self.ma.verify_textures_and_zero_missing()
        self.assertEqual(info["production_texture_count"], 64)
        self.assertEqual(info["source_master_count"], 64)
        self.assertEqual(info["missing_texture_count"], 0)
        self.assertGreaterEqual(info["referenced_texture_paths"], 50)
        self.assertLessEqual(info["max_tileable_wrap_ratio"], 1.25)
        self.assertLessEqual(info["exhaust_ti_wear_blue_dominant_pct"], 25.0)

    def test_pbr_100_materials_reproducible_paintable_and_antiglare(self) -> None:
        info = self.ma.verify_pbr_materials_and_reproducibility(self.spec)
        self.assertEqual(info["pbr_material_count"], 100)
        self.assertEqual(info["custom_base_materials_covered"], 50)
        self.assertEqual(info["duplicate_keys_with_prior_materials"], 0)
        self.assertTrue(info["all_dynamic_cubemap_enabled"])
        self.assertEqual(info["skins_verified"], ["factory", "baja_wear"])
        self.assertEqual(info["live_paintable_materials"], ["stratos_paint_orange", "stratos_paint_copper"])

    def test_uv_density_and_zero_missing_or_oob_uvs(self) -> None:
        self.assertEqual(self.uv["total_meshes"], 200)
        self.assertEqual(self.uv["missing_uv_meshes"], 0)
        self.assertEqual(self.uv["oob_uv_meshes"], 0)
        self.assertEqual(self.uv["per_dae"]["stratos_mechanical.dae"]["collapsed_uv_triangles"], 0)
        self.assertEqual(self.uv["per_dae"]["stratos_interior.dae"]["collapsed_uv_triangles"], 0)
        self.assertEqual(self.uv["per_dae"]["stratos_body.dae"]["collapsed_uv_triangles"], 0)
        self.assertLessEqual(self.uv["primary_bilateral_lr_max_asymmetry_pct"], 1.0)
        self.assertGreaterEqual(self.uv["per_dae"]["stratos_exterior.dae"]["base_td_1024_median_px_per_m"], 500.0)
        self.assertGreaterEqual(self.uv["per_dae"]["stratos_interior.dae"]["base_td_1024_median_px_per_m"], 800.0)
        self.assertGreaterEqual(self.uv["per_dae"]["stratos_mechanical.dae"]["effective_detail_min_px_per_m"], 512.0)
        self.assertGreaterEqual(self.uv["per_dae"]["stratos_body.dae"]["effective_detail_min_px_per_m"], 512.0)

    def test_blender_materials_showcase_and_renders_present(self) -> None:
        self.assertTrue((ROOT / "blender/production/STRATOS_MATERIALS.blend").exists())
        for rf in self.ma.RENDER_FILES:
            p = ROOT / "renders/materials" / rf
            self.assertTrue(p.exists(), f"Missing Phase 11 render: {rf}")
            self.assertGreater(p.stat().st_size, 50_000, f"Unexpectedly tiny render: {rf}")

    def test_live_beamng_day_night_paint_wear_and_compat_gates(self) -> None:
        self.assertEqual(self.live["instability_events"], 0)
        self.assertEqual(self.live["vehicle_material_errors"], 0)
        self.assertEqual(self.live["missing_textures"], 0)
        self.assertEqual(self.live["daylight_factory"]["nodes"], 618)
        self.assertEqual(self.live["daylight_factory"]["beams"], 3688)
        self.assertEqual(self.live["daylight_factory"]["broken_beams"], 0)
        self.assertTrue(self.live["daylight_factory"]["dash_and_steering_glare_eliminated"])
        self.assertTrue(self.live["live_paint_swap"]["instance_diffuse_verified"])
        self.assertTrue(self.live["daylight_baja_wear"]["stone_chip_dust_wear_verified"])
        self.assertTrue(self.live["daylight_baja_wear"]["exhaust_heat_patina_verified"])
        self.assertLess(self.live["midnight_night_scene"]["sun_elevation_deg"], -40.0)
        self.assertTrue(self.live["midnight_night_scene"]["night_fracture_glare_clear_sightline"])
        self.assertGreaterEqual(self.live["midnight_night_scene"]["night_fracture_windshield_diff_pct"], 3.0)
        self.assertEqual(self.live["backward_compat_body_physics"]["broken_beams"], 0)

    def test_negative_controls_reject_missing_textures_or_night_glare_failure(self) -> None:
        tex_info = self.ma.verify_textures_and_zero_missing()
        mat_info = self.ma.verify_pbr_materials_and_reproducibility(self.spec)

        bad_tex = deepcopy(tex_info)
        bad_tex["missing_texture_count"] = 1
        with self.assertRaises(AssertionError):
            self.ma.assert_phase11_gates(self.spec, self.uv, bad_tex, mat_info, self.live)

        bad_live = deepcopy(self.live)
        bad_live["midnight_night_scene"]["night_fracture_glare_clear_sightline"] = False
        with self.assertRaises(AssertionError):
            self.ma.assert_phase11_gates(self.spec, self.uv, tex_info, mat_info, bad_live)

        bad_live2 = deepcopy(self.live)
        bad_live2["vehicle_material_errors"] = 1
        with self.assertRaises(AssertionError):
            self.ma.assert_phase11_gates(self.spec, self.uv, tex_info, mat_info, bad_live2)

    def test_evidence_audit_passes_and_tracks_all_artifacts(self) -> None:
        tracked = self.ma.audit()
        self.assertGreaterEqual(len(tracked), 90)
        for rel in tracked:
            self.assertTrue((ROOT / rel).exists(), f"Missing tracked artifact: {rel}")


if __name__ == "__main__":
    unittest.main()
