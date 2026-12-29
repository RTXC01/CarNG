"""Validate the modular Stratos headlights Blender assets, BeamNG export, JBeam, and live checks."""

import hashlib
import json
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MOD = ROOT / "mod/vehicles/stratos"


def read(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


class HeadlightsTests(unittest.TestCase):
    def test_blender_geometry_and_wheel_sweep_report(self) -> None:
        report = read(ROOT / "tests/validation/headlights.json")
        self.assertEqual(report["triangles"], 30960)
        self.assertEqual(report["non_manifold"], 0)
        self.assertEqual(report["degenerate"], 0)
        self.assertEqual(report["self_intersections"], {})
        for key in ("source_uv", "baked_uv"):
            self.assertEqual(report[key]["out_of_bounds"], 0)
            self.assertEqual(report[key]["collapsed"], 0)
        for side in ("L", "R"):
            metrics = report["sides"][side]
            self.assertEqual(metrics["cover_contacts"], [])
            self.assertEqual(metrics["body_contacts"], [])
            self.assertEqual(metrics["lower_array_contacts"], [])
            self.assertEqual(metrics["baked_receiver_hits"], 0)
            self.assertTrue(all(v == 0 for v in metrics["withdrawal_mm"].values()))
            self.assertEqual(metrics["poses"], 234)
            for part in metrics["front_tire"].values():
                self.assertEqual(part["hits"], 0)
                self.assertGreater(part["min_vertex_mm"], 0)

    def test_dae_export_materials_and_zero_collisions(self) -> None:
        game = read(ROOT / "tests/validation/headlights_game.json")
        exp = game["export"]
        dae = ROOT / exp["dae_path"]
        self.assertTrue(dae.exists())
        self.assertEqual(hashlib.sha256(dae.read_bytes()).hexdigest(), exp["dae_sha256"])
        self.assertEqual(exp["mesh_count"], 16)
        self.assertEqual(exp["total_triangles"], 30960)
        self.assertEqual(game["dae_collisions_with_prior"], 0)
        self.assertEqual(game["missing_materials"], 0)
        for stats in game["meshes"].values():
            self.assertEqual(stats["non_manifold"], 0)

        hl_mats = read(MOD / "headlights.materials.json")
        self.assertEqual(sorted(hl_mats), game["new_materials"])
        prior_keys: set[str] = set()
        for mf in MOD.glob("*.materials.json"):
            if mf.name != "headlights.materials.json":
                prior_keys.update(read(mf).keys())
        self.assertEqual(set(hl_mats) & prior_keys, set())

    def test_modular_jbeam_slots_and_damage_wiring(self) -> None:
        parts = read(MOD / "stratos_headlights.jbeam")
        expected_parts = {
            "stratos_bp_fenderL_hlmod",
            "stratos_bp_fenderR_hlmod",
            "stratos_headlight_L_mod",
            "stratos_headlight_R_mod",
            "stratos_lighting_hlmod",
        }
        self.assertEqual(set(parts), expected_parts)

        total_spots = len(parts["stratos_lighting_hlmod"]["props"]) - 1
        for side in ("L", "R"):
            fender = parts[f"stratos_bp_fender{side}_hlmod"]
            slot_row = fender["slots2"][1]
            self.assertEqual(slot_row[0], f"stratos_headlight_{side}")
            self.assertEqual(slot_row[3], f"stratos_headlight_{side}_mod")
            mod_part = parts[f"stratos_headlight_{side}_mod"]
            self.assertEqual(mod_part["slotType"], f"stratos_headlight_{side}")
            # Sensor beam must disable mesh breaking so fender skin stays intact on lamp break.
            self.assertTrue(mod_part["beams"][1].get("disableMeshBreaking"))
            self.assertTrue(mod_part["beams"][1].get("disableTriangleBreaking"))
            glass_row = next(
                r for r in mod_part["flexbodies"][1:] if r[0] == f"stratos_hlmod_glass_{side}"
            )
            self.assertEqual(glass_row[3]["deformMaterialDamaged"], "stratos_bp_fracture")
            total_spots += len(mod_part["props"]) - 1
        self.assertEqual(total_spots, 21)

        pc = read(MOD / "baja_40.pc")["parts"]
        self.assertEqual(pc["stratos_bp_fenderL"], "stratos_bp_fenderL_hlmod")
        self.assertEqual(pc["stratos_bp_fenderR"], "stratos_bp_fenderR_hlmod")
        self.assertEqual(pc["stratos_headlight_L"], "stratos_headlight_L_mod")
        self.assertEqual(pc["stratos_headlight_R"], "stratos_headlight_R_mod")
        self.assertEqual(pc["stratos_lighting"], "stratos_lighting_hlmod")

    def test_live_beamng_verification_and_captures(self) -> None:
        game = read(ROOT / "tests/validation/headlights_game.json")
        live = read(ROOT / "tests/validation/headlights_live.json")
        self.assertEqual(live["errors"], 0)
        self.assertEqual(live["missing_materials"], 0)
        self.assertEqual(live["instability_events"], 0)
        self.assertEqual(set(live["baseline_telemetry"]["hlmod_meshes"]), set(game["meshes"]))
        self.assertEqual(live["baseline_telemetry"]["broken"], 0)

        rem = live["modular_removal_check"]
        self.assertEqual(rem["hlmod_count_before"], 16)
        self.assertEqual(rem["hlmod_count_after"], 10)
        self.assertEqual(rem["props_before"] - rem["props_after"], 3)
        self.assertEqual(rem["errors"], 0)
        self.assertEqual(rem["instability_events"], 0)

        dmg = live["damage_break_check"]
        self.assertTrue(dmg["deform_triggered"])
        self.assertTrue(dmg["disable_mesh_breaking"])
        self.assertTrue(dmg["fender_intact"])
        self.assertTrue(dmg["right_headlamp_lit"])

        self.assertEqual(live["backward_compat"]["errors"], 0)
        self.assertEqual(live["backward_compat"]["instability_events"], 0)
        for rel in live["screenshots"].values():
            p = ROOT / rel
            self.assertTrue(p.exists() and p.stat().st_size > 100000, f"Missing capture: {rel}")


if __name__ == "__main__":
    unittest.main()
