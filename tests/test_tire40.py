"""Check the optional Baja 40 package against the reviewed assets."""
import hashlib
import json
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MOD = ROOT / "mod/vehicles/stratos"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


class Baja40Tests(unittest.TestCase):
    def test_optional_fitment(self):
        size = read(ROOT / "engineering/chassis/tire40.json")
        base = read(ROOT / "engineering/vehicle_spec.json")["wheel"]
        self.assertEqual(size["bead"], base["bead"])
        self.assertEqual(read(ROOT / "tests/validation/tire40_study.json")["study"], size)
        parts = read(MOD / "stratos_race40.jbeam")
        config = read(MOD / "baja_40.pc")["parts"]
        original = read(MOD / "electronics_baja.pc")["parts"]
        self.assertEqual({k for k in config if config.get(k) != original.get(k)}, {
            "stratos_wheel_F", "stratos_tire_F", "stratos_wheel_R", "stratos_tire_R",
            "stratos_ballast",
            "stratos_bp_fenderL", "stratos_bp_fenderR",
            "stratos_headlight_L", "stratos_headlight_R", "stratos_lighting",
        })
        for axle in ("F", "R"):
            wheel = parts[config["stratos_wheel_" + axle]]
            tire = config["stratos_tire_" + axle]
            self.assertEqual(wheel["slots2"][1][3], tire)
            settings = next(r for r in parts[tire]["pressureWheels"] if "tireWidth" in r)
            self.assertEqual(settings["radius"] * 2, size["diameter"])
            self.assertEqual(settings["tireWidth"], size["section"])

    def test_export_matches_live_parts(self):
        report = read(ROOT / "tests/validation/tire40_mesh.json")
        live = read(ROOT / "tests/validation/tire40_live.json")
        export = report["export"]
        digest = hashlib.sha256((ROOT / export["dae_path"]).read_bytes()).hexdigest()
        self.assertEqual(digest, export["dae_sha256"])
        self.assertEqual(set(report["meshes"]), set(live["telemetry"]["meshes"]))
        self.assertEqual(len(report["meshes"]), 10)
        for check in report["static_checks"].values():
            self.assertEqual(check["crossings"], 0)
