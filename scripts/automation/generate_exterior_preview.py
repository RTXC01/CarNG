"""Deterministic generator for Phase 07 Exterior Visual Shell preview files in BeamNG.drive 0.41.

Preserves all 29 Phase 05/06 files in `mod/vehicles/stratos/` 100% untouched by writing
only four additive Phase 07 files:
  - `mod/vehicles/stratos/exterior.materials.json`    (14 PBR v1.5 exterior materials)
  - `mod/vehicles/stratos/stratos_exterior_shell.jbeam` (mounts all 64 exterior flexbodies via `stratos_mod`)
  - `mod/vehicles/stratos/exterior_preview.pc`        (Phase 06 driveable V8 + Phase 07 visual exterior shell)
  - `mod/vehicles/stratos/info_exterior_preview.json` (config metadata)

Full deformable exterior panel JBeam nodes, breakable glass, and detachable closures are
scoped to Phase 10 (Body physics).

Usage:
  py scripts/automation/generate_exterior_preview.py [--deploy]
"""

from __future__ import annotations

import argparse
import copy
import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DEPLOY_DIR = Path(r"C:\Users\audiu\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\stratos\vehicles\stratos")
SPEC_PATH = ROOT / "engineering" / "exterior" / "exterior_spec.json"
DAE_PATH = MOD_DIR / "stratos_exterior.dae"
DP_PC_PATH = MOD_DIR / "driveable_prototype.pc"


def _lin_to_srgb(c: float) -> float:
    """Convert Blender linear RGB [0..1] to sRGB [0..1] for BeamNG PBR v1.5 baseColorFactor."""
    c = max(0.0, min(1.0, float(c)))
    return round(12.92 * c if c <= 0.0031308 else 1.055 * (c ** (1.0 / 2.4)) - 0.055, 4)


def build_exterior_preview_files() -> dict[str, dict]:
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    dp_pc = json.loads(DP_PC_PATH.read_text(encoding="utf-8"))

    # 1. PBR v1.5 exterior.materials.json (automatically merged by BeamNG Torque3D alongside main.materials.json)
    ext_mats: dict[str, dict] = {}
    for mname, cfg in spec["materials"].items():
        lin_rgba = cfg["baseColorFactor"]
        srgb_rgba = [_lin_to_srgb(lin_rgba[0]), _lin_to_srgb(lin_rgba[1]), _lin_to_srgb(lin_rgba[2]), float(lin_rgba[3])]
        stage0: dict = {
            "baseColorFactor": srgb_rgba,
            "metallicFactor": float(cfg.get("metallicFactor", 0.0)),
            "roughnessFactor": float(cfg.get("roughnessFactor", 0.35)),
        }
        if "clearCoatFactor" in cfg:
            stage0["clearCoatFactor"] = float(cfg["clearCoatFactor"])
            stage0["clearCoatRoughnessFactor"] = float(cfg.get("clearCoatRoughnessFactor", 0.12))
        if "emissiveFactor" in cfg:
            stage0["emissiveFactor"] = cfg["emissiveFactor"]
            stage0["glow"] = True

        mat_def: dict = {
            "name": mname,
            "mapTo": mname,
            "class": "Material",
            "version": 1.5,
            "Stages": [stage0, {}, {}, {}],
            "translucentBlendOp": "None",
        }
        if cfg.get("translucent"):
            if "lens" in mname:
                # BeamNG PBR v1.5 clear polycarbonate lens: dark low-alpha tint preserves crisp specular highlights
                # without milky white washout over internal reflector bezels & glowing LED blades!
                stage0["baseColorFactor"] = [0.10, 0.12, 0.15, 0.14]
                stage0["opacityFactor"] = 0.14
                stage0["roughnessFactor"] = 0.04
            else:
                stage0["opacityFactor"] = float(lin_rgba[3])
            mat_def["translucent"] = True
            mat_def["translucentBlendOp"] = "LerpAlpha"
            mat_def["translucentZWrite"] = False
            mat_def["castShadows"] = False
            mat_def["doubleSided"] = True
        ext_mats[mname] = mat_def

    # 2. Extract exact mesh node names from stratos_exterior.dae so 100% of meshes bind 1:1
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    assert DAE_PATH.exists(), f"Run scripts/blender/exterior.py first to build {DAE_PATH}"
    dae_root = ET.parse(DAE_PATH).getroot()
    dae_nodes = [n.attrib["name"] for n in dae_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)]
    assert dae_nodes, "No mesh nodes found in stratos_exterior.dae"

    flex_rows: list = [["mesh", "[group]:", "nonFlexMaterials"]]
    for mname in dae_nodes:
        flex_rows.append([mname, ["stratos_frame"]])

    shell_jbeam = {
        "stratos_exterior_shell": {
            "information": {
                "authors": "Project Stratos",
                "name": "Phase 07 Production Exterior Visual Shell",
                "value": 18500,
            },
            "slotType": "stratos_mod",
            "flexbodies": flex_rows,
        }
    }

    # 3. exterior_preview.pc & info_exterior_preview.json
    preview_pc = copy.deepcopy(dp_pc)
    preview_pc["parts"]["stratos_mod"] = "stratos_exterior_shell"

    info_preview = {
        "Configuration": "Phase 07 Exterior Visual Shell (6.2L SC V8 4WD)",
        "Description": (
            "Driveable 2026 Stratos Prerunner fitted with the Phase 07 production exterior body shell "
            "(64 game-ready smooth-normal panels, 4.5 mm shut-lines, billet door/hood hinges & latches, "
            "5.5 mm laminated glazing, lit angular LED nose, black intake roof, and relieved wheel tubs). "
            "Visual shell bound to tubular spaceframe pending Phase 10 deformable body physics."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 203500,
        "defaultPaintName1": "Stratos Orange",
    }

    return {
        "exterior.materials.json": ext_mats,
        "stratos_exterior_shell.jbeam": shell_jbeam,
        "exterior_preview.pc": preview_pc,
        "info_exterior_preview.json": info_preview,
    }


def write_and_deploy(deploy: bool = False) -> None:
    files = build_exterior_preview_files()
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        nl = "\r\n" if p.suffix == ".json" else "\n"
        p.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    print(f"Wrote {len(files)} Phase 07 exterior preview mod files to {MOD_DIR.relative_to(ROOT)}")

    if deploy:
        DEPLOY_DIR.mkdir(parents=True, exist_ok=True)
        copied = 0
        for item in sorted(MOD_DIR.iterdir()):
            if item.is_file() and item.name != ".gitkeep":
                shutil.copy2(item, DEPLOY_DIR / item.name)
                copied += 1
        print(f"Deployed {copied} files cleanly to {DEPLOY_DIR}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--deploy", action="store_true")
    args = ap.parse_args()
    write_and_deploy(deploy=args.deploy)
