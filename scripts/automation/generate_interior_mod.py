"""Deterministic generator for Phase 09 Production Interior BeamNG.drive 0.41 mod files.

Preserves all 43 Phase 05, 06, 07, and 08 files in `mod/vehicles/stratos/` 100% untouched by
writing only six additive Phase 09 files:
  - `mod/vehicles/stratos/interior.materials.json`      (17 PBR v1.5 interior & mirror materials)
  - `mod/vehicles/stratos/stratos_interior.jbeam`       (`stratos_frame_interior` + modular `stratos_interior`,
                                                         `stratos_seat_L`, `stratos_seat_R`, `stratos_steering_wheel`
                                                         binding all 27 smooth-normal flexbodies, 7 animated cockpit
                                                         control props, and 3 BeamNG `mirrors` entries!)
  - `mod/vehicles/stratos/interior_preview.pc`          (Complete 2026 Stratos: Exterior + Mechanicals + Interior)
  - `mod/vehicles/stratos/info_interior_preview.json`   (config metadata)
  - `mod/vehicles/stratos/interior_cutaway.pc`          (Naked Mechanical Chassis + Complete Phase 09 Interior)
  - `mod/vehicles/stratos/info_interior_cutaway.json`   (config metadata)

Usage:
  py scripts/automation/generate_interior_mod.py [--deploy]
"""

from __future__ import annotations

import argparse
import copy
import json
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_mechanical_mod as mech_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DEPLOY_DIR = Path(r"C:\Users\audiu\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\stratos\vehicles\stratos")
SPEC_PATH = ROOT / "engineering" / "interior" / "interior_spec.json"
DAE_PATH = MOD_DIR / "stratos_interior.dae"


def _lin_to_srgb(c: float) -> float:
    """Convert Blender linear RGB [0..1] to sRGB [0..1] for BeamNG PBR v1.5 baseColorFactor."""
    c = max(0.0, min(1.0, float(c)))
    return round(12.92 * c if c <= 0.0031308 else 1.055 * (c ** (1.0 / 2.4)) - 0.055, 4)


def build_interior_mod_files() -> dict[str, dict]:
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    mech_files = mech_gen.build_mechanical_mod_files()
    mech_jb = mech_files["stratos_mechanical.jbeam"]

    # 1. interior.materials.json (17 PBR v1.5 interior materials)
    int_mats: dict[str, dict] = {}
    for mname, cfg in spec["materials"].items():
        lin = cfg["baseColorFactor"]
        srgb = [_lin_to_srgb(lin[0]), _lin_to_srgb(lin[1]), _lin_to_srgb(lin[2]), float(lin[3])]
        stage0: dict = {
            "baseColorFactor": srgb,
            "metallicFactor": float(cfg.get("metallicFactor", 0.0)),
            "roughnessFactor": float(cfg.get("roughnessFactor", 0.45)),
        }
        if "clearCoatFactor" in cfg:
            stage0["clearCoatFactor"] = float(cfg["clearCoatFactor"])
            stage0["clearCoatRoughnessFactor"] = float(cfg.get("clearCoatRoughnessFactor", 0.14))
        if "emissiveFactor" in cfg:
            ef = cfg["emissiveFactor"]
            stage0["emissiveFactor"] = [round(float(ef[0]), 4), round(float(ef[1]), 4), round(float(ef[2]), 4)]
        mat_def: dict = {
            "name": mname,
            "mapTo": mname,
            "class": "Material",
            "version": 1.5,
            "Stages": [stage0, {}, {}, {}],
            "translucentBlendOp": "None",
        }
        if "atlas" in cfg:
            stage0["baseColorMap"] = stage0["emissiveMap"] = "/vehicles/stratos/" + cfg["atlas"]
        if cfg.get("beamng_mirror"):
            mat_def["dynamicCubemap"] = True
            stage0["metallicFactor"] = 1.0
            stage0["roughnessFactor"] = 0.02
        int_mats[mname] = mat_def

    # 2. stratos_interior.jbeam (modular interior parts + stratos_frame_interior preserving 100% identical physics/curb mass)
    erg = spec["ergonomics"]
    sw_pitch = round(float(erg["steering_column_pitch_deg"]), 2)  # +21.47 deg around +X in (ref, ref_left, ref_up) basis!

    def prop_row(name):
        # BeamNG scales before clamping and adds the static offset last.
        cfg = spec["animated_props"][name]
        axis = cfg["axis"]
        pitch = sw_pitch if axis == "column_axial" else (12 if axis == "dial_normal" else 0)
        rot = {"x": cfg["sweep_deg"], "y": 0, "z": 0} if axis == "X" else {"x": 0, "y": -1, "z": 0}
        return [cfg["func"], name, "ref", "ref_left", "ref_up",
                {"x": pitch, "y": 0, "z": 0}, rot, {"x": 0, "y": 0, "z": 0},
                cfg["min"], cfg["max"], cfg.get("offset", 0), cfg["multiplier"]]

    frame_int = copy.deepcopy(mech_jb["stratos_frame_mech"])
    frame_int["information"]["name"] = "Stratos Tubular Space Frame & Cockpit Mount (Phase 09)"
    # Add modular stratos_interior slot while keeping 100% identical nodes, beams, and 2 camerasInternal (2,324.34 kg exact!)
    frame_int["slots2"].append(
        [
            "stratos_interior",
            ["stratos_interior"],
            [],
            "stratos_interior",
            "Phase 09 Complete Cockpit & Interior",
        ]
    )

    def mirror_row(mesh, side=0):
        m = spec["mirrors"]
        suffix = "L" if side == 1 else "R"
        x, y, z = m[f"wing_mirror_glass_{suffix}_center_m" if side else "interior_rearview_center_m"]
        pitch = m["wing_pitch_deg"][suffix] if side else m["interior_rearview_pitch_deg"]
        yaw = side * m["wing_yaw_deg"][suffix] if side else m["interior_rearview_yaw_deg"]
        ref = next(n for n in frame_int["nodes"] if isinstance(n, list) and n[0] == "ref")
        shift = spec["coordinate_systems"]["beamng_export_offset_m"][1]
        return [mesh, "ref", "ref_left", "ref_back", {
            "refBaseTranslation": dict(zip("xyz", [round(v - origin, 5) for v, origin in zip((x, y + shift, z), ref[1:4])])),
            "baseRotationGlobal": {"x": -pitch, "y": 0, "z": -yaw},
        }]

    int_parts: dict[str, dict] = {
        "stratos_frame_interior": frame_int,
        "stratos_interior": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Prerunner Complete Motorsport Cockpit (Phase 09)",
                "value": 14500,
            },
            "slotType": "stratos_interior",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_seat_L", ["stratos_seat_L"], [], "stratos_seat_L", "Driver FIA Carbon Race Seat & 5-Point Harness"],
                ["stratos_seat_R", ["stratos_seat_R"], [], "stratos_seat_R", "Co-Driver FIA Carbon Race Seat & 5-Point Harness"],
                ["stratos_steering_wheel", ["stratos_steering_wheel"], [], "stratos_steering_wheel", "Flat-Bottom Alcantara Motorsport Steering Wheel"],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_int_harness_bar", ["stratos_frame"]],
                ["stratos_int_dashboard", ["stratos_frame"]],
                ["stratos_int_vents", ["stratos_frame"]],
                ["stratos_int_dash_displays", ["stratos_frame"]],
                ["stratos_int_gauge_pod", ["stratos_frame"]],
                ["stratos_int_grab_handle_R", ["stratos_frame"]],
                ["stratos_int_steering_column", ["stratos_frame"]],
                ["stratos_int_console", ["stratos_frame"]],
                ["stratos_int_floor_L", ["stratos_frame"]],
                ["stratos_int_floor_R", ["stratos_frame"]],
                ["stratos_int_front_bulkhead", ["stratos_frame"]],
                ["stratos_int_pedal_box", ["stratos_frame"]],
                ["stratos_int_doorcard_L", ["stratos_frame"]],
                ["stratos_int_doorcard_R", ["stratos_frame"]],
                ["stratos_int_rear_bulkhead_trim", ["stratos_frame"]],
                ["stratos_int_headliner_trim", ["stratos_frame"]],
                ["stratos_int_cage_padding", ["stratos_frame"]],
                ["stratos_int_sunvisor_L", ["stratos_frame"]],
                ["stratos_int_sunvisor_R", ["stratos_frame"]],
                ["stratos_int_fire_extinguisher", ["stratos_frame"]],
                ["stratos_int_rearview_mirror", ["stratos_frame"]],
                ["stratos_int_mirror_glass_L", ["stratos_frame"]],
                ["stratos_int_mirror_glass_R", ["stratos_frame"]],
            ],
            "mirrors": [
                ["mesh", "idRef:", "id1:", "id2:"],
                mirror_row("stratos_int_rearview_mirror"),
                mirror_row("stratos_int_mirror_glass_L", 1),
                mirror_row("stratos_int_mirror_glass_R", -1),
            ],
            "props": [
                ["func", "mesh", "idRef:", "idX:", "idY:", "baseRotation", "rotation", "translation", "min", "max", "offset", "multiplier"],
                *[prop_row(name) for name in spec["animated_props"] if name != "stratos_int_steering_wheel"],
            ],
        },
        "stratos_seat_L": {
            "information": {
                "authors": "Project Stratos",
                "name": "Driver FIA Carbon Race Seat & 5-Point Harness",
                "value": 3400,
            },
            "slotType": "stratos_seat_L",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_int_seat_L", ["stratos_frame"]],
                ["stratos_int_harness_L", ["stratos_frame"]],
            ],
        },
        "stratos_seat_R": {
            "information": {
                "authors": "Project Stratos",
                "name": "Co-Driver FIA Carbon Race Seat & 5-Point Harness",
                "value": 3400,
            },
            "slotType": "stratos_seat_R",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_int_seat_R", ["stratos_frame"]],
                ["stratos_int_harness_R", ["stratos_frame"]],
            ],
        },
        "stratos_steering_wheel": {
            "information": {
                "authors": "Project Stratos",
                "name": "336 mm Flat-Bottom Alcantara Motorsport Steering Wheel",
                "value": 1250,
            },
            "slotType": "stratos_steering_wheel",
            "props": [
                ["func", "mesh", "idRef:", "idX:", "idY:", "baseRotation", "rotation", "translation", "min", "max", "offset", "multiplier"],
                prop_row("stratos_int_steering_wheel"),
            ],
        },
    }

    # The inspection config omits the doors. Keep both cards and reflective
    # inserts with their missing housings instead of leaving them in mid-air.
    cockpit = int_parts["stratos_interior"]
    slot = "stratos_door_trim"
    cockpit["slots2"].append([slot, [slot], [], "", "Door trim and wing mirrors"])
    flex = cockpit["flexbodies"]
    wing = [r for r in flex if r[0].startswith(("stratos_int_doorcard_", "stratos_int_mirror_glass_"))]
    int_parts[slot] = {
        "information": {"authors": "Project Stratos", "name": "Door cards and wing mirrors", "value": 500},
        "slotType": slot,
        "flexbodies": [flex[0], *wing],
        "mirrors": [cockpit["mirrors"][0], *cockpit["mirrors"][2:]],
    }
    cockpit["flexbodies"] = [r for r in flex if r not in wing]
    cockpit["mirrors"] = cockpit["mirrors"][:2]

    # 3. Verify 100% 1:1 coverage between stratos_interior.dae and stratos_interior.jbeam (excluding inherited frame flexbodies!)
    if DAE_PATH.exists():
        ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        dae_nodes = {n.attrib["name"] for n in ET.parse(DAE_PATH).getroot().findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
        bound_nodes = set()
        for pname, pdata in int_parts.items():
            if pname == "stratos_frame_interior":
                continue
            for row in pdata.get("flexbodies", [])[1:]:
                if isinstance(row, list):
                    bound_nodes.add(row[0])
            for row in pdata.get("props", [])[1:]:
                if isinstance(row, list):
                    bound_nodes.add(row[1])
        missing_in_dae = sorted(bound_nodes - dae_nodes)
        unused_in_dae = sorted(dae_nodes - bound_nodes)
        assert not missing_in_dae and not unused_in_dae, f"Interior DAE/JBeam mismatch: missing={missing_in_dae}, unused={unused_in_dae}"

    # Keep the earlier exterior preview intact. Reduce stacked tint on the six
    # cabin panes only, leaving the seals and lamp lenses unchanged.
    glass = "stratos_glass_laminated"
    clear = "stratos_int_clear_glass"
    pane = json.loads((MOD_DIR / "exterior.materials.json").read_text())[glass]
    pane.update(name=clear, mapTo=clear)
    pane["Stages"][0].update(baseColorFactor=[0.13, 0.18, 0.21, 0.10], opacityFactor=0.10, metallicFactor=0)
    int_mats[clear] = pane
    shell = json.loads((MOD_DIR / "stratos_exterior_shell.jbeam").read_text())["stratos_exterior_shell"]
    shell["information"]["name"] = "Prerunner body with clear cockpit glazing"
    for row in shell["flexbodies"][1:]:
        if isinstance(row, list) and row[0].startswith(("stratos_doorglass_", "stratos_quarterglass_", "stratos_windshield", "stratos_backlight")) and not row[0].endswith("_seal"):
            row.extend([[], {"materialOverride": [[glass, clear]]}])
    int_parts["stratos_exterior_cockpit"] = shell

    # 4. Build both Phase 09 configs:
    #    - `interior_preview.pc`  (Complete 2026 Stratos: Exterior + Mechanicals + Interior!)
    #    - `interior_cutaway.pc`  (Naked Mechanical Chassis + Complete Phase 09 Interior!)
    mp_pc = copy.deepcopy(mech_files["mechanical_preview.pc"])
    int_preview_pc = copy.deepcopy(mp_pc)
    int_preview_pc["parts"]["stratos_frame"] = "stratos_frame_interior"
    int_preview_pc["parts"]["stratos_interior"] = "stratos_interior"
    int_preview_pc["parts"]["stratos_seat_L"] = "stratos_seat_L"
    int_preview_pc["parts"]["stratos_seat_R"] = "stratos_seat_R"
    int_preview_pc["parts"]["stratos_steering_wheel"] = "stratos_steering_wheel"
    int_preview_pc["parts"][slot] = slot
    int_preview_pc["parts"]["stratos_mod"] = "stratos_exterior_cockpit"

    int_cutaway_pc = copy.deepcopy(int_preview_pc)
    int_cutaway_pc["parts"][slot] = ""
    int_cutaway_pc["parts"]["stratos_mod"] = ""

    info_preview = {
        "Configuration": "Phase 09 Complete Stratos Prerunner (Exterior + Mechanical + Interior)",
        "Description": (
            "Full 2026 Stratos Prerunner combining Phase 07 production exterior (67 meshes), "
            "Phase 08 production mechanicals (70 flexbodies + 7 spinning props), and Phase 09 "
            "production cockpit & interior (27 flexbodies + 7 animated cockpit control props: "
            "FIA carbon bucket seats, 5-point SFI harnesses, Alcantara/carbon dash with HVAC vents "
            "and dual telemetry displays, gated PRNDSM shifter, hydraulic rally handbrake, 2WD/4WD "
            "selector, billet pedals, analog RPM pod, and dynamic mirrors)."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 228000,
        "defaultPaintName1": "Stratos Orange",
    }

    info_cutaway = {
        "Configuration": "Phase 09 Interior & Mechanical Cutaway Inspection",
        "Description": (
            "Unobstructed cockpit and mechanical inspection configuration for the 2026 Stratos Prerunner: "
            "pairs the Phase 09 open cockpit (23 interior flexbodies + 7 animated controls) directly "
            "with the Phase 08 naked tubular spaceframe and rear-mid 6.2L SC V8 drivetrain."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 210000,
        "defaultPaintName1": "Stratos Orange",
    }

    return {
        "interior.materials.json": int_mats,
        "stratos_interior.jbeam": int_parts,
        "interior_preview.pc": int_preview_pc,
        "info_interior_preview.json": info_preview,
        "interior_cutaway.pc": int_cutaway_pc,
        "info_interior_cutaway.json": info_cutaway,
    }


def write_and_deploy(deploy: bool = False) -> None:
    files = build_interior_mod_files()
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        nl = "\r\n" if p.suffix == ".json" else "\n"
        p.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    print(f"Wrote {len(files)} Phase 09 interior mod files to {MOD_DIR.relative_to(ROOT)}")

    if deploy:
        DEPLOY_DIR.mkdir(parents=True, exist_ok=True)
        copied = 0
        phase_files = {*files, "stratos_interior.dae", "stratos_instruments.png"}
        for item in sorted(MOD_DIR.iterdir()):
            if not item.is_file() or item.name == ".gitkeep":
                continue
            if item.name in phase_files or not (DEPLOY_DIR / item.name).exists():
                shutil.copy2(item, DEPLOY_DIR / item.name)
                copied += 1
        print(f"Deployed {copied} files cleanly to {DEPLOY_DIR}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--deploy", action="store_true")
    args = ap.parse_args()
    write_and_deploy(deploy=args.deploy)
