"""Deterministic generator for Phase 08 Production Mechanical BeamNG.drive 0.41 mod files.

Preserves all 33 Phase 05, 06, and 07 files in `mod/vehicles/stratos/` 100% untouched by
writing only six additive Phase 08 files:
  - `mod/vehicles/stratos/mechanical.materials.json`     (18 PBR v1.5 mechanical materials)
  - `mod/vehicles/stratos/stratos_mechanical.jbeam`      (drop-in `*_mech` parts for every mechanical slot,
                                                          inheriting 100% identical Phase 05/06 physics while
                                                          binding all 70 smooth-normal flexbodies + 7 animated props!)
  - `mod/vehicles/stratos/mechanical_chassis.pc`         (naked Phase 08 mechanical inspection config)
  - `mod/vehicles/stratos/info_mechanical_chassis.json`  (config metadata)
  - `mod/vehicles/stratos/mechanical_preview.pc`         (Phase 08 mechanicals + Phase 07 exterior visual shell)
  - `mod/vehicles/stratos/info_mechanical_preview.json`  (config metadata)

Usage:
  py scripts/automation/generate_mechanical_mod.py [--deploy]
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
import generate_driveable_prototype as dp_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DEPLOY_DIR = Path(r"C:\Users\audiu\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\stratos\vehicles\stratos")
SPEC_PATH = ROOT / "engineering" / "mechanical" / "mechanical_spec.json"
DAE_PATH = MOD_DIR / "stratos_mechanical.dae"


def _lin_to_srgb(c: float) -> float:
    """Convert Blender linear RGB [0..1] to sRGB [0..1] for BeamNG PBR v1.5 baseColorFactor."""
    c = max(0.0, min(1.0, float(c)))
    return round(12.92 * c if c <= 0.0031308 else 1.055 * (c ** (1.0 / 2.4)) - 0.055, 4)


def _find_part(all_files: dict[str, dict], part_name: str) -> dict:
    for fname, content in all_files.items():
        if fname.endswith(".jbeam") and part_name in content:
            return copy.deepcopy(content[part_name])
    raise KeyError(f"Base JBeam part not found: {part_name}")


def build_mechanical_mod_files() -> dict[str, dict]:
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    base_files, _ = dp_gen.build_all()

    # 1. mechanical.materials.json (18 PBR v1.5 materials automatically merged by Torque3D)
    mech_mats: dict[str, dict] = {}
    for mname, cfg in spec["materials"].items():
        lin = cfg["baseColorFactor"]
        srgb = [_lin_to_srgb(lin[0]), _lin_to_srgb(lin[1]), _lin_to_srgb(lin[2]), float(lin[3])]
        stage0: dict = {
            "baseColorFactor": srgb,
            "metallicFactor": float(cfg.get("metallicFactor", 0.0)),
            "roughnessFactor": float(cfg.get("roughnessFactor", 0.35)),
        }
        if "clearCoatFactor" in cfg:
            stage0["clearCoatFactor"] = float(cfg["clearCoatFactor"])
            stage0["clearCoatRoughnessFactor"] = float(cfg.get("clearCoatRoughnessFactor", 0.12))
        mech_mats[mname] = {
            "name": mname,
            "mapTo": mname,
            "class": "Material",
            "version": 1.5,
            "Stages": [stage0, {}, {}, {}],
            "translucentBlendOp": "None",
        }

    # 2. Build drop-in `*_mech` parts preserving 100% identical Phase 05/06 physics
    mech_parts: dict[str, dict] = {}

    def clone_mech(base_name: str, mech_name: str, display_name: str, flexbodies: list | None = None, props: list | None = None) -> dict:
        p = _find_part(base_files, base_name)
        p["information"]["name"] = display_name
        if flexbodies is not None:
            p["flexbodies"] = [["mesh", "[group]:", "nonFlexMaterials"]] + flexbodies
        elif "flexbodies" in p:
            del p["flexbodies"]
        if props is not None:
            p["props"] = [
                ["func", "mesh", "idRef:", "idX:", "idY:", "baseRotation", "rotation", "translation", "min", "max", "offset", "multiplier"]
            ] + props
        mech_parts[mech_name] = p
        return p

    # Frame + Underside Armor + Thermal Firewall + Chassis Fasteners
    clone_mech(
        "stratos_frame",
        "stratos_frame_mech",
        "Stratos Tubular Space Frame & Underside Armor (Phase 08)",
        flexbodies=[
            ["stratos_mech_frame", ["stratos_frame"]],
            ["stratos_mech_underside_skids", ["stratos_frame"]],
            ["stratos_mech_firewall_shield", ["stratos_frame"]],
            ["stratos_mech_fasteners_chassis", ["stratos_frame"]],
        ],
    )

    # Body/Spares Ballast with Upgraded Smooth-Normal Upright Spares
    clone_mech(
        "stratos_ballast_body",
        "stratos_ballast_body_mech",
        "Phase 08 Body/Interior Ballast & Production Spares (485 kg)",
        flexbodies=[
            ["stratos_mech_spares", ["stratos_frame", "stratos_ballast_body"]],
        ],
    )

    # Rear-Mid 6.2L V8 Engine + Spinning Crank/Alternator/Water-Pump Pulleys (`rpmspin`)
    clone_mech(
        "stratos_engine_v8_62sc",
        "stratos_engine_v8_62sc_mech",
        "6.2L Supercharged V8 Engine (Phase 08 Production Detail)",
        flexbodies=[
            ["stratos_mech_engine_block", ["stratos_engine"]],
            ["stratos_mech_engine_heads", ["stratos_engine"]],
        ],
        props=[
            ["rpmspin", "stratos_mech_pulley_crank", "e3r", "e3l", "e4r", {"x": -90, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -360, 360, 0, 1.0],
            ["rpmspin", "stratos_mech_pulley_alt", "e3r", "e3l", "e4r", {"x": -90, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -900, 900, 0, 2.5],
            ["rpmspin", "stratos_mech_pulley_wp", "e3r", "e3l", "e4r", {"x": -90, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -540, 540, 0, -1.4],
        ],
    )

    # 3.0L Roots Supercharger + Charge-Air Intake/HX Circuit + Spinning SC Pulley (`rpmspin`, 1.85x)
    clone_mech(
        "stratos_supercharger_roots",
        "stratos_supercharger_roots_mech",
        "3.0L Twisted-Lobe Roots Supercharger & Charge Circuit (Phase 08)",
        flexbodies=[
            ["stratos_mech_supercharger", ["stratos_engine"]],
            ["stratos_mech_charge_circuit", ["stratos_frame", "stratos_engine"]],
        ],
        props=[
            ["rpmspin", "stratos_mech_pulley_sc", "e3r", "e3l", "e4r", {"x": -90, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -720, 720, 0, 1.85],
        ],
    )

    # Twin 4-into-1 Tubular Headers & Center-Channel Stainless Exhaust
    clone_mech(
        "stratos_exhaust",
        "stratos_exhaust_mech",
        "Twin 4-into-1 Headers & Center-Channel Exhaust (Phase 08)",
        flexbodies=[
            ["stratos_mech_exhaust_headers", ["stratos_engine", "stratos_exhaust"]],
            ["stratos_mech_exhaust_system", ["stratos_exhaust", "stratos_frame"]],
        ],
    )

    # 6-Speed Heavy-Duty Automatic Gearbox + Vertical Primary Drop-Gear Box
    clone_mech(
        "stratos_transmission_6A",
        "stratos_transmission_6A_mech",
        "6-Speed Automatic & Primary Drop Box (Phase 08)",
        flexbodies=[
            ["stratos_mech_transmission", ["stratos_transmission", "stratos_engine"]],
            ["stratos_mech_primary_drop", ["stratos_transmission", "stratos_engine"]],
        ],
    )

    # Selectable 2WD/4WD Split-Case 16-Bolt Transfer Case
    clone_mech(
        "stratos_transfer_case_4WD",
        "stratos_transfer_case_4WD_mech",
        "Selectable 2WD/4WD 16-Bolt Transfer Case (Phase 08)",
        flexbodies=[
            ["stratos_mech_transfercase", ["stratos_transfercase", "stratos_transmission"]],
        ],
    )

    # Front Radiator + Coolant Circuit + Dual Spinning 7-Blade Electric Cooling Fans (`radiatorFanSpin`)
    clone_mech(
        "stratos_radiator",
        "stratos_radiator_mech",
        "Dual-Pass Radiator, Oil Cooler & Dual Electric Fans (Phase 08)",
        flexbodies=[
            ["stratos_mech_radiator", ["stratos_radiator", "stratos_frame"]],
            ["stratos_mech_coolant_circuit", ["stratos_radiator", "stratos_frame"]],
        ],
        props=[
            ["radiatorFanSpin", "stratos_mech_fan_L", "rad2r", "rad2l", "rad1r", {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -360, 360, 0, 1.0],
            ["radiatorFanSpin", "stratos_mech_fan_R", "rad2r", "rad2l", "rad1r", {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -360, 360, 0, -1.0],
        ],
    )

    # Forward 47 L FIA Safety Fuel Cell & Braided AN-8 Fuel Circuit
    clone_mech(
        "stratos_fueltank",
        "stratos_fueltank_mech",
        "Forward 47 L FIA Fuel Cell & AN-8 Plumbing (Phase 08)",
        flexbodies=[
            ["stratos_mech_fuelcell", ["stratos_fueltank", "stratos_frame"]],
        ],
    )

    # Front Differential, Spinning Front Prop Shaft (`driveshaft_F`), Front CV Halfshafts, Rear CV Driveshaft
    clone_mech(
        "stratos_differential_F",
        "stratos_differential_F_mech",
        "Front Torsen/LSD Differential (Phase 08)",
        flexbodies=[
            ["stratos_mech_diff_F", ["stratos_diff_F", "stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_driveshaft_F",
        "stratos_driveshaft_F_mech",
        "Front Chromoly Prop Shaft & Carrier Bearing (Phase 08)",
        flexbodies=[
            ["stratos_mech_driveshaft_F", ["stratos_frame"]],
        ],
        props=[
            ["driveshaft_F", "stratos_mech_driveshaft_F_spin", "f4r", "f4l", "f5r", {"x": -90, "y": 0, "z": 0}, {"x": 0, "y": 1, "z": 0}, {"x": 0, "y": 0, "z": 0}, -360, 360, 0, 1.0, {"breakGroup": "driveshaft_F", "optional": True}],
        ],
    )
    clone_mech(
        "stratos_halfshafts_F",
        "stratos_halfshafts_F_mech",
        "300M Long-Travel Front CV Halfshafts (Phase 08)",
        flexbodies=[
            ["stratos_mech_halfshaft_FL", ["stratos_diff_F", "hub_FL"]],
            ["stratos_mech_halfshaft_FR", ["stratos_diff_F", "hub_FR"]],
        ],
    )
    clone_mech(
        "stratos_driveshaft_R",
        "stratos_driveshaft_R_mech",
        "Rear High-Angle CV Slip Driveshaft (Phase 08)",
        flexbodies=[
            ["stratos_mech_driveshaft_R", ["stratos_transfercase", "axle_R"]],
        ],
    )

    # Front Suspension, Steering, Travel Limits, Swaybar, Spinning Vented Rotors + Fixed 6-Piston Calipers
    clone_mech(
        "stratos_suspension_F",
        "stratos_suspension_F_mech",
        "Front Long-Travel Double Wishbones & Billet Knuckles (Phase 08)",
        flexbodies=[
            ["stratos_mech_lowerarm_FL", ["lowerarm_FL", "hub_FL", "stratos_frame"]],
            ["stratos_mech_lowerarm_FR", ["lowerarm_FR", "hub_FR", "stratos_frame"]],
            ["stratos_mech_upperarm_FL", ["upperarm_FL", "hub_FL", "stratos_frame"]],
            ["stratos_mech_upperarm_FR", ["upperarm_FR", "hub_FR", "stratos_frame"]],
            ["stratos_mech_hub_FL", ["hub_FL"]],
            ["stratos_mech_hub_FR", ["hub_FR"]],
        ],
    )
    clone_mech(
        "stratos_coilover_F",
        "stratos_coilover_F_mech",
        "Front 3.0\" Dual-Rate Coilovers & Reservoirs (Phase 08)",
        flexbodies=[
            ["stratos_mech_coilover_FL", ["stratos_frame", "lowerarm_FL"]],
            ["stratos_mech_coilover_FR", ["stratos_frame", "lowerarm_FR"]],
        ],
    )
    clone_mech(
        "stratos_shock_F",
        "stratos_shock_F_mech",
        "Front 3.5\" 5-Tube External Bypass Shocks (Phase 08)",
        flexbodies=[
            ["stratos_mech_bypass_FL", ["stratos_frame", "lowerarm_FL"]],
            ["stratos_mech_bypass_FR", ["stratos_frame", "lowerarm_FR"]],
        ],
    )
    clone_mech(
        "stratos_airbump_F",
        "stratos_airbump_F_mech",
        "Front 2.5\" Hydraulic Air-Bumps (Phase 08)",
        flexbodies=[
            ["stratos_mech_airbump_FL", ["stratos_frame"]],
            ["stratos_mech_airbump_FR", ["stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_limitstrap_F",
        "stratos_limitstrap_F_mech",
        "Front Quad-Wrap Nylon Limit Straps (Phase 08)",
        flexbodies=[
            ["stratos_mech_limitstrap_FL", ["stratos_frame", "lowerarm_FL"]],
            ["stratos_mech_limitstrap_FR", ["stratos_frame", "lowerarm_FR"]],
        ],
    )
    clone_mech(
        "stratos_swaybar_F",
        "stratos_swaybar_F_mech",
        "Front Splined Torsion Anti-Roll Bar (Phase 08)",
        flexbodies=[
            ["stratos_mech_swaybar_F", ["stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_steering",
        "stratos_steering_mech",
        "Rear-Steer Billet Rack, Pinion & 7075 Tie Rods (Phase 08)",
        flexbodies=[
            ["stratos_mech_rack_body", ["stratos_steering_rack", "stratos_frame"]],
            ["stratos_mech_tierod_FL", ["tierod_FL", "hub_FL", "stratos_steering_rack"]],
            ["stratos_mech_tierod_FR", ["tierod_FR", "hub_FR", "stratos_steering_rack"]],
        ],
    )
    clone_mech(
        "stratos_brake_F",
        "stratos_brake_F_mech",
        "Front 304 mm Vented Rotors & 6-Piston Monobloc Calipers (Phase 08)",
        flexbodies=[
            ["stratos_mech_rotor_FL", ["wheel_FL", "wheelhub_FL"]],
            ["stratos_mech_rotor_FR", ["wheel_FR", "wheelhub_FR"]],
            ["stratos_mech_caliper_FL", ["hub_FL"]],
            ["stratos_mech_caliper_FR", ["hub_FR"]],
        ],
    )
    clone_mech(
        "stratos_wheel_F_17x9",
        "stratos_wheel_F_17x9_mech",
        "Front 17x9 24-Bolt Forged Beadlock Wheels (Phase 08)",
        flexbodies=[
            ["stratos_mech_wheel_FL", ["wheel_FL", "wheelhub_FL"]],
            ["stratos_mech_wheel_FR", ["wheel_FR", "wheelhub_FR"]],
        ],
    )
    clone_mech(
        "stratos_tire_F_39x135_17",
        "stratos_tire_F_39x135_17_mech",
        "Front 39x13.5R17 Sculpted Baja Tires (Phase 08)",
        flexbodies=[
            ["stratos_mech_tire_FL", ["wheel_FL", "tire_FL"]],
            ["stratos_mech_tire_FR", ["wheel_FR", "tire_FR"]],
        ],
    )

    # Rear Suspension, Fabricated Diamond-Truss Axle, Travel Limits, Swaybar, Spinning Rotors + Fixed Calipers
    clone_mech(
        "stratos_suspension_R",
        "stratos_suspension_R_mech",
        "Rear Fabricated 10\" Live Axle & Boxed 4-Link (Phase 08)",
        flexbodies=[
            ["stratos_mech_axle_R", ["axle_R"]],
            ["stratos_mech_trailingarm_RL", ["lowerarm_RL", "axle_R", "stratos_frame"]],
            ["stratos_mech_trailingarm_RR", ["lowerarm_RR", "axle_R", "stratos_frame"]],
            ["stratos_mech_upperlink_RL", ["axle_R", "stratos_frame"]],
            ["stratos_mech_upperlink_RR", ["axle_R", "stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_coilover_R",
        "stratos_coilover_R_mech",
        "Rear 3.0\" Dual-Rate Coilovers (Phase 08)",
        flexbodies=[
            ["stratos_mech_coilover_RL", ["stratos_frame", "lowerarm_RL"]],
            ["stratos_mech_coilover_RR", ["stratos_frame", "lowerarm_RR"]],
        ],
    )
    clone_mech(
        "stratos_shock_R",
        "stratos_shock_R_mech",
        "Rear 3.5\" 5-Tube External Bypass Shocks (Phase 08)",
        flexbodies=[
            ["stratos_mech_bypass_RL", ["stratos_frame", "lowerarm_RL"]],
            ["stratos_mech_bypass_RR", ["stratos_frame", "lowerarm_RR"]],
        ],
    )
    clone_mech(
        "stratos_airbump_R",
        "stratos_airbump_R_mech",
        "Rear 2.5\" Hydraulic Air-Bumps (Phase 08)",
        flexbodies=[
            ["stratos_mech_airbump_RL", ["stratos_frame"]],
            ["stratos_mech_airbump_RR", ["stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_limitstrap_R",
        "stratos_limitstrap_R_mech",
        "Rear Quad-Wrap Nylon Limit Straps (Phase 08)",
        flexbodies=[
            ["stratos_mech_limitstrap_RL", ["stratos_frame", "lowerarm_RL"]],
            ["stratos_mech_limitstrap_RR", ["stratos_frame", "lowerarm_RR"]],
        ],
    )
    clone_mech(
        "stratos_swaybar_R",
        "stratos_swaybar_R_mech",
        "Rear Splined Torsion Anti-Roll Bar (Phase 08)",
        flexbodies=[
            ["stratos_mech_swaybar_R", ["stratos_frame"]],
        ],
    )
    clone_mech(
        "stratos_brake_R",
        "stratos_brake_R_mech",
        "Rear 298 mm Vented Rotors & 6-Piston Monobloc Calipers (Phase 08)",
        flexbodies=[
            ["stratos_mech_rotor_RL", ["wheel_RL", "wheelhub_RL"]],
            ["stratos_mech_rotor_RR", ["wheel_RR", "wheelhub_RR"]],
            ["stratos_mech_caliper_RL", ["axle_R"]],
            ["stratos_mech_caliper_RR", ["axle_R"]],
        ],
    )
    clone_mech(
        "stratos_wheel_R_17x9",
        "stratos_wheel_R_17x9_mech",
        "Rear 17x9 24-Bolt Forged Beadlock Wheels (Phase 08)",
        flexbodies=[
            ["stratos_mech_wheel_RL", ["wheel_RL", "wheelhub_RL"]],
            ["stratos_mech_wheel_RR", ["wheel_RR", "wheelhub_RR"]],
        ],
    )
    clone_mech(
        "stratos_tire_R_39x135_17",
        "stratos_tire_R_39x135_17_mech",
        "Rear 39x13.5R17 Sculpted Baja Tires (Phase 08)",
        flexbodies=[
            ["stratos_mech_tire_RL", ["wheel_RL", "tire_RL"]],
            ["stratos_mech_tire_RR", ["wheel_RR", "tire_RR"]],
        ],
    )

    # 3. Verify 100% 1:1 coverage between stratos_mechanical.dae and stratos_mechanical.jbeam!
    if DAE_PATH.exists():
        ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        dae_nodes = {n.attrib["name"] for n in ET.parse(DAE_PATH).getroot().findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
        bound_nodes = set()
        for pdata in mech_parts.values():
            for row in pdata.get("flexbodies", [])[1:]:
                if isinstance(row, list):
                    bound_nodes.add(row[0])
            for row in pdata.get("props", [])[1:]:
                if isinstance(row, list):
                    bound_nodes.add(row[1])
        missing_in_dae = sorted(bound_nodes - dae_nodes)
        unused_in_dae = sorted(dae_nodes - bound_nodes)
        assert not missing_in_dae and not unused_in_dae, f"DAE/JBeam mismatch: missing={missing_in_dae}, unused={unused_in_dae}"

    # 4. Build both Phase 08 configs:
    #    - `mechanical_chassis.pc` (unobstructed naked mechanical inspection config)
    #    - `mechanical_preview.pc` (Phase 08 mechanicals + Phase 07 exterior shell!)
    dp_pc = copy.deepcopy(base_files["driveable_prototype.pc"])
    mech_chassis_pc = copy.deepcopy(dp_pc)
    for slot_k, part_v in list(mech_chassis_pc["parts"].items()):
        cand = f"{part_v}_mech"
        if part_v and cand in mech_parts:
            mech_chassis_pc["parts"][slot_k] = cand
    mech_chassis_pc["parts"]["stratos_mod"] = ""

    mech_preview_pc = copy.deepcopy(mech_chassis_pc)
    mech_preview_pc["parts"]["stratos_mod"] = "stratos_exterior_shell"

    info_chassis = {
        "Configuration": "Phase 08 Mechanical Chassis (Naked Inspection)",
        "Description": (
            "Unobstructed Phase 08 mechanical geometry showcase for the 2026 Stratos Prerunner: "
            "rear-mid 6.2L Roots SC V8 with spinning crank/SC/alternator/water-pump pulleys, "
            "charge-air & cooling circuits with dual spinning electric fans, 6A gearbox & primary drop box, "
            "16-bolt split-case 2WD/4WD transfer case, spinning front prop shaft & articulating rear CV shaft, "
            "dual-rate coilovers, 5-tube bypasses, 2.5\" air-bumps, quad-wrap limit straps, spinning vented "
            "brake rotors with fixed 6-piston calipers, 4-into-1 tubular headers, and ribbed underside armor."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 195000,
        "defaultPaintName1": "Stratos Orange",
    }

    info_preview = {
        "Configuration": "Phase 08 Complete Mechanical + Exterior Preview",
        "Description": (
            "Full 2026 Stratos Prerunner combining the Phase 08 production mechanical geometry "
            "(70 smooth-normal mechanical flexbodies + 7 animated spinning powertrain/cooling props) "
            "with the Phase 07 production exterior visual shell (67 smooth-normal body panels & glazing)."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 212000,
        "defaultPaintName1": "Stratos Orange",
    }

    return {
        "mechanical.materials.json": mech_mats,
        "stratos_mechanical.jbeam": mech_parts,
        "mechanical_chassis.pc": mech_chassis_pc,
        "info_mechanical_chassis.json": info_chassis,
        "mechanical_preview.pc": mech_preview_pc,
        "info_mechanical_preview.json": info_preview,
    }


def write_and_deploy(deploy: bool = False) -> None:
    files = build_mechanical_mod_files()
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        nl = "\r\n" if p.suffix == ".json" else "\n"
        p.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    print(f"Wrote {len(files)} Phase 08 mechanical mod files to {MOD_DIR.relative_to(ROOT)}")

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
