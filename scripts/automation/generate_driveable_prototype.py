"""Deterministic Phase 06 Driveable Prototype JBeam & mod package generator for Project Stratos.

Builds upon Phase 05 (`generate_rolling_chassis.py`) to produce the unified BeamNG.drive 0.41
Stratos Prerunner vehicle mod under `mod/vehicles/stratos/`, preserving 100% compatibility with
`rolling_chassis.pc` while adding the complete live rear-mid powertrain and `driveable_prototype.pc`:

- `stratos_engine.jbeam`: Rear-mid 6.2L V8 (`stratos_engine_v8_62sc`), Roots supercharger
  (`stratos_supercharger_roots`), race ECU (`stratos_ecu_race`), full thermals & durability.
- `stratos_transmission.jbeam`: 6-speed automatic (`stratos_transmission_6A`, PRNDSM with manual
  override M1-M6) & heavy-duty torque converter (`stratos_converter_hd`, 1.9:1 stall).
- `stratos_transfercase.jbeam`: Selectable 2WD/4WD gear-driven transfer case with `driveModes`
  and `4wd` controllers (`2wd` RWD prerunner vs `4wd` locked center).
- `stratos_differential_F.jbeam`: Front LSD differential, front driveshaft, CV halfshafts &
  front wheel axles (`wheelaxleFL`/`wheelaxleFR`) with breakTriggerBeams.
- `stratos_differential_R.jbeam`: Rear LSD differential, rear driveshaft & rear wheel axles
  (`wheelaxleRL`/`wheelaxleRR`) with breakTriggerBeams.
- `stratos_radiator.jbeam`: Front heat exchanger + coolant tunnel plumbing + electric fan +
  `radiator_damage` deformGroup for live thermal cooling & failure simulation.
- `stratos_fueltank.jbeam`: 47 L forward safety fuel cell (`mainTank`) with live fuel mass and
  `fuelTank` containerBeam.
- `stratos_exhaust.jbeam`: Twin rear-mid V8 headers and center-channel rear exhaust (`isExhaust`).
- `driveable_prototype.pc` & `info_driveable_prototype.json`: Complete Phase 06 configuration
  replacing powertrain ballast with live powertrain devices + `stratos_ballast_body` (485 kg)
  to hold exact 2,324 kg curb mass and 43/57 F/R balance.
"""

from __future__ import annotations

import argparse
import copy
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_rolling_chassis as rc_gen  # noqa: E402

MOD_DIR = rc_gen.MOD_DIR
DEPLOY_DIR = rc_gen.DEPLOY_DIR
r4 = rc_gen.r4
pt = rc_gen.pt
sym_nodes = rc_gen.sym_nodes
dedupe_beam_list = rc_gen.dedupe_beam_list
load_json = rc_gen.load_json


def _extract_config_files(all_files: dict[str, dict], pc: dict) -> dict[str, dict]:
    """Filter JBeam files down to only the parts active in a given `.pc` configuration."""
    active_parts = {"stratos"}
    for part_name in pc["parts"].values():
        if part_name:
            active_parts.add(part_name)
    out: dict[str, dict] = {}
    for fname, content in all_files.items():
        if not fname.endswith(".jbeam"):
            continue
        sub = {pname: pdata for pname, pdata in content.items() if pname in active_parts}
        if sub:
            out[fname] = sub
    return out


def build_all() -> tuple[dict[str, dict], dict]:
    base_files, _ = rc_gen.build_all()
    files = copy.deepcopy(base_files)

    hp = load_json("engineering/hardpoints.json")
    pf = load_json("engineering/chassis/packaging_freeze.json")
    rc = load_json("engineering/chassis/rolling_chassis.json")
    dp = load_json("engineering/powertrain/driveable_prototype.json")

    y_off = float(rc["coordinate_transform"]["offset_m"][1])  # -1.60 m
    num_rays = int(rc["wheels_and_tires"]["num_rays"])
    psi_f = int(rc["wheels_and_tires"]["default_psi_F"])
    psi_r = int(rc["wheels_and_tires"]["default_psi_R"])
    hub_nw = 0.65
    tire_nw = 0.90

    # -------------------------------------------------------------------------
    # 1. Update info.json, main.materials.json, rolling_chassis.pc, stratos_frame.jbeam
    # -------------------------------------------------------------------------
    files["info.json"]["Description"] = (
        "Original 2026 rear-mid 6.2L supercharged V8 two-seat long-travel prerunner "
        "(Phase 06 Driveable Prototype + Phase 05 Rolling Chassis)."
    )
    files["info.json"]["default_pc"] = "driveable_prototype"

    files["main.materials.json"]["stratos_radiator_core"] = {
        "name": "stratos_radiator_core",
        "mapTo": "stratos_radiator_core",
        "class": "Material",
        "version": 1.5,
        "Stages": [{"baseColorFactor": [0.14, 0.16, 0.18, 1.0], "metallicFactor": 0.72, "roughnessFactor": 0.45}, {}, {}, {}],
        "translucentBlendOp": "None",
    }
    files["main.materials.json"]["stratos_coolant_hose"] = {
        "name": "stratos_coolant_hose",
        "mapTo": "stratos_coolant_hose",
        "class": "Material",
        "version": 1.5,
        "Stages": [{"baseColorFactor": [0.06, 0.07, 0.08, 1.0], "metallicFactor": 0.05, "roughnessFactor": 0.78}, {}, {}, {}],
        "translucentBlendOp": "None",
    }

    # Explicit empty powertrain slots on rolling_chassis.pc so Phase 05 stays 100% pure
    for slot_k in (
        "stratos_engine",
        "stratos_radiator",
        "stratos_fueltank",
        "stratos_differential_F",
        "stratos_differential_R",
    ):
        files["rolling_chassis.pc"]["parts"][slot_k] = ""

    # Add optional powertrain slots (default "") to stratos_frame + stratos_ballast_body (485 kg)
    frame_slots = files["stratos_frame.jbeam"]["stratos_frame"]["slots2"]
    frame_slots.extend([
        ["stratos_engine", ["stratos_engine"], [], "", "Rear-Mid 6.2L Supercharged V8 Engine"],
        ["stratos_radiator", ["stratos_radiator"], [], "", "Front Radiator & Cooling System"],
        ["stratos_fueltank", ["stratos_fueltank"], [], "", "Forward 47 L Safety Fuel Cell"],
        ["stratos_differential_F", ["stratos_differential_F"], [], "", "Front Differential & Halfshafts"],
        ["stratos_differential_R", ["stratos_differential_R"], [], "", "Rear Differential & Driveshaft"],
    ])

    body_ballast_specs = [
        ("bal_spare_l", [0.263, 3.705, 1.227], 65.5, ["f10l", "f11l", "f12l", "f12bl", "rs_topl"]),
        ("bal_spare_r", [-0.263, 3.705, 1.227], 65.5, ["f10r", "f11r", "f12r", "f12br", "rs_topr"]),
        ("bal_int_l", [0.481, 1.318, 1.074], 34.5, ["f4l", "f5l", "c1l", "c3l", "c6l"]),
        ("bal_int_r", [-0.481, 1.318, 1.074], 34.5, ["f4r", "f5r", "c1r", "c3r", "c6r"]),
        ("bal_bmf_l", [0.42, -0.750, 0.897], 22.0, ["f0l", "f1l", "f0r", "fx1l"]),
        ("bal_bmf_r", [-0.42, -0.750, 0.897], 22.0, ["f0r", "f1r", "f0l", "fx1r"]),
        ("bal_bmr_l", [0.42, 3.948, 0.931], 13.5, ["f11l", "f12l", "f12bl", "rs_topl"]),
        ("bal_bmr_r", [-0.42, 3.948, 0.931], 13.5, ["f11r", "f12r", "f12br", "rs_topr"]),
        ("bal_cab_l", [0.72, 1.477, 1.318], 44.0, ["c1l", "c2l", "c3l", "c4l", "c5l"]),
        ("bal_cab_r", [-0.72, 1.477, 1.318], 44.0, ["c1r", "c2r", "c3r", "c4r", "c5r"]),
        ("bal_shf_l", [0.68, 0.796, 1.255], 31.5, ["f1l", "f2l", "c1l", "c2l", "fs2l"]),
        ("bal_shf_r", [-0.68, 0.796, 1.255], 31.5, ["f1r", "f2r", "c1r", "c2r", "fs2r"]),
        ("bal_shr_l", [0.68, 2.596, 1.255], 31.5, ["c4l", "c5l", "f9l", "f10l", "rs1l"]),
        ("bal_shr_r", [-0.68, 2.596, 1.255], 31.5, ["c4r", "c5r", "f9r", "f10r", "rs1r"]),
    ]
    body_bal_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        {"group": "stratos_ballast_body"},
    ]
    body_bal_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 1401000, "beamDamp": 120, "beamDeform": 250000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]
    for bid, xyz, w, anchors in body_ballast_specs:
        p = pt(xyz, y_off, 1)
        body_bal_nodes.append([bid, p[0], p[1], p[2], {"nodeWeight": r4(w)}])
        for a in anchors:
            body_bal_beams.append([bid, a])
    body_bal_beams.append(["bal_spare_l", "bal_spare_r"])
    body_bal_beams.append(["bal_int_l", "bal_int_r"])
    body_bal_nodes.append({"group": ""})
    body_bal_beams.append({"dampCutoffHz": ""})
    body_bal_beams = dedupe_beam_list(body_bal_beams)

    files["stratos_frame.jbeam"]["stratos_ballast_body"] = {
        "information": {
            "authors": "Project Stratos",
            "name": "Phase 06 Body/Interior/Spares Ballast (485 kg)",
            "value": 0,
        },
        "slotType": "stratos_ballast",
        "flexbodies": [
            ["mesh", "[group]:", "nonFlexMaterials"],
            ["stratos_spares_proxy_mesh", ["stratos_frame", "stratos_ballast_body"]],
        ],
        "nodes": body_bal_nodes,
        "beams": body_bal_beams,
    }

    # -------------------------------------------------------------------------
    # 2. info_driveable_prototype.json & driveable_prototype.pc
    # -------------------------------------------------------------------------
    info_dp_json = {
        "Configuration": "Phase 06 Driveable Prototype (6.2L SC V8 4WD)",
        "Description": (
            "Original driveable Stratos Prerunner prototype with live rear-mid 6.2L supercharged V8 "
            "(~850 hp / 1,050 Nm), 6-speed heavy-duty automatic with manual override (PRNDSM), "
            "selectable 2WD/4WD transfer case, front/rear LSDs, active front radiator cooling, "
            "47 L forward safety fuel cell, and twin center-channel exhaust (2,324 kg, 43/57 F/R)."
        ),
        "Transmission": "6-Speed Automatic (PRNDSM)",
        "Drivetrain": "Selectable 2WD / 4WD",
        "Power": 850,
        "Torque": 1050,
        "Weight": 2324,
        "Value": 185000,
        "defaultPaintName1": "Stratos Orange",
    }

    driveable_prototype_pc = {
        "format": 2,
        "mainPartName": "stratos",
        "model": "stratos",
        "parts": {
            "stratos_frame": "stratos_frame",
            "stratos_ballast": "stratos_ballast_body",
            "stratos_engine": "stratos_engine_v8_62sc",
            "stratos_intake": "stratos_supercharger_roots",
            "stratos_ecu": "stratos_ecu_race",
            "stratos_exhaust": "stratos_exhaust",
            "stratos_transmission": "stratos_transmission_6A",
            "stratos_converter": "stratos_converter_hd",
            "stratos_transfer_case": "stratos_transfer_case_4WD",
            "stratos_radiator": "stratos_radiator",
            "stratos_fueltank": "stratos_fueltank",
            "stratos_differential_F": "stratos_differential_F",
            "stratos_driveshaft_F": "stratos_driveshaft_F",
            "stratos_halfshafts_F": "stratos_halfshafts_F",
            "stratos_differential_R": "stratos_differential_R",
            "stratos_driveshaft_R": "stratos_driveshaft_R",
            "stratos_suspension_F": "stratos_suspension_F",
            "stratos_coilover_F": "stratos_coilover_F",
            "stratos_shock_F": "stratos_shock_F",
            "stratos_airbump_F": "stratos_airbump_F",
            "stratos_limitstrap_F": "stratos_limitstrap_F",
            "stratos_swaybar_F": "stratos_swaybar_F",
            "stratos_steering": "stratos_steering",
            "stratos_brake_F": "stratos_brake_F",
            "stratos_wheeldata_F": "stratos_wheeldata_F",
            "stratos_wheel_F": "stratos_wheel_F_17x9",
            "stratos_tire_F": "stratos_tire_F_39x135_17",
            "stratos_suspension_R": "stratos_suspension_R",
            "stratos_coilover_R": "stratos_coilover_R",
            "stratos_shock_R": "stratos_shock_R",
            "stratos_airbump_R": "stratos_airbump_R",
            "stratos_limitstrap_R": "stratos_limitstrap_R",
            "stratos_swaybar_R": "stratos_swaybar_R",
            "stratos_brake_R": "stratos_brake_R",
            "stratos_wheeldata_R": "stratos_wheeldata_R",
            "stratos_wheel_R": "stratos_wheel_R_17x9",
            "stratos_tire_R": "stratos_tire_R_39x135_17",
            "stratos_mod": "",
        },
        "vars": {
            "$tirepressure_F": psi_f,
            "$tirepressure_R": psi_r,
            "$finaldrive": float(dp["driveline"]["final_drive_default"]),
            "$fuel": float(dp["fuel_and_exhaust"]["fuel_capacity_L"]),
        },
    }

    # -------------------------------------------------------------------------
    # 3. Rear-Mid 6.2L Supercharged V8 (`stratos_engine.jbeam`)
    # -------------------------------------------------------------------------
    # Exact 274.0 kg across 8 engine block/supercharger nodes matching frozen CG [0, 2.5976, 1.1158]
    eng_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.55, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        {"group": "stratos_engine", "engineGroup": "engine_block"},
        {"nodeWeight": 34.25, "chemEnergy": 1000, "burnRate": 0.39, "flashPoint": 800, "specHeat": 0.1, "selfIgnitionCoef": False, "smokePoint": 650, "baseTemp": "thermals", "conductionRadius": 0.2},
        *sym_nodes("e1", [0.24, 2.3576, 0.9458], y_off, 34.25, {"isExhaust": "mainEngine"}),
        *sym_nodes("e2", [0.24, 2.8376, 0.9458], y_off, 34.25, {}),
        {"chemEnergy": False, "burnRate": False, "flashPoint": False, "specHeat": False, "smokePoint": False, "selfIgnitionCoef": False, "baseTemp": False, "conductionRadius": False},
        {"engineGroup": ["engine_block", "engine_intake"]},
        *sym_nodes("e3", [0.24, 2.3576, 1.2858], y_off, 34.25, {}),
        *sym_nodes("e4", [0.24, 2.8376, 1.2858], y_off, 34.25, {}),
        {"engineGroup": "", "group": ""},
    ]

    eng_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 3501000, "beamDamp": 120, "beamDeform": 300000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        # Rigid 3D engine block box (all 28 pairs among 8 nodes)
    ]
    e_ids = ["e1l", "e1r", "e2l", "e2r", "e3l", "e3r", "e4l", "e4r"]
    for i in range(len(e_ids)):
        for j in range(i + 1, len(e_ids)):
            if e_ids[i].startswith(("e3", "e4")) and e_ids[j].startswith(("e3", "e4")):
                eng_beams.append([e_ids[i], e_ids[j], {"deformGroup": "mainEngine_supercharger", "deformationTriggerRatio": 0.02}])
            elif e_ids[i].startswith(("e1", "e2")) and e_ids[j].startswith(("e1", "e2")):
                eng_beams.append([e_ids[i], e_ids[j], {"beamDeform": 45000, "deformGroup": "oilpan_damage", "deformationTriggerRatio": 0.03}])
            else:
                eng_beams.append([e_ids[i], e_ids[j], {"deformGroup": "mainEngine", "deformationTriggerRatio": 0.02}])

    # Engine mounts to rear spaceframe cradle
    eng_beams.append({"beamSpring": 1601000, "beamDamp": 100, "beamDeform": 120000, "beamStrength": 350000, "breakGroup": "enginemount"})
    mount_pairs = [
        ("e1l", "f8l", True), ("e1l", "f9l", False), ("e1l", "c5l", False), ("e1l", "f8r", False),
        ("e1r", "f8r", False), ("e1r", "f9r", False), ("e1r", "c5r", False), ("e1r", "f8l", False),
        ("e2l", "f9l", False), ("e2l", "f10l", False), ("e2l", "rs1l", False), ("e2l", "f10r", False),
        ("e2r", "f9r", False), ("e2r", "f10r", False), ("e2r", "rs1r", False), ("e2r", "f10l", False),
        ("e3l", "c5l", False), ("e3l", "f9l", False), ("e3l", "rs1l", False),
        ("e3r", "c5r", False), ("e3r", "f9r", False), ("e3r", "rs1r", False),
        ("e4l", "rs1l", False), ("e4l", "rs_topl", False), ("e4l", "f10l", False),
        ("e4r", "rs1r", False), ("e4r", "rs_topr", False), ("e4r", "f10r", False),
    ]
    for a, b, is_trig in mount_pairs:
        if is_trig:
            eng_beams.append([a, b, {"name": "engine_mount"}])
        else:
            eng_beams.append([a, b])
    eng_beams.append({"breakGroup": "", "dampCutoffHz": ""})

    sc = dp["engine"]["supercharger"]
    stratos_engine = {
        "stratos_engine_v8_62sc": {
            "information": {"authors": "Project Stratos", "name": "6.2L Supercharged V8 Engine", "value": 34000},
            "slotType": "stratos_engine",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_intake", ["stratos_intake"], [], "stratos_supercharger_roots", "Forced Induction / Intake", {"coreSlot": True}],
                ["stratos_ecu", ["stratos_ecu"], [], "stratos_ecu_race", "Engine Management", {"coreSlot": True}],
                ["stratos_exhaust", ["stratos_exhaust"], [], "stratos_exhaust", "Twin Center-Channel Exhaust"],
                ["stratos_transmission", ["stratos_transmission"], [], "stratos_transmission_6A", "Transmission"],
            ],
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["combustionEngine", "mainEngine", "dummy", 0],
            ],
            "mainEngine": {
                # Base NA 6.2L V8 torque curve; multiplied live by Roots supercharger to ~1,050 Nm / ~850 hp
                "torque": [
                    ["rpm", "torque"],
                    [0, 0],
                    [500, 290],
                    [1000, 445],
                    [1500, 535],
                    [2000, 590],
                    [2500, 625],
                    [3000, 648],
                    [3500, 658],
                    [4000, 662],
                    [4500, 654],
                    [5000, 638],
                    [5500, 618],
                    [6000, 596],
                    [6200, 588],
                    [6500, 570],
                    [6800, 540],
                    [7200, 450],
                    [7800, 300],
                    [8500, 160],
                ],
                "idleRPM": int(dp["engine"]["idle_rpm"]),
                "maxRPM": int(dp["engine"]["redline_rpm"]),
                "maxPhysicalRPM": int(dp["engine"]["max_physical_rpm"]),
                "inertia": 0.16,
                "friction": 22,
                "dynamicFriction": 0.028,
                "engineBrakeTorque": 62,
                "burnEfficiency": [
                    [0, 0.10],
                    [0.05, 0.22],
                    [0.4, 0.34],
                    [0.7, 0.36],
                    [1.0, 0.25],
                ],
                "energyStorage": "mainTank",
                "requiredEnergyType": "gasoline",
                # Exhaust & afterfire audio
                "instantAfterFireSound": "event:>Vehicle>Afterfire>v8_crossflow_03>single",
                "sustainedAfterFireSound": "event:>Vehicle>Afterfire>v8_crossflow_03>multi",
                "shiftAfterFireSound": "event:>Vehicle>Afterfire>v8_crossflow_03>shift",
                "particulates": 0.025,
                "afterFireAudibleThresholdInstant": 500000,
                "instantAfterFireCoef": 1.2,
                "instantAfterFireVolumeCoef": 0.85,
                "afterFireAudibleThresholdShift": 150000,
                "shiftAfterFireVolumeCoef": 0.75,
                "afterFireAudibleThresholdSustained": 40000,
                "sustainedAfterFireCoef": 0.5,
                "sustainedAfterFireTime": 0.7,
                "sustainedAfterFireVolumeCoef": 0.5,
                # Cooling & thermals (liquid-cooled V8; omit blockFanMaxAirSpeed so coolant circulation stays active!)
                "thermalsEnabled": True,
                "engineBlockMaterial": "aluminum",
                "oilVolume": float(dp["cooling"]["oil_volume_L"]),
                "engineBlockAirCoolingEfficiency": 14,
                # Durability & failure paths
                "torqueReactionNodes:": ["e1l", "e2l", "e4r"],
                "engineBlockTemperatureDamageThreshold": 135,
                "cylinderWallTemperatureDamageThreshold": float(dp["cooling"]["cylinder_wall_damage_C"]),
                "headGasketDamageThreshold": 1200000,
                "pistonRingDamageThreshold": 1500000,
                "connectingRodDamageThreshold": 2000000,
                "maxTorqueRating": 1650,
                "maxOverTorqueDamage": 1200,
                "overRevDamage": 1500,
                # Node/beam interface
                "waterDamage": {"[engineGroup]:": ["engine_intake"]},
                "radiator": {"[engineGroup]:": ["radiator"]},
                "engineBlock": {"[engineGroup]:": ["engine_block"]},
                "breakTriggerBeam": "engine_mount",
                "uiName": "Engine",
                "soundConfig": "soundConfig",
                "soundConfigExhaust": "soundConfigExhaust",
                # Starter motor
                "starterSample": "event:>Engine>Starter>v8_20xy_eng",
                "starterSampleExhaust": "event:>Engine>Starter>v8_20xy_exh",
                "shutOffSampleEngine": "event:>Engine>Shutoff>v8_20xy_eng",
                "shutOffSampleExhaust": "event:>Engine>Shutoff>v8_20xy_exh",
                "starterVolume": 0.76,
                "starterVolumeExhaust": 0.76,
                "shutOffVolumeEngine": 0.76,
                "shutOffVolumeExhaust": 0.76,
                "idleRPMStartRate": 1.25,
                "idleRPMStartCoef": 1.0,
                "deformGroups": ["mainEngine"],
                "deformGroups_oilPan": ["oilpan_damage"],
            },
            "soundConfig": {
                "sampleName": "V8_cross_02_engine",
                "intakeMuffling": 0.85,
                "mainGain": 0,
                "onLoadGain": 1.0,
                "offLoadGain": 0.65,
                "maxLoadMix": 0.75,
                "minLoadMix": 0.0,
                "lowShelfGain": 6,
                "lowShelfFreq": 120,
                "highShelfGain": 0,
                "highShelfFreq": 6000,
                "eqLowGain": 0,
                "eqLowFreq": 300,
                "eqLowWidth": 0.5,
                "eqHighGain": 0,
                "eqHighFreq": 2500,
                "eqHighWidth": 0.5,
                "fundamentalFrequencyCylinderCount": 8,
                "eqFundamentalGain": 0,
            },
            "soundConfigExhaust": {
                "sampleName": "V8_cross_02_exhaust",
                "mainGain": 3,
                "onLoadGain": 1.0,
                "offLoadGain": 0.62,
                "maxLoadMix": 0.8,
                "minLoadMix": 0.0,
                "lowShelfGain": -4,
                "lowShelfFreq": 70,
                "highShelfGain": 4,
                "highShelfFreq": 2400,
                "eqLowGain": -1,
                "eqLowFreq": 110,
                "eqLowWidth": 0.5,
                "eqHighGain": 0,
                "eqHighFreq": 4000,
                "eqHighWidth": 0.5,
                "fundamentalFrequencyCylinderCount": 8,
                "eqFundamentalGain": 2,
            },
            "vehicleController": {
                "clutchLaunchStartRPM": 1600,
                "clutchLaunchTargetRPM": 2400,
                "highShiftDownRPM": [0, 0, 0, 3200, 3600, 3800, 3900, 4000],
                "highShiftUpRPM": 6450,
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_engine_mesh", ["stratos_engine"]],
            ],
            "nodes": eng_nodes,
            "beams": eng_beams,
        },
        "stratos_supercharger_roots": {
            "information": {"authors": "Project Stratos", "name": "3.0L Twisted-Lobe Roots Supercharger", "value": 8200},
            "slotType": "stratos_intake",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_supercharger_mesh", ["stratos_engine"]],
            ],
            "supercharger": {
                "gearRatio": float(sc["gear_ratio"]),
                "clutchEngageRPM": 100,
                "clutchEngageRange": 50,
                "pressureRatePSI": float(sc["pressure_rate_psi"]),
                "pressurePSIPer1kRPM": float(sc["pressure_psi_per_1k_rpm"]),
                "crankLossPer1kRPM": float(sc["crank_loss_per_1k_rpm"]),
                "type": sc["type"],
                "twistedLobes": bool(sc["twisted_lobes"]),
                "lobes": 4,
                "whineLoopEvent": "event:>Vehicle>Forced_Induction>Supercharger_05>supercharger",
                "whineVolumePerPSI": 0.032,
                "whinePitchPer10kRPM": 1.05,
                "boostController": [
                    [0, 0.2],
                    [100, 1.0],
                ],
            },
            "mainEngine": {
                "supercharger": "supercharger",
                "deformGroups_supercharger": ["mainEngine_supercharger"],
            },
            "soundConfig": {
                "$+intakeMuffling": -0.35,
                "$+maxLoadMix": 0.15,
            },
        },
        "stratos_ecu_race": {
            "information": {"authors": "Project Stratos", "name": "Stratos Motorsport ECU (6,800 RPM)", "value": 1800},
            "slotType": "stratos_ecu",
            "mainEngine": {
                "hasRevLimiter": True,
                "revLimiterRPM": int(dp["engine"]["redline_rpm"]),
                "revLimiterType": "rpmDrop",
                "revLimiterRPMDrop": 180,
                "revLimiterCutTime": 0.08,
                "idleRPMRoughness": 35,
            },
        },
    }

    # -------------------------------------------------------------------------
    # 4. 6-Speed Automatic Transmission & Torque Converter (`stratos_transmission.jbeam`)
    # -------------------------------------------------------------------------
    # Exact 111.0 kg across 4 nodes matching frozen CG [0.1285, 2.4582, 0.6934]
    tr_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        {"group": "stratos_transmission", "nodeWeight": 27.75},
        ["tra1l", r4(0.1285 + 0.14), r4(2.2582 + y_off), 0.6934],
        ["tra1r", r4(0.1285 - 0.14), r4(2.2582 + y_off), 0.6934],
        ["tra2l", r4(0.1285 + 0.14), r4(2.6582 + y_off), 0.6934],
        ["tra2r", r4(0.1285 - 0.14), r4(2.6582 + y_off), 0.6934],
        {"group": ""},
    ]
    tr_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 2801000, "beamDamp": 110, "beamDeform": 220000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        ["tra1l", "tra1r"], ["tra2l", "tra2r"],
        ["tra1l", "tra2l"], ["tra1r", "tra2r"],
        ["tra1l", "tra2r"], ["tra1r", "tra2l"],
        # Bolt transmission to rear-mid V8 block
        ["tra1l", "e1l"], ["tra1l", "e1r"], ["tra1l", "e2l"],
        ["tra1r", "e1r"], ["tra1r", "e1l"], ["tra1r", "e2r"],
        ["tra2l", "e2l"], ["tra2l", "e2r"], ["tra2l", "e1l"],
        ["tra2r", "e2r"], ["tra2r", "e2l"], ["tra2r", "e1r"],
        # Mount transmission to rear frame rails & crossmembers (breakable with engine mounts on extreme impact)
        {"beamSpring": 1601000, "beamDamp": 100, "beamDeform": 110000, "beamStrength": 320000, "breakGroup": "enginemount"},
        ["tra1l", "f7l"], ["tra1l", "f8l"], ["tra1l", "rx2l"], ["tra1l", "f7r"],
        ["tra1r", "f7r"], ["tra1r", "f8r"], ["tra1r", "rx2r"], ["tra1r", "f7l"],
        ["tra2l", "f8l"], ["tra2l", "f9l"], ["tra2l", "rx2l"],
        ["tra2r", "f8r"], ["tra2r", "f9r"], ["tra2r", "rx2r"],
        {"breakGroup": "", "dampCutoffHz": ""},
    ]

    stratos_transmission = {
        "stratos_transmission_6A": {
            "information": {"authors": "Project Stratos", "name": "6-Speed Heavy-Duty Automatic (PRNDSM)", "value": 9800},
            "slotType": "stratos_transmission",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_converter", ["stratos_converter"], [], "stratos_converter_hd", "Torque Converter", {"coreSlot": True}],
                ["stratos_transfer_case", ["stratos_transfer_case"], [], "stratos_transfer_case_4WD", "Transfer Case", {"coreSlot": True}],
            ],
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["torqueConverter", "torqueConverter", "mainEngine", 1],
                ["automaticGearbox", "gearbox", "torqueConverter", 1],
            ],
            "gearbox": {
                "uiName": "Gearbox",
                "gearRatios": list(dp["transmission"]["gear_ratios"]),
                "parkLockTorque": 3200,
                "oneWayViscousCoef": 55,
                "gearChangeTime": 0.16,
                "shiftEfficiency": 0.85,
                "friction": 1.75,
                "dynamicFriction": 0.0017,
                "torqueLossCoef": 0.017,
                "gearboxNode:": ["tra1l"],
            },
            "vehicleController": {
                "automaticModes": dp["transmission"]["automatic_modes"],
                "shiftDownRPMOffsetCoef": 1.15,
                "calculateOptimalLoadShiftPoints": True,
                "transmissionGearChangeDelay": 0.45,
                "aggressionHoldOffThrottleDelay": 2.0,
                "aggressionSmoothingUp": 2.0,
                "aggressionSmoothingDown": 0.25,
                "gearboxDecisionSmoothingUp": 2.0,
                "gearboxDecisionSmoothingDown": 2.0,
                "lowShiftDownRPM": 1300,
                "lowShiftUpRPM": [0, 0, 2200, 2000, 1900, 1850, 1850],
                "maxGearChangeTime": 0.45,
                "minGearChangeTime": 0.20,
                "sportGearChangeTime": 0.18,
                "throttleCoefWhileShifting": 0.55,
                "torqueConverterHasPartialLockup": True,
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_transmission_mesh", ["stratos_transmission", "stratos_engine"]],
            ],
            "nodes": tr_nodes,
            "beams": tr_beams,
        },
        "stratos_converter_hd": {
            "information": {"authors": "Project Stratos", "name": "Billet 1.9:1 Locking Torque Converter", "value": 1600},
            "slotType": "stratos_converter",
            "torqueConverter": {
                "uiName": "Torque Converter",
                "converterDiameter": float(dp["transmission"]["converter_diameter_m"]),
                "converterStiffness": 11,
                "couplingAVRatio": 0.86,
                "stallTorqueRatio": float(dp["transmission"]["converter_stall_ratio"]),
                "lockupClutchTorque": 1350,
                "additionalEngineInertia": 0.16,
            },
            "vehicleController": {
                "torqueConverterLockupRPM": 1900,
                "torqueConverterLockupMinGear": 2,
                "torqueConverterLockupRate": 4,
            },
        },
    }

    # -------------------------------------------------------------------------
    # 5. Selectable 2WD / 4WD Transfer Case (`stratos_transfercase.jbeam`)
    # -------------------------------------------------------------------------
    # Exact 93.22 kg across 2 nodes matching frozen Phase 03 CG [0.0086, 2.1273, 0.6825]
    tc_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        {"group": "stratos_transfercase", "nodeWeight": 46.61},
        ["tc1l", 0.1486, r4(2.1273 + y_off), 0.6825],
        ["tc1r", -0.1314, r4(2.1273 + y_off), 0.6825],
        {"group": ""},
    ]
    tc_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 2801000, "beamDamp": 110, "beamDeform": 220000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        ["tc1l", "tc1r"],
        ["tc1l", "tra1l"], ["tc1l", "tra1r"], ["tc1r", "tra1r"], ["tc1r", "tra1l"],
        {"beamSpring": 1801000, "beamDamp": 100},
        ["tc1l", "f6l"], ["tc1l", "f7l"], ["tc1l", "f8l"], ["tc1l", "f7r"], ["tc1l", "rx1l"], ["tc1l", "rx2l"],
        ["tc1r", "f6r"], ["tc1r", "f7r"], ["tc1r", "f8r"], ["tc1r", "f7l"], ["tc1r", "rx1r"], ["tc1r", "rx2r"],
        {"dampCutoffHz": ""},
    ]

    stratos_transfercase = {
        "stratos_transfer_case_4WD": {
            "information": {"authors": "Project Stratos", "name": "Selectable 2WD / 4WD Gear-Driven Transfer Case", "value": 6500},
            "slotType": "stratos_transfer_case",
            "controller": [
                ["fileName"],
                ["driveModes", {"name": "transfercaseControl"}],
                ["4wd", {"driveModesTransfercaseNames": ["transfercaseControl"]}],
            ],
            "transfercaseControl": {
                "uiName": "Drive Mode (2WD/4WD)",
                "quickAccessTitle": "Transfer Case",
                "quickAccessIcon": "radial_highrangebox",
                "quickAccessLevel": "/vehicleFeatures/",
                "enabledModes": ["2wd", "4wd"],
                "defaultMode": dp["driveline"]["default_drive_mode"],
                "modes": {
                    "2wd": {
                        "name": "2WD Prerunner (RWD)",
                        "order": 10,
                        "settings": [
                            ["type"],
                            ["powertrainDeviceMode", {"deviceName": "transfercase_F", "mode": "disconnected"}],
                            ["electricsValue", {"electricsName": "transfercase_state", "value": 1}],
                            ["simpleControlButton", {"buttonId": "transfercase", "icon": "powertrain_transfercase_high-2", "uiName": "2WD / 4WD"}],
                            ["quickAccess", {"icon": "rangeboxHi2"}],
                        ],
                    },
                    "4wd": {
                        "name": "4WD Locked Center",
                        "order": 20,
                        "settings": [
                            ["type"],
                            ["powertrainDeviceMode", {"deviceName": "transfercase_F", "mode": "connected"}],
                            ["electricsValue", {"electricsName": "transfercase_state", "value": 0}],
                            ["simpleControlButton", {"buttonId": "transfercase", "icon": "powertrain_transfercase_high-4", "uiName": "2WD / 4WD"}],
                            ["quickAccess", {"icon": "rangeboxHi4"}],
                        ],
                    },
                },
            },
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["differential", "transfercase", "gearbox", 1, {
                    "diffType": "locked",
                    "lockTorque": 14000,
                    "friction": 0.48,
                    "dynamicFriction": 0.0005,
                    "torqueLossCoef": 0.014,
                    "uiName": "Transfer Case",
                    "defaultVirtualInertia": 0.12,
                }],
                ["shaft", "transfercase_F", "transfercase", 2, {
                    "uiSimpleModeControl": False,
                    "canDisconnect": True,
                    "friction": 0.45,
                    "dynamicFriction": 0.00048,
                    "uiName": "Front Dog Clutch Output",
                }],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_transfercase_mesh", ["stratos_transfercase", "stratos_transmission"]],
            ],
            "nodes": tc_nodes,
            "beams": tc_beams,
        }
    }

    # -------------------------------------------------------------------------
    # 6. Front Differential, Front Driveshaft & CV Halfshafts (`stratos_differential_F.jbeam`)
    # -------------------------------------------------------------------------
    # 3 non-collinear nodes (15 kg each = 45.0 kg exact at CG [-0.137, 0.0, 0.554]) so stratos_diff_F defines a full 3D flexbody basis
    fd_c = hp["front_diff"]["center"]  # [-0.137, 0.0, 0.554]
    fd_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": False, "selfCollision": False},
        {"group": "stratos_diff_F", "nodeWeight": 15.0},
        ["fdiffl", r4(fd_c[0] + 0.12), r4(fd_c[1] - 0.065 + y_off), r4(fd_c[2])],
        ["fdiffr", r4(fd_c[0] - 0.12), r4(fd_c[1] - 0.065 + y_off), r4(fd_c[2])],
        ["fdiffp", r4(fd_c[0]), r4(fd_c[1] + 0.130 + y_off), r4(fd_c[2])],
        {"group": ""},
    ]
    fd_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 2201000, "beamDamp": 100, "beamDeform": 180000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        ["fdiffl", "fdiffr"], ["fdiffl", "fdiffp"], ["fdiffr", "fdiffp"],
        ["fdiffl", "fx1l"], ["fdiffl", "fx2l"], ["fdiffl", "fx3l"], ["fdiffl", "fx4l"], ["fdiffl", "fx1r"], ["fdiffl", "fx2r"],
        ["fdiffr", "fx1r"], ["fdiffr", "fx2r"], ["fdiffr", "fx3r"], ["fdiffr", "fx4r"], ["fdiffr", "fx1l"], ["fdiffr", "fx2l"],
        ["fdiffp", "fx2l"], ["fdiffp", "fx2r"], ["fdiffp", "fx4l"], ["fdiffp", "fx4r"],
        {"dampCutoffHz": ""},
    ]

    fd_default = float(dp["driveline"]["final_drive_default"])
    fd_lo, fd_hi = dp["driveline"]["final_drive_range"]

    stratos_differential_F = {
        "stratos_differential_F": {
            "information": {"authors": "Project Stratos", "name": "Front Torsen/LSD Differential", "value": 2400},
            "slotType": "stratos_differential_F",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_driveshaft_F", ["stratos_driveshaft_F"], [], "stratos_driveshaft_F", "Front Prop Shaft"],
                ["stratos_halfshafts_F", ["stratos_halfshafts_F"], [], "stratos_halfshafts_F", "Front CV Halfshafts"],
            ],
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$finaldrive", "range", ":1", "Differentials", fd_default, fd_lo, fd_hi, "Final Drive Gear Ratio", "Matched front and rear ring-and-pinion ratio", {"stepDis": 0.01}],
            ],
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["torsionReactor", "torsionReactorF", "driveshaft_F", 1],
                ["differential", "differential_F", "torsionReactorF", 1, {
                    "diffType": "lsd",
                    "gearRatio": "$finaldrive",
                    "lsdPreload": 180,
                    "lsdLockCoef": 0.18,
                    "lsdRevLockCoef": 0.12,
                    "friction": 4.2,
                    "dynamicFriction": 0.0022,
                    "torqueLossCoef": 0.025,
                    "uiName": "Front Differential",
                    "defaultVirtualInertia": 0.5,
                }],
            ],
            "torsionReactorF": {
                "torqueReactionNodes:": ["fx2l", "fx2r", "fx1r"],
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_diff_F_mesh", ["stratos_diff_F", "stratos_frame"]],
            ],
            "nodes": fd_nodes,
            "beams": fd_beams,
        },
        "stratos_driveshaft_F": {
            "information": {"authors": "Project Stratos", "name": "Front Chromoly Prop Shaft", "value": 650},
            "slotType": "stratos_driveshaft_F",
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["shaft", "driveshaft_F", "transfercase_F", 1, {
                    "breakTriggerBeam": "driveshaft_F",
                    "electricsName": "driveshaft_F",
                    "uiName": "Front Prop Shaft",
                    "friction": 0.45,
                    "dynamicFriction": 0.0010,
                }],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_driveshaft_F_mesh", ["stratos_frame", "stratos_diff_F"]],
            ],
            "nodes": [
                ["id", "posX", "posY", "posZ"],
                {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
                {"group": "stratos_driveline", "nodeWeight": 32.0},
                ["dsh_f1", -0.140, r4(0.900 + y_off), 0.546],
                {"group": ""},
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 1401000, "beamDamp": 90, "beamDeform": 180000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
                ["dsh_f1", "f4l"], ["dsh_f1", "f4r"], ["dsh_f1", "f5l"], ["dsh_f1", "f5r"], ["dsh_f1", "f3l"], ["dsh_f1", "f3r"],
                # Break-trigger driveshaft beam (frame-to-frame, zero travel)
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 0.15, "beamShortBound": 0.15},
                {"beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 4001000, "beamLimitDamp": 200, "beamDeform": 10000, "beamStrength": 16000},
                ["fdiffr", "tc1r", {"name": "driveshaft_F", "optional": True, "breakGroup": "driveshaft_F"}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "breakGroup": "", "dampCutoffHz": ""},
            ],
        },
        "stratos_halfshafts_F": {
            "information": {"authors": "Project Stratos", "name": "300M Long-Travel Front CV Halfshafts", "value": 1200},
            "slotType": "stratos_halfshafts_F",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_halfshaft_FL", ["stratos_diff_F", "hub_FL"]],
                ["stratos_halfshaft_FR", ["stratos_diff_F", "hub_FR"]],
            ],
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["shaft", "halfshaftFL", "differential_F", 1, {"breakTriggerBeam": "halfshaft_FL", "uiName": "Front Left Halfshaft", "friction": 2.0, "dynamicFriction": 0.004}],
                ["shaft", "halfshaftFR", "differential_F", 2, {"breakTriggerBeam": "halfshaft_FR", "uiName": "Front Right Halfshaft", "friction": 2.0, "dynamicFriction": 0.004}],
                ["shaft", "wheelaxleFL", "halfshaftFL", 1, {"connectedWheel": "FL", "breakTriggerBeam": "axle_FL", "uiName": "Front Left Axle", "friction": 1.8, "dynamicFriction": 0.0038}],
                ["shaft", "wheelaxleFR", "halfshaftFR", 1, {"connectedWheel": "FR", "breakTriggerBeam": "axle_FR", "uiName": "Front Right Axle", "friction": 1.8, "dynamicFriction": 0.0038}],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 0.30, "beamShortBound": 0.30},
                {"beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 3501000, "beamLimitDamp": 150, "beamDeform": 9000, "beamStrength": 15000},
                {"breakGroupType": 1, "optional": True},
                {"breakGroup": "wheel_FL"},
                ["fw1l", "fdiffl", {"name": "halfshaft_FL"}],
                {"breakGroup": "wheel_FR"},
                ["fw1r", "fdiffr", {"name": "halfshaft_FR"}],
                {"optional": False, "breakGroupType": 0, "breakGroup": "", "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
            ],
        },
    }

    # -------------------------------------------------------------------------
    # 7. Rear Differential & Rear Driveshaft (`stratos_differential_R.jbeam`)
    # -------------------------------------------------------------------------
    stratos_differential_R = {
        "stratos_differential_R": {
            "information": {"authors": "Project Stratos", "name": "Rear 10-Inch Heavy-Duty LSD Differential", "value": 2800},
            "slotType": "stratos_differential_R",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_driveshaft_R", ["stratos_driveshaft_R"], [], "stratos_driveshaft_R", "Rear Slip-Yoke Driveshaft"],
            ],
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["differential", "differential_R", "driveshaft_R", 1, {
                    "diffType": "lsd",
                    "gearRatio": "$finaldrive",
                    "lsdPreload": 350,
                    "lsdLockCoef": 0.28,
                    "lsdRevLockCoef": 0.22,
                    "friction": 6.2,
                    "dynamicFriction": 0.0030,
                    "torqueLossCoef": 0.028,
                    "uiName": "Rear Differential",
                    "defaultVirtualInertia": 0.5,
                }],
                ["shaft", "wheelaxleRL", "differential_R", 1, {"connectedWheel": "RL", "breakTriggerBeam": "axle_RL", "uiName": "Rear Left Axle", "friction": 2.8, "dynamicFriction": 0.0055}],
                ["shaft", "wheelaxleRR", "differential_R", 2, {"connectedWheel": "RR", "breakTriggerBeam": "axle_RR", "uiName": "Rear Right Axle", "friction": 2.8, "dynamicFriction": 0.0055}],
            ],
        },
        "stratos_driveshaft_R": {
            "information": {"authors": "Project Stratos", "name": "Rear Heavy-Duty CV Slip Driveshaft", "value": 850},
            "slotType": "stratos_driveshaft_R",
            "powertrain": [
                ["type", "name", "inputName", "inputIndex"],
                ["torsionReactor", "torsionReactorR", "transfercase", 1, {}],
                ["shaft", "driveshaft_R", "torsionReactorR", 1, {
                    "breakTriggerBeam": "driveshaft_R",
                    "electricsName": "driveshaft_R",
                    "uiName": "Rear Driveshaft",
                    "friction": 0.52,
                    "dynamicFriction": 0.0011,
                }],
            ],
            "torsionReactorR": {
                "torqueReactionNodes:": ["f8l", "f9l", "f9r"],
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_driveshaft_R_mesh", ["stratos_transfercase", "axle_R"]],
            ],
            "nodes": [
                ["id", "posX", "posY", "posZ"],
                {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
                {"group": "stratos_driveline", "nodeWeight": 22.0},
                ["dsh_r1", 0.007, r4(1.833 + y_off), 0.546],
                {"group": ""},
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 1401000, "beamDamp": 90, "beamDeform": 180000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
                ["dsh_r1", "f5l"], ["dsh_r1", "f5r"], ["dsh_r1", "f6l"], ["dsh_r1", "f6r"], ["dsh_r1", "f7l"], ["dsh_r1", "f7r"],
                # Break-trigger rear driveshaft beam with ample 35% slip allowance for 650 mm travel
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 0.35, "beamShortBound": 0.35},
                {"beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 5001000, "beamLimitDamp": 300, "beamDeform": 12000, "beamStrength": 18000},
                ["ax3", "tc1r", {"name": "driveshaft_R", "optional": True, "breakGroup": "driveshaft_R"}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "breakGroup": "", "dampCutoffHz": ""},
            ],
        },
    }

    # -------------------------------------------------------------------------
    # 8. Front Radiator & Cooling System (`stratos_radiator.jbeam`)
    # -------------------------------------------------------------------------
    # 32.0 kg front core + 31.0 kg coolant/lines = 63.0 kg exact at frozen Phase 03 CG [0, 0.267, 0.8005]
    rad_c = hp["radiator"]["center"]  # [0, -0.478, 0.956]
    cool = dp["cooling"]
    rad_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        {"group": "stratos_radiator", "engineGroup": "radiator"},
        {"chemEnergy": 200, "burnRate": 0.4, "flashPoint": 250, "specHeat": 0.8, "smokePoint": 150, "selfIgnitionCoef": False},
        *sym_nodes("rad1", [0.35, rad_c[1], rad_c[2] + 0.224], y_off, 8.0),
        *sym_nodes("rad2", [0.35, rad_c[1], rad_c[2] - 0.224], y_off, 8.0),
        {"chemEnergy": False, "burnRate": False, "flashPoint": False, "specHeat": False, "smokePoint": False, "selfIgnitionCoef": False, "engineGroup": ""},
        {"collision": False},
        *sym_nodes("cool", [0.20, 1.036, 0.640], y_off, 15.5),
        {"group": ""},
    ]
    rad_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 550000, "beamDamp": 50, "beamDeform": 6500, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        {"deformGroup": "radiator_damage", "deformationTriggerRatio": 0.05},
        ["rad1l", "rad1r"], ["rad2l", "rad2r"],
        ["rad1l", "rad2l"], ["rad1r", "rad2r"],
        ["rad1l", "rad2r"], ["rad1r", "rad2l"],
        {"deformGroup": ""},
        {"beamDeform": 24000},
        ["rad1l", "f0l"], ["rad1l", "f1l"], ["rad1l", "fs1l"],
        ["rad1r", "f0r"], ["rad1r", "f1r"], ["rad1r", "fs1r"],
        ["rad2l", "f0l"], ["rad2l", "f1l"], ["rad2l", "fx1l"],
        ["rad2r", "f0r"], ["rad2r", "f1r"], ["rad2r", "fx1r"],
        # Coolant tunnel mass nodes
        {"beamSpring": 1201000, "beamDamp": 80, "beamDeform": 180000},
        ["cooll", "coolr"],
        ["cooll", "f4l"], ["cooll", "f5l"], ["cooll", "f4r"], ["cooll", "f5r"],
        ["coolr", "f4r"], ["coolr", "f5r"], ["coolr", "f4l"], ["coolr", "f5l"],
        {"dampCutoffHz": ""},
    ]

    stratos_radiator = {
        "stratos_radiator": {
            "information": {"authors": "Project Stratos", "name": "High-Capacity Front Aluminum Radiator & Oil Cooler", "value": 2600},
            "slotType": "stratos_radiator",
            "mainEngine": {
                "radiatorArea": float(cool["radiator_area_m2"]),
                "radiatorEffectiveness": float(cool["radiator_effectiveness"]),
                "coolantVolume": float(cool["coolant_volume_L"]),
                "radiatorFanType": cool["fan_type"],
                "electricRadiatorFanOverrideIgnitionLevel": 1,
                "radiatorFanTemperature": float(cool["fan_temp_C"]),
                "radiatorFanMaxAirSpeed": float(cool["fan_max_air_speed_ms"]),
                "thermostatTemperature": float(cool["thermostat_C"]),
                "radiatorFanLoopEvent": "event:>Vehicle>Cooling Fan>Electric_05",
                "radiatorFanVolume": 0.65,
                "oilRadiatorArea": float(cool["oil_radiator_area_m2"]),
                "oilRadiatorEffectiveness": float(cool["oil_radiator_effectiveness"]),
                "oilThermostatTemperature": float(cool["oil_thermostat_C"]),
                "deformGroups_radiator": ["radiator_damage"],
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_radiator_mesh", ["stratos_radiator", "stratos_frame"]],
            ],
            "nodes": rad_nodes,
            "beams": rad_beams,
        }
    }

    # -------------------------------------------------------------------------
    # 9. Forward 47 L Safety Fuel Cell (`stratos_fueltank.jbeam`)
    # -------------------------------------------------------------------------
    # 20.76 kg dry + 47.0 L * 0.75 kg/L = 35.25 kg live fuel -> 56.01 kg exact wet mass at [0, 0.470, 1.005]
    fc_c = hp["fuel_cell"]["center"]  # [0, 0.47, 1.005]
    fuel_cap = float(dp["fuel_and_exhaust"]["fuel_capacity_L"])
    ft_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.6, "nodeMaterial": "|NM_PLASTIC", "collision": True, "selfCollision": False},
        {"group": "stratos_fueltank", "engineGroup": ["fuel"]},
        {"chemEnergy": 50, "burnRate": 1.2, "flashPoint": 220, "vaporPoint": 97, "specHeat": 0.03, "selfIgnitionCoef": 0.03, "smokePoint": 220, "containerBeam": "fuelTank"},
        *sym_nodes("ft1", [0.24, fc_c[1] - 0.11, fc_c[2]], y_off, 5.19),
        *sym_nodes("ft2", [0.24, fc_c[1] + 0.11, fc_c[2]], y_off, 5.19),
        {"engineGroup": "", "chemEnergy": False, "burnRate": False, "flashPoint": False, "vaporPoint": False, "specHeat": False, "selfIgnitionCoef": False, "smokePoint": False, "containerBeam": False, "group": ""},
    ]
    ft_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 500000, "beamDamp": 50, "beamDeform": 25000, "beamStrength": 95000, "dampCutoffHz": 400},
        ["ft1l", "ft1r", {"name": "fuelTank", "containerBeam": "fuelTank"}],
        ["ft2l", "ft2r"], ["ft1l", "ft2l"], ["ft1r", "ft2r"], ["ft1l", "ft2r"], ["ft1r", "ft2l"],
        ["ft1l", "f2l"], ["ft1l", "f3l"], ["ft1l", "c1l"], ["ft1l", "f2r"],
        ["ft1r", "f2r"], ["ft1r", "f3r"], ["ft1r", "c1r"], ["ft1r", "f2l"],
        ["ft2l", "f3l"], ["ft2l", "c1l"], ["ft2l", "c2l"], ["ft2l", "f3r"],
        ["ft2r", "f3r"], ["ft2r", "c1r"], ["ft2r", "c2r"], ["ft2r", "f3l"],
        {"dampCutoffHz": ""},
    ]

    stratos_fueltank = {
        "stratos_fueltank": {
            "information": {"authors": "Project Stratos", "name": "Forward 47 L FIA Safety Fuel Cell", "value": 2400},
            "slotType": "stratos_fueltank",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$fuel", "range", "L", "Chassis", fuel_cap, 0, fuel_cap, "Fuel Volume", "Initial gasoline volume in forward safety cell", {"stepDis": 0.5}],
            ],
            "energyStorage": [
                ["type", "name"],
                ["fuelTank", "mainTank"],
            ],
            "mainTank": {
                "energyType": "gasoline",
                "fuelCapacity": fuel_cap,
                "startingFuelCapacity": "$fuel",
                "fuel": {"[engineGroup]:": ["fuel"]},
                "breakTriggerBeam": "fuelTank",
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_fuelcell_mesh", ["stratos_fueltank", "stratos_frame"]],
            ],
            "nodes": ft_nodes,
            "beams": ft_beams,
        }
    }

    # -------------------------------------------------------------------------
    # 10. Twin Center-Channel V8 Exhaust (`stratos_exhaust.jbeam`)
    # -------------------------------------------------------------------------
    # 35.0 kg exact along frozen exhaust path -> CG [0, 2.960, 0.909]
    ex_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": False, "selfCollision": False},
        {"group": "stratos_exhaust"},
        *sym_nodes("ex1", [0.410, 2.640, 0.800], y_off, 11.5),
        *sym_nodes("ex2", [0.060, 3.170, 1.140], y_off, 3.5),
        *sym_nodes("ex3", [0.044, 4.140, 1.090], y_off, 2.5, {"afterFireAudioCoef": 1.0, "afterFireVisualCoef": 1.0, "afterFireVolumeCoef": 1.0, "afterFireMufflingCoef": 0.9, "exhaustAudioMufflingCoef": 0.85, "exhaustAudioGainChange": -1.5}),
        {"group": ""},
    ]
    ex_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 350000, "beamDamp": 35, "beamDeform": 35000, "beamStrength": 180000, "dampCutoffHz": 400},
        # Exhaust gas path (`isExhaust: "mainEngine"`) from engine headers to rear tips
        ["e1l", "ex1l", {"isExhaust": "mainEngine"}],
        ["e1r", "ex1r", {"isExhaust": "mainEngine"}],
        ["ex1l", "ex2l", {"isExhaust": "mainEngine"}],
        ["ex1r", "ex2r", {"isExhaust": "mainEngine"}],
        ["ex2l", "ex3l", {"isExhaust": "mainEngine"}],
        ["ex2r", "ex3r", {"isExhaust": "mainEngine"}],
        # Structural hangers & cross-bracing
        ["ex1l", "ex1r"], ["ex2l", "ex2r"], ["ex3l", "ex3r"],
        ["ex1l", "f9l"], ["ex1l", "f10l"], ["ex1l", "e2l"],
        ["ex1r", "f9r"], ["ex1r", "f10r"], ["ex1r", "e2r"],
        ["ex2l", "f10l"], ["ex2l", "f11l"], ["ex2l", "rs_topl"],
        ["ex2r", "f10r"], ["ex2r", "f11r"], ["ex2r", "rs_topr"],
        ["ex3l", "f11l"], ["ex3l", "f12l"], ["ex3l", "f12bl"],
        ["ex3r", "f11r"], ["ex3r", "f12r"], ["ex3r", "f12br"],
        {"dampCutoffHz": ""},
    ]

    stratos_exhaust = {
        "stratos_exhaust": {
            "information": {"authors": "Project Stratos", "name": "Twin Stainless Center-Channel V8 Exhaust", "value": 2200},
            "slotType": "stratos_exhaust",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_exhaust_mesh", ["stratos_exhaust", "stratos_frame"]],
            ],
            "nodes": ex_nodes,
            "beams": ex_beams,
        }
    }

    # Assemble all files
    files.update({
        "info_driveable_prototype.json": info_dp_json,
        "driveable_prototype.pc": driveable_prototype_pc,
        "stratos_engine.jbeam": stratos_engine,
        "stratos_transmission.jbeam": stratos_transmission,
        "stratos_transfercase.jbeam": stratos_transfercase,
        "stratos_differential_F.jbeam": stratos_differential_F,
        "stratos_differential_R.jbeam": stratos_differential_R,
        "stratos_radiator.jbeam": stratos_radiator,
        "stratos_fueltank.jbeam": stratos_fueltank,
        "stratos_exhaust.jbeam": stratos_exhaust,
    })

    # Validate BOTH configs statically (node/beam refs, mass/CG, 3x3 nodal eigenvalues)
    rc_subset = _extract_config_files(files, files["rolling_chassis.pc"])
    dp_subset = _extract_config_files(files, files["driveable_prototype.pc"])

    rc_summary = rc_gen.validate_jbeam_set(rc_subset, rc, y_off, num_rays, hub_nw, tire_nw)
    dp_summary = rc_gen.validate_jbeam_set(dp_subset, rc, y_off, num_rays, hub_nw, tire_nw)

    # Include 4.0 kg internal camera nodes in stratos_frame part mass ledger so sum(part_masses_kg) == analytical_dry_mass_kg
    for cfg_sum in (rc_summary, dp_summary):
        if "stratos_frame" in cfg_sum["part_masses_kg"]:
            cfg_sum["part_masses_kg"]["stratos_frame"] = round(cfg_sum["part_masses_kg"]["stratos_frame"] + 4.0, 2)

    # Add live fuel mass (47 L * 0.75 kg/L = 35.25 kg) to analytical wet total for driveable_prototype
    live_fuel_kg = round(fuel_cap * float(dp["fuel_and_exhaust"]["fuel_density_kg_L"]), 2)
    dp_summary["analytical_dry_mass_kg"] = dp_summary["analytical_total_mass_kg"]
    dp_summary["live_fuel_mass_kg"] = live_fuel_kg
    dp_summary["analytical_wet_mass_kg"] = round(dp_summary["analytical_dry_mass_kg"] + live_fuel_kg, 2)

    # Verify powertrain device graph connectivity + all breakTriggerBeams, deformGroups, and containerBeams statically
    pt_devices: dict[str, dict] = {}
    beam_names: set[str] = set()
    beam_deform_groups: set[str] = set()
    beam_container_beams: set[str] = set()
    req_break_triggers: set[str] = set()
    req_deform_groups: set[str] = set()
    req_container_beams: set[str] = set()

    for content in dp_subset.values():
        for pname, part in content.items():
            cur_dg = ""
            cur_cb = ""
            for item in part.get("beams", [])[1:]:
                if isinstance(item, dict):
                    if "deformGroup" in item:
                        cur_dg = item["deformGroup"] or ""
                    if "containerBeam" in item:
                        cur_cb = item["containerBeam"] or ""
                elif isinstance(item, list):
                    meta = item[2] if len(item) > 2 and isinstance(item[2], dict) else {}
                    if meta.get("name"):
                        beam_names.add(meta["name"])
                    dg = meta.get("deformGroup", cur_dg)
                    if dg:
                        beam_deform_groups.add(dg)
                    cb = meta.get("containerBeam", cur_cb)
                    if cb:
                        beam_container_beams.add(cb)
            cur_node_cb = ""
            for item in part.get("nodes", [])[1:]:
                if isinstance(item, dict) and "containerBeam" in item:
                    cur_node_cb = item["containerBeam"] or ""
                elif isinstance(item, list):
                    meta = item[4] if len(item) > 4 and isinstance(item[4], dict) else {}
                    ncb = meta.get("containerBeam", cur_node_cb)
                    if ncb:
                        req_container_beams.add(ncb)
            for row in part.get("powertrain", [])[1:]:
                if isinstance(row, list) and len(row) >= 4:
                    pt_devices[row[1]] = {"type": row[0], "input": row[2], "index": row[3], "part": pname}
                    if len(row) > 4 and isinstance(row[4], dict) and row[4].get("breakTriggerBeam"):
                        req_break_triggers.add(row[4]["breakTriggerBeam"])
            for sec_name in ("mainEngine", "mainTank"):
                sec = part.get(sec_name, {})
                if isinstance(sec, dict):
                    if sec.get("breakTriggerBeam"):
                        req_break_triggers.add(sec["breakTriggerBeam"])
                    for k, val in sec.items():
                        if k.startswith("deformGroups") and isinstance(val, list):
                            req_deform_groups.update(val)

    for dname, dinfo in pt_devices.items():
        inp = dinfo["input"]
        if inp != "dummy" and inp not in pt_devices:
            raise ValueError(f"Powertrain device '{dname}' references missing input '{inp}'")
    missing_bt = sorted(req_break_triggers - beam_names)
    if missing_bt:
        raise ValueError(f"Missing breakTriggerBeam(s): {missing_bt}")
    missing_dg = sorted(req_deform_groups - beam_deform_groups)
    if missing_dg:
        raise ValueError(f"Missing deformGroup(s) on beams: {missing_dg}")
    missing_cb = sorted(req_container_beams - beam_container_beams)
    if missing_cb:
        raise ValueError(f"Missing containerBeam(s) on beams: {missing_cb}")

    dp_summary["powertrain_device_count"] = len(pt_devices)
    dp_summary["powertrain_devices"] = sorted(pt_devices.keys())
    dp_summary["verified_break_triggers"] = sorted(req_break_triggers)
    dp_summary["verified_deform_groups"] = sorted(req_deform_groups)
    dp_summary["verified_container_beams"] = sorted(req_container_beams)

    summary = {
        "total_mod_json_jbeam_files": len(files),
        "rolling_chassis_config": rc_summary,
        "driveable_prototype_config": dp_summary,
    }
    return files, summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Stratos Phase 06 driveable prototype JBeam files.")
    parser.add_argument("--deploy", action="store_true", help="Copy mod/vehicles/stratos files to BeamNG unpacked mod folder.")
    args = parser.parse_args()

    files, summary = build_all()
    rc_gen.write_and_deploy(files, deploy=args.deploy)
    print(json.dumps(summary, indent=2))
    if args.deploy:
        print(f"Deployed {len(list(MOD_DIR.iterdir()))} items to {DEPLOY_DIR}")


if __name__ == "__main__":
    main()
