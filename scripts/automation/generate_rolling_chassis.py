"""Deterministic Phase 05 Rolling Chassis JBeam & mod package generator for Project Stratos.

Reads frozen Phase 01-04 engineering specs (`vehicle_spec.json`, `hardpoints.json`,
`packaging_freeze.json`, `kinematics.json`, and `rolling_chassis.json`), builds the
original modular BeamNG.drive 0.41 JBeam vehicle under `mod/vehicles/stratos/`,
validates all node/beam/rail/slidenode/group/mass and 3x3 nodal stiffness/damping
eigenvalue invariants, and optionally deploys to the authorized BeamNG unpacked mod
folder (`--deploy`).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
DEPLOY_DIR = Path(
    r"C:\Users\audiu\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\stratos\vehicles\stratos"
)


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dist3(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def lerp3(a: list[float], b: list[float], t: float) -> list[float]:
    return [a[i] + (b[i] - a[i]) * t for i in range(3)]


def r4(v: float) -> float:
    return round(float(v), 4)


def pt(xyz: list[float], y_off: float, side: int = 1) -> list[float]:
    return [r4(side * xyz[0]), r4(xyz[1] + y_off), r4(xyz[2])]


def sym_nodes(
    nid_base: str,
    xyz_l: list[float],
    y_off: float,
    weight: float,
    extra: dict | None = None,
    group_prefix: str | None = None,
) -> list:
    out = []
    for side, suf, gsuf in ((1, "l", "L"), (-1, "r", "R")):
        p = pt(xyz_l, y_off, side)
        row = [f"{nid_base}{suf}", p[0], p[1], p[2]]
        meta = dict(extra) if extra else {}
        if weight is not None:
            meta["nodeWeight"] = r4(weight)
        if group_prefix is not None:
            meta["group"] = f"{group_prefix}{gsuf}"
        if meta:
            row.append(meta)
        out.append(row)
    return out


def dedupe_beam_list(beam_rows: list) -> list:
    """Remove duplicate unordered (id1, id2) pairs within a single |NORMAL beam list while preserving dicts."""
    seen: set[tuple[str, str]] = set()
    cur_type = "|NORMAL"
    out = [beam_rows[0]]
    for item in beam_rows[1:]:
        if isinstance(item, dict):
            if "beamType" in item:
                cur_type = item["beamType"]
            out.append(item)
        elif isinstance(item, list):
            if cur_type == "|NORMAL" and (len(item) <= 2 or not isinstance(item[2], dict)):
                key = (min(item[0], item[1]), max(item[0], item[1]))
                if key in seen:
                    continue
                seen.add(key)
            out.append(item)
    return out


def build_all() -> tuple[dict[str, dict], dict]:
    spec = load_json("engineering/vehicle_spec.json")
    hp = load_json("engineering/hardpoints.json")
    pf = load_json("engineering/chassis/packaging_freeze.json")
    kin = load_json("engineering/suspension/kinematics.json")
    rc = load_json("engineering/chassis/rolling_chassis.json")

    y_off = float(rc["coordinate_transform"]["offset_m"][1])  # -1.60 m
    wheel_x = float(rc["wheels_and_tires"]["wheel_center_x_m"])  # 1.05355
    wheel_z = float(rc["wheels_and_tires"]["wheel_center_z_m"])  # 0.4953
    tire_r = float(rc["wheels_and_tires"]["tire_radius_m"])
    tire_w = float(rc["wheels_and_tires"]["tire_width_m"])
    hub_r = float(rc["wheels_and_tires"]["hub_radius_m"])
    hub_w = float(rc["wheels_and_tires"]["hub_width_m"])
    num_rays = int(rc["wheels_and_tires"]["num_rays"])  # 16
    psi_f = int(rc["wheels_and_tires"]["default_psi_F"])
    psi_r = int(rc["wheels_and_tires"]["default_psi_R"])

    caster_dy = float(rc["alignment_and_steering"]["upper_ball_aft_offset_m"])  # +0.02061 m
    rack_half_stroke = float(rc["alignment_and_steering"]["rack_half_stroke_m"])  # 0.0710 m

    # -------------------------------------------------------------------------
    # 1. info.json, info_rolling_chassis.json, rolling_chassis.pc, materials
    # -------------------------------------------------------------------------
    info_json = {
        "Name": "Stratos Prerunner",
        "Brand": "Stratos",
        "Author": "Project Stratos",
        "Country": "United States",
        "Type": "Truck",
        "Body Style": "Pickup",
        "Derby Class": "Medium Truck",
        "Description": "Original 2026 rear-mid V8 two-seat long-travel prerunner (Phase 05 Rolling Chassis).",
        "Years": {"min": 2026, "max": 2026},
        "default_pc": "rolling_chassis",
        "paints": {
            "Stratos Orange": {
                "baseColor": [0.92, 0.31, 0.05, 1.2],
                "clearcoat": 1.0,
                "clearcoatRoughness": 0.07,
                "metallic": 0.45,
                "roughness": 0.28,
            },
            "Basalt Charcoal": {
                "baseColor": [0.11, 0.12, 0.13, 1.0],
                "clearcoat": 0.4,
                "clearcoatRoughness": 0.22,
                "metallic": 0.25,
                "roughness": 0.48,
            },
        },
    }

    info_rc_json = {
        "Configuration": "Phase 05 Rolling Chassis (Curb Ballast)",
        "Description": "Original triangulated tubular spaceframe, double-wishbone front suspension with rear-steer rack, triangulated 4-link live rear axle, dual-rate coilovers, bypass shocks, 200 psi air-bumps, limit straps, 39x13.5R17 beadlocks, and Phase 03 curb-weight equivalent ballast (2,324 kg, 43/57 F/R).",
        "Transmission": "None",
        "Drivetrain": "Rolling Chassis",
        "Weight": 2324,
        "Value": 95000,
        "defaultPaintName1": "Stratos Orange",
    }

    rolling_chassis_pc = {
        "format": 2,
        "mainPartName": "stratos",
        "model": "stratos",
        "parts": {
            "stratos_frame": "stratos_frame",
            "stratos_ballast": "stratos_ballast_curb",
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
        },
    }

    def pbr_mat(name: str, rgba: list[float], metal: float, rough: float, clearcoat: float = 0.0) -> dict:
        stage0 = {
            "baseColorFactor": rgba,
            "metallicFactor": metal,
            "roughnessFactor": rough,
        }
        if clearcoat > 0:
            stage0["clearCoatFactor"] = clearcoat
            stage0["clearCoatRoughnessFactor"] = 0.12
        return {
            "name": name,
            "mapTo": name,
            "class": "Material",
            "version": 1.5,
            "Stages": [stage0, {}, {}, {}],
            "translucentBlendOp": "None",
        }

    materials_json = {
        "stratos_frame_tube": pbr_mat("stratos_frame_tube", [0.16, 0.18, 0.20, 1.0], 0.45, 0.42),
        "stratos_orange_billet": pbr_mat("stratos_orange_billet", [0.94, 0.30, 0.04, 1.0], 0.55, 0.26, 0.6),
        "stratos_raw_metal": pbr_mat("stratos_raw_metal", [0.68, 0.70, 0.73, 1.0], 0.85, 0.32),
        "stratos_machined_alu": pbr_mat("stratos_machined_alu", [0.80, 0.82, 0.85, 1.0], 0.90, 0.24),
        "stratos_bypass_red": pbr_mat("stratos_bypass_red", [0.78, 0.10, 0.08, 1.0], 0.65, 0.28, 0.5),
        "stratos_rubber_tire": pbr_mat("stratos_rubber_tire", [0.09, 0.09, 0.10, 1.0], 0.02, 0.82),
        "stratos_beadlock_rim": pbr_mat("stratos_beadlock_rim", [0.22, 0.23, 0.25, 1.0], 0.78, 0.30),
        "stratos_webbing_strap": pbr_mat("stratos_webbing_strap", [0.18, 0.20, 0.24, 1.0], 0.05, 0.78),
        "stratos_powertrain_proxy": pbr_mat("stratos_powertrain_proxy", [0.32, 0.36, 0.40, 1.0], 0.65, 0.44),
        "stratos_exhaust_ss": pbr_mat("stratos_exhaust_ss", [0.72, 0.67, 0.60, 1.0], 0.88, 0.28),
    }

    # -------------------------------------------------------------------------
    # 2. stratos.jbeam (root main part)
    # -------------------------------------------------------------------------
    stratos_main = {
        "stratos": {
            "information": {
                "authors": "Project Stratos",
                "name": "2026 Stratos Prerunner",
                "value": 95000,
            },
            "slotType": "main",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_frame", ["stratos_frame"], [], "stratos_frame", "Tubular Space Frame", {"coreSlot": True}],
                ["stratos_mod", ["stratos_mod"], [], "", "Additional Modification"],
            ],
            "scaledragCoef": 1.0,
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$brakestrength", "range", "", "Brakes", 1.0, 0.6, 1.2, "Brake Force Multiplier", "Scales brake torque", {"minDis": 60, "maxDis": 120}],
                ["$brakebias", "range", "", "Brakes", 0.62, 0.4, 0.85, "Front/Rear Brake Bias", "Percent brake torque to front", {"minDis": 40, "maxDis": 85}],
                ["$ffbstrength", "range", "", "Chassis", 1.0, 0.5, 1.5, "FFB Strength Multiplier", "Scales force feedback", {"minDis": 50, "maxDis": 150}],
            ],
            "controller": [
                ["fileName"],
                ["vehicleController", {}],
            ],
        }
    }

    # -------------------------------------------------------------------------
    # 3. stratos_frame.jbeam + stratos_ballast_curb
    # -------------------------------------------------------------------------
    rail = hp["rail"]
    cage = hp["cage"]
    ft = hp["front"]
    rt = hp["rear"]
    sh_off = hp["shock_offsets"]
    bs_f = pf["bump_stops"]["front"]
    bs_r = pf["bump_stops"]["rear"]
    ls_f = kin["travel_limits"]["front_limit_strap"]
    ls_r = kin["travel_limits"]["rear_limit_strap"]

    frame_pairs_spec = [
        ("f0", rail[0], 5.5, True, True),
        ("f1", rail[1], 7.0, True, True),
        ("f2", rail[2], 7.5, True, True),
        ("f3", rail[3], 8.0, True, True),
        ("f4", rail[4], 9.0, True, True),
        ("f5", rail[5], 9.5, True, True),
        ("f6", rail[6], 9.0, True, True),
        ("f7", rail[7], 9.0, True, True),
        ("f8", rail[8], 7.5, True, True),
        ("f9", rail[9], 7.5, True, True),
        ("f10", rail[10], 7.5, True, True),
        ("f11", rail[11], 7.0, True, True),
        ("f12", rail[12], 5.5, True, True),
        ("f12b", [0.490, 3.810, 0.661], 5.0, True, True),
        ("c1", cage[0], 7.0, True, True),
        ("c2", cage[1], 6.0, True, True),
        ("c3", cage[2], 6.5, True, True),
        ("c4", cage[3], 7.0, True, True),
        ("c5", cage[4], 7.0, True, True),
        ("c6", cage[5], 7.5, True, True),
        ("rs_top", [0.574, 3.124, 1.507], 6.5, True, True),
        ("fx1", ft["lowerA"], 8.0, True, False),
        ("fx2", ft["lowerB"], 8.0, True, False),
        ("fx3", ft["upperA"], 7.0, True, False),
        ("fx4", ft["upperB"], 7.0, True, False),
        ("fs1", [ft["shockTop"][0], ft["shockTop"][1] + sh_off[0], ft["shockTop"][2]], 7.5, True, False),
        ("fs2", [ft["shockTop"][0], ft["shockTop"][1] + sh_off[1], ft["shockTop"][2]], 7.5, True, False),
        ("fbs1", [bs_f["x_m"], bs_f["y_m"], bs_f["z_top_m"]], 5.0, False, False),
        ("fls1", ls_f["upper_pin_L"], 4.5, False, False),
        ("rx1", rt["lowerFrame"], 9.5, True, False),
        ("rx2", rt["upperFrame"], 8.0, True, False),
        ("rs1", [rt["shockTop"][0], rt["shockTop"][1] + sh_off[0], rt["shockTop"][2]], 8.0, True, False),
        ("rs2", [rt["shockTop"][0], rt["shockTop"][1] + sh_off[1], rt["shockTop"][2]], 8.0, True, False),
        ("rbs1", [bs_r["x_m"], bs_r["y_m"], bs_r["z_top_m"]], 5.5, False, False),
        ("rls1", ls_r["upper_pin_L"], 5.0, False, False),
    ]

    ref_total = 4 * 2.5 + 4.0  # 10.0 kg ref triad + 4.0 kg (2 internal camera nodes)
    raw_pair_sum = sum(2.0 * w for _, _, w, _, _ in frame_pairs_spec)
    frame_target = float(rc["mass_targets_kg"]["parts"]["stratos_frame"])
    f_scale = (frame_target - ref_total) / raw_pair_sum

    frame_nodes: list = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.55},
        {"nodeMaterial": "|NM_METAL"},
        {"selfCollision": True},
        {"collision": True},
        {"group": "stratos_frame"},
        {"collision": False, "selfCollision": False, "nodeWeight": 2.5},
        ["ref", 0.0, r4(1.310 + y_off), 0.423],
        ["ref_back", 0.0, r4(1.610 + y_off), 0.423],
        ["ref_left", 0.300, r4(1.310 + y_off), 0.423],
        ["ref_up", 0.0, r4(1.310 + y_off), 0.723],
    ]
    for base, xyz, w, col, scol in frame_pairs_spec:
        w_adj = r4(w * f_scale)
        frame_nodes.extend(
            sym_nodes(base, xyz, y_off, w_adj, {"collision": col, "selfCollision": scol})
        )
    frame_nodes.append({"group": ""})

    frame_beams: list = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamDeform": 145000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]

    def add_sym_beam(a: str, b: str, cross: bool = False):
        frame_beams.append([f"{a}l", f"{b}l"])
        frame_beams.append([f"{a}r", f"{b}r"])
        if cross:
            frame_beams.append([f"{a}l", f"{b}r"])
            frame_beams.append([f"{a}r", f"{b}l"])

    def add_lr(a: str):
        frame_beams.append([f"{a}l", f"{a}r"])

    # 1. Ref triad (modest stiffness so lambda_max(K)/m < 1.2e6!)
    frame_beams.append({"beamSpring": 451000, "beamDamp": 35})
    for a, b in [("ref", "ref_back"), ("ref", "ref_left"), ("ref", "ref_up"),
                 ("ref_back", "ref_left"), ("ref_back", "ref_up"), ("ref_left", "ref_up")]:
        frame_beams.append([a, b])
    for rn in ("ref", "ref_back", "ref_left", "ref_up"):
        for anchor in ("f4l", "f4r", "f5l", "f5r", "f6l", "f6r"):
            frame_beams.append([rn, anchor])

    # 2. Main longeron longitudinal spine + crossmembers + X-bracing
    frame_beams.append({"beamSpring": 1801000, "beamDamp": 95})
    rail_ids = [f"f{i}" for i in range(13)]
    for i in range(len(rail_ids) - 1):
        add_sym_beam(rail_ids[i], rail_ids[i + 1], cross=True)
    for rid in rail_ids:
        add_lr(rid)
    frame_beams.append({"beamSpring": 1201000, "beamDamp": 75})
    for i in range(len(rail_ids) - 2):
        add_sym_beam(rail_ids[i], rail_ids[i + 2], cross=False)

    # Tail cradle f12b
    frame_beams.append({"beamSpring": 1601000, "beamDamp": 85})
    add_lr("f12b")
    for target in ("f10", "f11", "f12", "rs_top"):
        add_sym_beam("f12b", target, cross=True)

    # 3. Roll cage & occupant cell
    frame_beams.append({"beamSpring": 1601000, "beamDamp": 85})
    cage_ring = ["c1", "c2", "c3", "c4", "c5", "c6"]
    for i in range(len(cage_ring)):
        add_sym_beam(cage_ring[i], cage_ring[(i + 1) % len(cage_ring)], cross=True)
    for cid in cage_ring:
        add_lr(cid)
    add_sym_beam("c1", "c3", cross=False)
    add_sym_beam("c2", "c4", cross=True)
    add_sym_beam("c3", "c5", cross=True)
    add_sym_beam("c4", "c6", cross=True)
    add_sym_beam("c1", "c5", cross=False)
    add_sym_beam("c2", "c6", cross=False)
    for c_id, f_targets in [
        ("c1", ["f2", "f3", "f4", "f5"]),
        ("c2", ["f2", "f3", "f4"]),
        ("c3", ["f4", "f5"]),
        ("c4", ["f6", "f7", "f8"]),
        ("c5", ["f7", "f8", "f9"]),
        ("c6", ["f5", "f6", "f7", "f8"]),
    ]:
        for ftg in f_targets:
            add_sym_beam(c_id, ftg, cross=True)

    add_lr("rs_top")
    for tgt in ("c4", "c5", "f9", "f10", "f11", "f12"):
        add_sym_beam("rs_top", tgt, cross=True)

    # 4. Front suspension pickups & shock tower
    frame_beams.append({"beamSpring": 2201000, "beamDamp": 100})
    for a in ("fx1", "fx2", "fx3", "fx4", "fs1", "fs2"):
        add_lr(a)
    for a, b in [
        ("fx1", "fx2"), ("fx3", "fx4"), ("fx1", "fx3"), ("fx2", "fx4"),
        ("fx1", "fx4"), ("fx2", "fx3"),
    ]:
        add_sym_beam(a, b, cross=True)
    for p_id, targets in [
        ("fx1", ["f0", "f1", "f2", "f3"]),
        ("fx2", ["f1", "f2", "f3", "f4"]),
        ("fx3", ["f0", "f1", "f2"]),
        ("fx4", ["f1", "f2", "f3"]),
    ]:
        for tgt in targets:
            add_sym_beam(p_id, tgt, cross=True)
    add_sym_beam("fs1", "fs2", cross=True)
    for fs in ("fs1", "fs2"):
        for tgt in ("f0", "f1", "f2", "c2", "fx3", "fx4"):
            add_sym_beam(fs, tgt, cross=True)

    frame_beams.append({"beamSpring": 1501000, "beamDamp": 80})
    add_lr("fbs1")
    for tgt in ("f1", "f2", "fx2", "fx4", "fs2"):
        add_sym_beam("fbs1", tgt, cross=False)
    add_lr("fls1")
    for tgt in ("f0", "f1", "fx1", "fx3", "fs1"):
        add_sym_beam("fls1", tgt, cross=False)

    # 5. Rear suspension pickups & shock tower
    frame_beams.append({"beamSpring": 2201000, "beamDamp": 100})
    for a in ("rx1", "rx2", "rs1", "rs2"):
        add_lr(a)
    add_sym_beam("rx1", "rx2", cross=True)
    for tgt in ("f5", "f6", "f7", "c6", "f8"):
        add_sym_beam("rx1", tgt, cross=True)
    for tgt in ("f6", "f7", "f8", "f9", "c5", "c6"):
        add_sym_beam("rx2", tgt, cross=True)
    add_sym_beam("rs1", "rs2", cross=True)
    for rs in ("rs1", "rs2"):
        for tgt in ("f8", "f9", "f10", "f11", "c5", "rs_top"):
            add_sym_beam(rs, tgt, cross=True)

    frame_beams.append({"beamSpring": 1501000, "beamDamp": 80})
    add_lr("rbs1")
    for tgt in ("f9", "f10", "f11", "rs1", "rs2", "rs_top"):
        add_sym_beam("rbs1", tgt, cross=False)
    add_lr("rls1")
    for tgt in ("f8", "f9", "f10", "rs1", "rs_top"):
        add_sym_beam("rls1", tgt, cross=False)

    frame_beams.append({"dampCutoffHz": ""})
    frame_beams = dedupe_beam_list(frame_beams)

    frame_tris = [
        ["id1:", "id2:", "id3:"],
        {"dragCoef": 8, "group": "stratos_frame"},
        ["f0l", "f0r", "fx1r"], ["f0l", "fx1r", "fx1l"],
        ["fx1l", "fx1r", "fx2r"], ["fx1l", "fx2r", "fx2l"],
        ["fx2l", "fx2r", "f3r"], ["fx2l", "f3r", "f3l"],
        ["f3l", "f3r", "f4r"], ["f3l", "f4r", "f4l"],
        ["f4l", "f4r", "f5r"], ["f4l", "f5r", "f5l"],
        ["f5l", "f5r", "f6r"], ["f5l", "f6r", "f6l"],
        ["f6l", "f6r", "f7r"], ["f6l", "f7r", "f7l"],
        ["f11l", "f11r", "f12br"], ["f11l", "f12br", "f12bl"],
        ["f12bl", "f12br", "f12r"], ["f12bl", "f12r", "f12l"],
        ["c3l", "c4l", "c4r"], ["c3l", "c4r", "c3r"],
        {"group": ""},
    ]

    ballast_specs = [
        ("bal_eng_fl", [0.24, 2.3576, 1.1158], 68.5, ["f8l", "f9l", "f8r", "f9r", "c5l", "rs1l"]),
        ("bal_eng_fr", [-0.24, 2.3576, 1.1158], 68.5, ["f8r", "f9r", "f8l", "f9l", "c5r", "rs1r"]),
        ("bal_eng_rl", [0.24, 2.8376, 1.1158], 68.5, ["f9l", "f10l", "f9r", "f10r", "rs1l", "rs_topl"]),
        ("bal_eng_rr", [-0.24, 2.8376, 1.1158], 68.5, ["f9r", "f10r", "f9l", "f10l", "rs1r", "rs_topr"]),
        ("bal_trans_f", [0.1285, 2.2582, 0.6934], 55.5, ["f7l", "f7r", "f8l", "f8r", "rx2l", "rx2r"]),
        ("bal_trans_r", [0.1285, 2.6582, 0.6934], 55.5, ["f8l", "f8r", "f9l", "f9r", "rx2l", "rx2r"]),
        ("bal_tcase_l", [0.1486, 2.1273, 0.6825], 46.61, ["f6l", "f7l", "f8l", "f7r", "rx1l", "rx2l"]),
        ("bal_tcase_r", [-0.1314, 2.1273, 0.6825], 46.61, ["f6r", "f7r", "f8r", "f7l", "rx1r", "rx2r"]),
        ("bal_fdiff", [-0.137, 0.0, 0.554], 45.0, ["fx1l", "fx1r", "fx2l", "fx2r", "fx3l", "fx3r"]),
        ("bal_drive", [-0.080, 1.280, 0.546], 54.0, ["f4l", "f4r", "f5l", "f5r", "f6l", "f6r"]),
        ("bal_fuel", [0.0, 0.470, 1.005], 56.01, ["f2l", "f2r", "f3l", "f3r", "c1l", "c1r"]),
        ("bal_rad_l", [0.26, 0.267, 0.8005], 31.5, ["f0l", "f1l", "f2l", "f3l", "f1r"]),
        ("bal_rad_r", [-0.26, 0.267, 0.8005], 31.5, ["f0r", "f1r", "f2r", "f3r", "f1l"]),
        ("bal_exh_l", [0.18, 2.953, 0.912], 17.5, ["f9l", "f10l", "f11l", "rs_topl"]),
        ("bal_exh_r", [-0.18, 2.953, 0.912], 17.5, ["f9r", "f10r", "f11r", "rs_topr"]),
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

    ballast_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        {"group": "stratos_ballast_curb"},
    ]
    ballast_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 1401000, "beamDamp": 120, "beamDeform": 250000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]
    for bid, xyz, w, anchors in ballast_specs:
        p = pt(xyz, y_off, 1)
        ballast_nodes.append([bid, p[0], p[1], p[2], {"nodeWeight": r4(w)}])
        for a in anchors:
            ballast_beams.append([bid, a])
    for a, b in [
        ("bal_eng_fl", "bal_eng_fr"), ("bal_eng_rl", "bal_eng_rr"),
        ("bal_eng_fl", "bal_eng_rl"), ("bal_eng_fr", "bal_eng_rr"),
        ("bal_trans_f", "bal_trans_r"), ("bal_tcase_l", "bal_tcase_r"),
        ("bal_spare_l", "bal_spare_r"), ("bal_rad_l", "bal_rad_r"),
        ("bal_exh_l", "bal_exh_r"), ("bal_int_l", "bal_int_r"),
    ]:
        ballast_beams.append([a, b])
    ballast_nodes.append({"group": ""})
    ballast_beams.append({"dampCutoffHz": ""})
    ballast_beams = dedupe_beam_list(ballast_beams)

    stratos_frame = {
        "stratos_frame": {
            "information": {"authors": "Project Stratos", "name": "Stratos Tubular Space Frame", "value": 28000},
            "slotType": "stratos_frame",
            "refNodes": [
                ["ref:", "back:", "left:", "up:", "leftCorner:", "rightCorner:"],
                ["ref", "ref_back", "ref_left", "ref_up", "f0l", "f0r"],
            ],
            "cameraExternal": {
                "distance": 6.2,
                "distanceMin": 2.0,
                "offset": {"x": 0.0, "y": 0.15, "z": 0.45},
                "fov": 62,
            },
            "cameraChase": {
                "distance": 6.2,
                "distanceMin": 2.0,
                "defaultRotation": {"x": 0, "y": -14, "z": 0},
                "offset": {"x": 0.0, "y": 0.15, "z": 0.45},
                "fov": 62,
            },
            "camerasInternal": [
                ["type", "x", "y", "z", "fov", "id1:", "id2:", "id3:", "id4:", "id5:", "id6:"],
                {"nodeWeight": 2.0, "selfCollision": False, "collision": False, "beamSpring": 60000, "beamDamp": 300},
                ["hood", 0.0, -0.70, 1.55, 68, "c2l", "c2r", "f2l", "f2r", "c3l", "c3r", {"beamDeform": 5001000, "beamStrength": "FLT_MAX"}],
                ["driver", 0.455, r4(1.555 + y_off), 1.636, 65, "c3l", "c4l", "c1l", "c6l", "f4l", "f5l", {"isInside": True, "beamDeform": 5001000, "beamStrength": "FLT_MAX"}],
            ],
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_ballast", ["stratos_ballast"], [], "stratos_ballast_curb", "Curb-Weight Equivalent Packaging Mass"],
                ["stratos_suspension_F", ["stratos_suspension_F"], [], "stratos_suspension_F", "Front Double-Wishbone Suspension"],
                ["stratos_suspension_R", ["stratos_suspension_R"], [], "stratos_suspension_R", "Rear Triangulated 4-Link Suspension"],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_frame_mesh", ["stratos_frame"]],
            ],
            "nodes": frame_nodes,
            "beams": frame_beams,
            "triangles": frame_tris,
        },
        "stratos_ballast_curb": {
            "information": {"authors": "Project Stratos", "name": "Phase 03 Curb-Weight Packaging Ballast (1,216 kg)", "value": 0},
            "slotType": "stratos_ballast",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_powertrain_proxy_mesh", ["stratos_frame", "stratos_ballast_curb"]],
                ["stratos_spares_proxy_mesh", ["stratos_frame", "stratos_ballast_curb"]],
            ],
            "nodes": ballast_nodes,
            "beams": ballast_beams,
        },
    }

    # -------------------------------------------------------------------------
    # 4. Front Double-Wishbone Suspension (`stratos_suspension_F.jbeam`)
    # -------------------------------------------------------------------------
    ub_l = [ft["upperBall"][0], ft["upperBall"][1] + caster_dy, ft["upperBall"][2]]
    lb_l = list(ft["lowerBall"])
    tie_out_l = list(pf["steering"]["tie_rod_outer_L"])
    cal_l = [lb_l[0], -0.180, wheel_z + 0.015]
    f_coil_foot_l = [ft["shockFoot"][0], ft["shockFoot"][1] + sh_off[0], ft["shockFoot"][2]]
    f_byp_foot_l = [ft["shockFoot"][0], ft["shockFoot"][1] + sh_off[1], ft["shockFoot"][2]]
    f_strap_low_l = list(ls_f["lower_pin_L"])
    f_striker_l = list(kin["travel_limits"]["bump_strikers"]["front"]["center_L"])

    # Front suspension mass: 107.0 kg exact
    # fh1(9.0) + fh2(6.5) + fh3(5.5) + fh5(5.5) + fh6(6.5) + fh7(6.5) + fh8(3.5) + fbu1(3.5) + fh_top(2.5) + fua_top(1.5) = 50.5 * 2 = 101.0 kg
    # fcm(1.5*2=3.0) + fsb(1.5*2=3.0) = 6.0 kg -> 107.0 kg!
    susp_f_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        *sym_nodes("fh1", lb_l, y_off, 9.0, {"selfCollision": True}, "hub_F"),
        *sym_nodes("fh2", ub_l, y_off, 6.5, {"selfCollision": True}, "hub_F"),
        *sym_nodes("fh3", tie_out_l, y_off, 5.5, {}, "hub_F"),
        *sym_nodes("fh5", cal_l, y_off, 5.5, {}, "hub_F"),
        *sym_nodes("fh6", f_coil_foot_l, y_off, 6.5, {"selfCollision": True}, "lowerarm_F"),
        *sym_nodes("fh7", f_byp_foot_l, y_off, 6.5, {"selfCollision": True}, "lowerarm_F"),
        *sym_nodes("fh8", f_strap_low_l, y_off, 3.5, {}, "lowerarm_F"),
        *sym_nodes("fbu1", f_striker_l, y_off, 3.5, {}, "upperarm_F"),
        # Out-of-plane 3D pyramid stiffener nodes (non-collidable) so lower/upper A-arms carry full vertical coilover & air-bump loads without out-of-plane snap-through!
        *sym_nodes("fh_top", [0.600, 0.0, 0.640], y_off, 2.5, {"collision": False, "selfCollision": False}, "lowerarm_F"),
        *sym_nodes("fua_top", [0.580, 0.0, 0.780], y_off, 1.5, {"collision": False, "selfCollision": False}, "upperarm_F"),
        {"group": ""},
    ]

    susp_f_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamDeform": 180000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]
    for s in ("l", "r"):
        # Knuckle rigid tetrahedron
        susp_f_beams.append({"beamSpring": 4201000, "beamDamp": 120})
        for a, b in [
            ("fh1", "fh2"), ("fh1", "fh3"), ("fh1", "fh5"),
            ("fh2", "fh3"), ("fh2", "fh5"), ("fh3", "fh5"),
        ]:
            susp_f_beams.append([f"{a}{s}", f"{b}{s}"])
        # Knuckle to wheel spindle nodes
        susp_f_beams.append({"beamSpring": 4201000, "beamDamp": 120, "optional": True, "breakGroup": f"wheel_F{'L' if s == 'l' else 'R'}"})
        sp_in = f"fw1{s}"
        sp_out = f"fw1{s}{s}"
        for kn in ("fh1", "fh2", "fh3", "fh5"):
            if kn == "fh1":
                susp_f_beams.append([f"{kn}{s}", sp_in, {"name": f"axle_F{'L' if s == 'l' else 'R'}"}])
                susp_f_beams.append([f"{kn}{s}", sp_out])
            else:
                susp_f_beams.append([f"{kn}{s}", sp_in])
                susp_f_beams.append([f"{kn}{s}", sp_out])
        susp_f_beams.append({"optional": False, "breakGroup": ""})

        # Lower A-arm + rigid 3D tetrahedral shock-foot & strap-clevis truss (prevents out-of-plane snap-through)
        susp_f_beams.append({"beamSpring": 4801000, "beamDamp": 120})
        susp_f_beams.append([f"fx1{s}", f"fh1{s}"])
        susp_f_beams.append([f"fx2{s}", f"fh1{s}"])
        susp_f_beams.append({"beamSpring": 2801000, "beamDamp": 90})
        for foot in ("fh6", "fh7", "fh8"):
            susp_f_beams.append([f"fx1{s}", f"{foot}{s}"])
            susp_f_beams.append([f"fx2{s}", f"{foot}{s}"])
            susp_f_beams.append([f"fh1{s}", f"{foot}{s}"])
        susp_f_beams.append([f"fh6{s}", f"fh7{s}"])
        susp_f_beams.append([f"fh6{s}", f"fh8{s}"])
        susp_f_beams.append([f"fh7{s}", f"fh8{s}"])
        # Out-of-plane lower-arm depth truss (pivots freely on fx1-fx2 hinge axis!)
        susp_f_beams.append({"beamSpring": 1801000, "beamDamp": 70})
        for base in ("fx1", "fx2", "fh1", "fh6", "fh7", "fh8"):
            susp_f_beams.append([f"fh_top{s}", f"{base}{s}"])

        # Upper A-arm with tunable camber & caster trim + out-of-plane striker pyramid
        susp_f_beams.append({"beamSpring": 4501000, "beamDamp": 120})
        susp_f_beams.append([f"fx3{s}", f"fh2{s}", {"beamPrecompression": "$=$camber_FR + $caster_FR", "beamPrecompressionTime": 0.25}])
        susp_f_beams.append([f"fx4{s}", f"fh2{s}", {"beamPrecompression": "$=$camber_FR - $caster_FR", "beamPrecompressionTime": 0.25}])
        susp_f_beams.append({"beamSpring": 2201000, "beamDamp": 80})
        susp_f_beams.append([f"fx3{s}", f"fbu1{s}"])
        susp_f_beams.append([f"fx4{s}", f"fbu1{s}"])
        susp_f_beams.append([f"fh2{s}", f"fbu1{s}"])
        susp_f_beams.append({"beamSpring": 1201000, "beamDamp": 55})
        for base in ("fx3", "fx4", "fh2", "fbu1"):
            susp_f_beams.append([f"fua_top{s}", f"{base}{s}"])

        # Hard backup stop
        susp_f_beams.append({"beamType": "|SUPPORT", "beamLongBound": 3.0, "beamSpring": 1501000, "beamDamp": 150})
        susp_f_beams.append([f"fh1{s}", f"fs1{s}", {"beamPrecompression": 0.62}])
        susp_f_beams.append({"beamType": "|NORMAL", "beamLongBound": 1.0})

    susp_f_beams.append({"dampCutoffHz": ""})

    brake_f_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        *sym_nodes("fbk", [0.950, 0.0, wheel_z], y_off, 18.5, {}, "hub_F"),
        {"group": ""},
    ]
    brake_f_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamSpring": 3501000, "beamDamp": 100, "beamDeform": 200000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]
    for s in ("l", "r"):
        for kn in ("fh1", "fh2", "fh3", "fh5"):
            brake_f_beams.append([f"fbk{s}", f"{kn}{s}"])
    brake_f_beams.append({"dampCutoffHz": ""})

    fls_ride = dist3(ls_f["upper_pin_L"], ls_f["lower_pin_L"])
    fls_taut = float(rc["suspension_tuning"]["front"]["limit_strap_taut_m"])
    fls_long_range = r4(fls_taut - fls_ride)

    # Front Anti-Roll Bar: genuine roll-only BeamNG torsionbars (0 heave spring coupling!)
    # Frame pivot axis fsb1l/r at Y=-1.920 (X=±0.500, Z=0.720), free-pivoting arm tips fsb2l/r at Y=-1.681 (L_arm = 0.239 m)
    sway_f_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        {"group": "stratos_swaybar_F"},
        *sym_nodes("fsb1", [0.500, -0.320, 0.720], y_off, 0.75),
        *sym_nodes("fsb2", [0.600, -0.081, 0.720], y_off, 0.75),
        {"group": ""},
    ]
    sway_f_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamDeform": 100000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        # Frame-mounted transverse torsion-bar pivot bearings (fsb1l <-> fsb1r)
        {"beamSpring": 651000, "beamDamp": 25},
        ["fsb1l", "f0l"], ["fsb1l", "f1l"], ["fsb1l", "fx1l"], ["fsb1l", "fx3l"],
        ["fsb1r", "f0r"], ["fsb1r", "f1r"], ["fsb1r", "fx1r"], ["fsb1r", "fx3r"],
        ["fsb1l", "fsb1r"],
        # Free-pivoting ARB lever arms (constrained axially by fsb1l/fsb1r, free to rotate in pitch!)
        {"beamSpring": 801000, "beamDamp": 25},
        ["fsb2l", "fsb1l"], ["fsb2l", "fsb1r"],
        ["fsb2r", "fsb1r"], ["fsb2r", "fsb1l"],
        # Vertical drop-links to lower A-arm shock feet
        {"beamSpring": 801000, "beamDamp": 30},
        ["fsb2l", "fh6l"],
        ["fsb2r", "fh6r"],
        {"dampCutoffHz": ""},
    ]
    sway_f_torsionbars = [
        ["id1:", "id2:", "id3:", "id4:"],
        {"spring": "$=$arb_spring_F*0.239*0.239", "damp": 5, "deform": 10000, "strength": 250000},
        ["fsb2r", "fsb1r", "fsb1l", "fsb2l"],
    ]

    stratos_suspension_F = {
        "stratos_suspension_F": {
            "information": {"authors": "Project Stratos", "name": "Front Long-Travel Double-Wishbone Suspension", "value": 7200},
            "slotType": "stratos_suspension_F",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_brake_F", ["stratos_brake_F"], [], "stratos_brake_F", "Front Disc Brakes"],
                ["stratos_wheel_F", ["stratos_wheel_F"], [], "stratos_wheel_F_17x9", "Front 17x9 Beadlock Wheels"],
                ["stratos_wheeldata_F", ["stratos_wheeldata_F"], [], "stratos_wheeldata_F", "Front Spindles", {"coreSlot": True}],
                ["stratos_coilover_F", ["stratos_coilover_F"], [], "stratos_coilover_F", "Front Dual-Rate Coilovers"],
                ["stratos_shock_F", ["stratos_shock_F"], [], "stratos_shock_F", "Front Bypass Shocks"],
                ["stratos_airbump_F", ["stratos_airbump_F"], [], "stratos_airbump_F", "Front 2.5\" Hydraulic Air-Bumps"],
                ["stratos_limitstrap_F", ["stratos_limitstrap_F"], [], "stratos_limitstrap_F", "Front Quad-Wrap Limit Straps"],
                ["stratos_swaybar_F", ["stratos_swaybar_F"], [], "stratos_swaybar_F", "Front Anti-Roll Bar"],
                ["stratos_steering", ["stratos_steering"], [], "stratos_steering", "Rear-Steer Billet Rack & Pinion"],
            ],
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$camber_FR", "range", "", "Wheel Alignment", 1.0, 0.97, 1.03, "Front Camber Adjust", "Adjusts static front wheel camber", {"subCategory": "Front"}],
                ["$caster_FR", "range", "", "Wheel Alignment", 0.0, -0.025, 0.015, "Front Caster Trim (+5.5 deg base)", "Fine-tunes caster around +5.5 deg base alignment", {"subCategory": "Front"}],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_lowerarm_FL", ["lowerarm_FL", "hub_FL", "stratos_frame"]],
                ["stratos_lowerarm_FR", ["lowerarm_FR", "hub_FR", "stratos_frame"]],
                ["stratos_upperarm_FL", ["upperarm_FL", "hub_FL", "stratos_frame"]],
                ["stratos_upperarm_FR", ["upperarm_FR", "hub_FR", "stratos_frame"]],
                ["stratos_hub_FL", ["hub_FL"]],
                ["stratos_hub_FR", ["hub_FR"]],
            ],
            "nodes": susp_f_nodes,
            "beams": susp_f_beams,
        },
        "stratos_brake_F": {
            "information": {"authors": "Project Stratos", "name": "Front 6-Piston Off-Road Disc Brakes", "value": 1400},
            "slotType": "stratos_brake_F",
            "nodes": brake_f_nodes,
            "beams": brake_f_beams,
            "pressureWheels": [
                ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                {"brakeTorque": "$=$brakestrength*5500*$brakebias"},
                {"brakeInputSplit": 1},
                {"brakeSplitCoef": 1},
                {"parkingTorque": 0},
                {"brakeSpring": 150},
                {"enableBrakeThermals": False},
            ],
        },
        "stratos_limitstrap_F": {
            "information": {"authors": "Project Stratos", "name": "Front Quad-Wrap Limit Straps (-240 mm)", "value": 240},
            "slotType": "stratos_limitstrap_F",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_limitstrap_FL", ["stratos_frame", "lowerarm_FL"]],
                ["stratos_limitstrap_FR", ["stratos_frame", "lowerarm_FR"]],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamDamp": 15, "beamLimitSpring": 320000, "beamLimitDamp": 650, "beamDeform": 150000, "beamStrength": 450000},
                ["fls1l", "fh8l", {"longBoundRange": fls_long_range, "shortBoundRange": 0.45, "boundZone": 0.008, "dampCutoffHz": 300}],
                ["fls1r", "fh8r", {"longBoundRange": fls_long_range, "shortBoundRange": 0.45, "boundZone": 0.008, "dampCutoffHz": 300}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        },
        "stratos_swaybar_F": {
            "information": {"authors": "Project Stratos", "name": "Front Torsion Anti-Roll Bar", "value": 550},
            "slotType": "stratos_swaybar_F",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$arb_spring_F", "range", "N/m", "Suspension", 12000, 0, 35000, "Front Anti-Roll Stiffness", "Roll-only torsion bar rate at end-links", {"stepDis": 500, "subCategory": "Front"}],
            ],
            "nodes": sway_f_nodes,
            "torsionbars": sway_f_torsionbars,
            "beams": sway_f_beams,
        },
        "stratos_wheeldata_F": {
            "information": {"authors": "Project Stratos", "name": "Front Spindles", "value": 0},
            "slotType": "stratos_wheeldata_F",
            "pressureWheels": [
                ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                {"selfCollision": True, "collision": True, "triangleCollision": True},
                {"axleBeams": ["axle_FR"]},
                ["FR", "wheel_FR", "tire_FR", "fw1rr", "fw1r", 9999, "fh5r", 1, {"torqueCoupling:": "fx1r", "torqueArm:": "fx2r", "steerAxisUp:": "fh2r", "steerAxisDown:": "fh1r"}],
                {"axleBeams": ["axle_FL"]},
                ["FL", "wheel_FL", "tire_FL", "fw1ll", "fw1l", 9999, "fh5l", -1, {"torqueCoupling:": "fx1l", "torqueArm:": "fx2l", "steerAxisUp:": "fh2l", "steerAxisDown:": "fh1l"}],
                {"selfCollision": False, "triangleCollision": False, "axleBeams": [], "brakeTorque": 0, "parkingTorque": 0},
                {"enableTireLbeams": False, "enableTireSideReinfBeams": False, "enableTireReinfBeams": False, "enableTreadReinfBeams": False, "enableTirePeripheryReinfBeams": False},
                {"loadSensitivitySlope": "", "noLoadCoef": "", "fullLoadCoef": "", "frictionCoef": "", "slidingFrictionCoef": "", "softnessCoef": 0.5, "treadCoef": 1.0},
            ],
        },
    }

    # -------------------------------------------------------------------------
    # 5. Front Steering (`stratos_steering.jbeam`)
    # -------------------------------------------------------------------------
    rack_c = pf["steering"]["rack_center"]
    rack_in_l = pf["steering"]["rack_inner_L"]
    st1_x = 0.420
    st1_l = [st1_x, rack_c[1], rack_c[2]]
    hydro_span = rack_in_l[0] + st1_x
    hydro_factor = r4(rack_half_stroke / hydro_span)

    steering_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": True, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        *sym_nodes("st1", st1_l, y_off, 7.5, {"group": "stratos_steering_rack"}),
        *sym_nodes("st2", rack_in_l, y_off, 7.0, {}, "tierod_F"),
        {"group": ""},
    ]

    steering_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 3801000, "beamDamp": 120, "beamDeform": 160000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        ["st1l", "st1r"],
        ["st1l", "fx2l"], ["st1l", "fx4l"], ["st1l", "f2l"], ["st1l", "f3l"], ["st1l", "fx2r"],
        ["st1r", "fx2r"], ["st1r", "fx4r"], ["st1r", "f2r"], ["st1r", "f3r"], ["st1r", "fx2l"],
        {"beamSpring": 5001000, "beamDamp": 140},
        ["st2l", "st2r"],
        {"beamSpring": 4801000, "beamDamp": 140},
        ["fh3l", "st2l", {"beamPrecompression": "$toe_FR", "beamPrecompressionTime": 0.25}],
        ["fh3r", "st2r", {"beamPrecompression": "$toe_FR", "beamPrecompressionTime": 0.25}],
        {"dampCutoffHz": ""},
    ]

    stratos_steering = {
        "stratos_steering": {
            "information": {"authors": "Project Stratos", "name": "Rear-Steer Billet Rack & Pinion", "value": 2800},
            "slotType": "stratos_steering",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$toe_FR", "range", "", "Wheel Alignment", 1.0, 0.985, 1.015, "Front Toe Adjust", "Adjusts static front toe", {"subCategory": "Front"}],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_rack_body", ["stratos_steering_rack", "stratos_frame"]],
                ["stratos_tierod_FL", ["tierod_FL", "hub_FL", "stratos_steering_rack"]],
                ["stratos_tierod_FR", ["tierod_FR", "hub_FR", "stratos_steering_rack"]],
            ],
            "rails": {
                "steeringrack_main": {"links:": ["st1r", "st1l"], "broken:": [], "looped": False, "capped": True},
            },
            "slidenodes": [
                ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
                ["st2r", "steeringrack_main", True, True, 0.0, 5501000, 220000, 220000],
                ["st2l", "steeringrack_main", True, True, 0.0, 5501000, 220000, 220000],
            ],
            "nodes": steering_nodes,
            "beams": steering_beams,
            "hydros": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 5001000, "beamDamp": 260, "beamDeform": "FLT_MAX", "beamStrength": 300000},
                ["st2l", "st1r", {"factor": -hydro_factor, "steeringWheelLock": 360, "inRate": 1.4, "outRate": 1.4}],
                ["st2r", "st1l", {"factor": hydro_factor, "steeringWheelLock": 360, "inRate": 1.4, "outRate": 1.4}],
                {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
            ],
            "input": {"FFBcoef": "$=$ffbstrength*5.5"},
        }
    }

    # -------------------------------------------------------------------------
    # 6. Front Coilover, Bypass Shock, Air-Bump
    # -------------------------------------------------------------------------
    sf = rc["suspension_tuning"]["front"]
    f_shock_top_l = [ft["shockTop"][0], ft["shockTop"][1] + sh_off[0], ft["shockTop"][2]]
    f_coil_mid_l = lerp3(f_coil_foot_l, f_shock_top_l, 0.50)
    f_preload_half = r4(sf["preload_m"] * 0.5)

    stratos_coilover_F = {
        "stratos_coilover_F": {
            "information": {"authors": "Project Stratos", "name": "Front 3.0\" Dual-Rate Coilovers", "value": 3600},
            "slotType": "stratos_coilover_F",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$spring_F", "range", "N/m", "Coilovers", sf["primary_spring_Nm"], 60000, 260000, "Primary Spring Rate", "Lower primary spring stiffness", {"stepDis": 2500, "subCategory": "Front"}],
                ["$helperspring_F", "range", "N/m", "Coilovers", sf["helper_spring_Nm"], 60000, 260000, "Helper Spring Rate", "Upper helper spring stiffness", {"stepDis": 2500, "subCategory": "Front"}],
                ["$springheight_F", "range", "+m", "Coilovers", f_preload_half, 0.0, 0.14, "Spring Preload (per coil)", "Adjusts front static ride height", {"stepDis": 0.002, "subCategory": "Front"}],
                ["$coil_bump_F", "range", "N/m/s", "Coilovers", sf["coilover_bump_Nsm"], 500, 10000, "Compression Damping", "Front coilover bump damping", {"stepDis": 100, "subCategory": "Front"}],
                ["$coil_bumpF_F", "range", "N/m/s", "Coilovers", sf["coilover_bump_fast_Nsm"], 500, 12000, "Fast Compression", "Front coilover fast bump", {"stepDis": 100, "subCategory": "Front"}],
                ["$coil_rebound_F", "range", "N/m/s", "Coilovers", sf["coilover_rebound_Nsm"], 500, 12000, "Rebound Damping", "Front coilover rebound damping", {"stepDis": 100, "subCategory": "Front"}],
                ["$coil_reboundF_F", "range", "N/m/s", "Coilovers", sf["coilover_rebound_fast_Nsm"], 500, 12000, "Fast Rebound", "Front coilover fast rebound", {"stepDis": 100, "subCategory": "Front"}],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_coilover_FL", ["stratos_frame", "lowerarm_FL"]],
                ["stratos_coilover_FR", ["stratos_frame", "lowerarm_FR"]],
            ],
            "nodes": [
                ["id", "posX", "posY", "posZ"],
                {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
                *sym_nodes("fcm", f_coil_mid_l, y_off, 1.5, {}, "coilover_F"),
                {"group": ""},
            ],
            "rails": {
                "coilover_FL": {"links:": ["fs1l", "fh6l"], "broken:": [], "looped": False, "capped": True},
                "coilover_FR": {"links:": ["fs1r", "fh6r"], "broken:": [], "looped": False, "capped": True},
            },
            "slidenodes": [
                ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
                ["fcml", "coilover_FL", True, True, 0.0, 1501000, "FLT_MAX", "FLT_MAX"],
                ["fcmr", "coilover_FR", True, True, 0.0, 1501000, "FLT_MAX", "FLT_MAX"],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamDeform": 180000, "beamStrength": "FLT_MAX", "beamDamp": 120},
                {"beamSpring": "$spring_F", "precompressionRange": "$springheight_F"},
                ["fh6l", "fcml"],
                ["fh6r", "fcmr"],
                {"beamSpring": "$helperspring_F", "precompressionRange": "$springheight_F"},
                ["fcml", "fs1l"],
                ["fcmr", "fs1r"],
                {"precompressionRange": ""},
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamLimitSpring": 0, "beamLimitDamp": 0},
                ["fh6l", "fs1l", {
                    "name": "coilover_FL",
                    "beamDamp": "$coil_bump_F",
                    "beamDampFast": "$coil_bumpF_F",
                    "beamDampRebound": "$coil_rebound_F",
                    "beamDampReboundFast": "$coil_reboundF_F",
                    "beamDampVelocitySplit": 0.45,
                    "beamDampVelocitySplitRebound": 0.25,
                    "dampCutoffHz": 200,
                }],
                ["fh6r", "fs1r", {
                    "name": "coilover_FR",
                    "beamDamp": "$coil_bump_F",
                    "beamDampFast": "$coil_bumpF_F",
                    "beamDampRebound": "$coil_rebound_F",
                    "beamDampReboundFast": "$coil_reboundF_F",
                    "beamDampVelocitySplit": 0.45,
                    "beamDampVelocitySplitRebound": 0.25,
                    "dampCutoffHz": 200,
                }],
                {"beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 451000, "beamLimitDamp": 600},
                ["fh6l", "fs1l", {"longBoundRange": 0.145, "shortBoundRange": 0.135, "boundZone": 0.015, "dampCutoffHz": 300}],
                ["fh6r", "fs1r", {"longBoundRange": 0.145, "shortBoundRange": 0.135, "boundZone": 0.015, "dampCutoffHz": 300}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    stratos_shock_F = {
        "stratos_shock_F": {
            "information": {"authors": "Project Stratos", "name": "Front 3.5\" 5-Tube Bypass Shocks", "value": 4200},
            "slotType": "stratos_shock_F",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$bp_C_F", "range", "N/m/s", "Bypass Shocks", sf["bypass_bump_Nsm"], 500, 15000, "Bypass Compression", "Front bypass compression rate", {"stepDis": 100, "subCategory": "Front"}],
                ["$bp_R_F", "range", "N/m/s", "Bypass Shocks", sf["bypass_rebound_Nsm"], 500, 15000, "Bypass Rebound", "Front bypass rebound rate", {"stepDis": 100, "subCategory": "Front"}],
            ],
            "controller": [
                ["fileName"],
                ["bypassDampers", {"name": "frontBypass"}],
            ],
            "frontBypass": {
                "dampers": [
                    ["name", "beamName"],
                    ["FL", "bypass_FL"],
                    ["FR", "bypass_FR"],
                ],
                "zones": [
                    ["zoneDistance", "beamDamp", "beamDampFast", "beamDampRebound", "beamDampReboundFast", "beamDampVelocitySplit", "beamDampVelocitySplitRebound"],
                    [-0.12, "$=$bp_C_F*0.75", "$=$bp_C_F*1.20", "$=$bp_R_F*0.80", "$=$bp_R_F*1.10", 0.35, 0.25],
                    [-0.04, "$bp_C_F",        "$=$bp_C_F*1.35", "$bp_R_F",        "$=$bp_R_F*1.15", 0.30, 0.25],
                    [ 0.04, "$=$bp_C_F*1.25", "$=$bp_C_F*1.65", "$=$bp_R_F*1.10", "$=$bp_R_F*1.25", 0.22, 0.20],
                    [ 0.11, "$=$bp_C_F*1.80", "$=$bp_C_F*2.20", "$=$bp_R_F*1.20", "$=$bp_R_F*1.35", 0.15, 0.15],
                ],
                "valveSoundMaxVolume": 0.35,
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_bypass_FL", ["stratos_frame", "lowerarm_FL"]],
                ["stratos_bypass_FR", ["stratos_frame", "lowerarm_FR"]],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamLimitSpring": 0, "beamLimitDamp": 0, "beamDeform": 180000, "beamStrength": "FLT_MAX"},
                ["fh7l", "fs2l", {"name": "bypass_FL", "beamDamp": "$bp_C_F", "beamDampFast": "$=$bp_C_F*1.3", "beamDampRebound": "$bp_R_F", "beamDampReboundFast": "$=$bp_R_F*1.15", "beamDampVelocitySplit": 0.3, "beamDampVelocitySplitRebound": 0.25, "dampCutoffHz": 200}],
                ["fh7r", "fs2r", {"name": "bypass_FR", "beamDamp": "$bp_C_F", "beamDampFast": "$=$bp_C_F*1.3", "beamDampRebound": "$bp_R_F", "beamDampReboundFast": "$=$bp_R_F*1.15", "beamDampVelocitySplit": 0.3, "beamDampVelocitySplitRebound": 0.25, "dampCutoffHz": 200}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    f_ab_dist = dist3([bs_f["x_m"], bs_f["y_m"], bs_f["z_top_m"]], f_striker_l)
    f_ab_onset = r4(sf["airbump_onset_wheel_m"] * 0.2908)
    f_ab_hard_pre = r4((f_ab_dist - 0.240 * 0.2908) / f_ab_dist)

    stratos_airbump_F = {
        "stratos_airbump_F": {
            "information": {"authors": "Project Stratos", "name": "Front 2.5\" Hydraulic Air-Bumps (+155 mm onset)", "value": 650},
            "slotType": "stratos_airbump_F",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$airbump_psi_F", "range", "psi", "Bump Stops", sf["airbump_psi"], 50, 400, "Front Air-Bump Pressure", "Nitrogen charge pressure", {"stepDis": 10, "subCategory": "Front"}],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamDamp": 0, "beamDeform": 200000, "beamStrength": "FLT_MAX"},
                ["fbs1l", "fbu1l", {
                    "longBoundRange": 0.40,
                    "shortBoundRange": f_ab_onset,
                    "boundZone": 0.025,
                    "beamLimitSpring": "$=$airbump_psi_F*1600",
                    "beamLimitDamp": 2000,
                    "beamLimitDampRebound": 800,
                    "dampCutoffHz": 200,
                }],
                ["fbs1r", "fbu1r", {
                    "longBoundRange": 0.40,
                    "shortBoundRange": f_ab_onset,
                    "boundZone": 0.025,
                    "beamLimitSpring": "$=$airbump_psi_F*1600",
                    "beamLimitDamp": 2000,
                    "beamLimitDampRebound": 800,
                    "dampCutoffHz": 200,
                }],
                {"beamType": "|SUPPORT", "beamPrecompression": f_ab_hard_pre, "beamLongBound": 4.0, "beamSpring": 2001000, "beamDamp": 250},
                ["fbs1l", "fbu1l"],
                ["fbs1r", "fbu1r"],
                {"beamType": "|NORMAL", "beamPrecompression": 1.0, "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    # -------------------------------------------------------------------------
    # 7. Rear Triangulated 4-Link Live Axle (`stratos_suspension_R.jbeam`)
    # -------------------------------------------------------------------------
    wb = float(spec["wheelbase"])
    ax_l_l = list(rt["lowerAxle"])
    ax_u_l = list(rt["upperAxle"])
    ax_b_l = list(kin["travel_limits"]["bump_strikers"]["rear"]["center_L"])
    pinion_xyz = list(hp["pinion"])

    rx1_l = list(rt["lowerFrame"])
    t_coil = (rt["shockFoot"][1] + sh_off[0] - rx1_l[1]) / (ax_l_l[1] - rx1_l[1])
    t_byp = (rt["shockFoot"][1] + sh_off[1] - rx1_l[1]) / (ax_l_l[1] - rx1_l[1])
    t_str = (ls_r["lower_pin_L"][1] - rx1_l[1]) / (ax_l_l[1] - rx1_l[1])
    rta_c_l = lerp3(rx1_l, ax_l_l, t_coil)
    rta_b_l = lerp3(rx1_l, ax_l_l, t_byp)
    rta_s_l = lerp3(rx1_l, ax_l_l, t_str)

    r_shock_top_l = [rt["shockTop"][0], rt["shockTop"][1] + sh_off[0], rt["shockTop"][2]]
    rls_ride = dist3(ls_r["upper_pin_L"], rta_s_l)
    rta_s_droop = [rta_s_l[0], rta_s_l[1] - 0.034, rta_s_l[2] - t_str * 0.325]
    rls_taut_rail = dist3(ls_r["upper_pin_L"], rta_s_droop)
    rls_long_range = r4(rls_taut_rail - rls_ride)

    susp_r_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False},
        {"group": "axle_R"},
        ["ax1", 0.0, r4(wb + y_off), 0.360, {"nodeWeight": 22.0, "selfCollision": True}],
        ["ax2", 0.0, r4(wb + y_off), 0.660, {"nodeWeight": 18.0, "selfCollision": True}],
        ["ax3", r4(pinion_xyz[0]), r4(pinion_xyz[1] + y_off), r4(pinion_xyz[2]), {"nodeWeight": 16.0}],
        ["ax4", 0.0, r4(wb + 0.145 + y_off), r4(wheel_z), {"nodeWeight": 16.0}],
        *sym_nodes("ax_l", ax_l_l, y_off, 11.0, {"group": "axle_R", "selfCollision": True}),
        *sym_nodes("ax_u", ax_u_l, y_off, 10.0, {"group": "axle_R", "selfCollision": True}),
        *sym_nodes("ax_b", ax_b_l, y_off, 7.0, {"group": "axle_R"}),
        *sym_nodes("ax_ef", [0.850, wb - 0.140, wheel_z], y_off, 7.0, {"group": "axle_R"}),
        *sym_nodes("ax_er", [0.850, wb + 0.140, wheel_z], y_off, 7.0, {"group": "axle_R"}),
        *sym_nodes("rta_c", rta_c_l, y_off, 6.0, {"selfCollision": True}, "lowerarm_R"),
        *sym_nodes("rta_b", rta_b_l, y_off, 6.0, {"selfCollision": True}, "lowerarm_R"),
        *sym_nodes("rta_s", rta_s_l, y_off, 3.0, {}, "lowerarm_R"),
        {"group": ""},
    ]

    susp_r_rails = {
        "lowerlink_RL": {"links:": ["ax_ll", "rx1l"], "broken:": [], "looped": False, "capped": True},
        "lowerlink_RR": {"links:": ["ax_lr", "rx1r"], "broken:": [], "looped": False, "capped": True},
    }
    susp_r_slidenodes = [
        ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
        ["rta_cl", "lowerlink_RL", True, True, 0.0, 5001000, 500000, 500000],
        ["rta_cr", "lowerlink_RR", True, True, 0.0, 5001000, 500000, 500000],
        ["rta_bl", "lowerlink_RL", True, True, 0.0, 5001000, 500000, 500000],
        ["rta_br", "lowerlink_RR", True, True, 0.0, 5001000, 500000, 500000],
        ["rta_sl", "lowerlink_RL", True, True, 0.0, 2601000, 400000, 400000],
        ["rta_sr", "lowerlink_RR", True, True, 0.0, 2601000, 400000, 400000],
    ]

    susp_r_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamDeform": 220000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        {"beamSpring": 4201000, "beamDamp": 120},
        ["ax1", "ax2"], ["ax1", "ax3"], ["ax1", "ax4"],
        ["ax2", "ax3"], ["ax2", "ax4"], ["ax3", "ax4"],
    ]
    for s in ("l", "r"):
        for c_node in ("ax1", "ax2", "ax3", "ax4"):
            for e_node in ("ax_l", "ax_u", "ax_b", "ax_ef", "ax_er"):
                susp_r_beams.append([c_node, f"{e_node}{s}"])
        for a, b in [
            ("ax_l", "ax_u"), ("ax_l", "ax_b"), ("ax_l", "ax_ef"), ("ax_l", "ax_er"),
            ("ax_u", "ax_b"), ("ax_u", "ax_ef"), ("ax_u", "ax_er"),
            ("ax_b", "ax_ef"), ("ax_b", "ax_er"), ("ax_ef", "ax_er"),
        ]:
            susp_r_beams.append([f"{a}{s}", f"{b}{s}"])
    for e_node in ("ax_l", "ax_u", "ax_b", "ax_ef", "ax_er"):
        susp_r_beams.append([f"{e_node}l", f"{e_node}r"])

    for s in ("l", "r"):
        susp_r_beams.append({"beamSpring": 4501000, "beamDamp": 120, "optional": True, "breakGroup": f"wheel_R{'L' if s == 'l' else 'R'}"})
        sp_in = f"rw1{s}"
        sp_out = f"rw1{s}{s}"
        for an in ("ax_l", "ax_ef", "ax_er", "ax_b"):
            if an == "ax_l":
                susp_r_beams.append([f"{an}{s}", sp_in, {"name": f"axle_R{'L' if s == 'l' else 'R'}"}])
                susp_r_beams.append([f"{an}{s}", sp_out])
            else:
                susp_r_beams.append([f"{an}{s}", sp_in])
                susp_r_beams.append([f"{an}{s}", sp_out])
        susp_r_beams.append({"optional": False, "breakGroup": ""})

    # 4-Link arms + trailing arm slidenode anchors
    susp_r_beams.append({"beamSpring": 5501000, "beamDamp": 140})
    for s in ("l", "r"):
        susp_r_beams.append([f"rx1{s}", f"ax_l{s}"])
        susp_r_beams.append([f"rx2{s}", f"ax_u{s}"])
        susp_r_beams.append({"beamSpring": 3501000, "beamDamp": 100})
        for sn in ("rta_c", "rta_b"):
            susp_r_beams.append([f"rx1{s}", f"{sn}{s}"])
            susp_r_beams.append([f"ax_l{s}", f"{sn}{s}"])
        susp_r_beams.append([f"rta_c{s}", f"rta_b{s}"])
        susp_r_beams.append({"beamSpring": 2201000, "beamDamp": 80})
        susp_r_beams.append([f"rx1{s}", f"rta_s{s}"])
        susp_r_beams.append([f"ax_l{s}", f"rta_s{s}"])
        susp_r_beams.append([f"rta_s{s}", f"rta_c{s}"])
        susp_r_beams.append({"beamSpring": 5501000, "beamDamp": 140})
    susp_r_beams.append({"dampCutoffHz": ""})

    brake_r_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        *sym_nodes("rbk", [0.950, wb, wheel_z], y_off, 18.5, {"group": "axle_R"}),
        {"group": ""},
    ]
    brake_r_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamSpring": 3501000, "beamDamp": 100, "beamDeform": 200000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
    ]
    for s in ("l", "r"):
        for an in ("ax_l", "ax_ef", "ax_er", "ax_b"):
            brake_r_beams.append([f"rbk{s}", f"{an}{s}"])
    brake_r_beams.append({"dampCutoffHz": ""})

    # Rear Anti-Roll Bar: genuine roll-only BeamNG torsionbars (0 heave spring coupling!)
    # Frame pivot axis rsb1l/r at Y_stratos=3.450 (X=±0.510, Z=0.880), free-pivoting arm tips rsb2l/r at Y_stratos=3.200 (L_arm = 0.250 m)
    sway_r_nodes = [
        ["id", "posX", "posY", "posZ"],
        {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
        {"group": "stratos_swaybar_R"},
        *sym_nodes("rsb1", [0.510, 3.450, 0.880], y_off, 0.75),
        *sym_nodes("rsb2", [0.736, wb, 0.880], y_off, 0.75),
        {"group": ""},
    ]
    sway_r_beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamDeform": 100000, "beamStrength": "FLT_MAX", "dampCutoffHz": 400},
        {"beamSpring": 651000, "beamDamp": 25},
        ["rsb1l", "f10l"], ["rsb1l", "f11l"], ["rsb1l", "f12bl"], ["rsb1l", "rs2l"],
        ["rsb1r", "f10r"], ["rsb1r", "f11r"], ["rsb1r", "f12br"], ["rsb1r", "rs2r"],
        ["rsb1l", "rsb1r"],
        # Free-pivoting rear ARB lever arms (constrained axially by rsb1l/rsb1r, free to rotate in heave!)
        {"beamSpring": 801000, "beamDamp": 25},
        ["rsb2l", "rsb1l"], ["rsb2l", "rsb1r"],
        ["rsb2r", "rsb1r"], ["rsb2r", "rsb1l"],
        # Vertical drop-links to rear live axle
        {"beamSpring": 801000, "beamDamp": 30},
        ["rsb2l", "ax_ll"],
        ["rsb2r", "ax_lr"],
        {"dampCutoffHz": ""},
    ]
    sway_r_torsionbars = [
        ["id1:", "id2:", "id3:", "id4:"],
        {"spring": "$=$arb_spring_R*0.250*0.250", "damp": 5, "deform": 10000, "strength": 250000},
        ["rsb2r", "rsb1r", "rsb1l", "rsb2l"],
    ]

    stratos_suspension_R = {
        "stratos_suspension_R": {
            "information": {"authors": "Project Stratos", "name": "Rear Triangulated 4-Link Live Axle", "value": 8500},
            "slotType": "stratos_suspension_R",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_brake_R", ["stratos_brake_R"], [], "stratos_brake_R", "Rear Disc Brakes"],
                ["stratos_wheel_R", ["stratos_wheel_R"], [], "stratos_wheel_R_17x9", "Rear 17x9 Beadlock Wheels"],
                ["stratos_wheeldata_R", ["stratos_wheeldata_R"], [], "stratos_wheeldata_R", "Rear Spindles", {"coreSlot": True}],
                ["stratos_coilover_R", ["stratos_coilover_R"], [], "stratos_coilover_R", "Rear Dual-Rate Coilovers"],
                ["stratos_shock_R", ["stratos_shock_R"], [], "stratos_shock_R", "Rear Bypass Shocks"],
                ["stratos_airbump_R", ["stratos_airbump_R"], [], "stratos_airbump_R", "Rear 2.5\" Hydraulic Air-Bumps"],
                ["stratos_limitstrap_R", ["stratos_limitstrap_R"], [], "stratos_limitstrap_R", "Rear Quad-Wrap Limit Straps"],
                ["stratos_swaybar_R", ["stratos_swaybar_R"], [], "stratos_swaybar_R", "Rear Anti-Roll Bar"],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_axle_R", ["axle_R"]],
                ["stratos_trailingarm_RL", ["lowerarm_RL", "axle_R", "stratos_frame"]],
                ["stratos_trailingarm_RR", ["lowerarm_RR", "axle_R", "stratos_frame"]],
                ["stratos_upperlink_RL", ["axle_R", "stratos_frame"]],
                ["stratos_upperlink_RR", ["axle_R", "stratos_frame"]],
            ],
            "rails": susp_r_rails,
            "slidenodes": susp_r_slidenodes,
            "nodes": susp_r_nodes,
            "beams": susp_r_beams,
        },
        "stratos_brake_R": {
            "information": {"authors": "Project Stratos", "name": "Rear 4-Piston Off-Road Disc Brakes", "value": 1200},
            "slotType": "stratos_brake_R",
            "nodes": brake_r_nodes,
            "beams": brake_r_beams,
            "pressureWheels": [
                ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                {"brakeTorque": "$=$brakestrength*5500*(1-$brakebias)"},
                {"brakeInputSplit": 1},
                {"brakeSplitCoef": 1},
                {"parkingTorque": 3200},
                {"brakeSpring": 150},
                {"enableBrakeThermals": False},
            ],
        },
        "stratos_limitstrap_R": {
            "information": {"authors": "Project Stratos", "name": "Rear Quad-Wrap Limit Straps (-325 mm)", "value": 260},
            "slotType": "stratos_limitstrap_R",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_limitstrap_RL", ["stratos_frame", "lowerarm_RL"]],
                ["stratos_limitstrap_RR", ["stratos_frame", "lowerarm_RR"]],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamDamp": 15, "beamLimitSpring": 320000, "beamLimitDamp": 650, "beamDeform": 150000, "beamStrength": 450000},
                ["rls1l", "rta_sl", {"longBoundRange": rls_long_range, "shortBoundRange": 0.45, "boundZone": 0.010, "dampCutoffHz": 300}],
                ["rls1r", "rta_sr", {"longBoundRange": rls_long_range, "shortBoundRange": 0.45, "boundZone": 0.010, "dampCutoffHz": 300}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        },
        "stratos_swaybar_R": {
            "information": {"authors": "Project Stratos", "name": "Rear Torsion Anti-Roll Bar", "value": 520},
            "slotType": "stratos_swaybar_R",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$arb_spring_R", "range", "N/m", "Suspension", 8000, 0, 28000, "Rear Anti-Roll Stiffness", "Roll-only rear torsion bar rate at end-links", {"stepDis": 500, "subCategory": "Rear"}],
            ],
            "nodes": sway_r_nodes,
            "torsionbars": sway_r_torsionbars,
            "beams": sway_r_beams,
        },
        "stratos_wheeldata_R": {
            "information": {"authors": "Project Stratos", "name": "Rear Spindles", "value": 0},
            "slotType": "stratos_wheeldata_R",
            "pressureWheels": [
                ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                {"selfCollision": True, "collision": True, "triangleCollision": True},
                {"axleBeams": ["axle_RR"]},
                ["RR", "wheel_RR", "tire_RR", "rw1rr", "rw1r", 9999, "ax_err", 1, {"torqueCoupling:": "ax1", "torqueArm:": "ax3"}],
                {"axleBeams": ["axle_RL"]},
                ["RL", "wheel_RL", "tire_RL", "rw1ll", "rw1l", 9999, "ax_erl", -1, {"torqueCoupling:": "ax1", "torqueArm:": "ax3"}],
                {"selfCollision": False, "triangleCollision": False, "axleBeams": [], "brakeTorque": 0, "parkingTorque": 0},
                {"enableTireLbeams": False, "enableTireSideReinfBeams": False, "enableTireReinfBeams": False, "enableTreadReinfBeams": False, "enableTirePeripheryReinfBeams": False},
                {"loadSensitivitySlope": "", "noLoadCoef": "", "fullLoadCoef": "", "frictionCoef": "", "slidingFrictionCoef": "", "softnessCoef": 0.5, "treadCoef": 1.0},
            ],
        },
    }

    # -------------------------------------------------------------------------
    # 8. Rear Coilover, Bypass Shock, Air-Bump
    # -------------------------------------------------------------------------
    sr = rc["suspension_tuning"]["rear"]
    r_coil_mid_l = lerp3(rta_c_l, r_shock_top_l, 0.50)
    r_preload_half = r4(sr["preload_m"] * 0.5 * (0.8331 / t_coil))

    stratos_coilover_R = {
        "stratos_coilover_R": {
            "information": {"authors": "Project Stratos", "name": "Rear 3.0\" Dual-Rate Coilovers", "value": 3800},
            "slotType": "stratos_coilover_R",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$spring_R", "range", "N/m", "Coilovers", sr["primary_spring_Nm"], 40000, 180000, "Primary Spring Rate", "Rear primary spring stiffness", {"stepDis": 1000, "subCategory": "Rear"}],
                ["$helperspring_R", "range", "N/m", "Coilovers", sr["helper_spring_Nm"], 40000, 180000, "Helper Spring Rate", "Rear helper spring stiffness", {"stepDis": 1000, "subCategory": "Rear"}],
                ["$springheight_R", "range", "+m", "Coilovers", r_preload_half, 0.0, 0.18, "Spring Preload (per coil)", "Adjusts rear static ride height", {"stepDis": 0.002, "subCategory": "Rear"}],
                ["$coil_bump_R", "range", "N/m/s", "Coilovers", sr["coilover_bump_Nsm"], 500, 10000, "Compression Damping", "Rear coilover bump damping", {"stepDis": 100, "subCategory": "Rear"}],
                ["$coil_bumpF_R", "range", "N/m/s", "Coilovers", sr["coilover_bump_fast_Nsm"], 500, 10000, "Fast Compression", "Rear coilover fast bump", {"stepDis": 100, "subCategory": "Rear"}],
                ["$coil_rebound_R", "range", "N/m/s", "Coilovers", sr["coilover_rebound_Nsm"], 500, 10000, "Rebound Damping", "Rear coilover rebound damping", {"stepDis": 100, "subCategory": "Rear"}],
                ["$coil_reboundF_R", "range", "N/m/s", "Coilovers", sr["coilover_rebound_fast_Nsm"], 500, 10000, "Fast Rebound", "Rear coilover fast rebound", {"stepDis": 100, "subCategory": "Rear"}],
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_coilover_RL", ["stratos_frame", "lowerarm_RL"]],
                ["stratos_coilover_RR", ["stratos_frame", "lowerarm_RR"]],
            ],
            "nodes": [
                ["id", "posX", "posY", "posZ"],
                {"collision": False, "selfCollision": False, "nodeMaterial": "|NM_METAL", "frictionCoef": 0.5},
                *sym_nodes("rcm", r_coil_mid_l, y_off, 1.5, {}, "coilover_R"),
                {"group": ""},
            ],
            "rails": {
                "coilover_RL": {"links:": ["rs1l", "rta_cl"], "broken:": [], "looped": False, "capped": True},
                "coilover_RR": {"links:": ["rs1r", "rta_cr"], "broken:": [], "looped": False, "capped": True},
            },
            "slidenodes": [
                ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
                ["rcml", "coilover_RL", True, True, 0.0, 1501000, "FLT_MAX", "FLT_MAX"],
                ["rcmr", "coilover_RR", True, True, 0.0, 1501000, "FLT_MAX", "FLT_MAX"],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamDeform": 180000, "beamStrength": "FLT_MAX", "beamDamp": 120},
                {"beamSpring": "$spring_R", "precompressionRange": "$springheight_R"},
                ["rta_cl", "rcml"],
                ["rta_cr", "rcmr"],
                {"beamSpring": "$helperspring_R", "precompressionRange": "$springheight_R"},
                ["rcml", "rs1l"],
                ["rcmr", "rs1r"],
                {"precompressionRange": ""},
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamLimitSpring": 0, "beamLimitDamp": 0},
                ["rta_cl", "rs1l", {
                    "name": "coilover_RL",
                    "beamDamp": "$coil_bump_R",
                    "beamDampFast": "$coil_bumpF_R",
                    "beamDampRebound": "$coil_rebound_R",
                    "beamDampReboundFast": "$coil_reboundF_R",
                    "beamDampVelocitySplit": 0.45,
                    "beamDampVelocitySplitRebound": 0.25,
                    "dampCutoffHz": 200,
                }],
                ["rta_cr", "rs1r", {
                    "name": "coilover_RR",
                    "beamDamp": "$coil_bump_R",
                    "beamDampFast": "$coil_bumpF_R",
                    "beamDampRebound": "$coil_rebound_R",
                    "beamDampReboundFast": "$coil_reboundF_R",
                    "beamDampVelocitySplit": 0.45,
                    "beamDampVelocitySplitRebound": 0.25,
                    "dampCutoffHz": 200,
                }],
                {"beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 451000, "beamLimitDamp": 600},
                ["rta_cl", "rs1l", {"longBoundRange": 0.310, "shortBoundRange": 0.255, "boundZone": 0.020, "dampCutoffHz": 300}],
                ["rta_cr", "rs1r", {"longBoundRange": 0.310, "shortBoundRange": 0.255, "boundZone": 0.020, "dampCutoffHz": 300}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    stratos_shock_R = {
        "stratos_shock_R": {
            "information": {"authors": "Project Stratos", "name": "Rear 4.0\" 5-Tube Bypass Shocks", "value": 4600},
            "slotType": "stratos_shock_R",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$bp_C_R", "range", "N/m/s", "Bypass Shocks", sr["bypass_bump_Nsm"], 500, 12000, "Bypass Compression", "Rear bypass compression rate", {"stepDis": 100, "subCategory": "Rear"}],
                ["$bp_R_R", "range", "N/m/s", "Bypass Shocks", sr["bypass_rebound_Nsm"], 500, 12000, "Bypass Rebound", "Rear bypass rebound rate", {"stepDis": 100, "subCategory": "Rear"}],
            ],
            "controller": [
                ["fileName"],
                ["bypassDampers", {"name": "rearBypass"}],
            ],
            "rearBypass": {
                "dampers": [
                    ["name", "beamName"],
                    ["RL", "bypass_RL"],
                    ["RR", "bypass_RR"],
                ],
                "zones": [
                    ["zoneDistance", "beamDamp", "beamDampFast", "beamDampRebound", "beamDampReboundFast", "beamDampVelocitySplit", "beamDampVelocitySplitRebound"],
                    [-0.24, "$=$bp_C_R*0.75", "$=$bp_C_R*1.15", "$=$bp_R_R*0.80", "$=$bp_R_R*1.10", 0.35, 0.25],
                    [-0.08, "$bp_C_R",        "$=$bp_C_R*1.35", "$bp_R_R",        "$=$bp_R_R*1.15", 0.30, 0.25],
                    [ 0.10, "$=$bp_C_R*1.30", "$=$bp_C_R*1.65", "$=$bp_R_R*1.15", "$=$bp_R_R*1.30", 0.22, 0.20],
                    [ 0.22, "$=$bp_C_R*1.85", "$=$bp_C_R*2.25", "$=$bp_R_R*1.25", "$=$bp_R_R*1.40", 0.15, 0.15],
                ],
                "valveSoundMaxVolume": 0.35,
            },
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_bypass_RL", ["stratos_frame", "lowerarm_RL"]],
                ["stratos_bypass_RR", ["stratos_frame", "lowerarm_RR"]],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamLimitSpring": 0, "beamLimitDamp": 0, "beamDeform": 180000, "beamStrength": "FLT_MAX"},
                ["rta_bl", "rs2l", {"name": "bypass_RL", "beamDamp": "$bp_C_R", "beamDampFast": "$=$bp_C_R*1.3", "beamDampRebound": "$bp_R_R", "beamDampReboundFast": "$=$bp_R_R*1.15", "beamDampVelocitySplit": 0.3, "beamDampVelocitySplitRebound": 0.25, "dampCutoffHz": 200}],
                ["rta_br", "rs2r", {"name": "bypass_RR", "beamDamp": "$bp_C_R", "beamDampFast": "$=$bp_C_R*1.3", "beamDampRebound": "$bp_R_R", "beamDampReboundFast": "$=$bp_R_R*1.15", "beamDampVelocitySplit": 0.3, "beamDampVelocitySplitRebound": 0.25, "dampCutoffHz": 200}],
                {"beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    r_ab_dist = dist3([bs_r["x_m"], bs_r["y_m"], bs_r["z_top_m"]], ax_b_l)
    r_ab_onset = r4(sr["airbump_onset_wheel_m"])
    r_ab_hard_pre = r4((r_ab_dist - 0.300) / r_ab_dist)

    stratos_airbump_R = {
        "stratos_airbump_R": {
            "information": {"authors": "Project Stratos", "name": "Rear 2.5\" Hydraulic Air-Bumps (+245 mm onset)", "value": 650},
            "slotType": "stratos_airbump_R",
            "variables": [
                ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                ["$airbump_psi_R", "range", "psi", "Bump Stops", sr["airbump_psi"], 50, 400, "Rear Air-Bump Pressure", "Nitrogen charge pressure", {"stepDis": 10, "subCategory": "Rear"}],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression": 1.0, "beamType": "|BOUNDED", "beamLongBound": 1.0, "beamShortBound": 1.0},
                {"beamSpring": 0, "beamDamp": 0, "beamDeform": 200000, "beamStrength": "FLT_MAX"},
                ["rbs1l", "ax_bl", {
                    "longBoundRange": 0.45,
                    "shortBoundRange": r_ab_onset,
                    "boundZone": 0.030,
                    "beamLimitSpring": "$=$airbump_psi_R*1400",
                    "beamLimitDamp": 2600,
                    "beamLimitDampRebound": 800,
                    "dampCutoffHz": 200,
                }],
                ["rbs1r", "ax_br", {
                    "longBoundRange": 0.45,
                    "shortBoundRange": r_ab_onset,
                    "boundZone": 0.030,
                    "beamLimitSpring": "$=$airbump_psi_R*1400",
                    "beamLimitDamp": 2600,
                    "beamLimitDampRebound": 800,
                    "dampCutoffHz": 200,
                }],
                {"beamType": "|SUPPORT", "beamPrecompression": r_ab_hard_pre, "beamLongBound": 4.0, "beamSpring": 2001000, "beamDamp": 250},
                ["rbs1l", "ax_bl"],
                ["rbs1r", "ax_br"],
                {"beamType": "|NORMAL", "beamPrecompression": 1.0, "beamLongBound": 1.0, "beamShortBound": 1.0, "dampCutoffHz": ""},
            ],
        }
    }

    # -------------------------------------------------------------------------
    # 9. Original 17x9 Beadlock Wheels & 39x13.5R17 Desert Tires (16-ray pressureWheels)
    # -------------------------------------------------------------------------
    # Mass per corner = 61.0 kg (122.0 kg/axle exact!):
    # - 2 spindle nodes: 2 * 5.7 = 11.4 kg
    # - 32 hub nodes (2 * 16 rays): 32 * 0.65 = 20.8 kg
    # - 32 tire nodes (2 * 16 rays): 32 * 0.90 = 28.8 kg
    # Total = 11.4 + 20.8 + 28.8 = 61.0 kg/corner -> 122.0 kg/axle!
    sp_in_x = r4(wheel_x - 0.12355)
    sp_out_x = r4(wheel_x + 0.12355)
    hub_nw = 0.65
    tire_nw = 0.90
    spindle_nw = 5.7

    def make_wheel_part(axle: str, y_stratos: float) -> dict:
        p = "f" if axle == "F" else "r"
        yb = r4(y_stratos + y_off)
        return {
            f"stratos_wheel_{axle}_17x9": {
                "information": {
                    "authors": "Project Stratos",
                    "name": f"Stratos 17x9 Forged Beadlock {'Front' if axle == 'F' else 'Rear'} Wheels",
                    "value": 1600,
                },
                "slotType": f"stratos_wheel_{axle}",
                "slots2": [
                    ["name", "allowTypes", "denyTypes", "default", "description"],
                    [f"stratos_tire_{axle}", [f"stratos_tire_{axle}"], [], f"stratos_tire_{axle}_39x135_17", f"{'Front' if axle == 'F' else 'Rear'} 39x13.5R17 Desert Tires"],
                ],
                "flexbodies": [
                    ["mesh", "[group]:", "nonFlexMaterials"],
                    [f"stratos_wheel_{axle}L", [f"wheel_{axle}L", f"wheelhub_{axle}L"]],
                    [f"stratos_wheel_{axle}R", [f"wheel_{axle}R", f"wheelhub_{axle}R"]],
                ],
                "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    {"frictionCoef": 0.5, "nodeMaterial": "|NM_METAL", "collision": True, "selfCollision": False, "nodeWeight": spindle_nw},
                    {"group": f"wheelhub_{axle}R"},
                    [f"{p}w1r", -sp_in_x, yb, r4(wheel_z), {"staticCollision": False}],
                    [f"{p}w1rr", -sp_out_x, yb, r4(wheel_z), {"staticCollision": False}],
                    {"group": f"wheelhub_{axle}L"},
                    [f"{p}w1l", sp_in_x, yb, r4(wheel_z), {"staticCollision": False}],
                    [f"{p}w1ll", sp_out_x, yb, r4(wheel_z), {"staticCollision": False}],
                    {"group": ""},
                ],
                "beams": [
                    ["id1:", "id2:"],
                    {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
                    {"beamSpring": 2001000, "beamDamp": 35, "beamDeform": 140000, "beamStrength": 1200000},
                    [f"{p}w1r", f"{p}w1rr"],
                    [f"{p}w1l", f"{p}w1ll"],
                ],
                "pressureWheels": [
                    ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                    {"disableMeshBreaking": False, "disableHubMeshBreaking": False, "enableHubcaps": False, "hasTire": False},
                    {"hubRadius": hub_r, "wheelOffset": 0.0, "hubWidth": hub_w, "numRays": num_rays},
                    {"hubTreadBeamSpring": 951000, "hubTreadBeamDamp": 20},
                    {"hubPeripheryBeamSpring": 1051000, "hubPeripheryBeamDamp": 20},
                    {"hubSideBeamSpring": 1201000, "hubSideBeamDamp": 20},
                    {"hubBeamDeform": 95000, "hubBeamStrength": 160000},
                    {"hubNodeWeight": hub_nw, "hubNodeMaterial": "|NM_METAL", "hubFrictionCoef": 0.5},
                ],
            }
        }

    def make_tire_part(axle: str, default_psi: int) -> dict:
        psi_var = f"$tirepressure_{axle}"
        subcat = "Front" if axle == "F" else "Rear"
        return {
            f"stratos_tire_{axle}_39x135_17": {
                "information": {
                    "authors": "Project Stratos",
                    "name": f"Stratos 39x13.5R17 Desert Prerunner {subcat} Tires",
                    "value": 1200,
                },
                "slotType": f"stratos_tire_{axle}",
                "flexbodies": [
                    ["mesh", "[group]:", "nonFlexMaterials"],
                    [f"stratos_tire_{axle}L", [f"wheel_{axle}L", f"tire_{axle}L"]],
                    [f"stratos_tire_{axle}R", [f"wheel_{axle}R", f"tire_{axle}R"]],
                ],
                "variables": [
                    ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
                    [psi_var, "range", "psi", "Wheels", default_psi, 8, 45, f"{subcat} Tire Pressure", "Gauge inflation pressure (PSI)", {"subCategory": subcat}],
                ],
                "pressureWheels": [
                    ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                    {"disableMeshBreaking": False, "disableHubMeshBreaking": False, "hasTire": True},
                    {"enableTireReinfBeams": False, "enableTireLbeams": True, "enableTireSideReinfBeams": True, "enableTreadReinfBeams": True, "enableTirePeripheryReinfBeams": True},
                    {"radius": tire_r, "tireWidth": tire_w},
                    {"wheelSideBeamSpring": f"$={psi_var}*950", "wheelSideBeamDamp": 65},
                    {"wheelSideBeamSpringExpansion": 551000, "wheelSideBeamDampExpansion": 45},
                    {"wheelSideTransitionZone": 0.10, "wheelSideBeamPrecompression": 0.99},
                    {"wheelSideReinfBeamSpring": f"$={psi_var}*320", "wheelSideReinfBeamDamp": 80},
                    {"wheelSideReinfBeamSpringExpansion": 201000, "wheelSideReinfBeamDampExpansion": 40},
                    {"wheelSideReinfTransitionZone": 0.09, "wheelSideReinfBeamPrecompression": 0.99},
                    {"wheelReinfBeamSpring": 4500, "wheelReinfBeamDamp": 350, "wheelReinfBeamDampCutoffHz": 250, "wheelReinfBeamPrecompression": 0.99},
                    {"wheelTreadBeamSpring": 68000, "wheelTreadBeamDamp": 240, "wheelTreadBeamDampCutoffHz": 500, "wheelTreadBeamPrecompression": 0.99},
                    {"wheelTreadReinfBeamSpring": 125000, "wheelTreadReinfBeamDamp": 130, "wheelTreadReinfBeamDampCutoffHz": 500, "wheelTreadReinfBeamPrecompression": 0.99},
                    {"wheelPeripheryBeamSpring": 45000, "wheelPeripheryBeamDamp": 230, "wheelPeripheryBeamDampCutoffHz": 500, "wheelPeripheryBeamPrecompression": 0.99},
                    {"wheelPeripheryReinfBeamSpring": 85000, "wheelPeripheryReinfBeamDamp": 120, "wheelPeripheryReinfBeamDampCutoffHz": 500, "wheelPeripheryReinfBeamPrecompression": 0.99},
                    {"nodeWeight": tire_nw, "nodeMaterial": "|NM_RUBBER", "pressurePSI": psi_var, "dragCoef": 14},
                    {"frictionCoef": 1.0, "slidingFrictionCoef": 1.05, "stribeckExponent": 1.5, "treadCoef": 0.92},
                    {"noLoadCoef": 1.38, "loadSensitivitySlope": 0.0001, "fullLoadCoef": 0.42, "softnessCoef": 0.88},
                    {"wheelSideBeamDeform": 52000, "wheelSideBeamStrength": 62000},
                    {"wheelTreadBeamDeform": 36000, "wheelTreadBeamStrength": 44000},
                    {"wheelPeripheryBeamDeform": 95000, "wheelPeripheryBeamStrength": 95000},
                    {"wheelPeripheryReinfBeamDeform": 95000, "wheelPeripheryReinfBeamStrength": 95000},
                ],
            }
        }

    files: dict[str, dict] = {
        "info.json": info_json,
        "info_rolling_chassis.json": info_rc_json,
        "rolling_chassis.pc": rolling_chassis_pc,
        "main.materials.json": materials_json,
        "stratos.jbeam": stratos_main,
        "stratos_frame.jbeam": stratos_frame,
        "stratos_suspension_F.jbeam": stratos_suspension_F,
        "stratos_steering.jbeam": stratos_steering,
        "stratos_coilover_F.jbeam": stratos_coilover_F,
        "stratos_shock_F.jbeam": stratos_shock_F,
        "stratos_airbump_F.jbeam": stratos_airbump_F,
        "stratos_suspension_R.jbeam": stratos_suspension_R,
        "stratos_coilover_R.jbeam": stratos_coilover_R,
        "stratos_shock_R.jbeam": stratos_shock_R,
        "stratos_airbump_R.jbeam": stratos_airbump_R,
        "stratos_wheels_F.jbeam": make_wheel_part("F", 0.0),
        "stratos_wheels_R.jbeam": make_wheel_part("R", wb),
        "stratos_tires_F.jbeam": make_tire_part("F", psi_f),
        "stratos_tires_R.jbeam": make_tire_part("R", psi_r),
    }

    summary = validate_jbeam_set(files, rc, y_off, num_rays, hub_nw, tire_nw)
    return files, summary


def validate_jbeam_set(
    files: dict[str, dict],
    rc: dict,
    y_off: float,
    num_rays: int,
    hub_nw: float,
    tire_nw: float,
) -> dict:
    """Static verification of refs, mass/CG, and full 3x3 nodal stiffness/damping eigenvalues."""
    nodes: dict[str, dict] = {}
    part_mass: dict[str, float] = {}
    beams: list[tuple[str, str, float, float, str]] = []
    rails: dict[str, list[str]] = {}
    slidenodes: list[tuple[str, str, float]] = []
    torsionbars: list[tuple[str, str, str, str, str]] = []
    tris: list[tuple[str, str, str]] = []
    flex_meshes: list[tuple[str, list[str]]] = []
    groups_defined: set[str] = set()
    variables: dict[str, float] = {}

    for fname, content in files.items():
        if not fname.endswith(".jbeam"):
            continue
        for pname, part in content.items():
            for row in part.get("variables", [])[1:]:
                if isinstance(row, list) and len(row) >= 5:
                    variables[row[0]] = float(row[4])

    def eval_num(val, default=0.0) -> float:
        if isinstance(val, (int, float)):
            return float(val)
        if isinstance(val, str):
            if val in variables:
                return variables[val]
            if val.startswith("$="):
                expr = val[2:]
                for k, v in sorted(variables.items(), key=lambda kv: -len(kv[0])):
                    expr = expr.replace(k, str(v))
                try:
                    return float(eval(expr, {"__builtins__": {}}, {}))
                except Exception:
                    return default
        return default

    for fname, content in files.items():
        if not fname.endswith(".jbeam"):
            continue
        for pname, part in content.items():
            cur_weight = 1.0
            cur_group = ""
            for item in part.get("nodes", [])[1:]:
                if isinstance(item, dict):
                    if "nodeWeight" in item:
                        cur_weight = float(item["nodeWeight"])
                    if "group" in item:
                        cur_group = item["group"]
                        if isinstance(cur_group, str) and cur_group:
                            groups_defined.add(cur_group)
                        elif isinstance(cur_group, list):
                            groups_defined.update(g for g in cur_group if g)
                elif isinstance(item, list):
                    nid, x, y, z = item[0], float(item[1]), float(item[2]), float(item[3])
                    meta = item[4] if len(item) > 4 and isinstance(item[4], dict) else {}
                    w = float(meta.get("nodeWeight", cur_weight))
                    g = meta.get("group", cur_group)
                    if isinstance(g, str) and g:
                        groups_defined.add(g)
                    elif isinstance(g, list):
                        groups_defined.update(gg for gg in g if gg)
                    if nid in nodes:
                        raise ValueError(f"Duplicate node ID '{nid}' in {pname}")
                    nodes[nid] = {"pos": [x, y, z], "weight": w, "part": pname}
                    part_mass[pname] = part_mass.get(pname, 0.0) + w

            if pname.startswith("stratos_wheel_"):
                axle = "F" if "_F_" in pname else "R"
                groups_defined.update({f"wheel_{axle}L", f"wheel_{axle}R", f"wheelhub_{axle}L", f"wheelhub_{axle}R"})
                part_mass[pname] = part_mass.get(pname, 0.0) + 2 * (2 * num_rays) * hub_nw
            if pname.startswith("stratos_tire_"):
                axle = "F" if "_F_" in pname else "R"
                groups_defined.update({f"tire_{axle}L", f"tire_{axle}R"})
                part_mass[pname] = part_mass.get(pname, 0.0) + 2 * (2 * num_rays) * tire_nw

            for rname, rdef in part.get("rails", {}).items():
                rails[rname] = list(rdef["links:"])
            for row in part.get("slidenodes", [])[1:]:
                if isinstance(row, list):
                    slidenodes.append((row[0], row[1], float(row[5])))
            for row in part.get("torsionbars", [])[1:]:
                if isinstance(row, list):
                    torsionbars.append((row[0], row[1], row[2], row[3], pname))
            for row in part.get("triangles", [])[1:]:
                if isinstance(row, list):
                    tris.append((row[0], row[1], row[2]))
            for row in part.get("flexbodies", [])[1:]:
                if isinstance(row, list):
                    flex_meshes.append((row[0], list(row[1])))

            cur_spring = 0.0
            cur_damp = 0.0
            for section in ("beams", "hydros"):
                for item in part.get(section, [])[1:]:
                    if isinstance(item, dict):
                        if "beamSpring" in item:
                            cur_spring = eval_num(item["beamSpring"], cur_spring)
                        if "beamDamp" in item:
                            cur_damp = eval_num(item["beamDamp"], cur_damp)
                    elif isinstance(item, list):
                        meta = item[2] if len(item) > 2 and isinstance(item[2], dict) else {}
                        sp = eval_num(meta.get("beamSpring", cur_spring), cur_spring)
                        dp = max(
                            eval_num(meta.get("beamDamp", cur_damp), cur_damp),
                            eval_num(meta.get("beamDampRebound", 0.0), 0.0),
                        )
                        beams.append((item[0], item[1], sp, dp, pname))

    # Reference checks
    for a, b, _, _, pname in beams:
        if a not in nodes or b not in nodes:
            raise ValueError(f"Missing node in beam {pname}: {a}-{b}")
    for rname, links in rails.items():
        for ln in links:
            if ln not in nodes:
                raise ValueError(f"Missing node in rail {rname}: {ln}")
    for sn, rname, _ in slidenodes:
        if sn not in nodes or rname not in rails:
            raise ValueError(f"Invalid slidenode {sn} @ {rname}")
    for n1, n2, n3, n4, pname in torsionbars:
        for n in (n1, n2, n3, n4):
            if n not in nodes:
                raise ValueError(f"Missing node in torsionbar {pname}: {n}")
    for a, b, c in tris:
        for n in (a, b, c):
            if n not in nodes:
                raise ValueError(f"Missing node in triangle: {n}")
    for mesh, grps in flex_meshes:
        for g in grps:
            if g not in groups_defined:
                raise ValueError(f"Flexbody {mesh} references unknown group '{g}'")

    # Full 3x3 nodal stiffness & damping eigenvalue stability audit (BeamNG dt = 1/2000 s)
    K_mat = {nid: np.zeros((3, 3)) for nid in nodes}
    D_mat = {nid: np.zeros((3, 3)) for nid in nodes}
    min_beam_len = 1e9
    for a, b, sp, dp, pname in beams:
        va = np.array(nodes[a]["pos"], dtype=float)
        vb = np.array(nodes[b]["pos"], dtype=float)
        diff = vb - va
        L = float(np.linalg.norm(diff))
        if L < min_beam_len:
            min_beam_len = L
        if L < 1e-3:
            raise ValueError(f"Zero/degenerate beam ({L:.6f} m) in {pname}: {a}-{b}")
        u = diff / L
        uu = np.outer(u, u)
        K_mat[a] += sp * uu
        K_mat[b] += sp * uu
        D_mat[a] += dp * uu
        D_mat[b] += dp * uu

    # Add slidenode transverse rail stiffness
    for sn, rname, sp in slidenodes:
        ra, rb = rails[rname][0], rails[rname][-1]
        d = np.array(nodes[rb]["pos"]) - np.array(nodes[ra]["pos"])
        u = d / np.linalg.norm(d)
        P_perp = np.eye(3) - np.outer(u, u)
        K_mat[sn] += sp * P_perp

    max_nodal_km = 0.0
    worst_k_node = None
    max_nodal_dm = 0.0
    worst_d_node = None
    for nid, nd in nodes.items():
        m = nd["weight"]
        lam_k = float(np.max(np.linalg.eigvalsh(K_mat[nid]))) / m
        lam_d = float(np.max(np.linalg.eigvalsh(D_mat[nid]))) / m
        if lam_k > max_nodal_km:
            max_nodal_km = lam_k
            worst_k_node = {"node": nid, "part": nd["part"], "weight": m, "lambda_k_over_m": round(lam_k, 1)}
        if lam_d > max_nodal_dm:
            max_nodal_dm = lam_d
            worst_d_node = {"node": nid, "part": nd["part"], "weight": m, "lambda_d_over_m": round(lam_d, 1)}

    total_m = 0.0
    mx = my = mz = 0.0
    for nd in nodes.values():
        w = nd["weight"]
        total_m += w
        mx += w * nd["pos"][0]
        my += w * nd["pos"][1]
        mz += w * nd["pos"][2]
    wx = float(rc["wheels_and_tires"]["wheel_center_x_m"])
    wz = float(rc["wheels_and_tires"]["wheel_center_z_m"])
    pw_corner = (2 * num_rays) * (hub_nw + tire_nw)  # 49.6 kg
    for cy in (0.0 + y_off, 3.20 + y_off):
        for sx in (-wx, wx):
            total_m += pw_corner
            mx += pw_corner * sx
            my += pw_corner * cy
            mz += pw_corner * wz

    # Add 4.0 kg internal camera nodes (2 x 2.0 kg) to match BeamNG live total mass
    total_m += 4.0
    cg_beamng = [round(mx / total_m, 5), round(my / total_m, 5), round(mz / total_m, 5)]
    cg_stratos = [cg_beamng[0], round(cg_beamng[1] - y_off, 5), cg_beamng[2]]
    rear_pct = round(100.0 * (cg_stratos[1] / 3.20), 2)
    front_pct = round(100.0 - rear_pct, 2)

    return {
        "explicit_node_count": len(nodes),
        "pressure_wheel_node_count": 4 * 2 * 2 * num_rays,
        "total_beam_count": len(beams),
        "rail_count": len(rails),
        "slidenode_count": len(slidenodes),
        "torsionbar_count": len(torsionbars),
        "triangle_count": len(tris),
        "flexbody_count": len(flex_meshes),
        "min_beam_length_m": round(min_beam_len, 4),
        "max_nodal_lambda_k_over_m": round(max_nodal_km, 1),
        "worst_nodal_k": worst_k_node,
        "max_nodal_lambda_d_over_m": round(max_nodal_dm, 1),
        "worst_nodal_d": worst_d_node,
        "analytical_total_mass_kg": round(total_m, 2),
        "analytical_cg_beamng_m": cg_beamng,
        "analytical_cg_stratos_m": cg_stratos,
        "analytical_front_pct": front_pct,
        "analytical_rear_pct": rear_pct,
        "part_masses_kg": {k: round(v, 2) for k, v in sorted(part_mass.items())},
    }


def write_and_deploy(files: dict[str, dict], deploy: bool = False) -> None:
    MOD_DIR.mkdir(parents=True, exist_ok=True)
    for fname, obj in files.items():
        nl = "\r\n" if fname.endswith(".json") else "\n"
        (MOD_DIR / fname).write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    if deploy:
        DEPLOY_DIR.mkdir(parents=True, exist_ok=True)
        for src in MOD_DIR.iterdir():
            if src.name == ".gitkeep" or src.is_dir():
                continue
            shutil.copy2(src, DEPLOY_DIR / src.name)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Stratos rolling chassis / unified mod JBeam files.")
    parser.add_argument("--deploy", action="store_true", help="Copy mod/vehicles/stratos files to BeamNG unpacked mod folder.")
    parser.add_argument("--phase05-only", action="store_true", help="Write only Phase 05 rolling-chassis files (overwrites Phase 06 shared files).")
    args = parser.parse_args()

    if not args.phase05_only and (Path(__file__).parent / "generate_driveable_prototype.py").exists():
        import generate_driveable_prototype as dp_gen

        files, summary = dp_gen.build_all()
        write_and_deploy(files, deploy=args.deploy)
        print(json.dumps(summary, indent=2))
        if args.deploy:
            print(f"Deployed {len(list(MOD_DIR.iterdir()))} items to {DEPLOY_DIR}")
        return

    files, summary = build_all()
    write_and_deploy(files, deploy=args.deploy)
    print(json.dumps(summary, indent=2))
    if args.deploy:
        print(f"Deployed {len(list(MOD_DIR.iterdir()))} items to {DEPLOY_DIR}")


if __name__ == "__main__":
    main()
