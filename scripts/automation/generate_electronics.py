"""Phase 12 Stratos Electronics Deterministic Mod Generator & Deployer.

Generates all additive Phase 12 BeamNG.drive 0.41 mod files without modifying any
frozen Phase 01-11 files:
  - `mod/vehicles/stratos/electronics.materials.json` (PBR v1.5 emissive/off glowMap & HTML screen materials)
  - `mod/vehicles/stratos/stratos_electronics.jbeam` (DSE CMU/ESC/TC/ABS/DriveModes, lighting glowMap + spotLights + crash deformGroups, live HTML gauges, animated switch/stalk props, horn & cabin soundscape)
  - `mod/vehicles/stratos/electronics_baja.pc` & `info_electronics_baja.json`
  - `mod/vehicles/stratos/electronics_wear.pc` & `info_electronics_wear.json`

Usage:
  py scripts/automation/generate_electronics.py [--deploy]
"""
from __future__ import annotations

import copy
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
USER_DEPLOY = Path(r"C:\Users\audiu\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\stratos\vehicles\stratos")
SPEC = json.loads((ROOT / "engineering" / "electronics" / "electronics_spec.json").read_text(encoding="utf-8"))
Y_OFF = float(SPEC["beamng_y_offset_m"])  # -1.60 m


def _pbr_mat(
    name: str,
    base_rgba: list[float],
    metallic: float = 0.1,
    roughness: float = 0.14,
    emissive: bool = False,
    emissive_rgb: list[float] | None = None,
    nits: float = 0.0,
    emissive_map: str | None = None,
    base_map: str | None = None,
) -> dict:
    st0: dict = {
        "baseColorFactor": base_rgba,
        "metallicFactor": metallic,
        "roughnessFactor": roughness,
    }
    if base_map:
        st0["baseColorMap"] = base_map
    if emissive:
        st0["emissive"] = True
        st0["emissiveFactor"] = emissive_rgb or [1.0, 1.0, 1.0]
        st0["emissiveIntensityNits"] = nits
        if emissive_map:
            st0["emissiveMap"] = emissive_map
    return {
        "name": name,
        "mapTo": name,
        "class": "Material",
        "version": 1.5,
        "dynamicCubemap": True,
        "materialTag0": "beamng",
        "materialTag1": "vehicle",
        "Stages": [st0, {}, {}, {}],
    }


def build_electronics_materials() -> dict:
    mats: dict[str, dict] = {}

    # Shared dark off-states & backing-off material
    mats["stratos_elec_backing_off"] = _pbr_mat("stratos_elec_backing_off", [0.025, 0.028, 0.032, 1.0], metallic=0.25, roughness=0.45)
    mats["stratos_elec_white_off"] = _pbr_mat("stratos_elec_white_off", [0.22, 0.24, 0.27, 1.0], metallic=0.35, roughness=0.14)
    mats["stratos_elec_amber_off"] = _pbr_mat("stratos_elec_amber_off", [0.24, 0.10, 0.02, 1.0], metallic=0.15, roughness=0.18)
    mats["stratos_elec_red_off"] = _pbr_mat("stratos_elec_red_off", [0.18, 0.02, 0.02, 1.0], metallic=0.15, roughness=0.16)
    mats["stratos_elec_led_dark"] = _pbr_mat("stratos_elec_led_dark", [0.05, 0.055, 0.062, 1.0], metallic=0.12, roughness=0.28)

    # Calibrated emissive ON states (crisp day & night without blooming)
    mats["stratos_elec_drl_dim"] = _pbr_mat("stratos_elec_drl_dim", [0.92, 0.95, 1.0, 1.0], 0.1, 0.1, True, [0.92, 0.96, 1.0], 1200)
    mats["stratos_elec_drl_on"] = _pbr_mat("stratos_elec_drl_on", [0.95, 0.97, 1.0, 1.0], 0.1, 0.1, True, [0.94, 0.97, 1.0], 2400)
    mats["stratos_elec_low_on"] = _pbr_mat("stratos_elec_low_on", [0.98, 0.98, 1.0, 1.0], 0.1, 0.1, True, [0.97, 0.98, 1.0], 5200)
    mats["stratos_elec_high_on"] = _pbr_mat("stratos_elec_high_on", [1.0, 1.0, 1.0, 1.0], 0.1, 0.1, True, [1.0, 0.99, 0.97], 8500)
    mats["stratos_elec_amber_on"] = _pbr_mat("stratos_elec_amber_on", [1.0, 0.48, 0.04, 1.0], 0.08, 0.14, True, [1.0, 0.45, 0.02], 3200)
    mats["stratos_elec_red_run"] = _pbr_mat("stratos_elec_red_run", [0.85, 0.04, 0.03, 1.0], 0.08, 0.14, True, [0.95, 0.05, 0.02], 1400)
    mats["stratos_elec_red_brake"] = _pbr_mat("stratos_elec_red_brake", [1.0, 0.06, 0.03, 1.0], 0.08, 0.12, True, [1.0, 0.06, 0.02], 5400)
    mats["stratos_elec_rev_on"] = _pbr_mat("stratos_elec_rev_on", [0.98, 0.99, 1.0, 1.0], 0.08, 0.12, True, [0.97, 0.99, 1.0], 3600)
    mats["stratos_elec_lightbar_on"] = _pbr_mat("stratos_elec_lightbar_on", [1.0, 1.0, 1.0, 1.0], 0.1, 0.1, True, [0.98, 0.99, 1.0], 9500)
    mats["stratos_elec_chase_on"] = _pbr_mat("stratos_elec_chase_on", [1.0, 0.46, 0.03, 1.0], 0.08, 0.14, True, [1.0, 0.46, 0.02], 3800)

    # Cockpit LED ON states
    mats["stratos_elec_shift_green_on"] = _pbr_mat("stratos_elec_shift_green_on", [0.1, 0.92, 0.28, 1.0], 0.05, 0.2, True, [0.1, 0.95, 0.28], 420)
    mats["stratos_elec_shift_amber_on"] = _pbr_mat("stratos_elec_shift_amber_on", [1.0, 0.62, 0.04, 1.0], 0.05, 0.2, True, [1.0, 0.64, 0.04], 520)
    mats["stratos_elec_shift_red_on"] = _pbr_mat("stratos_elec_shift_red_on", [1.0, 0.08, 0.04, 1.0], 0.05, 0.2, True, [1.0, 0.08, 0.04], 680)
    mats["stratos_elec_sw_cyan_on"] = _pbr_mat("stratos_elec_sw_cyan_on", [0.14, 0.82, 1.0, 1.0], 0.05, 0.2, True, [0.14, 0.84, 1.0], 340)
    mats["stratos_elec_sw_orange_on"] = _pbr_mat("stratos_elec_sw_orange_on", [1.0, 0.42, 0.05, 1.0], 0.05, 0.2, True, [1.0, 0.44, 0.05], 380)
    mats["stratos_elec_sw_red_on"] = _pbr_mat("stratos_elec_sw_red_on", [1.0, 0.08, 0.04, 1.0], 0.05, 0.2, True, [1.0, 0.08, 0.04], 440)
    mats["stratos_elec_sw_yellow_on"] = _pbr_mat("stratos_elec_sw_yellow_on", [1.0, 0.80, 0.06, 1.0], 0.05, 0.2, True, [1.0, 0.82, 0.06], 360)

    # Backlit analog tachometer dial state when headlights are on
    mats["stratos_int_graphics_backlit"] = _pbr_mat(
        "stratos_int_graphics_backlit",
        [1.0, 1.0, 1.0, 1.0],
        metallic=0.0,
        roughness=0.32,
        emissive=True,
        emissive_rgb=[1.0, 0.92, 0.82],
        nits=420,
        emissive_map="/vehicles/stratos/stratos_instruments.png",
        base_map="/vehicles/stratos/stratos_instruments.png",
    )

    # Live HTML5/Canvas cockpit screens (calibrated nits for rich night contrast & crisp daytime readability)
    mats["stratos_gauges_screen"] = _pbr_mat(
        "stratos_gauges_screen",
        [0.04, 0.05, 0.06, 1.0],
        metallic=0.18,
        roughness=0.12,
        emissive=True,
        emissive_rgb=[1.0, 1.0, 1.0],
        nits=360,
        emissive_map="@stratos_gauges_screen",
    )
    mats["stratos_nav_screen"] = _pbr_mat(
        "stratos_nav_screen",
        [0.04, 0.05, 0.06, 1.0],
        metallic=0.18,
        roughness=0.12,
        emissive=True,
        emissive_rgb=[1.0, 1.0, 1.0],
        nits=320,
        emissive_map="@stratos_nav_screen",
    )

    # Base DAE material placeholders (off by default, switched live by glowMap)
    for base_w in (
        "stratos_elec_hl_drl_L", "stratos_elec_hl_drl_R",
        "stratos_elec_hl_low_L", "stratos_elec_hl_low_R",
        "stratos_elec_hl_high_L", "stratos_elec_hl_high_R",
        "stratos_elec_tl_rev_L", "stratos_elec_tl_rev_R",
        "stratos_elec_lightbar_F_led",
    ):
        mats[base_w] = _pbr_mat(base_w, [0.22, 0.24, 0.27, 1.0], 0.35, 0.14)
    for base_a in (
        "stratos_elec_hl_sig_L", "stratos_elec_hl_sig_R",
        "stratos_elec_mir_sig_L", "stratos_elec_mir_sig_R",
        "stratos_elec_tl_sig_L", "stratos_elec_tl_sig_R",
        "stratos_elec_lightbar_R_chase",
    ):
        mats[base_a] = _pbr_mat(base_a, [0.24, 0.10, 0.02, 1.0], 0.15, 0.18)
    for base_r in ("stratos_elec_tl_run_L", "stratos_elec_tl_run_R", "stratos_elec_lightbar_R_chmsl"):
        mats[base_r] = _pbr_mat(base_r, [0.18, 0.02, 0.02, 1.0], 0.15, 0.16)
    for i in range(1, 8):
        k = f"stratos_shift_led_{i}"
        mats[k] = _pbr_mat(k, [0.05, 0.055, 0.062, 1.0], 0.12, 0.28)
    for swk in (
        "stratos_sw_led_ign", "stratos_sw_led_lights", "stratos_sw_led_lightbar",
        "stratos_sw_led_hazard", "stratos_sw_led_4wd", "stratos_sw_led_esc",
        "stratos_sw_ring_start", "stratos_sw_hazard_cap",
    ):
        mats[swk] = _pbr_mat(swk, [0.12, 0.04, 0.04, 1.0] if "hazard" in swk else [0.05, 0.055, 0.062, 1.0], 0.12, 0.28)

    # Hardware finishes for animated cockpit switches & stalks (low glare!)
    mats["stratos_elec_billet_dark"] = _pbr_mat("stratos_elec_billet_dark", [0.13, 0.14, 0.16, 1.0], metallic=0.80, roughness=0.42)
    mats["stratos_elec_billet_orange"] = _pbr_mat("stratos_elec_billet_orange", [0.82, 0.26, 0.05, 1.0], metallic=0.62, roughness=0.44)
    mats["stratos_elec_index_white"] = _pbr_mat("stratos_elec_index_white", [0.92, 0.94, 0.96, 1.0], metallic=0.05, roughness=0.25, emissive=True, emissive_rgb=[0.95, 0.97, 1.0], nits=160)

    return mats


def _spotlight(
    func: str,
    id_ref: str,
    id_x: str,
    id_y: str,
    pos: list[float],
    rot: list[float],
    color: list[int],
    intensity_cd: int,
    light_range: float,
    inner_deg: float,
    outer_deg: float,
    deform_group: str = "",
    cast_shadows: bool = False,
    cookie: str = "/art/special/BNG_light_cookie_generic_led.color.png",
    flare_scale: float = 0.04,
) -> list:
    opts: dict = {
        "baseTranslationGlobal": {"x": pos[0], "y": pos[1], "z": pos[2]},
        "baseRotationGlobal": {"x": rot[0], "y": rot[1], "z": rot[2]},
        "lightColor": {"r": color[0], "g": color[1], "b": color[2], "a": 255},
        "lightIntensityCd": intensity_cd,
        "lightRange": light_range,
        "lightInnerAngle": inner_deg,
        "lightOuterAngle": outer_deg,
        "lightCastShadows": cast_shadows,
        "cookieName": cookie,
        "flareName": "vehicleHeadLightFlare" if intensity_cd >= 20000 else "vehicleBrakeLightFlare",
        "flareScale": flare_scale,
    }
    if deform_group:
        opts["deformGroup"] = deform_group
    return [
        func,
        "SPOTLIGHT",
        id_ref,
        id_x,
        id_y,
        {"x": 0, "y": 0, "z": 0},
        {"x": 0, "y": 0, "z": 0},
        {"x": 0, "y": 0, "z": 0},
        0,
        0,
        0,
        1,
        opts,
    ]


def build_electronics_jbeam() -> dict:
    # Clone Phase 08 mechanical brakes cleanly and enable native 4-wheel ABS (brake torque sourced from spec)
    abs_cfg = SPEC["dse_and_drive_modes"]["abs"]
    btq = abs_cfg["total_brake_torque_nm"]
    ptq = abs_cfg["parking_torque_nm"]
    mech = json.loads((MOD_DIR / "stratos_mechanical.jbeam").read_text(encoding="utf-8"))
    brake_f = copy.deepcopy(mech["stratos_brake_F_mech"])
    brake_f["information"]["name"] = "Front 304 mm Vented Rotors, 6-Piston Calipers & ABS (Phase 12)"
    brake_f["pressureWheels"] = [
        ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
        {"brakeTorque": f"$=$brakestrength*{btq}*$brakebias"},
        {"brakeInputSplit": 1},
        {"brakeSplitCoef": 1},
        {"parkingTorque": 0},
        {"brakeSpring": 150},
        {"enableBrakeThermals": False},
        {"enableABS": True},
        {"absSlipRatioTarget": abs_cfg["front_slip_target"]},
        {"absHz": abs_cfg["abs_hz"]},
    ]

    brake_r = copy.deepcopy(mech["stratos_brake_R_mech"])
    brake_r["information"]["name"] = "Rear 298 mm Vented Rotors, 6-Piston Calipers & ABS (Phase 12)"
    brake_r["pressureWheels"] = [
        ["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
        {"brakeTorque": f"$=$brakestrength*{btq}*(1-$brakebias)"},
        {"brakeInputSplit": 1},
        {"brakeSplitCoef": 1},
        {"parkingTorque": ptq},
        {"brakeSpring": 150},
        {"enableBrakeThermals": False},
        {"enableABS": True},
        {"absSlipRatioTarget": abs_cfg["rear_slip_target"]},
        {"absHz": abs_cfg["abs_hz"]},
    ]

    # Build 5 selectable prerunner drive modes cleanly from spec
    dm_modes: dict = {}
    enabled_keys = []
    for mcfg in SPEC["dse_and_drive_modes"]["modes"]:
        k = mcfg["key"]
        enabled_keys.append(k)
        settings = [
            ["type"],
            ["transmission", {"defaultForwardMode": mcfg["transmission_mode"]}],
            ["supercharger", {"name": "mainEngine", "bypassPressure": mcfg["supercharger_bypass_psi"]}],
            ["controller", {"controllerName": "tractionControl", "isEnabled": mcfg["tcs_enabled"]}],
            ["controller", {"controllerName": "yawControl", "isEnabled": mcfg["esc_enabled"]}],
            [
                "controller",
                {
                    "controllerName": "motorTorqueControl",
                    "tractionControl.isEnabled": mcfg["tcs_enabled"],
                    "tractionControl.wheelGroupSettings.mainEngine.slipThreshold": mcfg["tcs_slip_threshold"],
                    "yawControl.isEnabled": mcfg["esc_enabled"],
                    "yawControl.yawAvThreshold": mcfg["esc_yaw_threshold"],
                },
            ],
            [
                "controller",
                {
                    "controllerName": "brakeControl",
                    "tractionControl.isEnabled": mcfg["tcs_enabled"],
                    "yawControl.isEnabled": mcfg["esc_enabled"],
                    "yawControl.yawAvThreshold": mcfg["esc_yaw_threshold"],
                },
            ],
            ["controller", {"controllerName": "gauge", "modeName": mcfg["ui_label"], "modeColor": mcfg["color"]}],
            ["controller", {"controllerName": "navGauge", "modeName": mcfg["ui_label"], "modeColor": mcfg["color"]}],
            [
                "controller",
                {
                    "controllerName": "stratosElectronics",
                    "modeName": mcfg["ui_label"],
                    "modeColor": mcfg["color"],
                    "dialNorm": mcfg["dial_norm"],
                    "tcsEnabled": mcfg["tcs_enabled"],
                    "escEnabled": mcfg["esc_enabled"],
                },
            ],
            [
                "simpleControlButton",
                {
                    "buttonId": "dse",
                    "uiName": "Drive Mode",
                    "icon": "powertrain_esc",
                    "color": mcfg["color"].lstrip("#"),
                    "offColor": "343434",
                    "offColorElectric": "dseWarningPulse",
                },
            ],
        ]
        dm_modes[k] = {
            "name": mcfg["name"],
            "order": mcfg["order"],
            "settings": settings,
        }

    # Animated cockpit switch/stalk props (local-pivot coordinates shifted Y - 1.60 m!)
    sw = SPEC["animated_switches"]

    def _tr(p_eng: list[float]) -> dict:
        return {"x": round(p_eng[0], 4), "y": round(p_eng[1] + Y_OFF, 4), "z": round(p_eng[2], 4)}

    switch_props = [
        ["func", "mesh", "idRef:", "idX:", "idY:", "baseRotation", "rotation", "translation", "min", "max", "offset", "multiplier"],
        [
            "turnsignal", "stratos_elec_stalk_signal", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 14, "z": 0}, {"x": 0, "y": 0, "z": 0}, -1, 1, 0, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_stalk_signal"]["pivot_eng_m"])},
        ],
        [
            "stratos_drivemode_norm", "stratos_elec_stalk_aux", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": -16, "z": 0}, {"x": 0, "y": 0, "z": 0}, 0, 1, -0.5, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_stalk_aux"]["pivot_eng_m"])},
        ],
        [
            "lights_state", "stratos_elec_knob_lights", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 45, "z": 0}, {"x": 0, "y": 0, "z": 0}, 0, 2, 0, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_knob_lights"]["pivot_eng_m"])},
        ],
        [
            "stratos_drivemode_norm", "stratos_elec_knob_drivemode", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 120, "z": 0}, {"x": 0, "y": 0, "z": 0}, 0, 1, -0.5, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_knob_drivemode"]["pivot_eng_m"])},
        ],
        [
            "stratos_lightbar_active", "stratos_elec_switch_lightbar", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": -24, "y": 0, "z": 0}, {"x": 0, "y": 0, "z": 0}, 0, 1, -0.5, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_switch_lightbar"]["pivot_eng_m"])},
        ],
        [
            "hazard_enabled", "stratos_elec_button_hazard", "ref", "ref_left", "ref_up",
            {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": 0, "z": 0}, {"x": 0, "y": -0.004, "z": 0}, 0, 1, 0, 1,
            {"baseTranslationGlobal": _tr(sw["stratos_elec_button_hazard"]["pivot_eng_m"])},
        ],
    ]

    # Dynamic exterior SPOTLIGHT emitters (BeamNG coords: Y_beam = Y_eng - 1.60; forward is rotZ = 180, rear is rotZ = 0)
    spot_props = [
        ["func", "mesh", "idRef:", "idX:", "idY:", "baseRotation", "rotation", "translation", "min", "max", "offset", "multiplier"],
        # Front Low Beams L/R
        _spotlight("lowbeam", "bp_fenderL_5", "bp_fenderL_10", "bp_fenderL_0", [0.76, -2.39, 1.15], [-1.2, 0, 180], [255, 246, 255], 28000, 145, 95, 112, "stratos_hl_L_break", True, "art/special/BNG_light_cookie_projector_us.color.png", 0.055),
        _spotlight("lowbeam", "bp_fenderR_5", "bp_fenderR_10", "bp_fenderR_0", [-0.76, -2.39, 1.15], [-1.2, 0, 180], [255, 246, 255], 28000, 145, 95, 112, "stratos_hl_R_break", True, "art/special/BNG_light_cookie_projector_us.color.png", 0.055),
        # Front High Beams L/R
        _spotlight("highbeam", "bp_fenderL_5", "bp_fenderL_10", "bp_fenderL_0", [0.64, -2.41, 1.14], [0.2, 0, 180], [255, 250, 255], 95000, 220, 95, 110, "stratos_hl_L_break", True, "art/special/BNG_light_cookie_high.color.png", 0.075),
        _spotlight("highbeam", "bp_fenderR_5", "bp_fenderR_10", "bp_fenderR_0", [-0.64, -2.41, 1.14], [0.2, 0, 180], [255, 250, 255], 95000, 220, 95, 110, "stratos_hl_R_break", True, "art/special/BNG_light_cookie_high.color.png", 0.075),
        # Front Turn Signals L/R
        _spotlight("signal_L", "bp_fenderL_5", "bp_fenderL_10", "bp_fenderL_0", [0.92, -2.26, 1.18], [0, 0, 162], [255, 110, 12], 850, 12, 0, 125, "stratos_hl_L_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("signal_R", "bp_fenderR_5", "bp_fenderR_10", "bp_fenderR_0", [-0.92, -2.26, 1.18], [0, 0, 198], [255, 110, 12], 850, 12, 0, 125, "stratos_hl_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        # Wing Mirror Turn Repeaters L/R (attached to deformable doors!)
        _spotlight("signal_L", "bp_doorL_15", "bp_doorL_6", "bp_doorL_3", [1.10, -0.77, 1.44], [0, 0, 150], [255, 110, 12], 420, 8, 0, 120, "", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.032),
        _spotlight("signal_R", "bp_doorR_15", "bp_doorR_6", "bp_doorR_3", [-1.10, -0.77, 1.44], [0, 0, 210], [255, 110, 12], 420, 8, 0, 120, "", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.032),
        # Rear Tail & Brake Lights L/R
        _spotlight("lowhighbeam", "bp_bedL_13", "bp_bedL_12", "bp_bedL_6", [0.88, 2.61, 1.24], [0, 0, 0], [255, 18, 12], 450, 10, 0, 125, "stratos_tl_L_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("lowhighbeam", "bp_bedR_13", "bp_bedR_12", "bp_bedR_6", [-0.88, 2.61, 1.24], [0, 0, 0], [255, 18, 12], 450, 10, 0, 125, "stratos_tl_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("brakelights", "bp_bedL_13", "bp_bedL_12", "bp_bedL_6", [0.88, 2.61, 1.24], [0, 0, 0], [255, 16, 10], 1600, 16, 0, 125, "stratos_tl_L_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.060),
        _spotlight("brakelights", "bp_bedR_13", "bp_bedR_12", "bp_bedR_6", [-0.88, 2.61, 1.24], [0, 0, 0], [255, 16, 10], 1600, 16, 0, 125, "stratos_tl_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.060),
        # Rear Amber Turn Signals L/R
        _spotlight("signal_L", "bp_bedL_13", "bp_bedL_12", "bp_bedL_6", [0.85, 2.60, 1.26], [0, 0, 0], [255, 110, 12], 850, 12, 0, 120, "stratos_tl_L_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("signal_R", "bp_bedR_13", "bp_bedR_12", "bp_bedR_6", [-0.85, 2.60, 1.26], [0, 0, 0], [255, 110, 12], 850, 12, 0, 120, "stratos_tl_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        # Rear Reverse Lights L/R
        _spotlight("reverse", "bp_bedL_13", "bp_bedL_12", "bp_bedL_6", [0.83, 2.60, 1.19], [0, 0, 0], [245, 250, 255], 2400, 28, 45, 105, "stratos_tl_L_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("reverse", "bp_bedR_13", "bp_bedR_12", "bp_bedR_6", [-0.83, 2.60, 1.19], [0, 0, 0], [245, 250, 255], 2400, 28, 45, 105, "stratos_tl_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        # Roof Forward Off-Road LED Lightbar (paired 75,000 cd = 150,000 cd; shadow casting disabled to keep max 2 concurrent shadow casters)
        _spotlight("stratos_lightbar_active", "bp_cab_7", "bp_cab_8", "bp_cab_4", [0.28, -0.57, 1.88], [-2.5, 0, 180], [250, 252, 255], 75000, 280, 60, 105, "stratos_lightbar_F_break", False, "art/special/BNG_light_cookie_high.color.png", 0.085),
        _spotlight("stratos_lightbar_active", "bp_cab_7", "bp_cab_8", "bp_cab_4", [-0.28, -0.57, 1.88], [-2.5, 0, 180], [250, 252, 255], 75000, 280, 60, 105, "stratos_lightbar_F_break", False, "art/special/BNG_light_cookie_high.color.png", 0.085),
        # Roof Rear CHMSL & Baja Amber Chase Bar (mounted aft of roof bar so zero interior rollcage spill!)
        _spotlight("brakelights", "bp_cab_13", "bp_cab_14", "bp_cab_10", [0.0, 0.65, 1.88], [-4, 0, 0], [255, 18, 12], 1200, 14, 0, 95, "stratos_lightbar_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.055),
        _spotlight("stratos_lightbar_active", "bp_cab_13", "bp_cab_14", "bp_cab_10", [0.36, 0.64, 1.87], [-5, 0, 0], [255, 125, 10], 950, 16, 0, 95, "stratos_lightbar_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
        _spotlight("stratos_lightbar_active", "bp_cab_13", "bp_cab_14", "bp_cab_10", [-0.36, 0.64, 1.87], [-5, 0, 0], [255, 125, 10], 950, 16, 0, 95, "stratos_lightbar_R_break", False, "/art/special/BNG_light_cookie_generic_led.color.png", 0.045),
    ]

    gauge_electrics = [
        "ignitionLevel", "rpm", "rpmTacho", "wheelspeed", "gear", "fuel", "watertemp",
        "boost", "stratos_boost_psi", "signal_L", "signal_R", "lowbeam", "highbeam",
        "fog", "lightbar", "stratos_lightbar_active", "hazard", "hazard_enabled",
        "parkingbrake", "hasABS", "absActive", "stratos_abs_active",
        "tcs", "tcsActive", "stratos_tcs_active", "stratos_tcs_disabled",
        "esc", "escActive", "stratos_esc_active", "stratos_esc_disabled",
        "transfercase_state", "stratos_horn_active", "checkengine", "odometer",
        "stratos_drivemode_name", "stratos_drivemode_color",
    ]
    nav_electrics = [
        "ignitionLevel", "wheelspeed", "watertemp", "fuel", "transfercase_state",
        "lowbeam", "highbeam", "fog", "lightbar", "stratos_lightbar_active", "hazard", "hazard_enabled",
        "absActive", "stratos_abs_active", "stratos_tcs_active", "stratos_esc_active",
        "stratos_pos_x", "stratos_pos_y", "stratos_heading_deg",
        "stratos_pitch_deg", "stratos_roll_deg", "stratos_g_lat", "stratos_g_lon",
        "stratos_drivemode_name", "stratos_drivemode_color",
    ]

    return {
        "stratos_electronics_pack": {
            "information": {
                "authors": "Project Stratos",
                "name": "Phase 12 Production Electronics, Live Displays & Lighting Suite",
                "value": 8500,
            },
            "slotType": "stratos_mod",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["paint_design", ["paint_design"], [], "stratos_skin_factory", "Paint & Surface Finish"],
                ["stratos_DSE", ["stratos_DSE"], [], "stratos_DSE", "Driving & Safety Electronics (DSE)"],
                ["stratos_lighting", ["stratos_lighting"], [], "stratos_lighting_full", "Functional LED Lighting & Roof Lightbar"],
                ["stratos_instruments_live", ["stratos_instruments_live"], [], "stratos_instruments_live", "Live HTML5 Digital Instruments & Switches"],
                ["soundscape_horn", ["soundscape_horn"], [], "soundscape_horn_126", "Off-Road Dual-Tone Horn"],
            ],
        },
        "stratos_DSE": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Driving & Safety Electronics (CMU / ESC / TCS / Drive Modes)",
                "value": 2400,
            },
            "slotType": "stratos_DSE",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["stratos_DSE_ESC", ["stratos_DSE_ESC"], [], "stratos_DSE_ESC", "Electronic Stability Control (ESC)"],
                ["stratos_DSE_TC", ["stratos_DSE_TC"], [], "stratos_DSE_TC", "Traction Control (TCS)"],
                ["stratos_DSE_drivemodes", ["stratos_DSE_drivemodes"], [], "stratos_DSE_drivemodes", "Selectable Prerunner Drive Modes"],
            ],
            "controller": [
                ["fileName"],
                ["drivingDynamics/CMU", {"name": "CMU"}],
                ["drivingDynamics/sensors/sensorHub"],
                ["drivingDynamics/sensors/virtualSensors", {"name": "sensors"}],
                ["drivingDynamics/sensors/vehicleData", {"name": "vehicleData"}],
                ["drivingDynamics/supervisors/components/motorTorqueControl", {"name": "motorTorqueControl"}],
                ["drivingDynamics/supervisors/components/brakeControl", {"name": "brakeControl"}],
                ["postCrashBrake", {"brakeThreshold": 60}],
            ],
            "vehicleData": {
                "skewStiffnessFront": 215000,
                "skewStiffnessRear": 235000,
            },
        },
        "stratos_DSE_ESC": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Yaw Stability Control (ESC)",
                "value": 900,
            },
            "slotType": "stratos_DSE_ESC",
            "controller": [
                ["fileName"],
                ["drivingDynamics/supervisors/yawControl", {"name": "yawControl"}],
                ["drivingDynamics/supervisors/yawProviders/STMEstimate"],
            ],
            "brakeControl": {
                "useForYawControl": True,
                "yawControl": {
                    "PIDSettings": [
                        ["type", "kP", "kI", "kD", "integralInCoef", "integralOutCoef"],
                        ["yawAV", 1.8, 0.45, 0.0, 80, 10],
                        ["slipAngle", 1.6, 0.8, 0.0, 10, 1],
                    ],
                    "yawAVThreshold": 0.65,
                    "slipAngleThreshold": 0.08,
                },
            },
            "motorTorqueControl": {
                "useForYawControl": True,
                "yawControl": {
                    "yawControlledMotors": ["mainEngine"],
                    "PIDSettings": [
                        ["type", "kP", "kI", "kD", "integralInCoef", "integralOutCoef"],
                        ["yawAV", 1.8, 0.45, 0.0, 80, 10],
                        ["slipAngle", 1.6, 0.8, 0.0, 10, 1],
                    ],
                    "yawAVThreshold": 0.55,
                    "slipAngleThreshold": 0.06,
                },
            },
        },
        "stratos_DSE_TC": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Off-Road & Street Traction Control (TCS)",
                "value": 900,
            },
            "slotType": "stratos_DSE_TC",
            "controller": [
                ["fileName"],
                ["drivingDynamics/supervisors/tractionControl", {"name": "tractionControl"}],
                ["drivingDynamics/supervisors/slipProviders/virtualSpeedSlip"],
            ],
            "tractionControl": {
                "tractionControlledMotors": ["mainEngine"],
            },
            "motorTorqueControl": {
                "useForTractionControl": True,
                "tractionControl": {
                    "wheelGroupSettings": [
                        ["motorName", "slipThreshold", "kP", "kI", "kD", "integralInCoef", "integralOutCoef"],
                        ["mainEngine", 0.22, 2.2, 1.4, 0.05, 16, 12],
                    ]
                },
            },
            "brakeControl": {
                "useForTractionControl": True,
                "tractionControl": {
                    "wheelGroupSettings": [
                        ["motorName", "slipThreshold", "slipRangeThreshold", "maxVelocity", "kP", "kI", "kD", "integralInCoef", "integralOutCoef"],
                        ["mainEngine", 0.14, 0.12, 35, 1.2, 1.6, 0, 18, 4],
                    ]
                },
            },
        },
        "stratos_DSE_drivemodes": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos 5-Mode Prerunner Drive Selector (Baja / Street / Sport / Crawl / Off)",
                "value": 600,
            },
            "slotType": "stratos_DSE_drivemodes",
            "controller": [
                ["fileName"],
                ["driveModes"],
            ],
            "driveModes": {
                "uiName": "Stratos Drive Mode",
                "quickAccessTitle": "Drive Mode",
                "enabledModes": enabled_keys,
                "defaultMode": "baja",
                "defaultSettings": [
                    ["type"],
                    ["transmission", {"defaultForwardMode": "S"}],
                    ["supercharger", {"name": "mainEngine", "bypassPressure": 9999}],
                    ["controller", {"controllerName": "tractionControl", "isEnabled": True}],
                    ["controller", {"controllerName": "yawControl", "isEnabled": True}],
                    ["controller", {"controllerName": "motorTorqueControl"}],
                    ["controller", {"controllerName": "brakeControl"}],
                ],
                "modes": dm_modes,
            },
        },
        "stratos_brake_F_elec": brake_f,
        "stratos_brake_R_elec": brake_r,
        "stratos_lighting_full": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Multi-Circuit LED Lighting & Roof Lightbar",
                "value": 3200,
            },
            "slotType": "stratos_lighting",
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_elec_hl_drl_L", ["stratos_bp_fenderL"], [], {"deformGroup": "stratos_hl_L_break", "deformMaterialBase": "stratos_elec_hl_drl_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_low_L", ["stratos_bp_fenderL"], [], {"deformGroup": "stratos_hl_L_break", "deformMaterialBase": "stratos_elec_hl_low_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_high_L", ["stratos_bp_fenderL"], [], {"deformGroup": "stratos_hl_L_break", "deformMaterialBase": "stratos_elec_hl_high_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_sig_L", ["stratos_bp_fenderL"], [], {"deformGroup": "stratos_hl_L_break", "deformMaterialBase": "stratos_elec_hl_sig_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_drl_R", ["stratos_bp_fenderR"], [], {"deformGroup": "stratos_hl_R_break", "deformMaterialBase": "stratos_elec_hl_drl_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_low_R", ["stratos_bp_fenderR"], [], {"deformGroup": "stratos_hl_R_break", "deformMaterialBase": "stratos_elec_hl_low_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_high_R", ["stratos_bp_fenderR"], [], {"deformGroup": "stratos_hl_R_break", "deformMaterialBase": "stratos_elec_hl_high_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_hl_sig_R", ["stratos_bp_fenderR"], [], {"deformGroup": "stratos_hl_R_break", "deformMaterialBase": "stratos_elec_hl_sig_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_mir_sig_L", ["stratos_bp_doorL"]],
                ["stratos_elec_mir_sig_R", ["stratos_bp_doorR"]],
                ["stratos_elec_tl_run_L", ["stratos_bp_bedL"], [], {"deformGroup": "stratos_tl_L_break", "deformMaterialBase": "stratos_elec_tl_run_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_tl_sig_L", ["stratos_bp_bedL"], [], {"deformGroup": "stratos_tl_L_break", "deformMaterialBase": "stratos_elec_tl_sig_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_tl_rev_L", ["stratos_bp_bedL"], [], {"deformGroup": "stratos_tl_L_break", "deformMaterialBase": "stratos_elec_tl_rev_L", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_tl_run_R", ["stratos_bp_bedR"], [], {"deformGroup": "stratos_tl_R_break", "deformMaterialBase": "stratos_elec_tl_run_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_tl_sig_R", ["stratos_bp_bedR"], [], {"deformGroup": "stratos_tl_R_break", "deformMaterialBase": "stratos_elec_tl_sig_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_tl_rev_R", ["stratos_bp_bedR"], [], {"deformGroup": "stratos_tl_R_break", "deformMaterialBase": "stratos_elec_tl_rev_R", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_lightbar_F_led", ["stratos_bp_cab"], [], {"deformGroup": "stratos_lightbar_F_break", "deformMaterialBase": "stratos_elec_lightbar_F_led", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_lightbar_R_chmsl", ["stratos_bp_cab"], [], {"deformGroup": "stratos_lightbar_R_break", "deformMaterialBase": "stratos_elec_lightbar_R_chmsl", "deformMaterialDamaged": "stratos_elec_backing_off"}],
                ["stratos_elec_lightbar_R_chase", ["stratos_bp_cab"], [], {"deformGroup": "stratos_lightbar_R_break", "deformMaterialBase": "stratos_elec_lightbar_R_chase", "deformMaterialDamaged": "stratos_elec_backing_off"}],
            ],
            "beams": [
                ["id1:", "id2:"],
                {"beamType": "|NORMAL", "beamPrecompression": 1.0, "beamLongBound": 1.0, "beamShortBound": 1.0, "beamSpring": 100, "beamDamp": 1, "beamDeform": 8000, "beamStrength": 20000, "deformationTriggerRatio": 0.05},
                ["bp_fenderL_0", "bp_fenderL_5", {"deformGroup": "stratos_hl_L_break", "deformLimitExpansion": ""}],
                ["bp_fenderR_0", "bp_fenderR_5", {"deformGroup": "stratos_hl_R_break", "deformLimitExpansion": ""}],
                ["bp_bedL_6", "bp_bedL_13", {"deformGroup": "stratos_tl_L_break", "deformLimitExpansion": ""}],
                ["bp_bedR_6", "bp_bedR_13", {"deformGroup": "stratos_tl_R_break", "deformLimitExpansion": ""}],
                ["bp_cab_6", "bp_cab_8", {"deformGroup": "stratos_lightbar_F_break", "deformLimitExpansion": ""}],
                ["bp_cab_12", "bp_cab_14", {"deformGroup": "stratos_lightbar_R_break", "deformLimitExpansion": ""}],
            ],
            "glowMap": {
                # Silence static Phase 07 backing LED materials so only active Phase 12 circuits glow
                "stratos_led_white": {"simpleFunction": {"stratos_backing_off": 1}, "off": "stratos_elec_backing_off", "on": "stratos_elec_backing_off"},
                "stratos_led_amber": {"simpleFunction": {"stratos_backing_off": 1}, "off": "stratos_elec_backing_off", "on": "stratos_elec_backing_off"},
                "stratos_led_red": {"simpleFunction": {"stratos_backing_off": 1}, "off": "stratos_elec_backing_off", "on": "stratos_elec_backing_off"},
                # Independent per-circuit exterior LED glowMaps (DRL full day 2400 nits / dimmed 1200 nits with headlights)
                "stratos_elec_hl_drl_L": {"simpleFunction": {"stratos_drl_night": 0.49, "stratos_drl": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_drl_dim", "on_intense": "stratos_elec_drl_on"},
                "stratos_elec_hl_drl_R": {"simpleFunction": {"stratos_drl_night": 0.49, "stratos_drl": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_drl_dim", "on_intense": "stratos_elec_drl_on"},
                "stratos_elec_hl_low_L": {"simpleFunction": {"lowbeam": 0.49, "highbeam": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_low_on", "on_intense": "stratos_elec_high_on"},
                "stratos_elec_hl_low_R": {"simpleFunction": {"lowbeam": 0.49, "highbeam": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_low_on", "on_intense": "stratos_elec_high_on"},
                "stratos_elec_hl_high_L": {"simpleFunction": {"highbeam": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_high_on", "on_intense": "stratos_elec_high_on"},
                "stratos_elec_hl_high_R": {"simpleFunction": {"highbeam": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_high_on", "on_intense": "stratos_elec_high_on"},
                "stratos_elec_hl_sig_L": {"simpleFunction": {"signal_L": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_hl_sig_R": {"simpleFunction": {"signal_R": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_mir_sig_L": {"simpleFunction": {"signal_L": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_mir_sig_R": {"simpleFunction": {"signal_R": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_tl_run_L": {"simpleFunction": {"lowhighbeam": 0.49, "brakelights": 1.0}, "off": "stratos_elec_red_off", "on": "stratos_elec_red_run", "on_intense": "stratos_elec_red_brake"},
                "stratos_elec_tl_run_R": {"simpleFunction": {"lowhighbeam": 0.49, "brakelights": 1.0}, "off": "stratos_elec_red_off", "on": "stratos_elec_red_run", "on_intense": "stratos_elec_red_brake"},
                "stratos_elec_tl_sig_L": {"simpleFunction": {"signal_L": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_tl_sig_R": {"simpleFunction": {"signal_R": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_amber_on", "on_intense": "stratos_elec_amber_on"},
                "stratos_elec_tl_rev_L": {"simpleFunction": {"reverse": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_rev_on", "on_intense": "stratos_elec_rev_on"},
                "stratos_elec_tl_rev_R": {"simpleFunction": {"reverse": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_rev_on", "on_intense": "stratos_elec_rev_on"},
                "stratos_elec_lightbar_F_led": {"simpleFunction": {"stratos_lightbar_active": 1.0}, "off": "stratos_elec_white_off", "on": "stratos_elec_lightbar_on", "on_intense": "stratos_elec_lightbar_on"},
                "stratos_elec_lightbar_R_chmsl": {"simpleFunction": {"brakelights": 1.0}, "off": "stratos_elec_red_off", "on": "stratos_elec_red_brake", "on_intense": "stratos_elec_red_brake"},
                "stratos_elec_lightbar_R_chase": {"simpleFunction": {"stratos_lightbar_active": 1.0}, "off": "stratos_elec_amber_off", "on": "stratos_elec_chase_on", "on_intense": "stratos_elec_chase_on"},
            },
            "props": spot_props,
        },
        "stratos_instruments_live": {
            "information": {
                "authors": "Project Stratos",
                "name": "Stratos Live HTML5 Cockpit Displays, Shift Bar & Animated Switches",
                "value": 2900,
            },
            "slotType": "stratos_instruments_live",
            "controller": [
                ["fileName"],
                ["stratosElectronics", {"name": "stratosElectronics", "defaultModeName": "BAJA", "defaultModeColor": "#FF6B1A", "defaultDialNorm": 0.0}],
                ["gauges/genericGauges", {"name": "gauge"}],
                ["gauges/genericGauges", {"name": "navGauge"}],
            ],
            "gauge": {
                "configuration": {
                    "materialName": "@stratos_gauges_screen",
                    "htmlPath": SPEC["displays"]["driver_cluster"]["html_path"],
                    "displayWidth": SPEC["displays"]["driver_cluster"]["width_px"],
                    "displayHeight": SPEC["displays"]["driver_cluster"]["height_px"],
                },
                "displayData": {"electrics": gauge_electrics},
            },
            "navGauge": {
                "configuration": {
                    "materialName": "@stratos_nav_screen",
                    "htmlPath": SPEC["displays"]["codriver_nav"]["html_path"],
                    "displayWidth": SPEC["displays"]["codriver_nav"]["width_px"],
                    "displayHeight": SPEC["displays"]["codriver_nav"]["height_px"],
                },
                "displayData": {"electrics": nav_electrics},
            },
            "soundscape": [
                ["name", "src"],
                ["indicatorStart", "event:>Vehicle>Interior>Indicator>POL_On"],
                ["indicatorStop", "event:>Vehicle>Interior>Indicator>POL_Off"],
                ["indLoop1", "event:>Vehicle>Interior>Indicator>FIPA_Click"],
                ["indLoop2", "event:>Vehicle>Interior>Indicator>FIPA_Clack"],
                ["LightOn", "event:>Vehicle>Interior>Light>AU5_Light_On"],
                ["LightOff", "event:>Vehicle>Interior>Light>AU5_Light_Off"],
                ["handbrakeDisengaged", "event:>Vehicle>Interior>Handbrake_Pedal>Pedal_04_Unlock"],
                ["handbrakeEngaging", "event:>Vehicle>Interior>Handbrake_Pedal>Pedal_04_Lock"],
                {"node:": "f0l"},
            ],
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                ["stratos_elec_screen_cluster", ["stratos_frame"]],
                ["stratos_elec_screen_nav", ["stratos_frame"]],
                ["stratos_elec_shift_bar", ["stratos_frame"]],
                ["stratos_elec_switch_leds", ["stratos_frame"]],
            ],
            "props": switch_props,
            "glowMap": {
                # Silence Phase 09 static shift-bar / map-light placeholder materials so only live Phase 12 LEDs glow
                "stratos_int_screen_cluster": {"simpleFunction": {"stratos_backing_off": 1}, "off": "stratos_elec_led_dark", "on": "stratos_elec_led_dark"},
                "stratos_int_screen_gps": {"simpleFunction": {"stratos_backing_off": 1}, "off": "stratos_elec_led_dark", "on": "stratos_elec_led_dark"},
                # Backlit analog tach face responds to headlights (uses unskinned base name so globalSkin resolves cleanly)
                "stratos_int_graphics": {"simpleFunction": {"lowhighbeam": 1.0}, "off": "stratos_int_graphics", "on": "stratos_int_graphics_backlit"},
                # 7 progressive RPM shift LEDs
                "stratos_shift_led_1": {"simpleFunction": {"stratos_shift_led_1": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_green_on"},
                "stratos_shift_led_2": {"simpleFunction": {"stratos_shift_led_2": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_green_on"},
                "stratos_shift_led_3": {"simpleFunction": {"stratos_shift_led_3": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_green_on"},
                "stratos_shift_led_4": {"simpleFunction": {"stratos_shift_led_4": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_amber_on"},
                "stratos_shift_led_5": {"simpleFunction": {"stratos_shift_led_5": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_amber_on"},
                "stratos_shift_led_6": {"simpleFunction": {"stratos_shift_led_6": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_red_on"},
                "stratos_shift_led_7": {"simpleFunction": {"stratos_shift_led_7": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_red_on"},
                # 6 cockpit toggle status LEDs + start ring + hazard button
                "stratos_sw_led_ign": {"simpleFunction": {"stratos_sw_ign": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_shift_green_on"},
                "stratos_sw_led_lights": {"simpleFunction": {"stratos_sw_lights": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_cyan_on"},
                "stratos_sw_led_lightbar": {"simpleFunction": {"stratos_sw_lightbar": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_orange_on"},
                "stratos_sw_led_hazard": {"simpleFunction": {"stratos_sw_hazard": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_red_on"},
                "stratos_sw_led_4wd": {"simpleFunction": {"stratos_sw_4wd": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_orange_on"},
                "stratos_sw_led_esc": {"simpleFunction": {"stratos_sw_esc": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_yellow_on"},
                "stratos_sw_ring_start": {"simpleFunction": {"stratos_start_ring": 1.0}, "off": "stratos_elec_led_dark", "on": "stratos_elec_sw_orange_on"},
                "stratos_sw_hazard_cap": {"simpleFunction": {"hazard": 1.0, "hazard_enabled": 0.49}, "off": "stratos_elec_red_off", "on": "stratos_elec_sw_red_on", "on_intense": "stratos_elec_red_brake"},
            },
        },
    }


def build_configs() -> dict[str, dict]:
    base_pc = json.loads((MOD_DIR / "materials_factory.pc").read_text(encoding="utf-8"))

    pc_baja = copy.deepcopy(base_pc)
    pc_baja["parts"]["stratos_mod"] = "stratos_electronics_pack"
    pc_baja["parts"]["stratos_brake_F"] = "stratos_brake_F_elec"
    pc_baja["parts"]["stratos_brake_R"] = "stratos_brake_R_elec"
    pc_baja["parts"]["stratos_DSE"] = "stratos_DSE"
    pc_baja["parts"]["stratos_DSE_ESC"] = "stratos_DSE_ESC"
    pc_baja["parts"]["stratos_DSE_TC"] = "stratos_DSE_TC"
    pc_baja["parts"]["stratos_DSE_drivemodes"] = "stratos_DSE_drivemodes"
    pc_baja["parts"]["stratos_lighting"] = "stratos_lighting_full"
    pc_baja["parts"]["stratos_instruments_live"] = "stratos_instruments_live"
    pc_baja["parts"]["soundscape_horn"] = "soundscape_horn_126"
    pc_baja["parts"]["paint_design"] = "stratos_skin_factory"

    pc_wear = copy.deepcopy(pc_baja)
    pc_wear["parts"]["paint_design"] = "stratos_skin_baja_wear"

    info_baja = {
        "Configuration": "Prerunner Electronics (Factory PBR)",
        "Description": "Phase 12 full electronics suite: multi-circuit LED lighting + roof lightbar, dual-tone horn, live 60 FPS HTML5 cockpit cluster & Baja GPS/inclinometer displays, animated switches, 4-wheel ABS, ESC/TCS, and 5 selectable prerunner drive modes + 2WD/4WD.",
        "Drivetrain": "Selectable 4WD",
        "Fuel Type": "Gasoline",
        "Induction Type": "SC",
        "Power": 856,
        "Torque": 1052,
        "Transmission": "Automatic",
        "Weight": 2324,
        "Value": 148000,
        "Config Type": "Factory",
    }
    info_wear = copy.deepcopy(info_baja)
    info_wear["Configuration"] = "Prerunner Electronics (Baja Desert Wear)"
    info_wear["Description"] = "Phase 12 full electronics suite paired with Phase 11 Baja Desert Weathered PBR skin (stone-chip dust patina, wiper-arc windshield dust, and heat-cycled titanium exhaust)."
    info_wear["Config Type"] = "Custom"

    return {
        "electronics_baja.pc": pc_baja,
        "info_electronics_baja.json": info_baja,
        "electronics_wear.pc": pc_wear,
        "info_electronics_wear.json": info_wear,
    }


def build_phase12_mod_files() -> dict[str, dict]:
    out = {
        "electronics.materials.json": build_electronics_materials(),
        "stratos_electronics.jbeam": build_electronics_jbeam(),
    }
    out.update(build_configs())
    return out


def deploy_to_beamng() -> None:
    USER_DEPLOY.mkdir(parents=True, exist_ok=True)
    for rel in (
        "electronics.materials.json",
        "stratos_electronics.jbeam",
        "stratos_electronics.dae",
        "electronics_baja.pc",
        "info_electronics_baja.json",
        "electronics_wear.pc",
        "info_electronics_wear.json",
        "lua/controller/stratosElectronics.lua",
        "ui/gauges_screen.html",
        "ui/nav_screen.html",
    ):
        src = MOD_DIR / rel
        if not src.exists():
            raise FileNotFoundError(f"Missing Phase 12 artifact to deploy: {src}")
        dst = USER_DEPLOY / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    print(f"Deployed 10 Phase 12 electronics files to {USER_DEPLOY}")


def main() -> None:
    files = build_phase12_mod_files()
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        nl = "\r\n" if p.suffix == ".json" else "\n"
        p.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    print(
        f"Generated {len(files)} Phase 12 mod files in {MOD_DIR} | "
        f"{len(files['electronics.materials.json'])} PBR materials | "
        f"{len(files['stratos_electronics.jbeam'])} JBeam parts"
    )
    if "--deploy" in sys.argv:
        deploy_to_beamng()


if __name__ == "__main__":
    main()
