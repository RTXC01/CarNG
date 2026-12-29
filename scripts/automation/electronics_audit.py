"""Phase 12 Electronics audit & evidence integrator for Project Stratos.

Validates:
- Frozen Phase 01-11 parent SHA-256 locks (`vehicle_spec`, `hardpoints`, `STRATOS_MASTER`,
  `STRATOS_EXTERIOR`, `STRATOS_MECHANICAL`, `STRATOS_INTERIOR`, `STRATOS_BODY`,
  `STRATOS_MATERIALS`, `pbr.materials.json`).
- Blender Phase 12 production assets (`STRATOS_ELECTRONICS_SOURCE.blend`,
  `STRATOS_ELECTRONICS.blend`, `stratos_electronics.dae`): `29` watertight meshes,
  `0` non-manifold edges, `0` OOB/collapsed UVs, `0` prior-DAE name collisions,
  `0` cockpit switch/screen BVH overlaps, and driver-eye sightline visibility of
  redesigned cluster zones (`>= 90%` on every zone, `100%` on header/RPM/speed/telltales/ignition-off).
- Deterministic reproducibility of all 6 generated Phase 12 JSON/JBeam/PC mod files,
  `62` additive PBR v1.5 materials (`0` key collisions, `0` missing textures), and
  `stratosElectronics.lua` + `ui/gauges_screen.html` + `ui/nav_screen.html`.
- Complete programmatic live BeamNG.drive 0.41 Gridmap V2 verification: day & night-dimmed
  DRLs, low/high/roof lightbar, independent signals/hazards/brake/reverse, crash `deformGroup`
  headlight outage, horn, live HTML5 displays & 7-LED shift bar, ignition off/on, 5-mode
  drive selector with explicit TCS/ESC disabled flags + 2WD/4WD transfer case, speed-matched
  2WD 4-wheel ABS A/B (`ON` vs `OFF`) + 4WD Baja ABS reference, live TCS/ESC A/B (`STREET`
  vs `ALL OFF`), `electronics_wear`, and `materials_factory` backward compatibility.
"""
from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_electronics as elec_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
SPEC_PATH = ROOT / "engineering" / "electronics" / "electronics_spec.json"
MESH_REPORT = ROOT / "tests" / "validation" / "electronics_mesh.json"
LIVE_REPORT = ROOT / "tests" / "validation" / "electronics_live.json"
DYN_TRACES = ROOT / "tests" / "validation" / "electronics_dyn_traces.json"
REPORT_PATH = ROOT / "tests" / "validation" / "electronics.json"

BLENDER_RENDERS = [
    "studio_night_lights_front3q.png",
    "studio_night_lights_rear3q.png",
    "studio_day_optics_detail.png",
    "studio_cockpit_displays_switches.png",
    "studio_cockpit_raking_switches.png",
    "studio_uv_screens_check.png",
    "telemetry_summary.png",
]

INGAME_RENDERS = [
    "ingame_night_drl_only.png",
    "ingame_night_lowbeam_leftsig.png",
    "ingame_night_highbeam_lightbar.png",
    "ingame_night_rear_brake_rev_haz.png",
    "ingame_cockpit_baja_rev_shift.png",
    "ingame_cockpit_street_2wd.png",
    "ingame_cockpit_nav_switches.png",
    "ingame_cockpit_ignition_off.png",
    "ingame_day_baja_drl.png",
    "ingame_night_crash_hl_break.png",
    "ingame_day_electronics_wear.png",
]

RENDER_FILES = BLENDER_RENDERS + INGAME_RENDERS

PRIOR_MAT_FILES = [
    "main.materials.json",
    "exterior.materials.json",
    "mechanical.materials.json",
    "interior.materials.json",
    "body.materials.json",
    "pbr.materials.json",
]

MAP_KEYS = (
    "baseColorMap",
    "normalMap",
    "roughnessMap",
    "metallicMap",
    "ambientOcclusionMap",
    "ambientOcclusionDetailMap",
    "clearCoatMap",
    "opacityMap",
    "emissiveMap",
    "colorPaletteMap",
)


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def verify_dae_and_mesh_report(spec: dict) -> dict:
    mesh_rep = load_json("tests/validation/electronics_mesh.json")
    mg = spec["mesh_gates"]
    assert mesh_rep["mesh_count"] == mg["expected_mesh_count"]
    assert 0 < mesh_rep["total_triangles"] <= mg["max_total_triangles"]
    assert mesh_rep["non_manifold_edges"] <= mg["max_non_manifold_edges"]
    assert mesh_rep["oob_uv_meshes"] <= mg["max_oob_uv_meshes"]
    assert mesh_rep["collapsed_uv_triangles"] <= mg["max_collapsed_uv_triangles"]
    assert len(mesh_rep["prior_dae_name_collisions"]) <= mg["max_dae_name_collisions_with_prior"]
    assert mesh_rep["switch_prop_overlaps"] <= mg["max_switch_prop_overlaps"]
    assert all(v > 0.0 for v in mesh_rep["clearance_mm"].values()), f"Non-positive clearance: {mesh_rep['clearance_mm']}"

    # Verify driver-eye BVH sightline visibility of redesigned cluster layout
    sight = mesh_rep["cluster_sightline_pct"]
    for z in ("header_bar", "rpm_bar", "digital_speed", "telltales_grid", "ignition_off_banner"):
        assert sight[z] == 100.0, f"Expected 100% visibility for {z}, got {sight[z]}"
    assert sight["vitals_bars"] >= 90.0 and sight["gear_card"] >= 95.0

    # Verify serialized Collada geometry count matches report
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    dae_root = ET.parse(MOD_DIR / "stratos_electronics.dae").getroot()
    dae_names = {g.attrib["name"] for g in dae_root.findall(".//c:geometry", ns)}
    assert len(dae_names) == mg["expected_mesh_count"]
    assert dae_names == set(mesh_rep["meshes"].keys())
    return mesh_rep


def verify_mod_files_and_materials() -> dict:
    expected = elec_gen.build_phase12_mod_files()
    mod_hashes: dict[str, str] = {}
    for fname, obj in sorted(expected.items()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing Phase 12 mod file: {p}"
        assert p.read_text(encoding="utf-8") == json.dumps(obj, indent=2) + "\n", f"Drifted Phase 12 mod file: {fname}"
        mod_hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)

    # Extra non-JSON Phase 12 mod assets
    for extra in (
        "stratos_electronics.dae",
        "lua/controller/stratosElectronics.lua",
        "ui/gauges_screen.html",
        "ui/nav_screen.html",
    ):
        p = MOD_DIR / extra
        assert p.exists() and p.stat().st_size > 200, f"Missing/empty Phase 12 asset: {p}"
        mod_hashes[f"mod/vehicles/stratos/{extra}"] = sha(p)

    # HTML5 screen required callbacks
    for ui_rel in ("ui/gauges_screen.html", "ui/nav_screen.html"):
        txt = (MOD_DIR / ui_rel).read_text(encoding="utf-8")
        for fn in ("window.setup", "window.updateData", "window.updateMode"):
            assert fn in txt, f"Missing {fn} callback in {ui_rel}"

    # Zero material key collisions with all 6 prior *.materials.json libraries
    prior_keys: set[str] = set()
    for mf in PRIOR_MAT_FILES:
        prior_keys.update(load_json(f"mod/vehicles/stratos/{mf}").keys())
    emats = expected["electronics.materials.json"]
    overlap = sorted(set(emats.keys()) & prior_keys)
    assert not overlap, f"Duplicate material keys vs Phase 05-11: {overlap}"
    assert len(emats) == 62 and "stratos_elec_drl_dim" in emats

    # Zero missing textures across electronics.materials.json (allowing @ HTML textures)
    missing: list[str] = []
    html_textures: list[str] = []
    for mname, mobj in emats.items():
        assert mobj.get("version") == 1.5 and mobj.get("dynamicCubemap") is True
        for st in mobj.get("Stages", []):
            if not isinstance(st, dict):
                continue
            for k in MAP_KEYS:
                val = st.get(k)
                if not val:
                    continue
                if val.startswith("@"):
                    html_textures.append(val)
                elif val.startswith("/vehicles/stratos/"):
                    rel = val[len("/vehicles/stratos/") :]
                    if not (MOD_DIR / rel).exists():
                        missing.append(f"{mname}:{k}->{val}")
                else:
                    missing.append(f"{mname}:{k}->{val}")
    assert not missing, f"Missing textures in electronics.materials.json: {missing}"
    assert set(html_textures) == {"@stratos_gauges_screen", "@stratos_nav_screen"}

    # Verify JBeam parts, glowMap circuits, spotLights (max 2 concurrent shadow casters), ABS, DSE, horn
    jb = expected["stratos_electronics.jbeam"]
    assert set(jb.keys()) == {
        "stratos_electronics_pack",
        "stratos_DSE",
        "stratos_DSE_ESC",
        "stratos_DSE_TC",
        "stratos_DSE_drivemodes",
        "stratos_brake_F_elec",
        "stratos_brake_R_elec",
        "stratos_lighting_full",
        "stratos_instruments_live",
    }
    spot_count = len(jb["stratos_lighting_full"]["props"]) - 1
    switch_count = len(jb["stratos_instruments_live"]["props"]) - 1
    glow_count = len(jb["stratos_lighting_full"]["glowMap"]) + len(jb["stratos_instruments_live"]["glowMap"])
    assert spot_count == 21
    assert switch_count == 6
    assert glow_count == 40
    assert jb["stratos_instruments_live"]["glowMap"]["stratos_int_graphics"]["simpleFunction"] == {"lowhighbeam": 1.0}
    assert jb["stratos_instruments_live"]["glowMap"]["stratos_int_graphics"]["off"] == "stratos_int_graphics"

    return {
        "electronics_material_count": len(emats),
        "duplicate_keys_with_prior_materials": 0,
        "missing_texture_count": 0,
        "html_textures": sorted(set(html_textures)),
        "jbeam_part_count": len(jb),
        "spotlight_count": spot_count,
        "animated_switch_prop_count": switch_count,
        "glowmap_circuit_count": glow_count,
        "mod_files_sha256": mod_hashes,
    }


def assert_live_gates(live: dict, mod_info: dict) -> dict:
    assert live["instability_events"] == 0
    assert live["vehicle_lua_material_errors"] == 0
    assert live["missing_textures"] == 0

    sb = live["spawn_baja"]
    assert sb["nodes"] == 618 and sb["beams"] == 3694 and sb["flexbodies"] == 197
    assert sb["props"] == 41 and sb["mirrors"] == 3
    assert abs(sb["wet_mass_kg"] - 2324.34) < 0.5
    assert sb["broken_beams"] == 0 and sb["deformed_beams"] == 0
    assert sb["has_abs"] and sb["has_tcs"] and sb["has_esc"] and sb["has_stratos_electronics_lua"]
    assert sb["default_drive_mode"] == "baja" and sb["default_transfercase"] == "4wd"

    lt = live["lighting_and_indicators"]
    assert all(
        lt[k] is True
        for k in (
            "drl_day_verified",
            "lowbeam_and_night_drl_dim_verified",
            "left_signal_only_verified",
            "highbeam_and_roof_lightbar_verified",
            "right_signal_only_verified",
            "rear_brake_rev_hazard_verified",
            "crash_deformgroup_hl_L_break_verified",
        )
    )
    assert lt["broken_beams_after_hl_break"] == 1

    hn = live["horn_and_soundscape"]
    assert hn["horn_part"] == "soundscape_horn_126" and hn["horn_input_verified"] is True

    inst = live["instruments_and_switches"]
    assert inst["peak_rev_rpm"] >= 6500.0 and inst["peak_rev_boost_psi"] >= 10.0
    assert inst["shift_led_7_active_on_rev"] is True
    assert inst["ignition_off_dark_verified"] is True and inst["ignition_restart_verified"] is True

    dm = live["drive_modes_and_transfercase"]
    modes = dm["modes_verified"]
    assert [m["key"] for m in modes] == ["baja", "street", "sport", "crawl", "off"]
    assert [m["dial"] for m in modes] == [0, 0.25, 0.5, 0.75, 1]
    assert [m["tcsDisabled"] for m in modes] == [False, False, False, False, True]
    assert [m["escDisabled"] for m in modes] == [False, False, False, True, True]
    assert [m["swEscLit"] for m in modes] == [True, True, True, True, False]
    assert dm["transfercase_2wd"]["dev"] == "disconnected" and dm["transfercase_2wd"]["state"] == 1
    assert dm["transfercase_4wd"]["dev"] == "connected" and dm["transfercase_4wd"]["state"] == 0

    # Speed-matched 2WD 4-wheel ABS A/B gate (+ 4WD Baja reference)
    ab = live["abs_dynamic_comparison"]
    assert ab["entry_speed_delta_kmh"] <= 2.0
    assert ab["abs_on_2wd"]["absActiveFrames"] >= 60 and ab["abs_on_2wd"]["brokenBeams"] == 0
    assert ab["abs_off_2wd"]["absActiveFrames"] == 0 and ab["abs_off_2wd"]["brokenBeams"] == 0
    assert ab["abs_on_2wd_locked_fraction_pct"] < ab["abs_off_2wd_locked_fraction_pct"] * 0.5
    assert ab["abs_on_2wd_steer_authority_deg"] > ab["abs_off_2wd_steer_authority_deg"] * 3.0
    assert ab["abs_on_4wd_baja"]["absActiveFrames"] >= 40 and ab["abs_on_4wd_baja"]["brokenBeams"] == 0

    # Live dynamic TCS & ESC A/B gate
    te = live["tcs_esc_dynamic_comparison"]
    assert te["street_on"]["tcsActiveFrames"] >= 100 and te["street_on"]["escActiveFrames"] >= 40
    assert te["street_on"]["ycBrakeFrames"] >= 20 and te["street_on"]["brokenBeams"] == 0
    assert te["all_off"]["tcsActiveFrames"] == 0 and te["all_off"]["escActiveFrames"] == 0 and te["all_off"]["brokenBeams"] == 0
    assert te["peak_wheelspin_reduction_pct"] >= 50.0
    assert te["peak_yaw_rate_reduction_pct"] >= 35.0

    # Baja wear & Phase 11 backward compatibility
    ew = live["electronics_wear_config"]
    assert ew["nodes"] == 618 and ew["beams"] == 3694 and ew["broken_beams"] == 0 and ew["hasABS"] == 1
    bc = live["backward_compat_materials_factory"]
    assert bc["nodes"] == 618 and bc["beams"] == 3688 and bc["flexbodies"] == 174 and bc["broken_beams"] == 0

    # Reconcile deployed file hashes and live capture hashes
    assert live["captures"] == {k: sha(ROOT / "renders/electronics" / k) for k in INGAME_RENDERS}
    expected_dep = {k[len("mod/vehicles/stratos/") :]: v for k, v in mod_info["mod_files_sha256"].items()}
    assert live["deployed_mod_files"] == expected_dep

    return {
        "mesh_uv_clearance_and_sightline_pass": True,
        "materials_and_jbeam_reproducible_pass": True,
        "lighting_indicators_drl_dim_crash_break_pass": True,
        "horn_and_soundscape_pass": True,
        "live_html5_displays_and_switches_pass": True,
        "abs_speed_matched_on_vs_off_dynamic_pass": True,
        "tcs_esc_street_vs_off_dynamic_pass": True,
        "drive_modes_and_transfercase_pass": True,
        "wear_and_backward_compat_pass": True,
    }


def build_report() -> dict:
    spec = load_json("engineering/electronics/electronics_spec.json")
    mesh_rep = verify_dae_and_mesh_report(spec)
    mod_info = verify_mod_files_and_materials()
    live = load_json("tests/validation/electronics_live.json")
    gates = assert_live_gates(live, mod_info)

    # Verify frozen Phase 01-11 parent SHA-256 locks
    parent = load_json("tests/validation/materials.json")
    frozen_parents = {}
    for k, rec in spec["frozen_parents"].items():
        actual = sha(rec["path"])
        assert actual == rec["sha256"], f"Frozen parent modified: {k}"
        frozen_parents[k] = {"path": rec["path"], "sha256": actual}
    for k in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend", "mechanical_blend", "interior_blend", "body_blend"):
        assert frozen_parents[k] == parent["frozen_parents"][k], f"Parent chain mismatch: {k}"
    assert frozen_parents["materials_blend"] == parent["blender_assets"]["materials_showcase_blend"]
    assert frozen_parents["pbr_materials_json"]["sha256"] == parent["mod_files_sha256"]["mod/vehicles/stratos/pbr.materials.json"]

    mod_summary = {k: v for k, v in mod_info.items() if k != "mod_files_sha256"}
    return {
        "phase": "12_electronics",
        "status": "PHASE_12_ELECTRONICS_COMPLETE_READY_FOR_PHASE_13_POWERTRAIN_AUDIO",
        "inputs": {
            "engineering/electronics/electronics_spec.json": sha(SPEC_PATH),
            "scripts/blender/electronics.py": sha("scripts/blender/electronics.py"),
            "scripts/automation/generate_electronics.py": sha("scripts/automation/generate_electronics.py"),
            "scripts/automation/electronics_plots.py": sha("scripts/automation/electronics_plots.py"),
            "scripts/automation/electronics_audit.py": sha("scripts/automation/electronics_audit.py"),
            "scripts/beamng/phase12_dyn_runner.lua": sha("scripts/beamng/phase12_dyn_runner.lua"),
            "tests/validation/electronics_mesh.json": sha(MESH_REPORT),
            "tests/validation/electronics_live.json": sha(LIVE_REPORT),
            "tests/validation/electronics_dyn_traces.json": sha(DYN_TRACES),
        },
        "frozen_parents": frozen_parents,
        "blender_assets": {
            "source_blend": {
                "path": "blender/master/STRATOS_ELECTRONICS_SOURCE.blend",
                "sha256": sha("blender/master/STRATOS_ELECTRONICS_SOURCE.blend"),
            },
            "production_blend": {
                "path": "blender/production/STRATOS_ELECTRONICS.blend",
                "sha256": sha("blender/production/STRATOS_ELECTRONICS.blend"),
            },
        },
        "mod_files_sha256": mod_info["mod_files_sha256"],
        "mesh_summary": {
            "mesh_count": mesh_rep["mesh_count"],
            "total_triangles": mesh_rep["total_triangles"],
            "total_vertices": mesh_rep["total_vertices"],
            "non_manifold_edges": mesh_rep["non_manifold_edges"],
            "oob_uv_meshes": mesh_rep["oob_uv_meshes"],
            "collapsed_uv_triangles": mesh_rep["collapsed_uv_triangles"],
            "switch_prop_overlaps": mesh_rep["switch_prop_overlaps"],
            "prior_dae_name_collisions": mesh_rep["prior_dae_name_collisions"],
            "clearance_mm": mesh_rep["clearance_mm"],
            "cluster_sightline_pct": mesh_rep["cluster_sightline_pct"],
        },
        "electronics_summary": mod_summary,
        "beamng_live": live,
        "gate_results": gates,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    _ = stage
    saved = load_json("tests/validation/electronics.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/electronics.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/master/STRATOS_ELECTRONICS_SOURCE.blend": sha("blender/master/STRATOS_ELECTRONICS_SOURCE.blend"),
        "blender/production/STRATOS_ELECTRONICS.blend": sha("blender/production/STRATOS_ELECTRONICS.blend"),
        "tests/validation/electronics_mesh.json": sha("tests/validation/electronics_mesh.json"),
        "tests/validation/electronics_live.json": sha("tests/validation/electronics_live.json"),
        "tests/validation/electronics_dyn_traces.json": sha("tests/validation/electronics_dyn_traces.json"),
        "tests/validation/electronics.json": sha("tests/validation/electronics.json"),
        "tests/test_electronics.py": sha("tests/test_electronics.py"),
    }
    out.update(saved["mod_files_sha256"])
    for rf in RENDER_FILES:
        rel = f"renders/electronics/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        ms = rep["mesh_summary"]
        es = rep["electronics_summary"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} | "
            f"{ms['mesh_count']} meshes ({ms['total_triangles']} tris, 0 overlaps) | "
            f"{es['electronics_material_count']} PBR mats | {es['spotlight_count']} spotLights | "
            f"{es['glowmap_circuit_count']} glowMaps | {es['animated_switch_prop_count']} animated switches | "
            f"Speed-matched ABS/TCS/ESC/5-mode verified live"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 12 electronics ({len(tracked)} tracked artifacts).")
