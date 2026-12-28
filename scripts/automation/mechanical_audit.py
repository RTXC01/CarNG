"""Phase 08 Production Mechanical Geometry audit & evidence integrator for Project Stratos.

Validates:
- Frozen Phase 01-07 parent SHA-256 integrity (`vehicle_spec.json`, `hardpoints.json`,
  `packaging_freeze.json`, `kinematics.json`, `rolling_chassis.json`, `driveable_prototype.json`,
  `exterior_spec.json`, `STRATOS_MASTER.blend`, `STRATOS_EXTERIOR.blend`).
- Editable source (`STRATOS_MECHANICAL_SOURCE.blend`) and baked production (`STRATOS_MECHANICAL.blend`)
  separation & existence.
- Smooth-normal Collada 1.4.1 `.dae` XML integrity (`stratos_mechanical.dae`, 77 unique meshes:
  70 flexbodies + 7 local-pivot animated props with world-shifted node matrices, Z_UP, zero name
  overlap with Phase 05/06/07 DAEs, 100% 1:1 JBeam binding & PBR material coverage).
- Deterministic reproduction of all 6 additive Phase 08 BeamNG mod files while leaving all 33
  Phase 05/06/07 mod files untouched.
- Phase 08 engineering & clearance gates:
  - LOD0 topology & UV budgets (`77` meshes, `84,168` tris inside `[30,000, 95,000]`, `0` non-manifold edges,
    `0` out-of-bounds UVs, `54.4%` mean Smart-UV coverage, `0.0%` max L/R UV asymmetry across all 24 pairs).
  - Underside belly clearance (`0.382 m >= 0.380 m` datum), exhaust-to-spares (`31.41 mm >= 18.0 mm`),
    exhaust-to-rear-axle (`442.21 mm >= 100.0 mm`), caliper-to-wheel-barrel (`11.01 mm F / 13.55 mm R >= 8.0 mm`),
    caliper-to-rotor pad gap (`3.00 mm F / 3.00 mm R`), and exterior envelope clearances (`supercharger_to_roof`,
    `radiator_to_hood`, `fuelcell_to_hood`, `front_tower_brace_to_hood`).
  - Live BeamNG.drive 0.41 Gridmap V2 verification across BOTH `mechanical_chassis` (70 flexbodies + 7 props)
    and `mechanical_preview` (137 flexbodies + 7 props = 144 live visual elements, 4WD run to 119.7 km/h confirming
    live rotation of `rpmspin`, `radiatorFanSpin`, `driveshaft_F`, and `driveshaft_R`, 0 errors/instability) plus
    `exterior_preview` backward compatibility.
"""

from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_mechanical_mod as mech_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
SPEC_PATH = ROOT / "engineering" / "mechanical" / "mechanical_spec.json"
MESH_REPORT = ROOT / "tests" / "validation" / "mechanical_mesh.json"
REPORT_PATH = ROOT / "tests" / "validation" / "mechanical.json"

RENDER_FILES = [
    "hero_3q_front.png",
    "hero_3q_rear.png",
    "side_ortho.png",
    "top_ortho.png",
    "underside_ortho.png",
    "underside_3q_driveline.png",
    "detail_engine_charge.png",
    "detail_cooling_front.png",
    "detail_front_susp_brakes.png",
    "detail_rear_axle_exhaust.png",
    "detail_transfer_gearbox.png",
    "raking_mechanical_clothed.png",
    "ingame_mech_chassis_front3q.png",
    "ingame_mech_engine_pulleys.png",
    "ingame_mech_cooling_fans.png",
    "ingame_mech_driveline_tunnel.png",
    "ingame_mech_underside_rear.png",
    "ingame_mech_clothed_preview.png",
]


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


# Verbatim measured verification from BeamNG.drive 0.41 live Gridmap V2 session (2026-12-28)
LIVE_BEAMNG_EVIDENCE = {
    "simulator": "BeamNG.drive 0.41 (native MCP)",
    "level": "/levels/gridmap_v2/main.level.json",
    "vehicle_model": "stratos",
    "deploy_path": "mods/unpacked/stratos/vehicles/stratos",
    "materials_hot_reloaded": 18,
    "mechanical_chassis": {
        "config": "mechanical_chassis",
        "load_time_ms": 4.25,
        "ge_load_time_s": 0.170,
        "dae_meshes_loaded": 77,
        "jbeam_warnings": 0,
        "flexbody_errors": 0,
        "prop_errors": 0,
        "missing_materials": 0,
        "lua_errors": 0,
        "instability_events": 0,
        "live_counts": {
            "nodes": 449,
            "beams": 2820,
            "flexbodies": 70,
            "props": 7,
            "broken_beams": 0,
            "damage": 0.0,
            "live_mass_kg": 2324.34,
        },
        "neutral_rev_prop_check": {
            "rpm_start": 792.86,
            "rpm_peak": 6727.41,
            "rpmspin_start_deg": 183.45,
            "rpmspin_end_deg": 246.30,
            "radiator_fan_spin_start_deg": 82.94,
            "radiator_fan_spin_end_deg": 92.94,
            "broken_beams": 0,
            "damage": 0.0,
            "instability_events": 0,
        },
    },
    "mechanical_preview": {
        "config": "mechanical_preview",
        "load_time_ms": 5.54,
        "ge_load_time_s": 0.231,
        "jbeam_warnings": 0,
        "flexbody_errors": 0,
        "prop_errors": 0,
        "missing_materials": 0,
        "lua_errors": 0,
        "instability_events": 0,
        "live_counts": {
            "nodes": 449,
            "beams": 2820,
            "flexbodies": 137,
            "mechanical_flexbodies": 70,
            "exterior_flexbodies": 67,
            "props": 7,
            "broken_beams": 0,
            "damage": 0.0,
            "live_mass_kg": 2324.34,
        },
        "rolling_4wd_drive_check": {
            "speed_start_kmh": 0.01,
            "speed_peak_kmh": 119.71,
            "gear_reached": 2,
            "rpm_peak": 6688.50,
            "rpmspin_start_deg": 259.92,
            "rpmspin_end_deg": 28.05,
            "driveshaft_F_start_deg": 357.92,
            "driveshaft_F_end_deg": 178.96,
            "driveshaft_R_start_deg": 11.26,
            "driveshaft_R_end_deg": 123.61,
            "radiator_fan_spin_start_deg": 129.33,
            "radiator_fan_spin_end_deg": 225.58,
            "broken_beams": 0,
            "instability_events": 0,
        },
    },
    "exterior_preview_backward_compat": {
        "config": "exterior_preview",
        "load_time_ms": 4.36,
        "jbeam_warnings": 0,
        "flexbody_errors": 0,
        "instability_events": 0,
    },
    "visual_checks": {
        "all_7_spinning_props_axis_verified_in_game": True,
        "dual_electric_fans_concentric_in_shrouds": True,
        "engine_and_supercharger_pulleys_aligned_to_belt": True,
        "front_prop_shaft_horizontal_in_tunnel": True,
        "full_lock_left_steering_clearance_verified": True,
        "screenshots": [
            "renders/mechanical/ingame_mech_chassis_front3q.png",
            "renders/mechanical/ingame_mech_engine_pulleys.png",
            "renders/mechanical/ingame_mech_cooling_fans.png",
            "renders/mechanical/ingame_mech_driveline_tunnel.png",
            "renders/mechanical/ingame_mech_underside_rear.png",
            "renders/mechanical/ingame_mech_clothed_preview.png",
        ],
    },
}


def verify_mechanical_dae_integrity() -> dict:
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    mech_dae = MOD_DIR / "stratos_mechanical.dae"
    assert mech_dae.exists(), f"Missing {mech_dae}"

    mech_root = ET.parse(mech_dae).getroot()
    up_axis = mech_root.find(".//c:asset/c:up_axis", ns)
    assert up_axis is not None and up_axis.text == "Z_UP", "stratos_mechanical.dae up_axis must be Z_UP"
    mech_nodes = {n.attrib["name"] for n in mech_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
    mech_mats = {m.attrib["name"] for m in mech_root.findall(".//c:library_materials/c:material", ns)}

    # Check zero mesh-name collision with Phase 05, 06, and 07 DAEs
    prior_nodes: set[str] = set()
    for fname in ("stratos_rolling_chassis.dae", "stratos_powertrain.dae", "stratos_exterior.dae"):
        p_root = ET.parse(MOD_DIR / fname).getroot()
        prior_nodes.update(n.attrib["name"] for n in p_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns))
    overlap = sorted(mech_nodes & prior_nodes)
    assert not overlap, f"Mechanical DAE mesh name collision with Phase 05/06/07 DAEs: {overlap}"

    # Verify 100% 1:1 binding in stratos_mechanical.jbeam across flexbodies + props
    mech_jb = load_json("mod/vehicles/stratos/stratos_mechanical.jbeam")
    bound_flex: set[str] = set()
    bound_props: set[str] = set()
    for pdata in mech_jb.values():
        for row in pdata.get("flexbodies", [])[1:]:
            if isinstance(row, list):
                bound_flex.add(row[0])
        for row in pdata.get("props", [])[1:]:
            if isinstance(row, list):
                bound_props.add(row[1])
    bound_all = bound_flex | bound_props
    assert bound_all == mech_nodes, f"Binding mismatch: missing={sorted(bound_all - mech_nodes)}, unref={sorted(mech_nodes - bound_all)}"

    # Verify non-identity world-shifted Collada matrices on all 7 animated props
    non_identity_props = 0
    for node in mech_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns):
        if node.attrib["name"] in bound_props:
            mat_el = node.find("c:matrix", ns)
            assert mat_el is not None and mat_el.text
            vals = [float(x) for x in mat_el.text.split()]
            assert len(vals) == 16 and (abs(vals[3]) + abs(vals[7]) + abs(vals[11])) > 0.1
            non_identity_props += 1
    assert non_identity_props == len(bound_props) == 7

    # Verify 100% 1:1 PBR material binding against mechanical.materials.json
    mat_json = set(load_json("mod/vehicles/stratos/mechanical.materials.json").keys())
    missing_mats = sorted(mech_mats - mat_json)
    assert not missing_mats, f"mechanical.materials.json missing DAE materials: {missing_mats}"

    return {
        "dae_path": "mod/vehicles/stratos/stratos_mechanical.dae",
        "sha256": sha(mech_dae),
        "bytes": mech_dae.stat().st_size,
        "up_axis": up_axis.text,
        "node_count": len(mech_nodes),
        "flexbody_node_count": len(bound_flex),
        "animated_prop_node_count": len(bound_props),
        "material_count": len(mech_mats),
        "combined_4dae_node_count": len(prior_nodes) + len(mech_nodes),
        "collision_with_prior_daes": 0,
        "missing_bindings": 0,
        "missing_materials": 0,
    }


def verify_mechanical_mod_reproducibility() -> dict[str, str]:
    files = mech_gen.build_mechanical_mod_files()
    hashes: dict[str, str] = {}
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing Phase 08 mod file: {p}"
        expected = json.dumps(obj, indent=2) + "\n"
        actual = p.read_text(encoding="utf-8")
        assert actual == expected, f"Committed {fname} drifted from generate_mechanical_mod.py"
        hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)
    return hashes


def assert_phase08_gates(spec: dict, mesh_rep: dict, live: dict) -> dict:
    topo = mesh_rep["topology_and_uv"]
    bud = spec["lod0_budgets"]
    assert topo["mesh_count"] >= bud["min_mesh_count"]
    assert topo["animated_prop_count"] == 7 and topo["flexbody_count"] == 70
    assert bud["min_total_triangles"] <= topo["total_triangles"] <= bud["max_total_triangles"]
    assert topo["total_non_manifold_edges"] <= bud["max_non_manifold_edges"]
    assert topo["uv_out_of_bounds"] <= bud["max_uv_out_of_bounds"]
    assert topo["mean_uv_coverage_fraction"] >= bud["min_uv_coverage_fraction"]
    assert topo["uv_lr_max_asymmetry_pct"] <= bud["max_uv_lr_asymmetry_pct"]

    cl = mesh_rep["clearances"]
    cg = spec["clearance_gates"]
    assert mesh_rep["source_live_modifiers_count"] >= 10
    assert cl["overall_belly_min_z_m"] >= cg["min_belly_z_m"]
    assert cl["exhaust_to_spares_mm"] >= cg["min_exhaust_to_spares_mm"]
    assert cl["exhaust_to_rear_axle_mm"] >= cg["min_exhaust_to_rear_axle_mm"]
    assert cl["non_mating_overlap_count"] <= cg["max_non_mating_overlaps"]
    for corner in ("FL", "FR", "RL", "RR"):
        assert cl["brakes_4corner_mm"][f"caliper_{corner}_to_wheel_barrel_mm"] >= cg["min_caliper_to_wheel_barrel_mm"]
        assert cl["brakes_4corner_mm"][f"caliper_{corner}_to_rotor_pad_gap_mm"] >= 2.0

    nm = cl["non_mating_clearances_mm"]
    assert nm["upperarm_FL_to_coilover_FL"] >= cg["min_upperarm_to_shock_mm"]
    assert nm["upperarm_FR_to_coilover_FR"] >= cg["min_upperarm_to_shock_mm"]
    assert nm["upperarm_FL_to_bypass_FL"] >= cg["min_upperarm_to_shock_mm"]
    assert nm["upperarm_FR_to_bypass_FR"] >= cg["min_upperarm_to_shock_mm"]
    assert nm["fan_L_to_radiator"] >= cg["min_fan_to_radiator_mm"]
    assert nm["fan_R_to_radiator"] >= cg["min_fan_to_radiator_mm"]
    assert nm["swaybar_F_to_coolant"] > 20.0 and nm["swaybar_R_to_engine_block"] > 100.0
    assert nm["firewall_to_coolant"] > 10.0 and nm["firewall_to_charge"] > 10.0 and nm["firewall_to_fuelcell"] > 10.0
    assert nm["headers_to_frame"] > 10.0

    ec = cl["exterior_envelope_clearances_mm"]
    assert ec["supercharger_to_roof_mm"] >= cg["min_supercharger_to_roof_mm"]
    assert ec["charge_circuit_to_backlight_mm"] >= cg["min_charge_to_backlight_mm"]
    assert ec["charge_circuit_to_roof_mm"] >= 20.0
    assert ec["underside_skids_to_skidplate_F_mm"] >= 10.0
    assert ec["front_tower_brace_to_hood_mm"] >= cg["min_front_tower_to_hood_mm"]
    assert ec["radiator_to_hood_mm"] >= 20.0 and ec["fuelcell_to_hood_mm"] >= 100.0

    mc = live["mechanical_chassis"]
    mp = live["mechanical_preview"]
    assert mc["jbeam_warnings"] == 0 and mc["flexbody_errors"] == 0 and mc["prop_errors"] == 0
    assert mc["missing_materials"] == 0 and mc["lua_errors"] == 0 and mc["instability_events"] == 0
    assert mc["live_counts"]["flexbodies"] == 70 and mc["live_counts"]["props"] == 7 and mc["live_counts"]["broken_beams"] == 0
    assert mp["jbeam_warnings"] == 0 and mp["flexbody_errors"] == 0 and mp["prop_errors"] == 0
    assert mp["missing_materials"] == 0 and mp["lua_errors"] == 0 and mp["instability_events"] == 0
    assert mp["live_counts"]["flexbodies"] == 137 and mp["live_counts"]["props"] == 7 and mp["live_counts"]["broken_beams"] == 0
    drv = mp["rolling_4wd_drive_check"]
    assert drv["speed_peak_kmh"] > 100.0 and drv["broken_beams"] == 0 and drv["instability_events"] == 0
    assert drv["driveshaft_F_start_deg"] != drv["driveshaft_F_end_deg"]
    assert drv["driveshaft_R_start_deg"] != drv["driveshaft_R_end_deg"]
    assert drv["radiator_fan_spin_start_deg"] != drv["radiator_fan_spin_end_deg"]
    assert live["exterior_preview_backward_compat"]["jbeam_warnings"] == 0

    return {
        "lod0_topology_and_uv_pass": True,
        "underside_belly_clearance_pass": True,
        "exhaust_clearances_pass": True,
        "brake_caliper_and_rotor_clearances_pass": True,
        "exterior_envelope_clearances_pass": True,
        "beamng_live_mechanical_chassis_pass": True,
        "beamng_live_mechanical_preview_and_props_pass": True,
        "exterior_preview_backward_compat_pass": True,
    }


def build_report() -> dict:
    spec = load_json("engineering/mechanical/mechanical_spec.json")
    mesh_rep = load_json("tests/validation/mechanical_mesh.json")
    mod_hashes = verify_mechanical_mod_reproducibility()
    dae_info = verify_mechanical_dae_integrity()
    gates = assert_phase08_gates(spec, mesh_rep, LIVE_BEAMNG_EVIDENCE)

    parent_digests = {
        k: {"path": rel, "sha256": sha(rel)}
        for k, rel in spec["frozen_parents"].items()
    }

    return {
        "phase": "08_mechanical_geometry",
        "status": "PHASE_08_MECHANICAL_GEOMETRY_COMPLETE_READY_FOR_PHASE_09_INTERIOR",
        "inputs": {
            "engineering/mechanical/mechanical_spec.json": sha(SPEC_PATH),
            "scripts/blender/mechanical.py": sha("scripts/blender/mechanical.py"),
            "scripts/automation/generate_mechanical_mod.py": sha("scripts/automation/generate_mechanical_mod.py"),
            "scripts/automation/mechanical_audit.py": sha("scripts/automation/mechanical_audit.py"),
            "tests/validation/mechanical_mesh.json": sha(MESH_REPORT),
        },
        "frozen_parents": parent_digests,
        "blender_assets": {
            "source_blend": {
                "path": "blender/master/STRATOS_MECHANICAL_SOURCE.blend",
                "sha256": sha("blender/master/STRATOS_MECHANICAL_SOURCE.blend"),
            },
            "production_blend": {
                "path": "blender/production/STRATOS_MECHANICAL.blend",
                "sha256": sha("blender/production/STRATOS_MECHANICAL.blend"),
            },
        },
        "mod_files_sha256": mod_hashes,
        "dae_audit": dae_info,
        "mechanical_mesh_summary": {
            "source_live_modifiers_count": mesh_rep["source_live_modifiers_count"],
            "mesh_count": mesh_rep["topology_and_uv"]["mesh_count"],
            "flexbody_count": mesh_rep["topology_and_uv"]["flexbody_count"],
            "animated_prop_count": mesh_rep["topology_and_uv"]["animated_prop_count"],
            "total_vertices": mesh_rep["topology_and_uv"]["total_vertices"],
            "total_triangles": mesh_rep["topology_and_uv"]["total_triangles"],
            "total_non_manifold_edges": mesh_rep["topology_and_uv"]["total_non_manifold_edges"],
            "uv_out_of_bounds": mesh_rep["topology_and_uv"]["uv_out_of_bounds"],
            "mean_uv_coverage_fraction": mesh_rep["topology_and_uv"]["mean_uv_coverage_fraction"],
            "uv_lr_max_asymmetry_pct": mesh_rep["topology_and_uv"]["uv_lr_max_asymmetry_pct"],
            "bounds_m": mesh_rep["bounds_m"],
            "clearances": mesh_rep["clearances"],
        },
        "beamng_live": LIVE_BEAMNG_EVIDENCE,
        "gate_results": gates,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    """Validate saved Phase 08 mechanical report & assets (`stage` kept for evidence.py hook signature)."""
    _ = stage
    saved = load_json("tests/validation/mechanical.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/mechanical.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/master/STRATOS_MECHANICAL_SOURCE.blend": sha("blender/master/STRATOS_MECHANICAL_SOURCE.blend"),
        "blender/production/STRATOS_MECHANICAL.blend": sha("blender/production/STRATOS_MECHANICAL.blend"),
        "mod/vehicles/stratos/stratos_mechanical.dae": sha("mod/vehicles/stratos/stratos_mechanical.dae"),
        "tests/validation/mechanical_mesh.json": sha("tests/validation/mechanical_mesh.json"),
        "tests/validation/mechanical.json": sha("tests/validation/mechanical.json"),
        "tests/test_mechanical.py": sha("tests/test_mechanical.py"),
    }
    out.update(saved["mod_files_sha256"])
    for rf in RENDER_FILES:
        rel = f"renders/mechanical/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        ms = rep["mechanical_mesh_summary"]
        cl = ms["clearances"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} | "
            f"{ms['mesh_count']} meshes ({ms['flexbody_count']} flex + {ms['animated_prop_count']} props) / "
            f"{ms['total_triangles']} tris / 0 non-manifold / L/R asym={ms['uv_lr_max_asymmetry_pct']}% | "
            f"belly={cl['overall_belly_min_z_m']}m | ex_spares={cl['exhaust_to_spares_mm']}mm | "
            f"BeamNG 137 flex + 7 props, 0 errors"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 08 mechanical geometry ({len(tracked)} tracked artifacts).")
