"""Verify the Phase 09 exported cockpit against Blender, deployment and recorded game evidence."""
from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_interior_mod as int_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
SPEC_PATH = ROOT / "engineering" / "interior" / "interior_spec.json"
MESH_REPORT = ROOT / "tests" / "validation" / "interior_mesh.json"
REPORT_PATH = ROOT / "tests" / "validation" / "interior.json"

RENDER_FILES = [
    "cockpit_3q_driver.png",
    "cockpit_3q_passenger.png",
    "driver_pov_eyeline.png",
    "cockpit_top_cutaway.png",
    "cockpit_side_section.png",
    "detail_seats_harnesses.png",
    "detail_dash_steering_vents.png",
    "detail_console_shifter_pedals.png",
    "detail_mirrors_headliner.png",
    "raking_interior_clothed.png",
    "ingame_driver_pov_eyeline.png",
    "ingame_cockpit_3q_controls.png",
    "ingame_cockpit_idle.png",
    "ingame_cockpit_actuated_props.png",
    "ingame_interior_cutaway.png",
    "ingame_mirrors.png",
    "ingame_levers.png",
    "ingame_pedals.png",
    "ingame_graphics_low_light.png",
]


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def verify_interior_dae_integrity() -> dict:
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    int_dae = MOD_DIR / "stratos_interior.dae"
    assert int_dae.exists(), f"Missing {int_dae}"

    int_root = ET.parse(int_dae).getroot()
    up_axis = int_root.find(".//c:asset/c:up_axis", ns)
    assert up_axis is not None and up_axis.text == "Z_UP", "stratos_interior.dae up_axis must be Z_UP"
    int_nodes = {n.attrib["name"] for n in int_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
    int_mats = {m.attrib["name"] for m in int_root.findall(".//c:library_materials/c:material", ns)}

    # Check the final serialized triangle corners. Narrow bevels can collapse
    # after rounding even when the Blender UV layer passes its bounds check.
    checked = 0
    for geom in int_root.findall(".//c:geometry", ns):
        gid = geom.attrib["id"]
        coords = geom.find(f".//c:source[@id='{gid}-map-0']/c:float_array", ns)
        uv = list(map(float, coords.text.split()))
        assert all(-1e-4 <= x <= 1.0001 for x in uv)
        for group in geom.findall("c:mesh/c:triangles", ns):
            indices = list(map(int, group.findtext("c:p", namespaces=ns).split()))
            assert len(indices) == int(group.attrib["count"]) * 9
            for i in range(0, len(indices), 9):
                a, b, c = [2 * k for k in indices[i+2:i+9:3]]
                area2 = ((uv[b]-uv[a]) * (uv[c+1]-uv[a+1])
                         - (uv[c]-uv[a]) * (uv[b+1]-uv[a+1]))
                assert abs(area2) >= 1e-14, f"Collapsed UV in {gid}, triangle {i // 9}"
                checked += 1
    assert checked == load_json("tests/validation/interior_mesh.json")["topology_and_uv"]["total_triangles"]

    # Check zero mesh-name collision with Phase 05, 06, 07, and 08 DAEs
    prior_nodes: set[str] = set()
    for fname in ("stratos_rolling_chassis.dae", "stratos_powertrain.dae", "stratos_exterior.dae", "stratos_mechanical.dae"):
        p_root = ET.parse(MOD_DIR / fname).getroot()
        prior_nodes.update(n.attrib["name"] for n in p_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns))
    overlap = sorted(int_nodes & prior_nodes)
    assert not overlap, f"Interior DAE mesh name collision with Phase 05-08 DAEs: {overlap}"

    # Verify 100% 1:1 binding in stratos_interior.jbeam across flexbodies + props (excluding inherited frame flexbodies)
    int_jb = load_json("mod/vehicles/stratos/stratos_interior.jbeam")
    bound_flex: set[str] = set()
    bound_props: set[str] = set()
    for pname, pdata in int_jb.items():
        if pname in ("stratos_frame_interior", "stratos_exterior_cockpit"):
            continue
        for row in pdata.get("flexbodies", [])[1:]:
            if isinstance(row, list):
                bound_flex.add(row[0])
        for row in pdata.get("props", [])[1:]:
            if isinstance(row, list):
                bound_props.add(row[1])
    assert len(int_nodes) == len(int_root.findall(".//c:library_geometries/c:geometry", ns)) == 34
    assert len(bound_flex) == 27 and not bound_flex & bound_props
    bound_all = bound_flex | bound_props
    assert bound_all == int_nodes, f"Binding mismatch: missing={sorted(bound_all - int_nodes)}, unref={sorted(int_nodes - bound_all)}"

    # Verify translation-only non-identity world-shifted Collada matrices on all 7 animated cockpit props
    non_identity_props = 0
    spec = load_json("engineering/interior/interior_spec.json")
    for node in int_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns):
        if node.attrib["name"] in bound_props:
            mat_el = node.find("c:matrix", ns)
            assert mat_el is not None and mat_el.text
            vals = [float(x) for x in mat_el.text.split()]
            assert len(vals) == 16 and (abs(vals[3]) + abs(vals[7]) + abs(vals[11])) > 0.1
            # Identity 3x3 rotation guarantees zero double-rotation with JBeam baseRotation!
            assert abs(vals[0] - 1.0) < 1e-5 and abs(vals[5] - 1.0) < 1e-5 and abs(vals[10] - 1.0) < 1e-5
            pivot = spec["animated_props"][node.attrib["name"]]["pivot_m"]
            offset = spec["coordinate_systems"]["beamng_export_offset_m"]
            expected = [1, 0, 0, pivot[0]+offset[0], 0, 1, 0, pivot[1]+offset[1], 0, 0, 1, pivot[2]+offset[2], 0, 0, 0, 1]
            assert max(abs(a-b) for a,b in zip(vals, expected)) < 1e-5, node.attrib["name"]
            non_identity_props += 1
    assert non_identity_props == len(bound_props) == 7

    # Verify 100% material coverage: custom interior.materials.json + BeamNG built-in dynamic mirror shaders
    mat_json = set(load_json("mod/vehicles/stratos/interior.materials.json").keys())
    builtin_mirrors = set(spec.get("engine_builtin_mirror_materials", {}).keys())
    missing_mats = sorted(int_mats - (mat_json | builtin_mirrors))
    assert not missing_mats, f"interior.materials.json missing DAE materials: {missing_mats}"
    assert builtin_mirrors.issubset(int_mats), f"Built-in BeamNG mirror shaders missing from DAE: {builtin_mirrors - int_mats}"

    return {
        "dae_path": "mod/vehicles/stratos/stratos_interior.dae",
        "sha256": sha(int_dae),
        "bytes": int_dae.stat().st_size,
        "up_axis": up_axis.text,
        "node_count": len(int_nodes),
        "valid_uv_triangles": checked,
        "flexbody_node_count": len(bound_flex),
        "animated_prop_node_count": len(bound_props),
        "custom_material_count": len(mat_json),
        "builtin_mirror_material_count": len(builtin_mirrors),
        "combined_5dae_node_count": len(prior_nodes) + len(int_nodes),
        "collision_with_prior_daes": 0,
        "missing_bindings": 0,
        "missing_materials": 0,
    }


def verify_interior_mod_reproducibility() -> dict[str, str]:
    files = int_gen.build_interior_mod_files()
    hashes: dict[str, str] = {}
    for fname, obj in sorted(files.items()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing Phase 09 mod file: {p}"
        expected = json.dumps(obj, indent=2) + "\n"
        actual = p.read_text(encoding="utf-8")
        assert actual == expected, f"Committed {fname} drifted from generate_interior_mod.py"
        hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)
    return hashes


def assert_phase09_gates(spec: dict, mesh_rep: dict, live: dict) -> dict:
    topo = mesh_rep["topology_and_uv"]
    bud = spec["lod0_budgets"]
    assert topo["mesh_count"] >= bud["min_mesh_count"]
    assert topo["animated_prop_count"] == 7 and topo["flexbody_count"] == 27
    assert bud["min_total_triangles"] <= topo["total_triangles"] <= bud["max_total_triangles"]
    assert topo["total_non_manifold_edges"] <= bud["max_non_manifold_edges"]
    assert topo["uv_out_of_bounds"] <= bud["max_uv_out_of_bounds"]
    assert topo["mean_uv_coverage_fraction"] >= bud["min_uv_coverage_fraction"]
    assert topo["uv_lr_max_asymmetry_pct"] <= bud["max_uv_lr_asymmetry_pct"]
    assert mesh_rep["source_live_modifiers_count"] >= bud["min_source_live_modifiers"]

    ec = mesh_rep["ergonomics_and_clearances"]
    cg = spec["clearance_and_ergonomic_gates"]

    # Bilateral helmet & knee clearances
    for side in ("L", "R"):
        h = ec["helmet_clearances"][side]
        assert h["helmet_overlap_count"] == 0
        assert h["helmet_to_roof_mm"] >= cg["min_helmet_to_roof_mm"]
        assert h["helmet_to_cage_mm"] >= cg["min_helmet_to_cage_mm"]
        assert h["helmet_to_headrest_mm"] >= cg["min_helmet_to_headrest_mm"]
        assert h["helmet_to_side_glass_mm"] >= cg["min_helmet_to_side_glass_mm"]
        k = ec["knee_clearances"][side]
        assert k["min_knee_gap_mm"] >= cg["min_knee_to_dash_or_wheel_mm"]

    # Driver eye-line & all 3 mirror optical sightlines
    eye = ec["eyeline"]
    assert eye["horizontal_blocker"] is None
    assert eye["first_downward_deg"] >= cg["min_downward_clear_deg"]
    assert eye["first_upward_clear_deg"] >= cg["min_upward_header_clear_deg"]
    mir = ec["mirrors"]
    for mk in ("left_wing_mirror", "right_wing_mirror", "interior_rearview_mirror"):
        assert mir[mk]["clear_sightline"] is True

    # Cross-assembly non-mating & full-range animated control sweeps
    assert ec["non_mating_overlap_count"] <= cg["max_non_mating_overlaps"]
    assert ec["animation_sweep_overlap_count"] <= cg["max_animation_sweep_overlaps"]
    assert len(ec["non_mating_clearances_mm"]) == 27
    assert len(ec["animation_sweeps"]) == 7
    wheel_angles = ec["animation_sweeps"]["stratos_int_steering_wheel"]["angles_deg"]
    assert {angle % 360 for angle in wheel_angles} == set(range(0, 360, 15))

    # Replay the measured inputs through the current JBeam, including clamp order.
    jb = load_json("mod/vehicles/stratos/stratos_interior.jbeam")
    rows = {r[0]:r for part in jb.values() for r in part.get("props", [])[1:]}
    assert len(rows) == 7
    samples = live["samples"]
    for key, sample in samples.items():
        counts = {"mech": (137, 7, 0), "cutaway": (93, 14, 1)}.get(key, (164, 14, 3))
        assert (sample["flex"], sample["props"], sample["mirrors"]) == counts
        assert sample["nodes"] == 449 and sample["beams"] == 2820 and not sample["broken"]
        assert abs(sample["mass"] - 2324.34) < 0.6
        if key == "mech":
            continue
        assert set(sample["channels"]) == set(rows)
        for func, ch in sample["channels"].items():
            r = rows[func]
            assert not ch["disabled"] and not ch["hidden"] and ch["pid"] >= 0
            value = max(r[8], min(r[9], ch["input"] * r[11])) + r[10]
            assert abs(sum(r[6].values()) * value - ch["rotationDeg"]) < 1e-4, func
    for i, gear in enumerate(("P", "R", "N", "D", "S1", "M1")):
        sample = samples[gear]
        assert sample["gear"] == gear
        assert abs(sample["channels"]["gear_A"]["rotationDeg"] - (14 - i * 5.6)) < 0.1
    rest = samples["end"]["channels"]
    active = samples["cockpit_actuated_props"]["channels"]
    for func in ("throttle", "brake", "transfercase_state"):
        assert rest[func]["input"] == 0 and active[func]["input"] > 0.5
    assert rest["parkingbrake"]["input"] == 1 and active["parkingbrake"]["input"] == 0
    assert rest["rpm"]["input"] < 1000 and active["rpm"]["input"] > 5000
    assert abs(active["steering"]["input"]) > 120
    assert live["steering"][0]["FL_positive_left"] > 15 and live["steering"][1]["FL_positive_left"] < -15
    for key, config in (("mech", "mechanical_preview"), ("cutaway", "interior_cutaway"),
                        ("final", "interior_preview"), ("end", "interior_preview")):
        car = live["status"][key]["vehicle"]
        assert car["configKey"] == config and car["jbeam"] == "stratos" and not car["damage"]
    for side in ("L", "C", "R"):
        target = live["mirror_targets"][side]
        assert target["camera"] == "driver" and target["fov"] == 55
        assert target["visible"] == (side != "C")
    assert live["instability_events"] == 0 and not live["vehicle_errors"]
    assert mesh_rep["collada_export"]["dae_sha256"] == sha(MOD_DIR / "stratos_interior.dae")
    assert set(mesh_rep["renders"]) == set(RENDER_FILES[:10])
    assert live["captures"] == {k: sha(ROOT / "renders/interior" / k) for k in RENDER_FILES[10:]}
    assert live["deployed"] == {k: sha(MOD_DIR / k) for k in
                                [*int_gen.build_interior_mod_files(), "stratos_interior.dae", "stratos_instruments.png"]}

    return {
        "lod0_topology_and_uv_pass": True,
        "helmet_and_knee_clearances_pass": True,
        "eyeline_and_mirror_sightlines_pass": True,
        "cross_assembly_and_animation_sweeps_pass": True,
        "beamng_live_interior_preview_pass": True,
        "beamng_live_interior_cutaway_pass": True,
        "mechanical_preview_backward_compat_pass": True,
    }


def build_report() -> dict:
    spec = load_json("engineering/interior/interior_spec.json")
    mesh_rep = load_json("tests/validation/interior_mesh.json")
    mod_hashes = verify_interior_mod_reproducibility()
    dae_info = verify_interior_dae_integrity()
    live = load_json("tests/validation/interior_live.json")
    gates = assert_phase09_gates(spec, mesh_rep, live)

    parent_digests = {
        k: {"path": rel, "sha256": sha(rel)}
        for k, rel in spec["frozen_parents"].items()
    }

    parent = load_json("tests/validation/mechanical.json")
    for key, record in parent_digests.items():
        if key == "mechanical_blend":
            assert record == parent["blender_assets"]["production_blend"]
        elif key == "mechanical_spec":
            assert record["sha256"] == parent["inputs"][record["path"]]
        else:
            assert record == parent["frozen_parents"][key], key
    return {
        "phase": "09_interior",
        "status": "PHASE_09_INTERIOR_COMPLETE_READY_FOR_PHASE_10_BODY_PHYSICS",
        "inputs": {
            "engineering/interior/interior_spec.json": sha(SPEC_PATH),
            "scripts/automation/interior_graphics.py": sha("scripts/automation/interior_graphics.py"),
            "scripts/blender/interior.py": sha("scripts/blender/interior.py"),
            "scripts/automation/generate_interior_mod.py": sha("scripts/automation/generate_interior_mod.py"),
            "scripts/automation/interior_audit.py": sha("scripts/automation/interior_audit.py"),
            "tests/validation/interior_mesh.json": sha(MESH_REPORT),
        },
        "frozen_parents": parent_digests,
        "blender_assets": {
            "source_blend": {
                "path": "blender/master/STRATOS_INTERIOR_SOURCE.blend",
                "sha256": sha("blender/master/STRATOS_INTERIOR_SOURCE.blend"),
            },
            "production_blend": {
                "path": "blender/production/STRATOS_INTERIOR.blend",
                "sha256": sha("blender/production/STRATOS_INTERIOR.blend"),
            },
        },
        "mod_files_sha256": mod_hashes,
        "dae_audit": dae_info,
        "interior_mesh_summary": {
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
            "ergonomics_and_clearances": mesh_rep["ergonomics_and_clearances"],
        },
        "beamng_live": live,
        "gate_results": gates,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    """Validate saved Phase 09 interior report & assets (`stage` kept for evidence.py hook signature)."""
    _ = stage
    saved = load_json("tests/validation/interior.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/interior.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/master/STRATOS_INTERIOR_SOURCE.blend": sha("blender/master/STRATOS_INTERIOR_SOURCE.blend"),
        "blender/production/STRATOS_INTERIOR.blend": sha("blender/production/STRATOS_INTERIOR.blend"),
        "mod/vehicles/stratos/stratos_interior.dae": sha("mod/vehicles/stratos/stratos_interior.dae"),
        "tests/validation/interior_mesh.json": sha("tests/validation/interior_mesh.json"),
        "tests/validation/interior.json": sha("tests/validation/interior.json"),
        "tests/test_interior.py": sha("tests/test_interior.py"),
    }
    out["renders/interior/occupant_overlay.png"] = sha("renders/interior/occupant_overlay.png")
    out.update(saved["mod_files_sha256"])
    for rel in ("tests/validation/interior_live.json", "mod/vehicles/stratos/stratos_instruments.png"):
        out[rel] = sha(rel)
    for rf in RENDER_FILES:
        rel = f"renders/interior/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        ims = rep["interior_mesh_summary"]
        ec = ims["ergonomics_and_clearances"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} | "
            f"{ims['mesh_count']} meshes ({ims['flexbody_count']} flex + {ims['animated_prop_count']} props) / "
            f"{ims['total_triangles']} tris / 0 non-manifold / L/R asym={ims['uv_lr_max_asymmetry_pct']}% | "
            f"helmet_roof={ec['helmet_clearances']['L']['helmet_to_roof_mm']}mm | "
            f"down_deg={ec['eyeline']['first_downward_deg']} | mirrors=3/3 | "
            f"BeamNG 164 flex + 14 props + 3 mirrors, 0 errors"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 09 interior ({len(tracked)} tracked artifacts).")
