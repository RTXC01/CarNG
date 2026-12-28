"""Verify the Phase 10 deformable body physics against Blender, JBeam, and live BeamNG evidence."""
from __future__ import annotations

import hashlib
import io
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_body as body_gen  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
MESH_REPORT = ROOT / "tests" / "validation" / "body_mesh.json"
FIT_REPORT = ROOT / "tests" / "validation" / "body_fit.json"
LIVE_REPORT = ROOT / "tests" / "validation" / "body_live.json"
REPORT_PATH = ROOT / "tests" / "validation" / "body.json"

BLENDER_RENDERS = [
    "front.png",
    "rear.png",
    "plan.png",
    "side.png",
    "nose.png",
    "tail.png",
    "raking_overlay.png",
]

INGAME_RENDERS = [
    "ingame_intact_3q.png",
    "ingame_headlamp_returns.png",
    "ingame_door_mirrors.png",
    "ingame_side_before.png",
    "ingame_side_detached_door.png",
    "ingame_rear_impact.png",
    "ingame_frontal_before.png",
    "ingame_frontal_after.png",
    "ingame_frontal_benchmark.png",
    "ingame_windshield_fracture.png",
    "ingame_driver_pov_fracture.png",
    "ingame_modular_stripped.png",
]

RENDER_FILES = BLENDER_RENDERS + INGAME_RENDERS

EXPECTED_REPLACED_EXTERIOR = {
    "stratos_backlight",
    "stratos_belt_reveal_L",
    "stratos_belt_reveal_R",
    "stratos_bumper_R",
    "stratos_doorglass_L",
    "stratos_doorglass_R",
    "stratos_glass_seals",
    "stratos_quarterglass_L",
    "stratos_quarterglass_R",
    "stratos_side_intake_L",
    "stratos_side_intake_R",
    "stratos_windshield",
}

EXPECTED_PANELS = [
    "stratos_bp_hood",
    "stratos_bp_barF",
    "stratos_bp_barR",
    "stratos_bp_fenderL",
    "stratos_bp_bedL",
    "stratos_bp_doorL",
    "stratos_bp_fenderR",
    "stratos_bp_bedR",
    "stratos_bp_doorR",
    "stratos_bp_cab",
]

EXPECTED_GLASS_GROUPS = {
    "bp_crack_windshield",
    "bp_crack_backlight",
    "bp_crack_doorglass_L",
    "bp_crack_doorglass_R",
    "bp_crack_quarterglass_L",
    "bp_crack_quarterglass_R",
}


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def verify_body_dae_integrity() -> dict:
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    body_dae = MOD_DIR / "stratos_body.dae"
    assert body_dae.exists(), f"Missing {body_dae}"

    mesh_rep = load_json("tests/validation/body_mesh.json")
    body_root = ET.parse(body_dae).getroot()
    up_axis = body_root.find(".//c:asset/c:up_axis", ns)
    assert up_axis is not None and up_axis.text == "Z_UP", "stratos_body.dae up_axis must be Z_UP"

    body_nodes = {n.attrib["name"] for n in body_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
    body_mats = {m.attrib["name"] for m in body_root.findall(".//c:library_materials/c:material", ns)}
    assert len(body_nodes) == len(body_root.findall(".//c:library_geometries/c:geometry", ns)) == 22

    checked_tris = 0
    for geom in body_root.findall(".//c:geometry", ns):
        gid = geom.attrib["id"]
        coords = geom.find(f".//c:source[@id='{gid}-map-0']/c:float_array", ns)
        assert coords is not None and coords.text
        uv = list(map(float, coords.text.split()))
        assert all(-1e-4 <= x <= 1.0001 for x in uv), f"UV out of bounds in {gid}"
        for group in geom.findall("c:mesh/c:triangles", ns):
            indices = list(map(int, group.findtext("c:p", namespaces=ns).split()))
            assert len(indices) == int(group.attrib["count"]) * 9
            for i in range(0, len(indices), 9):
                a, b, c = [2 * k for k in indices[i + 2 : i + 9 : 3]]
                area2 = (uv[b] - uv[a]) * (uv[c + 1] - uv[a + 1]) - (uv[c] - uv[a]) * (uv[b + 1] - uv[a + 1])
                assert abs(area2) >= 1e-14, f"Collapsed UV in {gid}, triangle {i // 9}"
                checked_tris += 1
    assert checked_tris == mesh_rep["total_triangles"] == 8160

    prior_nodes: set[str] = set()
    ext_nodes: set[str] = set()
    for fname in (
        "stratos_rolling_chassis.dae",
        "stratos_powertrain.dae",
        "stratos_exterior.dae",
        "stratos_mechanical.dae",
        "stratos_interior.dae",
    ):
        p_root = ET.parse(MOD_DIR / fname).getroot()
        names = {n.attrib["name"] for n in p_root.findall(".//c:library_visual_scenes/c:visual_scene/c:node", ns)}
        prior_nodes.update(names)
        if fname == "stratos_exterior.dae":
            ext_nodes = names

    overlap = sorted(body_nodes & prior_nodes)
    assert not overlap, f"Body DAE mesh name collision with Phase 05-09 DAEs: {overlap}"

    # Verify 100% flexbody binding of all 22 stratos_body.dae meshes & complete exterior accounting
    body_jb = load_json("mod/vehicles/stratos/stratos_body.jbeam")
    flex_list: list[str] = []
    for pdata in body_jb.values():
        for row in pdata.get("flexbodies", [])[1:]:
            if isinstance(row, list):
                flex_list.append(row[0])
    assert len(flex_list) == len(set(flex_list)), "Duplicate flexbody mesh bindings in stratos_body.jbeam"
    flex_set = set(flex_list)
    assert body_nodes.issubset(flex_set), f"Unbound stratos_body.dae meshes: {sorted(body_nodes - flex_set)}"
    unmapped_ext = ext_nodes - flex_set
    assert unmapped_ext == EXPECTED_REPLACED_EXTERIOR, f"Unexpected exterior replacement diff: {sorted(unmapped_ext)}"

    # Verify 100% material coverage across exterior + interior + body material libraries
    all_mats: set[str] = set()
    for mfile in ("exterior.materials.json", "interior.materials.json", "body.materials.json"):
        all_mats.update(load_json(f"mod/vehicles/stratos/{mfile}").keys())
    missing_mats = sorted(body_mats - all_mats)
    assert not missing_mats, f"Missing materials for stratos_body.dae: {missing_mats}"

    return {
        "dae_path": "mod/vehicles/stratos/stratos_body.dae",
        "sha256": sha(body_dae),
        "bytes": body_dae.stat().st_size,
        "up_axis": up_axis.text,
        "node_count": len(body_nodes),
        "valid_uv_triangles": checked_tris,
        "combined_6dae_node_count": len(prior_nodes) + len(body_nodes),
        "collision_with_prior_daes": 0,
        "missing_bindings": 0,
        "missing_materials": 0,
    }


def verify_body_mod_reproducibility() -> dict[str, str]:
    outputs = body_gen.files()
    hashes: dict[str, str] = {}
    for fname, obj in sorted(outputs.items()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing Phase 10 mod file: {p}"
        expected = json.dumps(obj, indent=2) + "\n"
        actual = p.read_text(encoding="utf-8")
        assert actual == expected, f"Committed {fname} drifted from generate_body.py"
        hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)

    # Verify deterministic procedural fracture artwork matches committed PNGs byte-for-byte
    art = body_gen.fracture()
    for fname, img in (
        ("stratos_fracture.png", art.convert("RGB")),
        ("stratos_fracture_mask.png", art.getchannel("A").convert("RGB")),
    ):
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        p = MOD_DIR / fname
        assert p.exists() and p.read_bytes() == buf.getvalue(), f"Committed {fname} drifted from generate_body.fracture()"
        hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)

    return hashes


def verify_jbeam_structure_and_mass() -> dict:
    frame = load_json("mod/vehicles/stratos/stratos_frame.jbeam")["stratos_frame"]
    mech_ballast = load_json("mod/vehicles/stratos/stratos_mechanical.jbeam")["stratos_ballast_body_mech"]
    body = load_json("mod/vehicles/stratos/stratos_body.jbeam")
    pc = load_json("mod/vehicles/stratos/body_physics.pc")

    # Verify slots2 & body_physics.pc wiring
    slots = [r[0] for r in body["stratos_body"]["slots2"][1:]]
    assert slots == EXPECTED_PANELS, f"Slot mismatch: {slots}"
    assert pc["parts"]["stratos_ballast"] == "stratos_body"
    assert pc["parts"]["stratos_mod"] == ""
    assert pc["parts"]["stratos_door_trim"] == ""
    for pkey in EXPECTED_PANELS:
        assert pc["parts"][pkey] == pkey

    f_nodes = {r[0]: r[1:4] for r in frame["nodes"][1:] if isinstance(r, list)}
    all_nodes = dict(f_nodes)

    def part_cg(parts_dict: dict) -> tuple[float, list[float]]:
        mx = my = mz = mt = 0.0
        for p in parts_dict.values():
            nw = 0.0
            for r in p.get("nodes", [])[1:]:
                if isinstance(r, dict) and "nodeWeight" in r:
                    nw = r["nodeWeight"]
                elif isinstance(r, list):
                    w = r[4].get("nodeWeight", nw) if len(r) > 4 and isinstance(r[4], dict) else nw
                    mx += w * r[1]
                    my += w * r[2]
                    mz += w * r[3]
                    mt += w
        return mt, [mx / mt, my / mt, mz / mt]

    m_old, cg_old = part_cg({"ballast": mech_ballast})
    m_new, cg_new = part_cg(body)
    assert abs(m_new - m_old) < 0.02, f"Body mass conservation failed: {m_new} vs {m_old}"
    veh_cg_shift_mm = [round(1000.0 * (a - b) * m_new / 2324.36, 2) for a, b in zip(cg_new, cg_old)]
    assert max(abs(x) for x in veh_cg_shift_mm) <= 15.0, f"Vehicle CG shift too large: {veh_cg_shift_mm}"

    total_nodes = total_beams = total_tris = 0
    break_groups: set[str] = set()
    glass_flex_groups: set[str] = set()
    glass_beam_groups: set[str] = set()
    for pname, p in body.items():
        for r in p.get("nodes", [])[1:]:
            if isinstance(r, list):
                assert r[0] not in all_nodes, f"Duplicate node {r[0]}"
                all_nodes[r[0]] = r[1:4]
                total_nodes += 1
        for r in p.get("flexbodies", [])[1:]:
            if isinstance(r, list) and len(r) == 4 and isinstance(r[3], dict) and "deformGroup" in r[3]:
                dg = r[3]["deformGroup"]
                glass_flex_groups.add(dg)
                assert r[3]["deformMaterialBase"] == "stratos_glass_laminated"
                assert r[3]["deformMaterialDamaged"] == "stratos_bp_fracture"
                assert r[3]["materialOverride"] == [["stratos_glass_laminated", "stratos_int_clear_glass"]]
        for r in p.get("triangles", [])[1:]:
            if isinstance(r, list):
                total_tris += 1

    min_frame_clearance_mm = 1e9
    for pname, p in body.items():
        if pname.startswith("stratos_bp_"):
            for r in p["nodes"][1:]:
                if not isinstance(r, list):
                    continue
                opts = r[4] if len(r) > 4 and isinstance(r[4], dict) else {}
                if opts.get("collision", True) is False:
                    continue
                d_mm = 1000.0 * min(math.dist(r[1:4], fp) for fp in f_nodes.values())
                min_frame_clearance_mm = min(min_frame_clearance_mm, d_mm)
        for r in p.get("beams", [])[1:]:
            if isinstance(r, list):
                total_beams += 1
                a, b = r[0], r[1]
                assert a in all_nodes and b in all_nodes, f"Missing beam endpoint in {pname}: {a}, {b}"
                assert math.dist(all_nodes[a], all_nodes[b]) >= 0.05, f"Short beam in {pname}: {a}-{b}"
                if len(r) > 2 and isinstance(r[2], dict):
                    if "breakGroup" in r[2]:
                        break_groups.add(r[2]["breakGroup"])
                    if "deformGroup" in r[2]:
                        glass_beam_groups.add(r[2]["deformGroup"])

    assert min_frame_clearance_mm >= 80.0, f"Body collision node too close to frame: {min_frame_clearance_mm:.1f} mm"
    assert glass_flex_groups == EXPECTED_GLASS_GROUPS, f"Glass flex deformGroups mismatch: {glass_flex_groups}"
    assert glass_beam_groups == EXPECTED_GLASS_GROUPS, f"Glass beam deformGroups mismatch: {glass_beam_groups}"

    # Verify both wing mirrors are bound to deformable door nodes
    for side in ("L", "R"):
        mirrors = body[f"stratos_bp_door{side}"].get("mirrors", [])[1:]
        assert len(mirrors) == 1
        row = mirrors[0]
        assert row[0] == f"stratos_int_mirror_glass_{side}"
        assert all(n.startswith(f"bp_door{side}_") for n in row[1:4])

    return {
        "panel_count": len(EXPECTED_PANELS),
        "body_nodes": total_nodes,
        "body_beams": total_beams,
        "body_triangles": total_tris,
        "body_mass_kg": round(m_new, 2),
        "replaced_ballast_mass_kg": round(m_old, 2),
        "vehicle_cg_shift_mm": veh_cg_shift_mm,
        "min_collision_node_to_frame_mm": round(min_frame_clearance_mm, 2),
        "break_group_count": len(break_groups),
        "glass_deform_group_count": len(glass_flex_groups),
    }


def assert_phase10_gates(mesh_rep: dict, fit_rep: dict, live: dict) -> dict:
    assert mesh_rep["mesh_count"] == 22
    assert mesh_rep["total_vertices"] == 4198
    assert mesh_rep["total_triangles"] == 8160
    assert mesh_rep["total_non_manifold_edges"] == 0
    assert mesh_rep["total_uv_out_of_bounds"] == 0
    assert mesh_rep["dae_sha256"] == sha(MOD_DIR / "stratos_body.dae")

    # Fit check across all 10 panels & bilateral L/R symmetry
    assert set(fit_rep.keys()) == set(EXPECTED_PANELS)
    max_fit_mm = max(max(v.values()) for v in fit_rep.values())
    assert max_fit_mm <= 45.0, f"Panel contact node too far from skin: {max_fit_mm} mm"
    for base in ("fender", "bed", "door"):
        l_max = max(fit_rep[f"stratos_bp_{base}L"].values())
        r_max = max(fit_rep[f"stratos_bp_{base}R"].values())
        assert abs(l_max - r_max) < 1.0, f"Bilateral fit asymmetry on {base}: {l_max} vs {r_max}"

    # Live BeamNG gates
    assert live["instability_events"] == 0
    assert not live["vehicle_errors"]

    st = live["static_settle"]
    assert st["nodes"] == 618 and st["beams"] == 3688 and st["flexbodies"] == 174
    assert st["props"] == 14 and st["mirrors"] == 3
    assert abs(st["mass_kg"] - 2324.36) < 0.5
    assert st["broken_beams"] == 0 and st["deformed_beams"] == 0 and st["damage"] == 0.0
    assert EXPECTED_GLASS_GROUPS.issubset(set(st["deform_groups_registered"]))

    drv = live["driving_integrity"]
    assert drv["verified_speed_kmh"] >= 80.0
    assert drv["broken_beams"] == 0 and drv["deformed_beams"] == 0 and drv["damage"] == 0.0
    assert drv["instability_events"] == 0

    for side, left_m in (("L", 3.5), ("R", -3.5)):
        m = live["door_mirror_targets"][side]
        assert m["camera"] == "driver" and m["fov"] == 55 and m["visible"] is True
        assert abs(m["rear_m"] - 8.0) <= 0.1 and abs(m["left_m"] - left_m) <= 0.1

    side_hit = live["side_impact_pickup_50kmh"]
    assert side_hit["broken_beams"] > 0 and side_hit["floating_door_trim_observed"] is False
    for bg in ("bp_doorL_upper", "bp_doorL_lower", "bp_doorL_latch"):
        assert side_hit["broken_break_groups"].get(bg, 0) > 0
    assert side_hit["detached_door_rest_z_m"]["min_z"] >= 99.80
    assert side_hit["instability_events"] == 0

    rear_hit = live["rear_impact_wall_55kmh"]
    assert rear_hit["rear_rack_and_spares_intact_on_frame"] is True
    assert rear_hit["side_scoop_moved_with_bedside"] is True
    assert rear_hit["broken_break_groups"].get("bp_barR_l", 0) > 0
    assert rear_hit["broken_break_groups"].get("bp_barR_r", 0) > 0
    assert rear_hit["instability_events"] == 0

    front = live["frontal_barrier_benchmark_50kmh"]
    fs = front["stratos_body_physics"]
    ft = front["official_sp_dunekicker_tt2"]
    assert fs["hood_rear_hinges_held"] is True and fs["broken_beams"] > 0 and fs["instability_events"] == 0
    assert ft["deformed_beams"] > 0 and ft["instability_events"] == 0

    glass = live["glazing_fracture_all_6_panes"]
    assert set(glass["deform_group_damage"].keys()) == EXPECTED_GLASS_GROUPS
    assert all(val > 0.0 for val in glass["deform_group_damage"].values())
    assert glass["cockpit_readable_through_cracked_windshield"] is True
    assert glass["instability_events"] == 0

    mod_rm = live["modular_panel_removal"]
    assert len(mod_rm["removed_slots"]) == 5
    assert abs(mod_rm["measured_mass_reduction_kg"] - 145.0) < 0.2
    assert mod_rm["mirrors"] == 1 and mod_rm["broken_beams"] == 0 and mod_rm["damage"] == 0.0
    assert mod_rm["instability_events"] == 0

    compat = live["backward_compat_interior_preview"]
    assert compat["nodes"] == 449 and compat["beams"] == 2820 and compat["flexbodies"] == 164
    assert compat["broken_beams"] == 0 and compat["damage"] == 0.0 and compat["instability_events"] == 0

    # Hash reconciliation against committed renders & mod files
    expected_deployed = {
        k: sha(MOD_DIR / k)
        for k in [
            "stratos_body.dae",
            "stratos_body.jbeam",
            "body.materials.json",
            "body_physics.pc",
            "info_body_physics.json",
            "stratos_fracture.png",
            "stratos_fracture_mask.png",
        ]
    }
    assert live["deployed"] == expected_deployed
    assert live["captures"] == {k: sha(ROOT / "renders/body" / k) for k in INGAME_RENDERS}

    return {
        "blender_body_topology_and_uv_pass": True,
        "jbeam_structure_mass_and_fit_pass": True,
        "beamng_static_and_driving_integrity_pass": True,
        "beamng_deformable_door_mirrors_pass": True,
        "beamng_side_rear_frontal_deformation_pass": True,
        "beamng_all_6_glazing_panes_pass": True,
        "beamng_modular_removal_and_compat_pass": True,
    }


def build_report() -> dict:
    mesh_rep = load_json("tests/validation/body_mesh.json")
    fit_rep = load_json("tests/validation/body_fit.json")
    live = load_json("tests/validation/body_live.json")
    mod_hashes = verify_body_mod_reproducibility()
    dae_info = verify_body_dae_integrity()
    jbeam_info = verify_jbeam_structure_and_mass()
    gates = assert_phase10_gates(mesh_rep, fit_rep, live)

    parent = load_json("tests/validation/interior.json")
    frozen_parents = {
        "vehicle_spec": {"path": "engineering/vehicle_spec.json", "sha256": sha("engineering/vehicle_spec.json")},
        "hardpoints": {"path": "engineering/hardpoints.json", "sha256": sha("engineering/hardpoints.json")},
        "master_blend": {"path": "blender/master/STRATOS_MASTER.blend", "sha256": sha("blender/master/STRATOS_MASTER.blend")},
        "exterior_blend": {"path": "blender/production/STRATOS_EXTERIOR.blend", "sha256": sha("blender/production/STRATOS_EXTERIOR.blend")},
        "mechanical_blend": {"path": "blender/production/STRATOS_MECHANICAL.blend", "sha256": sha("blender/production/STRATOS_MECHANICAL.blend")},
        "interior_blend": {"path": "blender/production/STRATOS_INTERIOR.blend", "sha256": sha("blender/production/STRATOS_INTERIOR.blend")},
    }
    for key in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend", "mechanical_blend"):
        assert frozen_parents[key] == parent["frozen_parents"][key], f"Frozen parent drift: {key}"
    assert frozen_parents["interior_blend"] == parent["blender_assets"]["production_blend"]
    assert mesh_rep["source_blend_sha256"] == frozen_parents["exterior_blend"]["sha256"]

    return {
        "phase": "10_body_physics",
        "status": "PHASE_10_BODY_PHYSICS_COMPLETE_READY_FOR_PHASE_11_MATERIALS",
        "inputs": {
            "scripts/blender/body_parts.py": sha("scripts/blender/body_parts.py"),
            "scripts/blender/body_views.py": sha("scripts/blender/body_views.py"),
            "scripts/automation/generate_body.py": sha("scripts/automation/generate_body.py"),
            "scripts/automation/body_audit.py": sha("scripts/automation/body_audit.py"),
            "tests/validation/body_mesh.json": sha(MESH_REPORT),
            "tests/validation/body_fit.json": sha(FIT_REPORT),
            "tests/validation/body_live.json": sha(LIVE_REPORT),
        },
        "frozen_parents": frozen_parents,
        "blender_assets": {
            "production_blend": {
                "path": "blender/production/STRATOS_BODY.blend",
                "sha256": sha("blender/production/STRATOS_BODY.blend"),
            }
        },
        "mod_files_sha256": mod_hashes,
        "dae_audit": dae_info,
        "jbeam_summary": jbeam_info,
        "fit_max_mm": {k: max(v.values()) for k, v in fit_rep.items()},
        "beamng_live": live,
        "gate_results": gates,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    """Validate saved Phase 10 body physics report & assets (`stage` kept for evidence.py signature)."""
    _ = stage
    saved = load_json("tests/validation/body.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/body.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/production/STRATOS_BODY.blend": sha("blender/production/STRATOS_BODY.blend"),
        "mod/vehicles/stratos/stratos_body.dae": sha("mod/vehicles/stratos/stratos_body.dae"),
        "tests/validation/body_mesh.json": sha("tests/validation/body_mesh.json"),
        "tests/validation/body_fit.json": sha("tests/validation/body_fit.json"),
        "tests/validation/body_live.json": sha("tests/validation/body_live.json"),
        "tests/validation/body.json": sha("tests/validation/body.json"),
        "tests/test_body.py": sha("tests/test_body.py"),
    }
    out.update(saved["mod_files_sha256"])
    for rf in RENDER_FILES:
        rel = f"renders/body/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        jb = rep["jbeam_summary"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} | "
            f"{rep['dae_audit']['node_count']} DAE meshes / {rep['dae_audit']['valid_uv_triangles']} tris / 0 non-manifold | "
            f"{jb['panel_count']} panels ({jb['body_nodes']} nodes, {jb['body_beams']} beams, {jb['body_triangles']} tris, {jb['body_mass_kg']} kg) | "
            f"6/6 glass panes, 2/2 door mirrors, 0 instability"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 10 body physics ({len(tracked)} tracked artifacts).")
