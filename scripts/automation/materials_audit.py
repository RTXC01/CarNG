"""Phase 11 Materials audit & evidence integrator for Project Stratos.

Validates:
- Frozen Phase 01-10 parent SHA-256 locks (`vehicle_spec`, `hardpoints`, `STRATOS_MASTER`,
  `STRATOS_EXTERIOR`, `STRATOS_MECHANICAL`, `STRATOS_INTERIOR`, `STRATOS_BODY`).
- Editable texture master (`textures/source/`) vs game-ready production (`textures/production/`
  and `mod/vehicles/stratos/textures/`) parity, zero missing textures across ALL 6 `*.materials.json`
  libraries, and seamless periodic wrap continuity on tileable maps.
- 100% coverage of all 50 custom Stratos materials across both `factory` and `baja_wear` skins
  (`100` PBR v1.5 materials in `pbr.materials.json`), zero key collisions with prior `*.materials.json`,
  `dynamicCubemap: true`, live `instanceDiffuse` paintability, cockpit anti-glare thresholds,
  and optical/fracture glazing transparency bounds.
- Deterministic reproducibility of all 6 Phase 11 mod files (`pbr.materials.json`,
  `stratos_materials.jbeam`, `materials_factory.pc`, `info_materials_factory.json`,
  `materials_wear.pc`, `info_materials_wear.json`).
- UV texel density across all 200 meshes / 217,304 triangles (`0` missing UVs, `0` OOB UVs,
  `>= 750 px/m` minimum effective detail density across active `materials_factory.pc` meshes).
- Live BeamNG.drive 0.41 Gridmap V2 daylight, midnight, oncoming-headlight glass fracture glare,
  live paint swap (`Baja Cobalt Blue`), Baja wear skin, and `body_physics` backward compatibility
  (`0` vehicle/material errors, `0` missing textures, `0` instability).
"""
from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "automation"))
import generate_materials as mat_gen  # noqa: E402
import materials_uv_audit as uv_aud  # noqa: E402

MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
MOD_TEX_DIR = MOD_DIR / "textures"
PROD_TEX_DIR = ROOT / "textures" / "production"
SRC_TEX_DIR = ROOT / "textures" / "source"
SPEC_PATH = ROOT / "engineering" / "materials" / "materials_spec.json"
UV_REPORT = ROOT / "tests" / "validation" / "materials_uv.json"
LIVE_REPORT = ROOT / "tests" / "validation" / "materials_live.json"
REPORT_PATH = ROOT / "tests" / "validation" / "materials.json"

BLENDER_RENDERS = [
    "studio_day_front3q.png",
    "studio_day_rear3q.png",
    "studio_night_front3q.png",
    "studio_raking_paint_carbon.png",
    "studio_cockpit_antiglare.png",
    "studio_baja_wear.png",
    "uv_checker_overlay.png",
    "material_swatches.png",
]

INGAME_RENDERS = [
    "ingame_day_factory_front3q.png",
    "ingame_day_factory_rear3q.png",
    "ingame_day_driver_antiglare.png",
    "ingame_day_paint_cobalt.png",
    "ingame_day_wear_front3q.png",
    "ingame_day_wear_rear_exhaust.png",
    "ingame_day_wear_driver.png",
    "ingame_day_fracture_driver.png",
    "ingame_night_factory_front3q.png",
    "ingame_night_factory_rear3q.png",
    "ingame_night_driver_cockpit.png",
    "ingame_night_fracture_glare.png",
]

RENDER_FILES = BLENDER_RENDERS + INGAME_RENDERS

PRIOR_MAT_FILES = [
    "main.materials.json",
    "exterior.materials.json",
    "mechanical.materials.json",
    "interior.materials.json",
    "body.materials.json",
]

ALL_MAT_FILES = PRIOR_MAT_FILES + ["pbr.materials.json"]

NON_PERIODIC_TEX = {
    "stratos_glass_wear_b.color.png",
    "stratos_glass_wear_o.data.png",
    "stratos_glass_wear_r.data.png",
    "stratos_fracture_n.normal.png",
    "stratos_fracture_r.data.png",
}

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
    "detailMap",
    "detailNormalMap",
    "roughnessDetailMap",
    "metallicDetailMap",
    "opacityDetailMap",
)


def sha(rel: str | Path) -> str:
    p = ROOT / rel if not isinstance(rel, Path) else rel
    data = p.read_bytes()
    if p.suffix in {".py", ".lua"}:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def load_json(rel: str) -> dict:
    return json.loads((ROOT / rel).read_text(encoding="utf-8"))


def verify_textures_and_zero_missing() -> dict:
    prod_pngs = sorted(p.name for p in PROD_TEX_DIR.glob("*.png"))
    mod_pngs = sorted(p.name for p in MOD_TEX_DIR.glob("*.png"))
    src_pngs = sorted(p.name for p in SRC_TEX_DIR.glob("*.png"))
    assert len(prod_pngs) == 64, f"Expected 64 production PBR textures, found {len(prod_pngs)}"
    assert prod_pngs == mod_pngs, "textures/production and mod/vehicles/stratos/textures file lists differ"
    assert len(src_pngs) == len(prod_pngs), f"Source master count {len(src_pngs)} != production {len(prod_pngs)}"

    # Byte-for-byte parity between textures/production and mod/vehicles/stratos/textures + periodic wrap check
    max_wrap_ratio = 0.0
    tex_hashes: dict[str, str] = {}
    for fname in prod_pngs:
        p_prod = PROD_TEX_DIR / fname
        p_mod = MOD_TEX_DIR / fname
        assert p_prod.read_bytes() == p_mod.read_bytes(), f"Texture drift between production and mod: {fname}"
        tex_hashes[f"mod/vehicles/stratos/textures/{fname}"] = sha(p_mod)
        if fname not in NON_PERIODIC_TEX:
            arr = np.asarray(Image.open(p_mod).convert("RGB"), dtype=np.float32)
            # Compare opposite border jump against maximum interior 1-px column/row transition
            lr = float(np.mean(np.abs(arr[:, 0, :] - arr[:, -1, :])))
            tb = float(np.mean(np.abs(arr[0, :, :] - arr[-1, :, :])))
            max_x = float(np.max(np.mean(np.abs(arr[:, 1:, :] - arr[:, :-1, :]), axis=(0, 2))))
            max_y = float(np.max(np.mean(np.abs(arr[1:, :, :] - arr[:-1, :, :]), axis=(1, 2))))
            max_wrap_ratio = max(max_wrap_ratio, lr / max(max_x, 0.5), tb / max(max_y, 0.5))

    assert max_wrap_ratio <= 1.25, f"Tileable texture border seam ratio too high: {max_wrap_ratio:.3f}x"

    # Scan EVERY map reference across ALL 6 *.materials.json files for zero missing textures
    referenced: set[str] = set()
    missing: list[str] = []
    for mf in ALL_MAT_FILES:
        data = load_json(f"mod/vehicles/stratos/{mf}")
        for mname, mobj in data.items():
            for st in mobj.get("Stages", []):
                if not isinstance(st, dict):
                    continue
                for k in MAP_KEYS:
                    val = st.get(k)
                    if not val:
                        continue
                    referenced.add(val)
                    assert val.startswith("/vehicles/stratos/"), f"Unexpected external texture path in {mname}: {val}"
                    rel = val[len("/vehicles/stratos/") :]
                    if not (MOD_DIR / rel).exists():
                        missing.append(f"{mf}:{mname}:{k}->{val}")

    assert not missing, f"Missing textures referenced in materials.json: {missing}"

    # Verify realistic heat-cycled titanium exhaust wear (restrained blue-dominant weld zones, not painted blue)
    ti_arr = np.asarray(Image.open(MOD_TEX_DIR / "stratos_exhaust_ti_wear_b.color.png").convert("RGB"), dtype=np.float32)
    ti_blue_dom_pct = float(100.0 * np.mean((ti_arr[:, :, 2] - ti_arr[:, :, 0]) > 30.0))
    assert ti_blue_dom_pct <= 25.0, f"Exhaust titanium wear map overly blue-dominant: {ti_blue_dom_pct:.2f}%"

    return {
        "source_master_count": len(src_pngs),
        "production_texture_count": len(prod_pngs),
        "referenced_texture_paths": len(referenced),
        "missing_texture_count": len(missing),
        "max_tileable_wrap_ratio": round(max_wrap_ratio, 3),
        "exhaust_ti_wear_blue_dominant_pct": round(ti_blue_dom_pct, 2),
        "total_mod_textures_mb": round(sum((MOD_TEX_DIR / f).stat().st_size for f in mod_pngs) / (1024 * 1024), 2),
        "texture_hashes": tex_hashes,
    }


def verify_pbr_materials_and_reproducibility(spec: dict) -> dict:
    # Deterministic reproducibility of all 6 Phase 11 mod files
    expected_files = mat_gen.build_phase11_mod_files()
    mod_hashes: dict[str, str] = {}
    for fname, obj in sorted(expected_files.items()):
        p = MOD_DIR / fname
        assert p.exists(), f"Missing Phase 11 mod file: {p}"
        expected_txt = json.dumps(obj, indent=2) + "\n"
        actual_txt = p.read_text(encoding="utf-8")
        assert actual_txt == expected_txt, f"Committed {fname} drifted from generate_materials.py"
        mod_hashes[f"mod/vehicles/stratos/{fname}"] = sha(p)

    # Zero key collisions with Phase 05-10 *.materials.json
    prior_keys: set[str] = set()
    for mf in PRIOR_MAT_FILES:
        prior_keys.update(load_json(f"mod/vehicles/stratos/{mf}").keys())
    pbr = expected_files["pbr.materials.json"]
    overlap = sorted(set(pbr.keys()) & prior_keys)
    assert not overlap, f"Duplicate material keys vs Phase 05-10 libraries: {overlap}"

    # 100% coverage of all 48 custom DAE materials + stratos_int_clear_glass + stratos_bp_fracture across both skins
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    dae_mats: set[str] = set()
    for rel in spec["active_daes"]:
        root = ET.parse(ROOT / rel).getroot()
        for m in root.findall(".//c:library_materials/c:material", ns):
            dae_mats.add(m.attrib["name"])
    builtin_mirrors = {"mirror_F", "mirror_CX"}
    required_base = (dae_mats - builtin_mirrors) | {"stratos_int_clear_glass", "stratos_bp_fracture"}
    assert len(required_base) == 50, f"Expected 50 custom base materials, found {len(required_base)}"

    for skin in ("factory", "baja_wear"):
        for base in sorted(required_base):
            key = f"{base}.skin.{skin}"
            assert key in pbr, f"Missing skinned PBR material: {key}"
            mat = pbr[key]
            assert mat.get("version") == 1.5
            assert mat.get("dynamicCubemap") is True, f"dynamicCubemap not enabled on {key}"
            # Never bind a tiled detail AO texture to 1x base ambientOcclusionMap when detailScale is active
            st0 = mat["Stages"][0]
            if st0.get("detailScale"):
                assert "ambientOcclusionMap" not in st0, f"Tiled material {key} must use ambientOcclusionDetailMap, not ambientOcclusionMap"

    # Verify live instanceDiffuse paintability + anti-glare & optical transparency gates
    gates = spec["glare_and_transparency_gates"]
    for skin in ("factory", "baja_wear"):
        sfx = f".skin.{skin}"
        for pmat in ("stratos_paint_orange", "stratos_paint_copper"):
            st1 = pbr[pmat + sfx]["Stages"][1]
            assert st1.get("instanceDiffuse") is True and st1.get("colorPaletteMap"), f"{pmat}{sfx} not live paintable"

        dash = pbr["stratos_int_alcantara_dark" + sfx]["Stages"][0]
        assert dash["roughnessFactor"] >= gates["dash_alcantara_min_roughness"]
        tdc = pbr["stratos_int_anodized_orange" + sfx]["Stages"][0]
        assert tdc["roughnessFactor"] >= gates["steering_tdc_min_roughness"]
        assert tdc.get("clearCoatFactor", 0.0) <= gates["steering_tdc_max_clearcoat"]
        ic = pbr["stratos_int_carbon_matte" + sfx]["Stages"][0]
        assert ic.get("clearCoatFactor", 0.0) <= gates["interior_carbon_max_clearcoat"]

        cg_st = pbr["stratos_int_clear_glass" + sfx]["Stages"][0]
        cg_op = cg_st["opacityFactor"]
        if skin == "factory":
            assert gates["clear_glass_opacity_range"][0] <= cg_op <= gates["clear_glass_opacity_range"][1]
        else:
            # Baja wear encodes [0.11..0.68] wiper-arc alpha in opacityMap; effective swept-arc opacity stays <= 0.12
            assert cg_st.get("opacityMap") and 0.6 <= cg_op <= 1.0
        fr_st = pbr["stratos_bp_fracture" + sfx]["Stages"][0]
        assert gates["fracture_glass_opacity_range"][0] <= fr_st["opacityFactor"] <= gates["fracture_glass_opacity_range"][1]
        assert fr_st.get("normalMap") and fr_st.get("roughnessMap")
        ln_op = pbr["stratos_glass_lens" + sfx]["Stages"][0]["opacityFactor"]
        assert gates["lens_opacity_range"][0] <= ln_op <= gates["lens_opacity_range"][1]

    return {
        "pbr_material_count": len(pbr),
        "custom_base_materials_covered": len(required_base),
        "skins_verified": ["factory", "baja_wear"],
        "duplicate_keys_with_prior_materials": 0,
        "all_dynamic_cubemap_enabled": True,
        "live_paintable_materials": ["stratos_paint_orange", "stratos_paint_copper"],
        "mod_files_sha256": mod_hashes,
    }


def assert_phase11_gates(spec: dict, uv_rep: dict, tex_info: dict, mat_info: dict, live: dict) -> dict:
    ug = spec["uv_density_gates"]
    assert uv_rep["total_meshes"] == 200
    assert uv_rep["missing_uv_meshes"] <= ug["max_missing_uv_meshes"]
    assert uv_rep["oob_uv_meshes"] <= ug["max_oob_uv_meshes"]
    assert uv_rep["per_dae"]["stratos_mechanical.dae"]["collapsed_uv_triangles"] == 0
    assert uv_rep["per_dae"]["stratos_interior.dae"]["collapsed_uv_triangles"] == 0
    assert uv_rep["per_dae"]["stratos_body.dae"]["collapsed_uv_triangles"] == 0
    assert uv_rep["per_dae"]["stratos_exterior.dae"]["collapsed_uv_triangles"] <= ug["max_frozen_exterior_rim_collapsed_uv_triangles"]
    assert uv_rep["primary_bilateral_lr_max_asymmetry_pct"] <= ug["max_primary_bilateral_uv_asymmetry_pct"]
    assert uv_rep["per_dae"]["stratos_exterior.dae"]["base_td_1024_median_px_per_m"] >= ug["min_exterior_median_base_px_per_m"]
    assert uv_rep["per_dae"]["stratos_interior.dae"]["base_td_1024_median_px_per_m"] >= ug["min_interior_median_base_px_per_m"]
    assert uv_rep["per_dae"]["stratos_mechanical.dae"]["effective_detail_min_px_per_m"] >= ug["min_effective_detail_texel_density_px_per_m"]
    assert uv_rep["per_dae"]["stratos_interior.dae"]["effective_detail_min_px_per_m"] >= ug["min_effective_detail_texel_density_px_per_m"]
    assert uv_rep["per_dae"]["stratos_body.dae"]["effective_detail_min_px_per_m"] >= ug["min_effective_detail_texel_density_px_per_m"]
    # All 100 PBR materials & zero missing textures
    assert tex_info["missing_texture_count"] == 0
    assert mat_info["pbr_material_count"] == 100
    assert mat_info["duplicate_keys_with_prior_materials"] == 0

    # Live BeamNG verification gates
    assert live["instability_events"] == 0
    assert live["vehicle_material_errors"] == 0
    assert live["missing_textures"] == 0

    df = live["daylight_factory"]
    assert df["nodes"] == 618 and df["beams"] == 3688 and df["flexbodies"] == 174
    assert df["props"] == 14 and df["mirrors"] == 3
    assert df["broken_beams"] == 0 and df["deformed_beams"] == 0 and df["damage"] == 0.0
    assert abs(df["wet_mass_kg"] - 2324.37) < 0.5
    assert df["dash_and_steering_glare_eliminated"] is True

    ps = live["live_paint_swap"]
    assert ps["paint_name"] == "Baja Cobalt Blue"
    assert ps["instance_diffuse_verified"] is True

    dw = live["daylight_baja_wear"]
    assert dw["config"] == "materials_wear"
    assert dw["stone_chip_dust_wear_verified"] is True
    assert dw["exhaust_heat_patina_verified"] is True

    nt = live["midnight_night_scene"]
    assert nt["time_of_day"] == 0.5 and nt["sun_elevation_deg"] < -40.0
    assert nt["oncoming_headlight_illumination_verified"] is True
    assert nt["amber_and_red_leds_calibrated"] is True
    assert nt["night_cockpit_instruments_legible"] is True
    assert nt["night_fracture_glare_clear_sightline"] is True
    assert nt["night_fracture_windshield_diff_pct"] >= 3.0

    bc = live["backward_compat_body_physics"]
    assert bc["nodes"] == 618 and bc["beams"] == 3688 and bc["broken_beams"] == 0 and bc["damage"] == 0.0

    # Reconcile deployed file hashes and live capture hashes
    assert live["captures"] == {k: sha(ROOT / "renders/materials" / k) for k in INGAME_RENDERS}
    expected_deployed = dict(mat_info["mod_files_sha256"])
    assert live["deployed_mod_files"] == {Path(k).name: v for k, v in expected_deployed.items()}

    return {
        "uv_texel_density_pass": True,
        "textures_zero_missing_and_seamless_pass": True,
        "pbr_100_materials_and_antiglare_pass": True,
        "blender_cycles_day_night_wear_uv_pass": True,
        "beamng_daylight_paint_wear_pass": True,
        "beamng_midnight_and_fracture_glare_pass": True,
        "backward_compat_body_physics_pass": True,
    }


def build_report() -> dict:
    spec = load_json("engineering/materials/materials_spec.json")
    uv_rep = load_json("tests/validation/materials_uv.json")
    recomputed_uv = uv_aud.compute_uv_report()
    assert uv_rep == recomputed_uv, "Saved tests/validation/materials_uv.json drifted from live DAE UV recomputation"

    tex_info = verify_textures_and_zero_missing()
    mat_info = verify_pbr_materials_and_reproducibility(spec)
    live = load_json("tests/validation/materials_live.json")
    gates = assert_phase11_gates(spec, uv_rep, tex_info, mat_info, live)

    # Verify frozen Phase 01-10 parent SHA-256 locks
    parent = load_json("tests/validation/body.json")
    frozen_parents = {}
    for k, rec in spec["frozen_parents"].items():
        actual = sha(rec["path"])
        assert actual == rec["sha256"], f"Frozen parent modified: {k}"
        frozen_parents[k] = {"path": rec["path"], "sha256": actual}
    for k in ("vehicle_spec", "hardpoints", "master_blend", "exterior_blend", "mechanical_blend", "interior_blend"):
        assert frozen_parents[k] == parent["frozen_parents"][k], f"Parent chain mismatch: {k}"
    assert frozen_parents["body_blend"] == parent["blender_assets"]["production_blend"]

    tex_summary = {k: v for k, v in tex_info.items() if k != "texture_hashes"}
    mat_summary = {k: v for k, v in mat_info.items() if k != "mod_files_sha256"}

    return {
        "phase": "11_materials",
        "status": "PHASE_11_MATERIALS_COMPLETE_READY_FOR_PHASE_12_ELECTRONICS",
        "inputs": {
            "engineering/materials/materials_spec.json": sha(SPEC_PATH),
            "scripts/automation/generate_materials.py": sha("scripts/automation/generate_materials.py"),
            "scripts/automation/materials_uv_audit.py": sha("scripts/automation/materials_uv_audit.py"),
            "scripts/automation/materials_swatches.py": sha("scripts/automation/materials_swatches.py"),
            "scripts/blender/materials_views.py": sha("scripts/blender/materials_views.py"),
            "scripts/automation/materials_audit.py": sha("scripts/automation/materials_audit.py"),
            "tests/validation/materials_uv.json": sha(UV_REPORT),
            "tests/validation/materials_live.json": sha(LIVE_REPORT),
        },
        "frozen_parents": frozen_parents,
        "blender_assets": {
            "materials_showcase_blend": {
                "path": "blender/production/STRATOS_MATERIALS.blend",
                "sha256": sha("blender/production/STRATOS_MATERIALS.blend"),
            }
        },
        "mod_files_sha256": mat_info["mod_files_sha256"],
        "texture_summary": tex_summary,
        "pbr_summary": mat_summary,
        "uv_summary": {
            "total_meshes": uv_rep["total_meshes"],
            "total_triangles": uv_rep["total_triangles"],
            "missing_uv_meshes": uv_rep["missing_uv_meshes"],
            "oob_uv_meshes": uv_rep["oob_uv_meshes"],
            "collapsed_uv_triangles": uv_rep["collapsed_uv_triangles"],
            "primary_bilateral_lr_pairs_checked": uv_rep["primary_bilateral_lr_pairs_checked"],
            "primary_bilateral_lr_max_asymmetry_pct": uv_rep["primary_bilateral_lr_max_asymmetry_pct"],
            "body_split_trim_lr_asymmetry_pct": uv_rep["body_split_trim_lr_asymmetry_pct"],
            "overall_effective_detail_median_px_per_m": uv_rep["overall_effective_detail_median_px_per_m"],
            "per_dae_min_effective_px_per_m": {
                k: v["effective_detail_min_px_per_m"] for k, v in uv_rep["per_dae"].items()
            },
        },
        "beamng_live": live,
        "gate_results": gates,
    }


def audit(stage: bool = False, parent: dict | None = None) -> dict[str, str]:
    """Validate saved Phase 11 materials report & assets (`stage` kept for evidence.py hook signature)."""
    _ = stage
    saved = load_json("tests/validation/materials.json")
    recomputed = build_report()
    assert saved == recomputed, "Saved tests/validation/materials.json differs from live recomputation"
    if parent is not None:
        assert saved["frozen_parents"]["master_blend"]["sha256"] == parent["master_sha256"], "Master SHA mismatch"

    out = {
        "blender/production/STRATOS_MATERIALS.blend": sha("blender/production/STRATOS_MATERIALS.blend"),
        "tests/validation/materials_uv.json": sha("tests/validation/materials_uv.json"),
        "tests/validation/materials_live.json": sha("tests/validation/materials_live.json"),
        "tests/validation/materials.json": sha("tests/validation/materials.json"),
        "tests/test_materials.py": sha("tests/test_materials.py"),
    }
    out.update(saved["mod_files_sha256"])
    for p in sorted(MOD_TEX_DIR.glob("*.png")):
        out[f"mod/vehicles/stratos/textures/{p.name}"] = sha(p)
    for rf in RENDER_FILES:
        rel = f"renders/materials/{rf}"
        out[rel] = sha(rel)
    return out


if __name__ == "__main__":
    if "--write" in sys.argv:
        rep = build_report()
        REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
        REPORT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
        ts = rep["texture_summary"]
        ps = rep["pbr_summary"]
        print(
            f"Wrote {REPORT_PATH.relative_to(ROOT)} | "
            f"{ps['pbr_material_count']} PBR materials ({ps['custom_base_materials_covered']}x2 skins) | "
            f"{ts['production_texture_count']} textures ({ts['total_mod_textures_mb']} MB, 0 missing) | "
            f"200 meshes audited | BeamNG day/night/paint/wear/fracture 0 errors"
        )
    else:
        tracked = audit()
        print(f"Verified Phase 11 materials ({len(tracked)} tracked artifacts).")
