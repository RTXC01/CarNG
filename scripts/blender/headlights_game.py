"""Export the modular Stratos headlights and recessed fenders to BeamNG.drive.

Run in isolated background Blender 5.3.1:
    blender-launcher.exe -b --factory-startup -P scripts/blender/headlights_game.py
"""

import copy
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).parent))
import mechanical as mech

ROOT = mech.ROOT
MOD = mech.MOD_DIR
PROD_BLEND = ROOT / "blender/production/STRATOS_HEADLIGHTS.blend"
OUT_DAE = MOD / "stratos_headlights.dae"
OUT_MATS = MOD / "headlights.materials.json"
OUT_JBEAM = MOD / "stratos_headlights.jbeam"
OUT_REPORT = ROOT / "tests/validation/headlights_game.json"

assert bpy.app.background and "--factory-startup" in sys.argv, (
    "Run in isolated background Blender with --factory-startup"
)

MESH_MAP = {
    "stratos_fender_FL": "stratos_hlmod_fender_FL",
    "stratos_fender_FR": "stratos_hlmod_fender_FR",
    "stratos_hl_receiver_L": "stratos_hlmod_receiver_L",
    "stratos_hl_receiver_R": "stratos_hlmod_receiver_R",
    "stratos_headlight_L": "stratos_hlmod_housing_L",
    "stratos_headlight_R": "stratos_hlmod_housing_R",
    "stratos_headlight_glass_L": "stratos_hlmod_glass_L",
    "stratos_headlight_glass_R": "stratos_hlmod_glass_R",
    "stratos_elec_hl_drl_L": "stratos_hlmod_drl_L",
    "stratos_elec_hl_drl_R": "stratos_hlmod_drl_R",
    "stratos_elec_hl_low_L": "stratos_hlmod_low_L",
    "stratos_elec_hl_low_R": "stratos_hlmod_low_R",
    "stratos_elec_hl_high_L": "stratos_hlmod_high_L",
    "stratos_elec_hl_high_R": "stratos_hlmod_high_R",
    "stratos_elec_hl_sig_L": "stratos_hlmod_sig_L",
    "stratos_elec_hl_sig_R": "stratos_hlmod_sig_R",
}

MAT_MAP = {
    "stratos_paint_orange": "stratos_paint_orange",
    "HL / DRL L": "stratos_elec_hl_drl_L",
    "HL / DRL R": "stratos_elec_hl_drl_R",
    "HL / Low L": "stratos_elec_hl_low_L",
    "HL / Low R": "stratos_elec_hl_low_R",
    "HL / High L": "stratos_elec_hl_high_L",
    "HL / High R": "stratos_elec_hl_high_R",
    "HL / Signal L": "stratos_elec_hl_sig_L",
    "HL / Signal R": "stratos_elec_hl_sig_R",
    "HL / Hardcoat PC": "stratos_hlmod_glass",
    "HL / EPDM": "stratos_hlmod_epdm",
    "HL / Graphite PA": "stratos_hlmod_case",
    "HL / Obsidian": "stratos_hlmod_piano",
    "HL / Black baffle": "stratos_hlmod_baffle",
    "HL / Smoked titanium": "stratos_hlmod_titan",
    "HL / Anodized ember": "stratos_hlmod_copper",
    "HL / Bright cut": "stratos_hlmod_alu",
    "HL / Opal": "stratos_hlmod_opal",
}


def lin_to_srgb(c: float) -> float:
    if c <= 0.0031308:
        return round(12.92 * c, 4)
    return round(1.055 * (c ** (1.0 / 2.4)) - 0.055, 4)


def save_json(path: Path, data: dict) -> None:
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def load_json(name: str) -> dict:
    return json.loads((MOD / name).read_text(encoding="utf-8"))


def build_materials() -> dict:
    def pbr(name: str, lin_rgb: tuple[float, float, float], metal: float, rough: float, **extra) -> dict:
        srgb = [lin_to_srgb(c) for c in lin_rgb]
        stage = {
            "baseColorFactor": [*srgb, 1.0],
            "metallicFactor": metal,
            "roughnessFactor": rough,
        }
        stage.update(extra)
        return {
            "name": name,
            "mapTo": name,
            "class": "Material",
            "version": 1.5,
            "dynamicCubemap": True,
            "materialTag0": "beamng",
            "materialTag1": "vehicle",
            "Stages": [stage, {}, {}, {}],
            "translucentBlendOp": "None",
        }

    mats = {
        "stratos_hlmod_epdm": pbr("stratos_hlmod_epdm", (0.009, 0.011, 0.014), 0.02, 0.62),
        "stratos_hlmod_case": pbr("stratos_hlmod_case", (0.021, 0.026, 0.035), 0.24, 0.36),
        "stratos_hlmod_piano": pbr(
            "stratos_hlmod_piano",
            (0.008, 0.012, 0.019),
            0.32,
            0.16,
            clearCoatFactor=0.85,
            clearCoatRoughnessFactor=0.08,
        ),
        "stratos_hlmod_baffle": pbr("stratos_hlmod_baffle", (0.004, 0.006, 0.009), 0.04, 0.56),
        "stratos_hlmod_titan": pbr("stratos_hlmod_titan", (0.165, 0.20, 0.249), 0.79, 0.25),
        "stratos_hlmod_alu": pbr("stratos_hlmod_alu", (0.79, 0.84, 0.89), 0.84, 0.18),
        "stratos_hlmod_copper": pbr("stratos_hlmod_copper", (0.74, 0.155, 0.022), 0.68, 0.25),
        "stratos_hlmod_opal": pbr("stratos_hlmod_opal", (0.49, 0.57, 0.66), 0.20, 0.24),
        "stratos_hlmod_glass": {
            "name": "stratos_hlmod_glass",
            "mapTo": "stratos_hlmod_glass",
            "class": "Material",
            "version": 1.5,
            "dynamicCubemap": True,
            "materialTag0": "beamng",
            "materialTag1": "vehicle",
            "Stages": [
                {
                    "baseColorFactor": [0.10, 0.13, 0.17, 0.11],
                    "metallicFactor": 0.02,
                    "roughnessFactor": 0.03,
                    "opacityFactor": 0.11,
                    "clearCoatFactor": 0.85,
                    "clearCoatRoughnessFactor": 0.04,
                },
                {},
                {},
                {},
            ],
            "translucentBlendOp": "LerpAlpha",
            "translucent": True,
            "translucentZWrite": False,
            "castShadows": False,
            "doubleSided": True,
        },
    }

    # Verify zero key collisions against all existing material libraries.
    prior_keys: set[str] = set()
    for mf in sorted(MOD.glob("*.materials.json")):
        if mf.name == OUT_MATS.name:
            continue
        prior_keys.update(json.loads(mf.read_text(encoding="utf-8")).keys())
    overlap = sorted(set(mats) & prior_keys)
    assert not overlap, f"Material key collision: {overlap}"
    save_json(OUT_MATS, mats)
    return mats


def build_jbeam_and_config(spot_coords: dict[str, dict[str, list[float]]]) -> dict:
    body = load_json("stratos_body.jbeam")
    elec = load_json("stratos_electronics.jbeam")
    lighting_base = elec["stratos_lighting_full"]

    parts: dict[str, dict] = {}
    for side in ("L", "R"):
        base_fender = copy.deepcopy(body[f"stratos_bp_fender{side}"])
        fender_key = f"stratos_bp_fender{side}_hlmod"
        mod_slot = f"stratos_headlight_{side}"
        mod_key = f"stratos_headlight_{side}_mod"
        group = f"stratos_bp_fender{side}"
        brk = f"stratos_hl_{side}_break"

        base_fender["information"]["name"] = f"Front Fender {side} (Recessed Headlamp)"
        base_fender["slots2"] = [
            ["name", "allowTypes", "denyTypes", "default", "description"],
            [mod_slot, [mod_slot], [], mod_key, f"Modular LED Headlamp {side}"],
        ]
        base_fender["flexbodies"] = [
            ["mesh", "[group]:", "nonFlexMaterials"],
            [f"stratos_hlmod_fender_F{side}", [group]],
            [f"stratos_hlmod_receiver_{side}", [group]],
            [f"stratos_eyebrow_F{side}", [group]],
            [f"stratos_wheeltub_F{side}", [group]],
            [f"stratos_bp_vent_{side}", [group]],
        ]
        parts[fender_key] = base_fender

        # Extract the matching front spotlight templates from Phase 12 lighting_full
        # and update their baseTranslationGlobal to the new recessed optic centers.
        low_tpl = copy.deepcopy(
            next(
                p
                for p in lighting_base["props"][1:]
                if p[0] == "lowbeam" and p[2] == f"bp_fender{side}_5"
            )
        )
        high_tpl = copy.deepcopy(
            next(
                p
                for p in lighting_base["props"][1:]
                if p[0] == "highbeam" and p[2] == f"bp_fender{side}_5"
            )
        )
        sig_tpl = copy.deepcopy(
            next(
                p
                for p in lighting_base["props"][1:]
                if p[0] == f"signal_{side}" and p[2] == f"bp_fender{side}_5"
            )
        )

        for tpl, key in ((low_tpl, "low"), (high_tpl, "high"), (sig_tpl, "sig")):
            x, y, z = spot_coords[side][key]
            tpl[-1]["baseTranslationGlobal"] = {"x": x, "y": y, "z": z}

        sensor_beam = copy.deepcopy(
            next(
                b
                for b in lighting_base["beams"][1:]
                if isinstance(b, list) and b[0] == f"bp_fender{side}_0"
            )
        )
        beam_defaults = copy.deepcopy(lighting_base["beams"][1])
        beam_defaults["disableMeshBreaking"] = True
        beam_defaults["disableTriangleBreaking"] = True

        hl_glow = {
            f"stratos_elec_hl_{ch}_{side}": copy.deepcopy(
                lighting_base["glowMap"][f"stratos_elec_hl_{ch}_{side}"]
            )
            for ch in ("drl", "low", "high", "sig")
        }

        parts[mod_key] = {
            "information": {
                "authors": "Project Stratos",
                "name": f"Modular LED Headlamp {side}",
                "value": 1200,
            },
            "slotType": mod_slot,
            "flexbodies": [
                ["mesh", "[group]:", "nonFlexMaterials"],
                [f"stratos_hlmod_housing_{side}", [group]],
                [
                    f"stratos_hlmod_glass_{side}",
                    [group],
                    [],
                    {
                        "deformGroup": brk,
                        "deformMaterialBase": "stratos_hlmod_glass",
                        "deformMaterialDamaged": "stratos_bp_fracture",
                    },
                ],
                [
                    f"stratos_hlmod_drl_{side}",
                    [group],
                    [],
                    {
                        "deformGroup": brk,
                        "deformMaterialBase": f"stratos_elec_hl_drl_{side}",
                        "deformMaterialDamaged": "stratos_elec_backing_off",
                    },
                ],
                [
                    f"stratos_hlmod_low_{side}",
                    [group],
                    [],
                    {
                        "deformGroup": brk,
                        "deformMaterialBase": f"stratos_elec_hl_low_{side}",
                        "deformMaterialDamaged": "stratos_elec_backing_off",
                    },
                ],
                [
                    f"stratos_hlmod_high_{side}",
                    [group],
                    [],
                    {
                        "deformGroup": brk,
                        "deformMaterialBase": f"stratos_elec_hl_high_{side}",
                        "deformMaterialDamaged": "stratos_elec_backing_off",
                    },
                ],
                [
                    f"stratos_hlmod_sig_{side}",
                    [group],
                    [],
                    {
                        "deformGroup": brk,
                        "deformMaterialBase": f"stratos_elec_hl_sig_{side}",
                        "deformMaterialDamaged": "stratos_elec_backing_off",
                    },
                ],
            ],
            "beams": [
                ["id1:", "id2:"],
                beam_defaults,
                sensor_beam,
            ],
            "glowMap": hl_glow,
            "props": [
                copy.deepcopy(lighting_base["props"][0]),
                low_tpl,
                high_tpl,
                sig_tpl,
            ],
        }

    # Companion lighting harness for modular headlamps: preserves mirrors, taillights,
    # roof lightbar, CHMSL and chase pods while delegating front headlamp flexbodies,
    # front spotlights, sensor beams and front glowMaps to the removable modules.
    lighting_mod = copy.deepcopy(lighting_base)
    lighting_mod["information"]["name"] = "Stratos LED Lighting Harness (Modular Headlamps)"
    lighting_mod["flexbodies"] = [lighting_mod["flexbodies"][0]] + [
        row
        for row in lighting_mod["flexbodies"][1:]
        if not row[0].startswith("stratos_elec_hl_")
    ]
    lighting_mod["beams"] = [
        row
        for row in lighting_mod["beams"]
        if not (isinstance(row, list) and row[0] in ("bp_fenderL_0", "bp_fenderR_0"))
    ]
    lighting_mod["glowMap"] = {
        k: v
        for k, v in lighting_mod["glowMap"].items()
        if not k.startswith("stratos_elec_hl_")
    }
    lighting_mod["props"] = [lighting_mod["props"][0]] + [
        row
        for row in lighting_mod["props"][1:]
        if row[2] not in ("bp_fenderL_5", "bp_fenderR_5")
    ]
    parts["stratos_lighting_hlmod"] = lighting_mod

    save_json(OUT_JBEAM, parts)

    # Wire Baja 40 to the recessed modular headlamps while preserving all 40" wheel/tire parts.
    pc = load_json("baja_40.pc")
    pc["parts"]["stratos_bp_fenderL"] = "stratos_bp_fenderL_hlmod"
    pc["parts"]["stratos_bp_fenderR"] = "stratos_bp_fenderR_hlmod"
    pc["parts"]["stratos_headlight_L"] = "stratos_headlight_L_mod"
    pc["parts"]["stratos_headlight_R"] = "stratos_headlight_R_mod"
    pc["parts"]["stratos_lighting"] = "stratos_lighting_hlmod"
    save_json(MOD / "baja_40.pc", pc)

    info = load_json("info_baja_40.json")
    info["Description"] = (
        "40x12.50R17 race tires, 17-inch bronze split-spoke beadlocks, paired vertical spares, "
        "and flush modular LED headlamps in sculpted front fenders. Rear-mid V8 with selectable 4WD."
    )
    save_json(MOD / "info_baja_40.json", info)
    return parts


def collect_prior_dae_nodes() -> set[str]:
    nodes: set[str] = set()
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    for dae in sorted(MOD.glob("*.dae")):
        if dae.name == OUT_DAE.name:
            continue
        root = ET.parse(dae).getroot()
        for node in root.findall(".//c:visual_scene/c:node", ns):
            name = node.attrib.get("name") or node.attrib.get("id")
            if name:
                nodes.add(name)
    return nodes


def main() -> None:
    bpy.ops.wm.open_mainfile(filepath=str(PROD_BLEND))
    scene_meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    assert {o.name for o in scene_meshes} == set(MESH_MAP), (
        f"Unexpected meshes in {PROD_BLEND}: {sorted(o.name for o in scene_meshes)}"
    )

    # Ensure every Blender material maps cleanly to a BeamNG material name.
    new_mats: dict[str, bpy.types.Material] = {}
    for orig_name, bng_name in MAT_MAP.items():
        if bng_name not in new_mats:
            src = bpy.data.materials.get(orig_name)
            if orig_name == bng_name and src is not None:
                mat = src
            else:
                mat = bpy.data.materials.get(bng_name) or bpy.data.materials.new(bng_name)
                if src is not None:
                    mat.diffuse_color = src.diffuse_color
            assert mat.name == bng_name, f"Material name collision: {mat.name} != {bng_name}"
            new_mats[bng_name] = mat

    exported_objs: list[bpy.types.Object] = []
    mesh_stats: dict[str, dict] = {}
    spot_coords: dict[str, dict[str, list[float]]] = {"L": {}, "R": {}}

    for orig_name in sorted(MESH_MAP):
        ob = bpy.data.objects[orig_name]
        bng_name = MESH_MAP[orig_name]
        ob.name = bng_name
        ob.data.name = bng_name

        mapped_slots = []
        for idx, mat in enumerate(ob.data.materials):
            assert mat is not None and mat.name in MAT_MAP, (
                f"Unmapped material on {orig_name}: {mat}"
            )
            target_name = MAT_MAP[mat.name]
            ob.data.materials[idx] = new_mats[target_name]
            mapped_slots.append(target_name)

        bm = bmesh.new()
        bm.from_mesh(ob.data)
        non_manifold = sum(not e.is_manifold for e in bm.edges)
        degenerate = sum(f.calc_area() < 1e-12 for f in bm.faces)
        bm.free()
        assert non_manifold == 0, f"Non-manifold edges on {bng_name}: {non_manifold}"
        assert degenerate == 0, f"Degenerate faces on {bng_name}: {degenerate}"

        ob.data.calc_loop_triangles()
        uv_layer = ob.data.uv_layers.active
        assert uv_layer is not None, f"Missing UV layer on {bng_name}"
        uv = uv_layer.data
        oob = 0
        collapsed = 0
        for tri in ob.data.loop_triangles:
            a, b, c = (uv[k].uv for k in tri.loops)
            if any(u < -1e-5 or u > 1.0 + 1e-5 for p in (a, b, c) for u in p):
                oob += 1
            if abs((a - b).cross(c - b)) < 1e-13:
                collapsed += 1
        assert oob == 0 and collapsed == 0, (
            f"Bad UVs on {bng_name}: oob={oob}, collapsed={collapsed}"
        )

        # Compute BeamNG-shifted optic centers for SPOTLIGHT alignment.
        pts = [ob.matrix_world @ v.co for v in ob.data.vertices]
        cx = sum(p.x for p in pts) / len(pts)
        min_y = min(p.y for p in pts) + mech.Y_EXPORT_OFFSET
        cz = sum(p.z for p in pts) / len(pts)
        for side in ("L", "R"):
            for ch in ("low", "high", "sig"):
                if bng_name == f"stratos_hlmod_{ch}_{side}":
                    # Place spotlight flare slightly forward of the optic emitter face.
                    spot_coords[side][ch] = [
                        round(cx, 4),
                        round(min_y - 0.018, 4),
                        round(cz, 4),
                    ]

        mesh_stats[bng_name] = {
            "vertices": len(ob.data.vertices),
            "tris": len(ob.data.loop_triangles),
            "non_manifold": non_manifold,
            "materials": mapped_slots,
        }
        exported_objs.append(ob)

    prior_nodes = collect_prior_dae_nodes()
    overlap = sorted(set(mesh_stats) & prior_nodes)
    assert not overlap, f"DAE mesh name collision with prior DAEs: {overlap}"

    used_mat_names = sorted({m for st in mesh_stats.values() for m in st["materials"]})
    used_mats = [new_mats[name] for name in used_mat_names]

    export_info = mech.export_collada_141(
        exported_objs, used_mats, OUT_DAE, mech.Y_EXPORT_OFFSET
    )
    export_info.pop("animated_prop_nodes", None)
    export_info["dae_sha256"] = hashlib.sha256(OUT_DAE.read_bytes()).hexdigest()

    hl_mats = build_materials()
    # Verify 100% material coverage across existing + new libraries.
    all_mat_keys: set[str] = set()
    for mf in sorted(MOD.glob("*.materials.json")):
        all_mat_keys.update(json.loads(mf.read_text(encoding="utf-8")).keys())
    missing_mats = sorted(set(used_mat_names) - all_mat_keys)
    assert not missing_mats, f"Missing BeamNG materials: {missing_mats}"

    jbeam_parts = build_jbeam_and_config(spot_coords)

    report = {
        "source_blend": "blender/production/STRATOS_HEADLIGHTS.blend",
        "source_blend_sha256": hashlib.sha256(PROD_BLEND.read_bytes()).hexdigest(),
        "export": export_info,
        "meshes": mesh_stats,
        "dae_collisions_with_prior": 0,
        "new_materials": sorted(hl_mats),
        "all_used_materials": used_mat_names,
        "missing_materials": 0,
        "jbeam_parts": sorted(jbeam_parts),
        "spotlight_positions": spot_coords,
    }
    save_json(OUT_REPORT, report)
    print("HEADLIGHTS_GAME_EXPORT_OK", len(mesh_stats), export_info["dae_sha256"][:12])


if __name__ == "__main__":
    main()
