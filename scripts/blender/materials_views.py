"""Build blender/production/STRATOS_MATERIALS.blend and render Phase 11 Cycles PBR & UV inspection plates.

Non-destructively appends frozen production assemblies (exterior, mechanical, interior, body),
wires every material to our original textures/production PBR maps on Principled BSDF, verifies
UV texel density visually, and renders daylight, night, raking, cockpit anti-glare, Baja wear,
UV-checker, and texture swatch contact-sheet plates under renders/materials/.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]
TEX_DIR = ROOT / "textures" / "production"
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
OUT_BLEND = ROOT / "blender" / "production" / "STRATOS_MATERIALS.blend"
RENDER_DIR = ROOT / "renders" / "materials"

REPLACED_EXT = {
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

IMG_CACHE: dict[tuple[str, str], bpy.types.Image] = {}


def load_image(rel_or_name: str, colorspace: str = "sRGB") -> bpy.types.Image:
    key = (rel_or_name, colorspace)
    if key in IMG_CACHE:
        return IMG_CACHE[key]
    if rel_or_name.startswith("/vehicles/stratos/textures/"):
        p = TEX_DIR / rel_or_name.split("/")[-1]
    elif rel_or_name.startswith("/vehicles/stratos/"):
        p = MOD_DIR / rel_or_name.split("/")[-1]
    else:
        p = TEX_DIR / rel_or_name
    assert p.exists(), f"Missing texture for Blender Cycles shader: {p}"
    im = bpy.data.images.load(str(p), check_existing=True)
    im.colorspace_settings.name = colorspace
    IMG_CACHE[key] = im
    return im


def srgb_to_linear(c: float) -> float:
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def apply_pbr_skin(pbr_lib: dict, skin: str, paints: list[dict]) -> None:
    """Wire every Blender material to its corresponding Phase 11 PBR texture maps in pbr.materials.json."""
    sfx = f".skin.{skin}"
    paint0 = paints[0]
    paint1 = paints[1]

    for mat in bpy.data.materials:
        base_name = mat.name
        key = base_name + sfx
        if key not in pbr_lib:
            continue
        spec = pbr_lib[key]
        st0 = spec["Stages"][0]
        st1 = spec["Stages"][1] if spec.get("activeLayers", 1) >= 2 else {}

        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        uv_node = nt.nodes.new("ShaderNodeTexCoord")

        def make_tex(path_str: str, cs: str, scale: list[float] | None = None):
            tex = nt.nodes.new("ShaderNodeTexImage")
            tex.image = load_image(path_str, cs)
            if scale is not None:
                mp = nt.nodes.new("ShaderNodeMapping")
                mp.inputs["Scale"].default_value = (float(scale[0]), float(scale[1]), 1.0)
                nt.links.new(uv_node.outputs["UV"], mp.inputs["Vector"])
                nt.links.new(mp.outputs["Vector"], tex.inputs["Vector"])
            else:
                nt.links.new(uv_node.outputs["UV"], tex.inputs["Vector"])
            return tex

        # Live paintable 2-layer materials (stratos_paint_orange, stratos_paint_copper)
        if st1.get("instanceDiffuse"):
            pinfo = paint0 if base_name == "stratos_paint_orange" else paint1
            p_rgb = tuple(srgb_to_linear(v) for v in pinfo["baseColor"][:3]) + (1.0,)
            if st1.get("opacityMap"):
                # Baja wear: mix Stage 0 dusty substrate with Stage 1 live paint via wear opacity
                sub_tex = make_tex(st0["baseColorMap"], "sRGB")
                op_tex = make_tex(st1["opacityMap"], "Non-Color")
                mix_col = nt.nodes.new("ShaderNodeMix")
                mix_col.data_type = "RGBA"
                mix_col.inputs["B"].default_value = p_rgb
                nt.links.new(op_tex.outputs["Color"], mix_col.inputs["Factor"])
                nt.links.new(sub_tex.outputs["Color"], mix_col.inputs["A"])
                nt.links.new(mix_col.outputs["Result"], bsdf.inputs["Base Color"])

                r_sub = make_tex(st0["roughnessMap"], "Non-Color")
                mix_r = nt.nodes.new("ShaderNodeMix")
                mix_r.data_type = "FLOAT"
                mix_r.inputs["B"].default_value = float(pinfo["roughness"])
                nt.links.new(op_tex.outputs["Color"], mix_r.inputs["Factor"])
                nt.links.new(r_sub.outputs["Color"], mix_r.inputs["A"])
                nt.links.new(mix_r.outputs["Result"], bsdf.inputs["Roughness"])

                mix_m = nt.nodes.new("ShaderNodeMix")
                mix_m.data_type = "FLOAT"
                mix_m.inputs["A"].default_value = float(st0.get("metallicFactor", 0.08))
                mix_m.inputs["B"].default_value = float(pinfo["metallic"])
                nt.links.new(op_tex.outputs["Color"], mix_m.inputs["Factor"])
                nt.links.new(mix_m.outputs["Result"], bsdf.inputs["Metallic"])

                if st1.get("clearCoatMap"):
                    cc_tex = make_tex(st1["clearCoatMap"], "Non-Color")
                    nt.links.new(cc_tex.outputs["Color"], bsdf.inputs["Coat Weight"])
                else:
                    bsdf.inputs["Coat Weight"].default_value = float(st1.get("clearCoatFactor", 0.5))
                bsdf.inputs["Coat Roughness"].default_value = float(st1.get("clearCoatRoughnessFactor", 0.16))
            else:
                bsdf.inputs["Base Color"].default_value = p_rgb
                bsdf.inputs["Metallic"].default_value = float(pinfo["metallic"])
                bsdf.inputs["Roughness"].default_value = float(pinfo["roughness"])
                bsdf.inputs["Coat Weight"].default_value = float(pinfo["clearcoat"])
                bsdf.inputs["Coat Roughness"].default_value = float(pinfo["clearcoatRoughness"])
            if st1.get("detailNormalMap"):
                ntex = make_tex(st1["detailNormalMap"], "Non-Color", st1.get("detailScale", [32, 32]))
                nmap = nt.nodes.new("ShaderNodeNormalMap")
                nmap.inputs["Strength"].default_value = float(st1.get("detailNormalMapStrength", 0.15))
                nt.links.new(ntex.outputs["Color"], nmap.inputs["Color"])
                nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
            continue

        # Standard single-stage PBR v1.5 material
        bcf = st0.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0])
        lin_bcf = (srgb_to_linear(bcf[0]), srgb_to_linear(bcf[1]), srgb_to_linear(bcf[2]), 1.0)
        dscale = st0.get("detailScale")

        if st0.get("baseColorMap"):
            btex = make_tex(st0["baseColorMap"], "sRGB")
            mix_b = nt.nodes.new("ShaderNodeMix")
            mix_b.data_type = "RGBA"
            mix_b.blend_type = "MULTIPLY"
            mix_b.inputs["Factor"].default_value = 1.0
            mix_b.inputs["B"].default_value = lin_bcf
            nt.links.new(btex.outputs["Color"], mix_b.inputs["A"])
            base_out = mix_b.outputs["Result"]
        elif st0.get("detailMap"):
            dtex = make_tex(st0["detailMap"], "sRGB", dscale or [24, 24])
            mix_b = nt.nodes.new("ShaderNodeMix")
            mix_b.data_type = "RGBA"
            mix_b.blend_type = "MULTIPLY"
            mix_b.inputs["Factor"].default_value = 1.0
            mix_b.inputs["B"].default_value = lin_bcf
            nt.links.new(dtex.outputs["Color"], mix_b.inputs["A"])
            base_out = mix_b.outputs["Result"]
        else:
            base_out = None

        ao_path = st0.get("ambientOcclusionDetailMap") or st0.get("ambientOcclusionMap")
        if ao_path:
            ao_scale = (dscale or [24, 24]) if st0.get("ambientOcclusionDetailMap") else None
            aotex = make_tex(ao_path, "Non-Color", ao_scale)
            mix_ao = nt.nodes.new("ShaderNodeMix")
            mix_ao.data_type = "RGBA"
            mix_ao.blend_type = "MULTIPLY"
            mix_ao.inputs["Factor"].default_value = 0.85
            if base_out is not None:
                nt.links.new(base_out, mix_ao.inputs["A"])
            else:
                mix_ao.inputs["A"].default_value = lin_bcf
            nt.links.new(aotex.outputs["Color"], mix_ao.inputs["B"])
            nt.links.new(mix_ao.outputs["Result"], bsdf.inputs["Base Color"])
        elif base_out is not None:
            nt.links.new(base_out, bsdf.inputs["Base Color"])
        else:
            bsdf.inputs["Base Color"].default_value = lin_bcf

        bsdf.inputs["Metallic"].default_value = float(st0.get("metallicFactor", 0.0))

        if st0.get("roughnessMap"):
            rtex = make_tex(st0["roughnessMap"], "Non-Color")
            nt.links.new(rtex.outputs["Color"], bsdf.inputs["Roughness"])
        elif st0.get("roughnessDetailMap"):
            rtex = make_tex(st0["roughnessDetailMap"], "Non-Color", dscale or [24, 24])
            nt.links.new(rtex.outputs["Color"], bsdf.inputs["Roughness"])
        else:
            bsdf.inputs["Roughness"].default_value = float(st0.get("roughnessFactor", 0.5))

        if st0.get("clearCoatFactor"):
            bsdf.inputs["Coat Weight"].default_value = float(st0["clearCoatFactor"])
            bsdf.inputs["Coat Roughness"].default_value = float(st0.get("clearCoatRoughnessFactor", 0.12))

        if st0.get("detailNormalMap"):
            ntex = make_tex(st0["detailNormalMap"], "Non-Color", dscale or [24, 24])
            nmap = nt.nodes.new("ShaderNodeNormalMap")
            nmap.inputs["Strength"].default_value = float(st0.get("detailNormalMapStrength", 0.45))
            nt.links.new(ntex.outputs["Color"], nmap.inputs["Color"])
            nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
        elif st0.get("normalMap"):
            ntex = make_tex(st0["normalMap"], "Non-Color")
            nmap = nt.nodes.new("ShaderNodeNormalMap")
            nmap.inputs["Strength"].default_value = 0.6
            nt.links.new(ntex.outputs["Color"], nmap.inputs["Color"])
            nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])

        if spec.get("translucent"):
            op = float(st0.get("opacityFactor", 0.2))
            bsdf.inputs["Alpha"].default_value = op
            bsdf.inputs["IOR"].default_value = 1.52
            if st0.get("opacityMap"):
                otex = make_tex(st0["opacityMap"], "Non-Color")
                math_mul = nt.nodes.new("ShaderNodeMath")
                math_mul.operation = "MULTIPLY"
                math_mul.inputs[1].default_value = op
                nt.links.new(otex.outputs["Color"], math_mul.inputs[0])
                nt.links.new(math_mul.outputs["Value"], bsdf.inputs["Alpha"])

        if st0.get("emissiveFactor"):
            ef = st0["emissiveFactor"]
            if st0.get("emissiveMap"):
                etex = make_tex(st0["emissiveMap"], "sRGB")
                nt.links.new(etex.outputs["Color"], bsdf.inputs["Emission Color"])
                bsdf.inputs["Emission Strength"].default_value = 1.4
            else:
                mx = max(max(ef), 1e-3)
                bsdf.inputs["Emission Color"].default_value = (ef[0] / mx, ef[1] / mx, ef[2] / mx, 1.0)
                bsdf.inputs["Emission Strength"].default_value = min(mx * 3.5, 8.0)


def apply_uv_checker() -> None:
    """Assign a high-contrast UV grid image to every visible mesh for visual texel-density audit."""
    img = bpy.data.images.new("UV_Density_Checker", width=1024, height=1024)
    img.generated_type = "COLOR_GRID"
    mat = bpy.data.materials.new("STRATOS_UV_CHECKER")
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes["Principled BSDF"]
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = img
    nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = 0.55

    for obj in bpy.data.objects:
        if obj.type == "MESH" and obj.name.startswith("stratos_"):
            obj.data.materials.clear()
            obj.data.materials.append(mat)


def append_blend_meshes(blend_path: Path, skip_names: set[str] | None = None) -> list[bpy.types.Object]:
    skip = skip_names or set()
    added: list[bpy.types.Object] = []
    with bpy.data.libraries.load(str(blend_path), link=False) as (data_from, data_to):
        data_to.objects = [n for n in data_from.objects if n.startswith("stratos_") and n not in skip]
    coll = bpy.context.scene.collection
    for obj in data_to.objects:
        if obj is not None and obj.type == "MESH":
            coll.objects.link(obj)
            added.append(obj)
    return added


def setup_scene_base() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 28
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 8
    sc.cycles.transparent_max_bounces = 8
    sc.render.resolution_x = 1280
    sc.render.resolution_y = 720
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    try:
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        sc.view_settings.look = "None"

    # Ground plane
    bpy.ops.mesh.primitive_plane_add(size=40.0, location=(0.0, 1.6, 0.0))
    ground = bpy.context.active_object
    ground.name = "Studio_Ground"
    gmat = bpy.data.materials.new("Studio_Floor_Mat")
    gmat.use_nodes = True
    gbsdf = gmat.node_tree.nodes["Principled BSDF"]
    gbsdf.inputs["Base Color"].default_value = (0.14, 0.15, 0.16, 1.0)
    gbsdf.inputs["Roughness"].default_value = 0.65
    ground.data.materials.append(gmat)


def set_lighting(mode: str) -> None:
    # Remove previous lights
    for obj in list(bpy.data.objects):
        if obj.type == "LIGHT":
            bpy.data.objects.remove(obj, do_unlink=True)
    sc = bpy.context.scene
    world = sc.world or bpy.data.worlds.new("World")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]

    def add_area(name, loc, target, energy, size, color=(1, 1, 1)):
        ldata = bpy.data.lights.new(name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        sc.collection.objects.link(lobj)
        lobj.location = loc
        direction = Vector(target) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        return lobj

    if mode == "day":
        bg.inputs["Color"].default_value = (0.45, 0.56, 0.72, 1.0)
        bg.inputs["Strength"].default_value = 0.85
        add_area("Key_Day", (-5.5, -4.0, 6.0), (0.0, 1.6, 1.1), 1600.0, 4.5, (1.0, 0.96, 0.90))
        add_area("Fill_Day", (5.8, 0.5, 4.0), (0.0, 1.6, 1.0), 550.0, 5.5, (0.80, 0.90, 1.0))
        add_area("Rim_Day", (2.5, 6.5, 4.5), (0.0, 1.6, 1.2), 700.0, 4.0, (1.0, 0.95, 0.88))
    elif mode == "night":
        bg.inputs["Color"].default_value = (0.012, 0.018, 0.035, 1.0)
        bg.inputs["Strength"].default_value = 0.35
        add_area("Moon_Rim", (4.5, 5.5, 5.5), (0.0, 1.6, 1.0), 220.0, 4.0, (0.55, 0.70, 1.0))
        add_area("Street_Fill", (-5.0, -3.5, 3.8), (0.0, 1.5, 1.0), 140.0, 3.0, (1.0, 0.80, 0.55))
    elif mode == "raking":
        bg.inputs["Color"].default_value = (0.06, 0.07, 0.09, 1.0)
        bg.inputs["Strength"].default_value = 0.30
        # Narrow grazing strip lights to reveal clearcoat orange-peel & carbon weave reflections
        l1 = add_area("Strip_Top", (-2.2, -1.8, 3.6), (0.0, 0.8, 1.25), 900.0, 0.45, (1.0, 0.98, 0.95))
        l1.data.shape = "RECTANGLE"
        l1.data.size = 4.2
        l1.data.size_y = 0.35
        l2 = add_area("Strip_Side", (3.6, 0.2, 2.2), (0.0, 1.2, 1.15), 500.0, 0.45, (0.85, 0.92, 1.0))
        l2.data.shape = "RECTANGLE"
        l2.data.size = 3.8
        l2.data.size_y = 0.35


def render_cam(name: str, loc: tuple[float, float, float], target: tuple[float, float, float], lens: float, out_png: Path) -> None:
    sc = bpy.context.scene
    cam_data = bpy.data.cameras.new(name)
    cam_data.lens = lens
    cam_data.clip_start = 0.05
    cam_data.clip_end = 150.0
    cam_obj = bpy.data.objects.new(name, cam_data)
    sc.collection.objects.link(cam_obj)
    cam_obj.location = loc
    direction = Vector(target) - Vector(loc)
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    sc.camera = cam_obj
    out_png.parent.mkdir(parents=True, exist_ok=True)
    sc.render.filepath = str(out_png)
    bpy.ops.render.render(write_still=True)
    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.cameras.remove(cam_data, do_unlink=True)


def main() -> None:
    only_cockpit = "--only-cockpit" in sys.argv
    only_refresh = "--only-refresh" in sys.argv
    spec = json.loads((ROOT / "engineering/materials/materials_spec.json").read_text(encoding="utf-8"))
    pbr_lib = json.loads((MOD_DIR / "pbr.materials.json").read_text(encoding="utf-8"))
    paints = [
        spec["paints"]["Stratos Ember Orange"],
        spec["paints"]["Stratos Copper Accent"],
        spec["paints"]["Basalt Satin"],
    ]

    setup_scene_base()
    append_blend_meshes(ROOT / "blender/production/STRATOS_EXTERIOR.blend", skip_names=REPLACED_EXT)
    append_blend_meshes(ROOT / "blender/production/STRATOS_MECHANICAL.blend")
    append_blend_meshes(ROOT / "blender/production/STRATOS_INTERIOR.blend")
    append_blend_meshes(ROOT / "blender/production/STRATOS_BODY.blend")

    # Save factory PBR Blender production scene first
    apply_pbr_skin(pbr_lib, "factory", paints)
    set_lighting("day")
    OUT_BLEND.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_BLEND))

    if only_cockpit:
        render_cam("Cam_Cockpit", (0.455, 1.555, 1.636), (0.46, 0.85, 1.28), 24.0, RENDER_DIR / "studio_cockpit_antiglare.png")
        print("Phase 11 Blender cockpit anti-glare render complete.")
        return

    if only_refresh:
        render_cam("Cam_Day_F3Q", (-3.8, -2.9, 1.95), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "studio_day_front3q.png")
        apply_pbr_skin(pbr_lib, "baja_wear", paints)
        render_cam("Cam_Wear_F3Q", (-3.8, -2.9, 1.95), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "studio_baja_wear.png")
        print("Phase 11 Blender refreshed factory + Baja wear renders complete.")
        return

    # Vehicle sits around Y in [-0.7, 4.3] m (wheelbase 0.0 -> 3.2 m), Z in [0.0, 2.05] m
    render_cam("Cam_Day_F3Q", (-3.8, -2.9, 1.95), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "studio_day_front3q.png")
    render_cam("Cam_Day_R3Q", (3.8, 6.2, 2.05), (0.0, 1.75, 1.05), 38.0, RENDER_DIR / "studio_day_rear3q.png")

    set_lighting("raking")
    render_cam("Cam_Raking", (-2.1, -1.25, 1.78), (0.05, 0.72, 1.32), 45.0, RENDER_DIR / "studio_raking_paint_carbon.png")

    set_lighting("day")
    render_cam("Cam_Cockpit", (0.455, 1.555, 1.636), (0.46, 0.85, 1.28), 24.0, RENDER_DIR / "studio_cockpit_antiglare.png")

    set_lighting("night")
    render_cam("Cam_Night_F3Q", (-3.8, -2.9, 1.95), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "studio_night_front3q.png")

    # Switch to Baja Wear PBR skin and render daylight wear plate
    apply_pbr_skin(pbr_lib, "baja_wear", paints)
    set_lighting("day")
    render_cam("Cam_Wear_F3Q", (-3.8, -2.9, 1.95), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "studio_baja_wear.png")

    # UV density diagnostic grid overlay
    apply_uv_checker()
    set_lighting("day")
    render_cam("Cam_UV_Checker", (-3.9, -2.9, 2.15), (0.0, 1.6, 1.02), 38.0, RENDER_DIR / "uv_checker_overlay.png")

    print("Phase 11 Blender PBR showcase complete: 7 Cycles plates rendered.")


if __name__ == "__main__":
    main()
