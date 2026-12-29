# Phase 11 · Stratos Production PBR Materials, UV Density & Day/Night Calibration

Phase 11 upgrades the Stratos Prerunner from flat placeholder shaders to a complete **BeamNG.drive PBR v1.5 material and texture suite** (`100` additive skinned materials across `factory` and `baja_wear` finishes, `64` original seamless procedural PBR maps in `textures/source/`, `textures/production/`, and `mod/vehicles/stratos/textures/`, `7.64 MB` deployed) delivered via `stratos_pbr_materials` (`stratos_mod` slot -> `paint_design` `globalSkin`) in [materials_factory.pc](../mod/vehicles/stratos/materials_factory.pc) and [materials_wear.pc](../mod/vehicles/stratos/materials_wear.pc). All frozen Phase 01–10 parent `.blend` files, `.dae` libraries, `*.materials.json` files, and earlier configurations (`body_physics`, `interior_preview`, `mechanical_preview`, `exterior_preview`, `driveable_prototype`, `rolling_chassis`) remain byte-for-byte untouched.

![Daylight Factory PBR front 3/4 in BeamNG.drive 0.41](../renders/materials/ingame_day_factory_front3q.png)

## Original PBR Texture Library & Material Architecture

Running [generate_materials.py](../scripts/automation/generate_materials.py) deterministically synthesizes **64 original PBR maps** (`15.72 MB` editable high-resolution masters in `textures/source/`, downsampled to `7.64 MB` game-ready `.color.png`, `.normal.png`, and `.data.png` maps in `textures/production/` and `mod/vehicles/stratos/textures/`, verified byte-identical with `0` missing texture references across all six `*.materials.json` libraries and seamless periodic wrap continuity (`<= 1.163×` max border-to-interior transition ratio across all 59 tileable maps)):

![16 of 64 original procedural PBR v1.5 production texture swatches](../renders/materials/material_swatches.png)

- **100% coverage of all 50 custom Stratos materials (`× 2` skins = `100` PBR v1.5 materials in [pbr.materials.json](../mod/vehicles/stratos/pbr.materials.json), `0` key collisions):** Every material enables `dynamicCubemap: true` for live sky, horizon, and night reflection fidelity, and all five tiled high-frequency detail materials (`stratos_carbon_composite`, `stratos_int_alcantara_perf`, `stratos_int_floor_grip`, `stratos_mech_cast_alu`, `stratos_mech_radiator_core`) bind their AO maps to **`ambientOcclusionDetailMap`** (never 1× `ambientOcclusionMap`) so rockers, inner bed walls, perforated Alcantara, diamond plate, cast aluminum, and radiator cores tile crisply at `18×–32×` with zero coarse checkerboard artifacts. Built-in BeamNG dynamic mirror shaders (`mirror_F`, `mirror_CX`) remain untouched.
- **Live `instanceDiffuse` + `colorPaletteMap` paintability:** `stratos_paint_orange` (Paint Slot 1 via `stratos_palette_r.color.png`) and `stratos_paint_copper` (Paint Slot 2 via `stratos_palette_g.color.png`) use official 2-layer PBR v1.5 (`activeLayers: 2`) with Stage 1 clearcoat orange-peel micro-normals (`detailScale: [40, 40]`, no redundant Stage 0 normal) and metallic flake roughness. Changing vehicle paint live in BeamNG repaints all body panels and accent handles cleanly while leaving carbon fiber, rubber, glass, and trim untouched.
- **Baja desert weathered finish (`stratos_skin_baja_wear` / `materials_wear.pc`):** Places a warm Mojave sand/dust composite substrate on Stage 0 beneath live `instanceDiffuse` paint masked by stone-chip/dust opacity (`stratos_wear_paint_o.data.png`) and eroded clearcoat (`stratos_wear_paint_cc.data.png`), paired with dusty dark vulcanized 39" Baja tires (`stratos_rubber_wear_b/r`), directional warm straw/bronze titanium exhaust with restrained localized violet heat-cycle weld bands (`stratos_exhaust_ti_wear_b`, `9.14%` blue-dominant pixels), scuffed titanium skid armor, dusty powdercoated frame tubes, and a twin wiper-arc windshield dust gradient (`stratos_glass_wear_b/o/r`) verified live from driver POV ([ingame_day_wear_driver.png](../renders/materials/ingame_day_wear_driver.png)) keeping the driver's central swept sightline clear.
- **Cockpit anti-glare calibration:** Deep matte charcoal micro-suede Alcantara (`stratos_int_alcantara_dark`, roughness `0.93`), staggered perforated Alcantara seat centers (`roughness 0.91`), satin bead-blasted steering-wheel TDC & anodized bezels (`stratos_int_anodized_orange`, roughness `0.42`, `clearCoatFactor: 0.12` down from glossy `0.60`), and matte satin interior carbon (`clearCoatFactor: 0.14`) eliminate daytime dashboard and steering-wheel glare in driver POV.
- **Day/night calibrated glazing, optics & fractured glass:** Intact cabin glazing (`stratos_int_clear_glass`, `opacityFactor: 0.11`), polycarbonate lamp lenses (`stratos_glass_lens`, `opacityFactor: 0.14` with fluted micro-optic normal), and spiderweb laminated glass fracture (`stratos_bp_fracture`, `opacityFactor: 0.46`, matched `stratos_fracture_n.normal.png` + `stratos_fracture_r.data.png` derived directly from `generate_body.fracture()`) refract daylight sharply without milky washout under oncoming headlights at midnight. Exterior LEDs (`stratos_led_white/red/amber`, `1800–4200 nits`) and backlit cockpit gauges (`stratos_int_graphics`, `240 nits`) stay crisp at night without blooming.

## UV Texel Density Audit & Blender Cycles Verification

[materials_uv_audit.py](../scripts/automation/materials_uv_audit.py) audits all **200 meshes / 217,304 triangles** across the four active Collada libraries (`stratos_exterior.dae`, `stratos_mechanical.dae`, `stratos_interior.dae`, `stratos_body.dae`) in [materials_uv.json](../tests/validation/materials_uv.json):

| Active DAE | Meshes | Triangles | Missing / OOB UV | Collapsed UV Tris | Base Median @1024px | Min Effective Detail |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `stratos_exterior.dae` | 67 | 66,584 | 0 / 0 | 1,771* | 882.64 px/m | 477.56 px/m** |
| `stratos_mechanical.dae` | 77 | 98,792 | 0 / 0 | 0 | 1,149.93 px/m | 1,567.54 px/m |
| `stratos_interior.dae` | 34 | 43,768 | 0 / 0 | 0 | 1,586.91 px/m | 4,413.32 px/m |
| `stratos_body.dae` | 22 | 8,160 | 0 / 0 | 0 | 1,286.28 px/m | 799.96 px/m |
| **Combined** | **200** | **217,304** | **0 / 0** | **1,771*** | **—** | **>= 799.96 px/m (active)** |

*\*Frozen Phase 07 `stratos_exterior.dae` contains `1,771` degenerate thin-edge 3.5 mm solidify rim triangles (`2.66%`); all mechanical, interior, and body DAEs have `0` collapsed UV triangles. Across all `60` primary bilateral L/R pairs (Phases 07–10 body/fender/bed/door/mechanical/interior meshes), max UV density asymmetry is `0.82%`; the `4` Phase 10 B-pillar split thin-trim pairs (`stratos_bp_fixed/moving_belt/seal_L/R`, all high-density `888–3,871 px/m`) differ by `2.43%–58.97%` due to independent Smart-UV packing and the single centered backlight surround assigned to `stratos_bp_fixed_seal_L` (all explicitly recorded in [materials_uv.json](../tests/validation/materials_uv.json)).*
*\*\*`477.56 px/m` belongs to replaced `stratos_windshield` in `stratos_exterior.dae`; the active `stratos_bp_windshield` in `stratos_body.dae` is `799.96 px/m`, and large multi-part mechanical meshes (`stratos_mech_frame` `95.3 px/m` base, `stratos_mech_spares` `96.7 px/m` base) achieve `1,848.0 px/m` and `1,567.5 px/m` effective detail density via calibrated `detailScale` (`[40, 40]` and `[36, 36]`).*

[materials_views.py](../scripts/blender/materials_views.py) assembled [STRATOS_MATERIALS.blend](../blender/production/STRATOS_MATERIALS.blend) from the frozen production `.blend` files with Principled BSDF image shaders and rendered seven Cycles plates ([day front 3/4](../renders/materials/studio_day_front3q.png), [day rear 3/4](../renders/materials/studio_day_rear3q.png), [night front 3/4](../renders/materials/studio_night_front3q.png), [raking paint & carbon](../renders/materials/studio_raking_paint_carbon.png), [cockpit anti-glare](../renders/materials/studio_cockpit_antiglare.png), [Baja wear](../renders/materials/studio_baja_wear.png), and [UV grid checker](../renders/materials/uv_checker_overlay.png)).

![Blender Cycles UV checker overlay across exterior, mechanical and interior meshes](../renders/materials/uv_checker_overlay.png)

## Live BeamNG.drive 0.41 Daylight & Night Verification · 29 December 2026

Verified live on `/levels/gridmap_v2/main.level.json` (Direct3D11, native MCP) with **`0` vehicle/material errors, `0` missing textures, and `0` physics instability events**. Full telemetry and SHA-256 capture hashes are archived in [materials_live.json](../tests/validation/materials_live.json) and enforced by [materials_audit.py](../scripts/automation/materials_audit.py):

| Test Scenario | Config | Time of Day (`sun_elev`) | Load (ms) | Nodes / Beams | Broken / Damage | Visual Result |
| --- | --- | --- | ---: | --- | --- | --- |
| Daylight factory PBR | `materials_factory` | `0.10` (`+66.6°`) | 8.82 | 618 / 3,688 | 0 / 0.0 | Crisp orange clearcoat, obsidian 2×2 carbon, deep rubber, zero dash/wheel glare ([front](../renders/materials/ingame_day_factory_front3q.png), [rear](../renders/materials/ingame_day_factory_rear3q.png), [driver](../renders/materials/ingame_day_driver_antiglare.png)) |
| Live paint swap | `materials_factory` | `0.10` (`+66.6°`) | — | 618 / 3,688 | 0 / 0.0 | Live `Baja Cobalt Blue` metallic clearcoat + silver accents via `instanceDiffuse`, carbon/trim untouched ([cobalt](../renders/materials/ingame_day_paint_cobalt.png)) |
| Daylight Baja wear | `materials_wear` | `0.10` (`+66.6°`) | 8.86 | 618 / 3,688 | 0 / 0.0 | Stone chips over desert dust substrate, dusty 39" tires, straw/bronze + localized violet titanium exhaust, live wiper-arc driver POV ([wear](../renders/materials/ingame_day_wear_front3q.png), [exhaust](../renders/materials/ingame_day_wear_rear_exhaust.png), [driver](../renders/materials/ingame_day_wear_driver.png)) |
| Daylight glass fracture | `materials_factory` | `0.10` (`+66.6°`) | — | 618 / 3,688 | 1 glass / 500 | 3D beveled crack normal refraction with clear horizon readability ([day crack](../renders/materials/ingame_day_fracture_driver.png)) |
| Midnight exterior + beams | `materials_factory` | `0.50` (`-66.6°`) | — | 618 / 3,688 | 0 / 0.0 | Warm amber brows, ruby taillights, gleaming beadlocks, crisp 2×2 carbon and DRLs under oncoming high beams ([front](../renders/materials/ingame_night_factory_front3q.png), [rear](../renders/materials/ingame_night_factory_rear3q.png)) |
| Night A/B fracture glare | `materials_factory` | `0.266` (`-4.9°`, post-sunset civil twilight / `phase: "night"`) | — | 618 / 3,688 | 0 vs cracked | Controlled A/B identical-pose night driver POV facing oncoming D-Series high beams (`13.5 m` ahead, `nightLightsActive: true`): `23.63%` windshield ROI diff (`>15/255`), crisp spiderweb cracks with zero opaque milky bloom, oncoming headlights/grille & backlit gauges legible ([intact](../renders/materials/ingame_night_driver_cockpit.png), [cracked](../renders/materials/ingame_night_fracture_glare.png)) |
| Backward compatibility | `body_physics` | `0.10` (`+66.6°`) | 7.41 | 618 / 3,688 | 0 / 0.0 | Phase 10 config reloads cleanly with zero errors or instability |

![Midnight Stratos front 3/4 illuminated by oncoming pickup headlights in BeamNG.drive 0.41](../renders/materials/ingame_night_factory_front3q.png)

## Reproduction

```powershell
py scripts/automation/generate_materials.py --deploy
py scripts/automation/materials_uv_audit.py
py scripts/automation/materials_swatches.py
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/materials_views.py"
py scripts/automation/materials_audit.py --write
py -m unittest tests/test_materials.py -v
py scripts/automation/evidence.py
```

Phase 12 advances to functional electronics, lighting/headlamps, indicators, horn, live digital instrument displays, ABS, traction control, and selectable drive modes.
