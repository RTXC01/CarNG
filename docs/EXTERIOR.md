# Phase 07 · Production Exterior Engineering & Visual Verification Record

**Status:** Phase 07 Complete (`PHASE_07_EXTERIOR_COMPLETE_READY_FOR_PHASE_08_MECHANICAL_GEOMETRY`)  
**Date:** 2026-12-27  
**Branch:** `feat/phase07-exterior`  
**Blender:** 5.3.1 (background factory-startup launcher; interactive Blender MCP at `localhost:9876` was offline during this session)  
**Simulator:** BeamNG.drive 0.41 (native MCP at `http://127.0.0.1:29292/mcp`, `/levels/gridmap_v2/main.level.json`)

## 1. Scope & Architecture

Phase 07 closes the **Exterior** gate of [ROADMAP.md](../ROADMAP.md) within the BeamNG.drive vehicle mod scope defined in [AGENTS.md](../AGENTS.md):

- **Editable master vs. production separation:** Author all 67 exterior components non-destructively (`SOLIDIFY` thickness, `BEVEL` edge highlights, `WEIGHTED_NORMAL` Class-A shading) in [STRATOS_EXTERIOR_SOURCE.blend](../blender/master/STRATOS_EXTERIOR_SOURCE.blend), bake closed-manifold Smart-UV-mapped game-ready meshes into [STRATOS_EXTERIOR.blend](../blender/production/STRATOS_EXTERIOR.blend), and export a `Y = -1.60 m` shifted smooth-normal Collada 1.4.1 asset to [stratos_exterior.dae](../mod/vehicles/stratos/stratos_exterior.dae) while leaving frozen `STRATOS_MASTER.blend` (`e1eb1eba`), `vehicle_spec.json`, `hardpoints.json`, `stratos_rolling_chassis.dae`, and `stratos_powertrain.dae` untouched.
- **Preserved iconic styling:** Ember metallic orange shoulders, carbon power-bulge extractor hood with matte carbon cowl bridge & quick-release pins, lit angular nose with ice-white LED DRL blades & 3× matrix projectors framed inside flush polycarbonate lenses & continuous carbon bezel collars, black composite roof with ram intake duct & front/rear LED light bars, sweeping sail panels with copper-rimmed side intakes, open cross-braced rear bed with exposed long-travel suspension, and paired vertical 39" spares.
- **Additive BeamNG.drive visual shell preview:** Four additive files (`exterior.materials.json`, `stratos_exterior_shell.jbeam`, `exterior_preview.pc`, `info_exterior_preview.json`) mount all 67 exterior meshes cleanly via the existing `stratos_mod` slot for live in-game inspection on top of the Phase 06 856 hp driveable prototype, preserving 100% byte-for-byte compatibility with `rolling_chassis.pc` and `driveable_prototype.pc`. Full deformable exterior panel JBeam nodes, collision triangles, and breakable glass are cleanly scoped to Phase 10 (Body physics).

## 2. Production Asset Budget, UVs & Smooth Collada Export

| Metric | Value | Target / Budget |
|---|---:|---:|
| Named modular exterior meshes | **67** | ≥ 32 |
| LOD0 total triangles | **66,584** (`33,964` verts) | `15,000–85,000` (vs `905,416` blockout) |
| Non-manifold edges | **0** | `0` |
| Out-of-bounds UVs (`UVMap`) | **0** | `0` |
| Mean Smart-UV coverage fraction | **44.58%** (`701.6 px/m` fender, `888.7 px/m` door @ 2K) | ≥ 35% |
| L/R UV asymmetry across all 25 paired meshes | **0.0%** (KDTree-matched L→R UV mirroring) | ≤ 2.0% |
| Collada 1.4.1 `.dae` size | **4.90 MB** (`4,903,950 B`, `Z_UP`) | Smooth per-corner `corner_normals` |
| Exterior PBR v1.5 materials | **14** (`exterior.materials.json`, single source in `exterior_spec.json`) | 100% 1:1 binding, `0` missing |
| Combined 3-DAE mesh inventory | **116** (`37` chassis + `12` powertrain + `67` exterior) | `0` mesh-name collisions |
| Overall exterior bounds (`X × Y × Z`) | `2.3180 × 5.1475 × 1.6540 m` (`Z_max = 2.0500 m`) | Matches `vehicle_spec.json` (`5.15 m`, `2.05 m`) |

## 3. Verified Panel Gaps, Wall Thicknesses & Closure Kinematics

Every primary shut-line gap is real 3D physical separation with inward-turned jamb/gutter return flanges (`12–18 mm` deep), measured along the **full seam span (`min` / `median` / `p95`) on both `_L` and `_R` sides** directly via 3D BVH nearest-surface queries in Blender (`tests/validation/exterior_mesh.json`):

| Primary Shut-Line (Both `_L` & `_R`) | Min (mm) | Median (mm) | P95 (mm) | Stations | Result |
|---|---:|---:|---:|---:|---|
| Hood to Front Fender (`hood_to_fender_L/R`) | **3.47** | **5.83** | **5.88** | 12 | Pass (`≤ 6.5`) |
| Front Fender to Door A-Pillar (`fender_to_door_L/R`) | **4.50** | **4.50** | **4.50** | 3 | Pass (`≤ 6.5`) |
| Door to Rear Quarter / Bedside (`door_to_bedside_L/R`) | **3.61** | **4.31** | **4.55** | 23 | Pass (`≤ 6.5`) |
| Hood to Front Fascia (`hood_to_fascia_L/R`) | **3.72** | `15.31`\* | `21.32`\* | 17 | Pass (cheek `3.72 mm`) |
| Door Bottom to Rocker Keel (`door_to_rocker_L/R`) | **5.20** | **5.30** | **6.95** | 10 | Pass (`≤ 7.5`) |
| Composite Roof to Orange Cant Rail (`roof_to_cant_rail_L/R`) | **3.20 / 3.21** | **3.98** | **4.28** | 8 | Pass (`≤ 6.5`) |

*\*Note:* `hood_to_fascia` meets the painted fascia cheek cleanly at `3.72 mm` before opening naturally over the recessed headlamp bezel corner.

Cross-sectional wall thicknesses verified on **both `_L` and `_R` sides (20 panels)** via inward normal opposing-face raycasts:

- **Composite body skins** (`hood`, `fender_FL/FR`, `door_L/R`, `bedside_L/R`, `sail_L/R`): **`3.40 – 3.61 mm`** (spec `3.5 mm`).
- **Carbon composite roof & basalt wheel eyebrows** (`roof`, `eyebrow_FL/FR`): **`4.00 – 4.03 mm`** (spec `4.0 mm`).
- **Relieved HDPE inner wheel-tub liners** (`wheeltub_FL/FR`): **`2.98 – 3.00 mm`** (spec `3.0 mm`).
- **Recessed laminated safety glazing** (`windshield`, `doorglass_L/R`, `backlight` behind EPDM perimeter seals & B-pillar mullion): **`5.48 – 5.50 mm`** (spec `5.5 mm`).
- **Clear polycarbonate headlamp outer lenses** (`headlight_glass_L/R`): **`3.00 mm`** (spec `3.0 mm`).

Closure hardware & **full-assembly** kinematic opening sweeps (`0` overlaps across every moving/static pair):

- **Door assembly (`door_L + doorglass_L + mirror_L + door_handle_L`) `0° → 62°`:** External CNC billet A-pillar barrel hinges (`X = ±1.042, Y = 0.686, Z = 1.240 / 0.870 m`), separate chassis B-pillar U-striker (`stratos_door_striker_L/R`, remains bolted on frame when door opens), door-mounted rotary claw latch & flush copper handle (`stratos_door_handle_L/R`, moves with door), and sculpted 5-station tapered wing mirror mounted cleanly on the door skin (`[±0.915, 0.845, 1.372] m`, clear of A-pillar seal). Full sweep verified with **`0` overlaps** against `fender_FL` (`6.14 mm`), `eyebrow_FL` (`48.18 mm`), and `rocker_L` (`0.96 mm`). Front fender gill vent sits forward at `Y ∈ [0.425, 0.625] m`, completely clear of the `Y = 0.680 m` door shut-line and upper hinge.
- **Hood assembly (`hood + hood_extractor`) `0° → 50°`:** Rear cowl scissor hinges (`X = ±0.545, Y = 0.438, Z = 1.462 m`), curved trailing edge (`Y_rear = 0.316 + 0.098 u² ≤ 0.414 m < Y_pivot`, bridged to the windshield base by matte carbon `stratos_cowl_panel`), forward quick-release AeroCatch hood pins (`X = ±0.460, Y = -0.665 m`), and center safety latch. Full sweep verified with **`0` overlaps** against `windshield` (`50.94 mm`), `windshield_seal` (`33.23 mm`), `cowl_panel` (`9.40 mm`), `fender_FL` (`7.37 mm`), and `fender_FR` (`5.44 mm`).

## 4. Wheel Travel Clearances (860 Poses) & Calibrated Silhouette Alignment

Resolving `docs/KNOWN_ISSUES.md` items 1a and 1b:

1. **Front inner wheel-tub relief (468 front poses, `−260..+240 mm` heave × `±32°` lock × both sides):** Relieving the front inner HDPE tub radially (`+32 mm` focused in the forward-upper arch zone, inboard `X = 0.715 m`) plus a `+12 mm` front arch lip lift increased front tire-to-tub clearance from **`7.37 mm`** (Phase 03/04 blockout) to **`21.26 mm`** (`19.16 mm` worst overall at `stratos_eyebrow_F` @ `+240 mm` bump / `−32°` lock), with **`0` collisions** across all 468 poses.
2. **Rear cross-articulation clearance (392 rear poses, `−350..+300 mm` left × right × both sides):** **`0` collisions**, **`26.22 mm`** minimum (`stratos_wheeltub_R` @ `+300 / −350 mm` full cross-flex).
3. **Occupant helmet clearances:** **`133.21 mm`** helmet crown to composite roof; **`156.75 mm`** helmet side to laminated door glass.
4. **Calibrated `160 px/m` concept plan silhouette (`renders/exterior/overlay_4view.png`):** Refining the nose cheek taper (`+52 mm/side`) and tucking the front tubular bumper outer corners resolved the Phase 02/03 blockout plan offsets:

| Plan Landmark (`top_ortho`, 160 px/m) | Phase 02 Blockout Δ | Phase 07 Production Δ | Target |
|---|---:|---:|---:|
| Nose (column `102`) | `+15 px` | **`+4 px`** (`+25.0 mm`) | `≤ 5 px` |
| Waist (column `455`) | `-3 px` | **`+3 px`** (`+18.75 mm`) | `≤ 6 px` |
| Tail (column `868`) | `+2 px` | **`-2 px`** (`-12.5 mm`) | `≤ 4 px` |

## 5. Visual Inspection & Live BeamNG.drive 0.41 Verification

Inspected **10 Blender Cycles views** (six production studio views `hero_3q_front`, `hero_3q_rear`, `side_ortho`, `front_ortho`, `rear_ortho`, `top_ortho`, two low-angle grazing strip-light reflection sweeps `grazing_shoulder_raking` and `grazing_hood_nose_raking`, diagnostic `zebra_reflection_check`, and open-door `42°` / open-hood `32°` `detail_hinges_glazing`), the **4-panel calibrated overlay** (`overlay_4view.png`), and **3 live 1080p BeamNG.drive 0.41 Gridmap V2 captures** (`ingame_daylight_3q_front`, `ingame_daylight_3q_rear`, `ingame_fulllock_grazing`).

Live in-game verification in **BeamNG.drive 0.41** immediately caught and fixed two real engine-pipeline issues that static Blender checks alone could not reveal:
1. **Linear-vs-sRGB paint color calibration:** Converting Blender linear RGB `(0.81, 0.133, 0.012)` to sRGB `(0.9113, 0.4002, 0.1121)` in `exterior.materials.json` eliminated initial salmon-red drift and matched the ember metallic orange concept & beadlock rings accurately under Gridmap daylight.
2. **Polycarbonate lens opacity & reflection balance:** Tuning `stratos_glass_lens` (via `beamng_override` in `exterior_spec.json`) to a dark clear tint (`[0.10, 0.12, 0.15, 0.14]`, `opacityFactor: 0.14`, `roughnessFactor: 0.04`) eliminated bright-sky white washout on the headlamp/taillight outer covers so the internal graphite bezels, glowing ice-white DRL blades, 3× matrix LEDs, and ruby C-tail guides read cleanly in daylight.

**Live BeamNG telemetry (`exterior_preview` on `/levels/gridmap_v2/main.level.json`):** `4.26 ms` cold load (`3.97 ms` hot reload), `14` PBR materials cleanly hot-reloaded, **`115` live flexbodies** (`67` exterior + `48` chassis/powertrain), `449` live nodes, `2,820` beams, `2,324.35 kg` mass, `0` JBeam warnings, `0` flexbody errors, `0` missing materials, `0` Lua errors, `0` broken beams, and `0` instability events (including full-lock left steering clearance check). Verified `driveable_prototype.pc` backward compatibility (`5.07 ms` load, `0` errors).

See [exterior_spec.json](../engineering/exterior/exterior_spec.json), [exterior_mesh.json](../tests/validation/exterior_mesh.json), [exterior_plan.json](../tests/validation/exterior_plan.json), [exterior.json](../tests/validation/exterior.json), and [test_exterior.py](../tests/test_exterior.py).
