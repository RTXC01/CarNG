# Phase 07 · Production Exterior Engineering & Visual Verification Record

**Status:** Phase 07 Complete (`PHASE_07_EXTERIOR_COMPLETE_READY_FOR_PHASE_08_MECHANICAL_GEOMETRY`)  
**Date:** 2026-12-27  
**Branch:** `feat/phase07-exterior`  
**Blender:** 5.3.1 (background factory-startup launcher; interactive Blender MCP at `localhost:9876` was offline during this session)  
**Simulator:** BeamNG.drive 0.41 (native MCP at `http://127.0.0.1:29292/mcp`, `/levels/gridmap_v2/main.level.json`)

## 1. Scope & Architecture

Phase 07 closes the **Exterior** gate of [ROADMAP.md](../ROADMAP.md) within the BeamNG.drive vehicle mod scope defined in [AGENTS.md](../AGENTS.md):

- **Editable master vs. production separation:** Author all 64 exterior components non-destructively (`SOLIDIFY` thickness, `BEVEL` edge highlights, `WEIGHTED_NORMAL` Class-A shading) in [STRATOS_EXTERIOR_SOURCE.blend](../blender/master/STRATOS_EXTERIOR_SOURCE.blend), bake closed-manifold UV-mapped game-ready meshes into [STRATOS_EXTERIOR.blend](../blender/production/STRATOS_EXTERIOR.blend), and export a `Y = -1.60 m` shifted smooth-normal Collada 1.4.1 asset to [stratos_exterior.dae](../mod/vehicles/stratos/stratos_exterior.dae) while leaving frozen `STRATOS_MASTER.blend` (`e1eb1eba`), `vehicle_spec.json`, `hardpoints.json`, `stratos_rolling_chassis.dae`, and `stratos_powertrain.dae` untouched.
- **Preserved iconic styling:** Ember metallic orange shoulders, carbon power-bulge extractor hood with quick-release pins, lit angular nose with ice-white LED DRL blades & 3× matrix projectors behind clear polycarbonate lenses, black composite roof with ram intake duct & front/rear LED light bars, sweeping sail panels with copper-rimmed side intakes, open cross-braced rear bed with exposed long-travel suspension, and paired vertical 39" spares.
- **Additive BeamNG.drive visual shell preview:** Four additive files (`exterior.materials.json`, `stratos_exterior_shell.jbeam`, `exterior_preview.pc`, `info_exterior_preview.json`) mount all 64 exterior meshes cleanly via the existing `stratos_mod` slot for live in-game inspection on top of the Phase 06 856 hp driveable prototype, preserving 100% byte-for-byte compatibility with `rolling_chassis.pc` and `driveable_prototype.pc`. Full deformable exterior panel JBeam nodes, collision triangles, and breakable glass are cleanly scoped to Phase 10 (Body physics).

## 2. Production Asset Budget, UVs & Smooth Collada Export

| Metric | Value | Target / Budget |
|---|---:|---:|
| Named modular exterior meshes | **64** | ≥ 32 |
| LOD0 total triangles | **60,500** (`30,920` verts) | `15,000–85,000` (vs `905,416` blockout) |
| Non-manifold edges | **0** | `0` |
| Out-of-bounds UVs (`UVMap`) | **0** | `0` |
| Mean UV coverage fraction | **20.46%** (`893 px/m` @ 2K on front fender) | ≥ 15% |
| Collada 1.4.1 `.dae` size | **4.31 MB** (`4,311,809 B`, `Z_UP`) | Smooth per-corner `corner_normals` |
| Exterior PBR v1.5 materials | **14** (`exterior.materials.json`) | 100% 1:1 binding, `0` missing |
| Combined 3-DAE mesh inventory | **113** (`37` chassis + `12` powertrain + `64` exterior) | `0` mesh-name collisions |
| Overall exterior bounds (`X × Y × Z`) | `2.3171 × 5.1475 × 1.6540 m` (`Z_max = 2.0500 m`) | Matches `vehicle_spec.json` (`5.15 m`, `2.05 m`) |

## 3. Verified Panel Gaps, Wall Thicknesses & Closure Kinematics

Every primary shut-line gap is real 3D physical separation with inward-turned jamb/gutter return flanges (`12–18 mm` deep), measured directly via 3D BVH nearest-surface queries in Blender (`tests/validation/exterior_mesh.json`):

| Primary Shut-Line | Measured Gap (mm) | Spec Window (mm) | Result |
|---|---:|---:|---|
| Hood to Front Fender (`hood_to_fender_L`) | **3.39** | `3.0 – 6.5` | Pass |
| Front Fender to Door A-Pillar (`fender_to_door_L`) | **4.50** | `3.0 – 6.5` | Pass |
| Door to Rear Quarter / Bedside (`door_to_bedside_L`) | **4.36** | `3.0 – 6.5` | Pass |
| Hood to Front Fascia (`hood_to_fascia_L`) | **3.22** | `3.0 – 6.5` | Pass |
| Door Bottom to Rocker Keel (`door_to_rocker_L`) | **4.88** | `3.0 – 6.5` | Pass |
| Composite Roof to Orange Cant Rail (`roof_to_cant_rail_L`) | **4.90** | `3.0 – 6.5` | Pass |

Cross-sectional wall thicknesses verified via inward normal opposing-face raycasts:

- **Composite body skins** (`hood`, `fender_FL`, `door_L`, `bedside_L`, `sail_L`): **`3.50 – 3.66 mm`** (spec `3.5 mm`).
- **Carbon composite roof & basalt wheel eyebrows**: **`4.00 – 4.02 mm`** (spec `4.0 mm`).
- **Relieved HDPE inner wheel-tub liner**: **`2.98 mm`** (spec `3.0 mm`).
- **Recessed laminated safety glazing** (`windshield`, `doorglass_L`, `backlight` behind EPDM perimeter seals & B-pillar mullion): **`5.49 – 5.50 mm`** (spec `5.5 mm`).
- **Clear polycarbonate headlamp & taillight outer lenses**: **`3.00 mm`** (spec `3.0 mm`).

Closure hardware & kinematic opening sweeps:

- **Door A-pillar external CNC billet barrel hinges** (`X = ±1.042, Y = 0.686, Z = 1.240 / 0.870 m`), rotary claw latch & B-pillar U-striker (`Y = 1.930, Z = 1.185 m`), flush copper-anodized handles, and wing mirrors: **`0` fender overlaps** across `0° → 62°` opening sweep (`5.99 mm` minimum clearance).
- **Rear cowl hood scissor hinges** (`X = ±0.545, Y = 0.445, Z = 1.462 m`), curved cowl trailing edge matching the windshield base, forward quick-release AeroCatch hood pins (`X = ±0.460, Y = -0.665 m`), and center safety latch: **`0` windshield overlaps** across `0° → 50°` opening sweep (`33.52 mm` minimum clearance).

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
1. **Linear-vs-sRGB paint color calibration:** Converting Blender linear RGB `(0.81, 0.133, 0.012)` to sRGB `(0.9114, 0.4008, 0.1112)` in `exterior.materials.json` eliminated initial salmon-red drift and matched the ember metallic orange concept & beadlock rings accurately under Gridmap daylight.
2. **Polycarbonate lens opacity & reflection balance:** Tuning `stratos_glass_lens` to a dark clear tint (`[0.10, 0.12, 0.15, 0.14]`, `opacityFactor: 0.14`, `roughnessFactor: 0.04`) eliminated bright-sky white washout on the headlamp/taillight outer covers so the internal graphite bezels, glowing ice-white DRL blades, 3× matrix LEDs, and ruby C-tail guides read cleanly in daylight.

**Live BeamNG telemetry (`exterior_preview` on `/levels/gridmap_v2/main.level.json`):** `6.35 ms` cold load (`4.61 ms` hot reload), `14` PBR materials cleanly hot-reloaded, **`112` live flexbodies** (`64` exterior + `48` chassis/powertrain), `449` live nodes, `2,820` beams, `2,324.37 kg` mass, `0` JBeam warnings, `0` flexbody errors, `0` missing materials, `0` Lua errors, `0` broken beams, and `0` instability events (including full-lock left steering clearance check). Verified `driveable_prototype.pc` backward compatibility (`5.07 ms` load, `0` errors).

See [exterior_spec.json](../engineering/exterior/exterior_spec.json), [exterior_mesh.json](../tests/validation/exterior_mesh.json), [exterior_plan.json](../tests/validation/exterior_plan.json), [exterior.json](../tests/validation/exterior.json), and [test_exterior.py](../tests/test_exterior.py).
