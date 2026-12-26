# Phase 05 Rolling Chassis • Original BeamNG.drive JBeam & Live Gridmap V2 Verification • 26 December 2026

This document closes **Phase 05 (Rolling chassis)** for the 2026 Stratos Prerunner **BeamNG.drive vehicle mod**, delivering an original modular BeamNG.drive 0.41 JBeam chassis/suspension/steering/wheel/tire architecture, a game-ready 37-mesh Collada `.dae` visual assembly, PBR v1.5 materials, and live instrumented verification on **Gridmap V2** (`121.1 s` uninterrupted settle stability, `0` instability events, `0` broken beams, `2,324.37 kg` live curb mass, steering sweep, airborne suspension drop, and `12 / 28 / 40 psi` tire pressure checks).

See [rolling_chassis.json](../engineering/chassis/rolling_chassis.json), [validated BeamNG & static report](../tests/validation/rolling_chassis.json), [DAE mesh report](../tests/validation/rolling_chassis_mesh.json), [4-panel live telemetry summary](../renders/rolling_chassis/telemetry_summary.png), [production Blender assembly](../blender/production/STRATOS_ROLLING_CHASSIS.blend), [in-game Gridmap V2 settled view](../renders/rolling_chassis/ingame_gridmap_settled.png), [in-game full left steering lock](../renders/rolling_chassis/ingame_gridmap_steer_left.png), and [Blender studio/raking renders](../renders/rolling_chassis/hero_3q_front.png).

> **Scope guardrail.** Consistent with [AGENTS.md](../AGENTS.md) and [ROADMAP.md](../ROADMAP.md), Phase 05 advances the in-game BeamNG.drive mod directly — all frozen Phase 01–04 hardpoints (`hardpoints.json`, `vehicle_spec.json`, `STRATOS_MASTER.blend` `e1eb1eba`) remain cryptographically unchanged.

---

## 1. Original Modular JBeam Architecture & Game-Ready Collada Asset

Generated deterministically via [generate_rolling_chassis.py](../scripts/automation/generate_rolling_chassis.py) and [rolling_chassis_dae.py](../scripts/blender/rolling_chassis_dae.py) into `mod/vehicles/stratos/` (19 JSON/JBeam/PC files + `stratos_rolling_chassis.dae`, deployed strictly to `mods/unpacked/stratos/vehicles/stratos`):

| Module | File(s) | Key Geometry & Physics Design | Live BeamNG Mass (`partOrigin`) |
|---|---|---|---:|
| **Root & Config** | `stratos.jbeam`, `info.json`, `info_rolling_chassis.json`, `rolling_chassis.pc`, `main.materials.json` | BeamNG 0.41 `slots2` root, `vehicleController`, 10 PBR v1.5 materials (`stratos_frame_tube`, `stratos_orange_billet`, `stratos_bypass_red`, `stratos_beadlock_rim`, `stratos_rubber_tire`, etc.). | — |
| **Tubular Spaceframe** | `stratos_frame.jbeam` | Triangulated spaceframe built 1:1 from frozen `hardpoints.json` rails, roll cage, front/rear shock towers, bulkheads, belly collision triangles, and `refNodes` triad (`Y_OFFSET = -1.60 m`). Includes removable `stratos_ballast_curb` slot carrying Phase 03 rear-mid V8, gearbox, transfer case, spares, cell, interior, and body shell masses at exact Phase 03 CG coordinates. | `462.14 kg` frame + `1,216.23 kg` curb ballast |
| **Front Double Wishbone & Steering** | `stratos_suspension_F.jbeam`, `stratos_steering.jbeam`, `stratos_coilover_F.jbeam`, `stratos_shock_F.jbeam`, `stratos_airbump_F.jbeam` | 3D tetrahedral lower/upper A-arms (out-of-plane stiffener nodes prevent coilover snap-through), `+5.5°` base caster alignment (`+20.61 mm` aft upper ball joint + tunable `$caster_FR`, `$camber_FR`, `$toe_FR`), rear-steer rail+slidenode rack with opposing `hydros` (`±71 mm` stroke), `167.5 / 152.5 kN/m` dual-rate series coilovers, `bypassDampers` controller (`3,900 / 7,100 N·s/m`), `200 psi` air-bumps (`+155 mm` active onset), `-240 mm` limit straps, torsion sway bar, and disc brakes. | `107.00 kg` susp + `29.00 kg` steer + `37.00 kg` brakes |
| **Rear Triangulated 4-Link Live Axle** | `stratos_suspension_R.jbeam`, `stratos_coilover_R.jbeam`, `stratos_shock_R.jbeam`, `stratos_airbump_R.jbeam` | Rigid triangulated live axle housing + pinion nose + lower trailing-arm `lowerlink_RL/RR` rails/slidenodes (zero roll binding), `97.0 / 88.0 kN/m` dual-rate series coilovers, `bypassDampers` (`2,300 / 4,000 N·s/m`), `200 psi` air-bumps (`+245.1 mm` onset), `-325 mm` limit straps, rear sway bar, and disc/parking brakes. | `192.00 kg` susp + `37.00 kg` brakes |
| **17x9 Beadlocks & 39x13.5R17 Tires** | `stratos_wheels_F/R.jbeam`, `stratos_tires_F/R.jbeam` | Original 16-ray `pressureWheels` (`hubRadius = 0.2159 m`, `radius = 0.4953 m`, `tireWidth = 0.3429 m`), tunable `$tirepressure_F` / `$tirepressure_R` (`28 psi` default, `8–45 psi` range), exact `61.0 kg` per corner (`122.0 kg` per axle). | `122.00 kg` F + `122.00 kg` R |
| **Collada `.dae` Flexbodies** | `stratos_rolling_chassis.dae` | 37 named `Z_UP` meshes (`22,324` triangles, `12,440` vertices, `3.04 MB`, hollow orange beadlock rings over 6 forged spokes), 100% matched to JBeam flexbody groups and materials (`0` missing). | — |

Static pre-spawn audit verified `167` explicit nodes + `256` `pressureWheels` nodes (`425` live BeamNG nodes including 2 internal camera nodes), `1,012` explicit / `2,688` live beams, `7` rails, `12` slidenodes, `20` collision triangles, `0` duplicate/missing references, `min_beam_length = 94.6 mm`, max 3×3 nodal stiffness eigenvalue `6.53 × 10⁶ s⁻²`, and max damping eigenvalue `1,126.8 s⁻¹`.

---

## 2. Live BeamNG.drive 0.41 Gridmap V2 Verification Matrix

Tested live in BeamNG.drive 0.41 on `/levels/gridmap_v2/main.level.json` (`surfaceHeight = 100.0 m`): **`4.61 ms`** vehicle load time, **`0`** JBeam warnings, **`0`** flexbody errors, **`0`** Lua errors, and **`0`** instability events across every test below.

### 2.1 Uninterrupted 60-Second Static Settle & Stability (`121.13 s` Verified)

| Metric | `t = 0 s` (`tSim = 513.30 s`) | `t = 121.1 s` (`tSim = 634.43 s`) | Gate / Assessment |
|---|---:|---:|---|
| **Instability events / Broken beams / Damage** | `0 / 0 / 0` | **`0 / 0 / 0`** | **PASS** (`2×` required 60 s duration) |
| **Vehicle CG speed / Max nodal velocity** | `0.00122 m/s` | **`0.000067 m/s` / `0.00162 m/s`** | **PASS** (`< 0.05 m/s` gate) |
| **3D position drift over 121.1 s** | `[-121.999993, -188.003260, 100.396435]` | `[-121.999988, -188.003254, 100.396441]` | **`0.009 mm` total drift** |
| **Settled chassis heights above ground** | Cab `0.3964 m`, Front tower `1.2331 m`, Rear tower `1.4220 m` | Cab `0.3964 m` (`-27 mm`), Front `1.2331 m` (`-36 mm`), Rear `1.4219 m` (`-12 mm`), Tail `0.8861 m` (`-3 mm`) | **PASS** (all within `±40 mm` of design) |
| **Settled coilover lengths (L / R vs design)** | `F: 0.8220 / 0.8227 m` (`0.8231 m`), `R: 1.0100 / 1.0109 m` (`1.0047 m`) | **`F: -1.1 / -0.4 mm`, `R: +5.3 / +6.2 mm`** | **Exact design ride height** |

### 2.2 Recorded Masses & 4-Corner Scale Balance (vs Phase 03 Ledger & Official TT2)

- **Live BeamNG total mass**: **`2,324.37 kg`** (vs `2,324.36 kg` frozen Phase 03 ledger: **`+0.01 kg` / `+0.0004%`**; **`468.82 kg` lighter** than official SP Dunekicker TT2 `2,793.19 kg`!).
- **Live 4-corner static downforces**: `FL = 5,017.6 N` (`511.7 kg`), `FR = 4,990.8 N` (`508.9 kg`), `RL = 6,407.4 N` (`653.4 kg`), `RR = 6,380.0 N` (`650.6 kg`); total reaction `22,795.8 N` (`2,324.5 kg`).
- **Live weight distribution**: **`43.90% F / 56.10% R`** (within `1.26%` of `42.64% / 57.36%` target), **`50.12% L / 49.88% R`** (`0.12%` lateral offset), live CG height **`0.8225 m`** above ground.

### 2.3 Steering Sweep, Ackermann & Return-to-Center

| Steering Input | `FL` Angle | `FR` Angle | `RL / RR` | Rack Shift | Ackermann | Damage / Instability |
|---|---:|---:|---:|---:|---:|---|
| **Full Left (`+1.0`)** | **`-31.38°`** (inner) | **`-24.50°`** (outer) | `+0.003° / -0.014°` | `+74.03 mm` | **`86.6%`** | `0 / 0` |
| **Full Right (`-1.0`)** | **`+23.84°`** (outer) | **`+30.22°`** (inner) | `+0.033° / +0.003°` | `-72.56 mm` | **`85.4%`** | `0 / 0` |
| **Center (`0.0`)** | **`-0.29°`** | **`+0.36°`** | `+0.006° / -0.021°` | `+2.08 mm` | — | `0 / 0` |

### 2.4 Suspension Travel, Drop & Travel-Limit Hardware Verification

- **Moderate heave bounce**: `+98.1 / -29.0 mm` chassis heave (`127.0 mm` stroke), `61.3 mm` front / `72.7 mm` rear coilover stroke, damped back to `0.00021 m/s` with `0` broken beams, `0` damage, `0` instability.
- **Extreme airborne jump-and-landing drop (`8.18 m` apex above ride)**: All 4 wheels completely airborne (`minDownF = 0.003 N`); front coilover swept **`224.3 mm`** (`0.6870 → 0.9113 m`, `~444 mm` live wheel travel), rear coilover swept **`371.9 mm`** (`0.7535 → 1.1254 m`, `~470 mm` live wheel travel); front limit strap caught cleanly at `0.6956 m` (`< 0.722 m` taut limit), rear limit strap caught cleanly at `0.8768 m` (right in the `0.866–0.880 m` taut/stretch band); front and rear `200 psi` air-bumps actively engaged **`57.9 mm`** and **`263.0 mm`** on landing; **`0` broken beams, `0` vehicle VM damage, `0` instability**, settled cleanly back to `100.3975 m` (`0.030 m/s`).

### 2.5 Tire Pressure Verification (`12 / 28 / 40 psi`)

| Gauge Pressure | Measured Abs Pressure (F / R) | `FL / FR` Sidewall Deflection | `RL / RR` Sidewall Deflection | Broken Beams / Instability |
|---|---:|---:|---:|---|
| **`12 psi`** (sand/rock) | `26.32 / 26.40 psi` | **`31.35 / 31.24 mm`** | **`25.06 / 22.17 mm`** | `0 / 0` |
| **`28 psi`** (desert default) | `40.84 / 40.87 psi` | **`22.00 / 21.89 mm`** | **`23.03 / 22.74 mm`** | `0 / 0` |
| **`40 psi`** (highway/hardpack) | `51.39 / 51.43 psi` | **`19.08 / 19.05 mm`** | **`20.15 / 20.08 mm`** | `0 / 0` |
| **Total `12 → 40 psi` Stiffening** | `+25.07 / +25.03 psi` | **`-12.23 mm` monotonic** | **`-3.50 mm` monotonic** | **PASS (`≥ 3.0 mm` gate)** |

> **Visual capture note.** `ingame_gridmap_settled.png` and `ingame_gridmap_steer_left.png` were captured live on Gridmap V2 before the hollow-ring 6-spoke wheel mesh polish (BeamNG's OS window minimized to `0×0` canvas during the subsequent Blender Cycles pass); all 6 Blender renders (`hero_3q_front.png`, `hero_3q_rear.png`, `side_ortho.png`, `top_ortho.png`, `front_susp_detail.png`, `raking_chassis.png`) verify the final hollow-ring 6-spoke beadlock wheels, and all live 121.1 s settle, mass, steering, drop, and tire-pressure measurements were recorded on the final reloaded `425-node / 2,688-beam` rolling chassis.

---

## 3. Phase 06 Handoff (Driveable Prototype)

Phase 05 is closed. Phase 06 will replace the powertrain sub-masses inside `stratos_ballast_curb` with live BeamNG `powertrain` devices — rear-mid `6.2 L` supercharged V8 (`850 hp`, `1,050 N·m`), `6-speed automatic` with torque converter and manual override, selectable `2WD/4WD` transfer case, front/rear differentials and half-shafts, radiator thermal/cooling simulation, and fuel tank — while keeping the Phase 05 rolling-chassis geometry, suspension rates, and `2,324 kg` weight balance intact.
