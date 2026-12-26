# Phase 03 Packaging Freeze (BeamNG.drive Mod Scope) • 26 December 2026

This document closes **Phase 03 (Packaging and chassis)** for the 2026 Stratos Prerunner **BeamNG.drive vehicle mod**, freezing `engineering/hardpoints.json`, `engineering/vehicle_spec.json`, `blender/master/STRATOS_MASTER.blend` (`e1eb1eba`), and all seven frozen transfer-case assemblies while adding the final vehicle-level packaging hardware and JBeam mass-distribution ledger required for **Phase 04 (Kinematics)** and **Phase 05 (Rolling chassis)**.

See [packaging_freeze.json](../engineering/chassis/packaging_freeze.json), [validated report](../tests/validation/packaging_freeze.json), [3D mesh & sweep report](../tests/validation/packaging_freeze_mesh.json), [calibrated summary](../renders/packaging_freeze/summary.png), [editable source](../blender/master/STRATOS_PACKAGING_FREEZE_SOURCE.blend), and [baked production asset](../blender/production/STRATOS_PACKAGING_FREEZE.blend).

> **Scope guardrail.** Consistent with [AGENTS.md](../AGENTS.md) and [ROADMAP.md](../ROADMAP.md), all real-world manufacturing and transfer-case micro-FEA items (3D solid FEA, residual adhesive peel, `±2–5 µm` flatness/waviness, raceway tilt, washer/oil-feed wear, casting draft/fillets, torque release, and bearing-life ratings) are closed as out of scope for a BeamNG.drive vehicle mod.

---

## 1. Frozen Vehicle-Level Packaging Hardware

Added **32 closed manifold meshes** (**2,620 triangles**, **1,384 vertices**, **0** non-manifold edges, single UV layer `"Packaging freeze"` at **31.96%** atlas coverage and **0** out-of-bounds UVs, **38.523 kg** estimated thin-wall/hollow hardware mass — already allocated inside existing `budget.json` groups without double-counting) registered directly to `STRATOS_MASTER.blend`:

| Subsystem | Parts | Key Geometry & Mates | Verified Clearances |
|---|---|---|---|
| **Rear-steer rack & tie rods** | `stratos_steering_rack`, `rack_pedestal_L/R`, `rack_brace_L/R`, `rack_boot_L/R`, `tie_rod_L/R`, `steering_arm_L/R` (11 parts, `6.97 kg`) | Rear-steer billet rack at `Y = +0.375 m, Z = 0.485 m`, pedestals on `Belly pan`, lateral braces to `Main longeron`, steering arms mated to `Knuckle` (`[±0.926, 0.038, 0.438] → [±0.9051, 0.165, 0.450]`) | `104.46 mm` to `Front prop` (surface), `15.03 mm` min static tie-rod clearance & `93.82 mm` min moving clearance to half-shaft/arms across **468** poses (`0` overlaps) |
| **Front shock-tower cross-braces** | `stratos_front_tower_brace_fore`, `stratos_front_tower_brace_aft` (2 parts) | Twin `Ø44 × 2.0 mm` chromoly cross-ties spanning `Shock bridge` L/R (`X = ±0.586 m, Z = 1.269 m`) at `Y = −0.174` & `+0.185 m` | `114.74 / 161.63 mm` under `Hood crown`, `346.17 mm` ahead of `Cell can`, `23.34 / 31.32 mm` to front dampers |
| **Chassis-mounted radiator cradle** | `stratos_rad_mount_side_L/R`, `stratos_rad_cradle_beam`, `stratos_rad_cradle_strut_L/R`, `stratos_rad_pad_L/R` (7 parts; `9.51 kg` incl. braces) | Side brackets tying `radiator` to `Main longeron` (`Y = −0.478, Z = 0.878 m`) plus lower cradle beam suspended from `Main longeron` (chassis-isolated from body-armor bumper mounts) | `22.12 mm` to `Cooling fan`, `170.25 mm` cradle-to-fan, `31.76 mm` to `Bumper mount` |
| **Twin rear-mid V8 exhaust** | `stratos_exhaust_flange_L/R`, `stratos_exhaust_pipe_L/R`, `stratos_exhaust_hanger_L/R` (6 parts, `14.04 kg`) | `10 mm` stainless header flanges on `engine`, `Ø48 × 1.6 mm` collectors turning inboard aft of engine (`Y = 3.095 m`) down the `183.1 mm` center channel between `ReserveL/R` (`X = ±0.044 m`) with `45 mm` recessed hollow tips and hangers attached directly from the straight center pipe (`Y = 3.22 m`) to `Bulkhead.006` | `31.78 mm` to `Rear hoop`, `33.33 mm` to `ReserveL/R` carcasses, `55.44 mm` hanger-to-spare, **`150.15 mm`** to `Final drive` across **392** rear poses (`0` overlaps) |
| **Front & rear hydraulic bump stops** | `stratos_bumpstop_front_L/R`, `bumpstop_mount_front_L/R`, `stratos_bumpstop_rear_L/R` (6 parts, `8.00 kg`) | 2.5" (`Ø64 mm`) anodized aluminum air-bump canisters mounted to `Main longeron` / `Pickup bridge` above front `upper_B` (`X = ±0.500, Y = +0.192, Z ∈ [0.768, 0.908]`) and rear axle tube (`X = ±0.467, Y = 3.20, Z ∈ [0.915, 1.075]`) | Front: `+34.50 mm` ride gap, **`42.64 mm`** full-bump striker engagement, **`+29.36 mm`** canister clearance; Rear: `+252.70 mm` ride gap, **`47.30 mm`** striker engagement, **`+32.70 mm`** canister clearance (`42.69 mm` to `ReserveL/R`) |

All **32** freeze parts passed 3D BVHTree screening against **970** vehicle meshes/curves in `STRATOS_MASTER.blend` with **zero unintended overlaps**, **100%** confirmed physical mate contacts on all 22 chassis-mounted parts, **20/20** verified internal freeze-part-to-freeze-part connections (`freeze_internal_mates`, zero floating hardware), and a passing synthetic `+70 mm` rack-to-`Front prop` intrusion negative control.

Inspect [hero cutaway](../renders/packaging_freeze/hero_cutaway.png), [front steering bay](../renders/packaging_freeze/front_steering.png), [front raking light](../renders/packaging_freeze/front_raking.png), [rear twin exhaust](../renders/packaging_freeze/rear_exhaust.png), [rear raking light](../renders/packaging_freeze/rear_raking.png), [side orthographic cutaway](../renders/packaging_freeze/side_cutaway.png), [top chassis view](../renders/packaging_freeze/top_chassis.png), and [exploded freeze kit](../renders/packaging_freeze/exploded.png).

---

## 2. Verified CV Angles, Shaft Slip, Steering Kinematics & Clearances

### Driveline & CV Operating Envelopes
| Joint / Shaft | Ride | Peak Operating State | Verified Limit / Reserve | Status |
|---|---:|---:|---:|---|
| **Front outer CV** | `4.72°` | **`43.24°`** (`dz = −260 mm, steer = ±32°`) | `< 45.0°` high-angle bell CV (`1.76°` margin; `41.61°` at `−240 mm` strap droop) | Pass |
| **Front inner plunging CV** | `4.72°` | **`31.29°`** (`dz = −260 mm, steer = ±32°`) | `< 32.0°` peak; **`29.05°`** (`< 30.0°`) at `−240 mm` limit-strap droop | Pass (strap note for Ph04/05) |
| **Front half-shaft plunge** | `592.01 mm` | `586.05–601.63 mm` (**`15.59 mm`** stroke) | `< 40.0 mm` plunging 934/935 stroke | Pass |
| **Rear pinion CV** | `16.75°` | **`34.40°`** (`L = −350, R = −350 mm`) | `< 40.0°` RCV fixed (`2.60°` reserve after `3.0°` dynamic allowance) | Pass |
| **Rear transfer CV** | `16.75°` | **`33.88°`** (`L = −350, R = −350 mm`) | `< 40.0°` RCV fixed | Pass |
| **Rear slip shaft** | `761.31 mm` | `740.81–792.60 mm` (**`51.79 mm`** slip) | `10.81 mm` compression & `27.40 mm` extension reserve (`720–830 mm` stops) | Pass |
| **Front rigid prop shaft** | `2.36°` | `2.36°` static (`2,000.69 mm` frame-to-frame) | `< 5.0°` fixed | Pass |

### Rear-Steer Kinematics (Ready for Phase 04 & Phase 05 JBeam Hydro)
- **Tie-rod length (`L0`)**: `659.03 mm` (`rack_inner_L = [0.2814, 0.375, 0.485]`, `tie_rod_outer_L = [0.9051, 0.165, 0.450]`).
- **Bump steer across full 500 mm vertical travel (`−260..+240 mm`)**: **`−0.014°` to `+0.202°`** (`≤ 0.202°` vs `0.50°` freeze gate).
- **Ackermann geometry at 32° inner lock**: **`25.22°`** outer wheel (**`83.52%`** of ideal `23.88°` Ackermann — progressive `61.8% → 83.5%` across `4° → 32°` lock, ideal for loose-surface prerunner turn-in).
- **Rack stroke**: **`74.62 mm`** ride-height half-stroke (**`149.24 mm`** lock-to-lock), exact match between analytical solver and Blender 3D sweep (`< 0.01 mm` delta).

### Critical Moving & Cutaway Clearances (Zero Overlaps)
- **Master vehicle sweeps (`468` front + `392` rear poses, `0` overlaps)**:
  - `front_tire_to_body_vertices`: **`7.37 mm`** to `Wheel tub` (`9.94 mm` to `Basalt wheel eyebrow`, `16.32 mm` to `Front clamshell`) at `dz = +240 mm, steer = −32°`. *Phase 07/10 note: relieve inner front wheel-tub liner `~10 mm` at `Y ≈ −0.56 m, Z ≈ 0.92 m` for BeamNG deformable tire sidewall margin.*
  - `front_arms_to_casing`: **`9.70 mm`** to `upper_A` (`33.40 mm` to `upper_B`, `42.97 mm` to `lower_A`) at `dz = −260 mm, steer = −32°`.
  - `rear_tire_to_body_vertices`: **`22.50 mm`**, `front_damper_to_rail`: **`41.20 mm`**, `rear_damper_to_rail`: **`22.32 mm`**, `axle_to_spares`: **`32.88 mm`**, `shaft_to_sump`: **`31.20 mm`**.
- **Frame & fluid corridors**: `176` spaceframe tube segments (`86.111 m`), `28/28` required support contacts verified, fluid gaps `13.31 / 16.92 / 18.15 mm` (`> 10 mm`).

---

## 3. Reconciled Vehicle Mass Ledger & BeamNG JBeam Node-Group Allocation

Reconciling `engineering/chassis/budget.json` (`2,314.14 kg`) with the **frozen transfer-case hardware** (`55.468` base 25° insert & 6 catalog bearings + `1.136` saddle excluding replaced `stratos_shoe` + `0.652` stepped shoe & lower return + `0.525` collared idler rails + `0.317` 6-bolt output-end rail + `1.122` internal cover ribs & corner gusset = **`59.220 kg`**, `+10.220 kg` over the `49.000 kg` placeholder; zero double-counting of `stratos_shoe` or budgeted freeze hardware):

| Metric | Reconciled Stratos (Full Fluids) | Stratos (Dry Fuel) | Official SP Dunekicker TT2 (`tt2.json`) |
|---|---:|---:|---:|
| **Total vehicle mass** | **`2,324.36 kg`** (`+1.06%` vs `2,300 kg` target) | `2,289.36 kg` | `2,793.19 kg` (`Stratos −468.83 kg`) |
| **Center of gravity (X, Y, Z)** | `(+0.00443, 1.83551, 0.86251) m` | `(+0.00450, 1.85639, 0.86033) m` | — |
| **Front / Rear static split** | **`42.64% / 57.36%`** (`991.11 / 1,333.25 kg`) | `41.99% / 58.01%` | Rear-biased prerunner |
| **Left / Right cross-weight** | **`50.21% / 49.79%`** (`1,167.07 / 1,157.29 kg`) | `50.21% / 49.79%` | — |
| **Sprung / Unsprung split** | **`1,818.31 kg` (`78.23%`) / `506.05 kg` (`21.77%`)** | `F 210.45 / R 295.60 kg` unsprung | — |
| **Lumped-point / paired-X inertia estimate (`Iyy / Ixx / Izz`)** | **`835.2 / 3,195.7 / 3,669.8 kg·m²`** *(analytical; Phase 05 measures live JBeam node inertia)* | `834.5 / 3,128.8 / 3,603.5 kg·m²` | — |

### Authoritative 21-Group BeamNG JBeam Node-Mass Targets (Phase 05 Input)
| JBeam Group | Target Mass (kg) | Group CG (X, Y, Z) m | Included Ledger Items |
|---|---:|---|---|
| `stratos_frame` | `462.14` | `(+0.007, 1.710, 0.920)` | 2.0 mm steel spaceframe (`253.14`), fittings/gussets (`56`), floor/bulkheads/skid (`68`), battery/electrics (`39`), fasteners/residual (`46`) |
| `stratos_engine` | `274.00` | `(+0.000, 2.598, 1.116)` | 6.2L V8 (`222`), supercharger (`26`), lubricants/hydraulic fluids (`26`) |
| `stratos_suspension_R` | `192.00` | `(+0.000, 2.950, 0.604)` | Rear live axle, 4-link arms, final drive, coilovers/bypasses/air-bumps |
| `stratos_spares` | `131.00` | `(+0.000, 3.705, 1.227)` | Twin vertical 39" spares + straps/buckles/saddles |
| `stratos_body` | `126.00` | `(+0.000, 1.696, 1.255)` | Composite shell, hood, flares, lights and closures |
| `stratos_wheeldata_F` | `122.00` | `(+0.000, 0.000, 0.495)` | Front pair 39" tires & 17" beadlocks (`61 kg` each) |
| `stratos_wheeldata_R` | `122.00` | `(+0.000, 3.200, 0.495)` | Rear pair 39" tires & 17" beadlocks (`61 kg` each) |
| `stratos_transmission` | `111.00` | `(+0.128, 2.458, 0.693)` | 6-speed automatic (`92`) + torque converter (`19`) |
| `stratos_suspension_F` | `107.00` | `(+0.000, 0.000, 0.642)` | Front wishbones, uprights, coilovers/bypasses/air-bumps |
| `stratos_transfercase` | `93.22` | `(+0.009, 2.127, 0.682)` | Primary drop drive (`34`) + frozen transfer case (`59.22`) |
| `stratos_doors_glass` | `88.00` | `(+0.000, 1.477, 1.318)` | Doors, glazing and exterior/cab trim |
| `stratos_brakes_hubs` | `74.00` | `(+0.000, 1.560, 0.515)` | Four-corner hubs, rotors, calipers and brake lines |
| `stratos_interior` | `69.00` | `(+0.000, 1.318, 1.074)` | Two bucket seats, harnesses, dash, wheel and pedals |
| `stratos_radiator` | `63.00` | `(+0.000, 0.267, 0.801)` | Front radiator/fans (`32`) + coolant & underfloor plumbing (`31`) |
| `stratos_fueltank` | `56.01` | `(+0.000, 0.470, 1.005)` | Forward fuel cell/pump (`21`) + `46.99 L` fuel (`35.01`) |
| `stratos_driveline` | `54.00` | `(-0.080, 1.280, 0.546)` | Front/rear prop shafts, CVs and front half-shafts |
| `stratos_differential_F` | `45.00` | `(-0.137, 0.000, 0.554)` | Front differential housing and carrier |
| `stratos_bumper_F` | `44.00` | `(+0.000, -0.750, 0.897)` | Front nose guard, skid plate and winch/recovery |
| `stratos_exhaust` | `35.00` | `(+0.000, 2.953, 0.912)` | Twin rear-mid V8 headers, collectors and center-exit tailpipes |
| `stratos_steering` | `29.00` | `(+0.090, 0.410, 0.800)` | Rear-steer billet rack, tie rods, column and steering pump |
| `stratos_bumper_R` | `27.00` | `(+0.000, 3.948, 0.931)` | Rear nerf bar, tail skid and recovery shackles |

---

## 4. Frozen Hardpoints Lock & Handoff to Phase 04

- **`engineering/vehicle_spec.json`**: `a84404d3...` (frozen)
- **`engineering/hardpoints.json`**: `4b630be8...` (frozen — all rear-mid V8, suspension, cage, spare, and driveline coordinates preserved intact)
- **`blender/master/STRATOS_MASTER.blend`**: `e1eb1eba...` (frozen)
- **All 7 frozen production sub-assemblies** (`STRATOS_CELL`, `STRATOS_TRANSFER`, `STRATOS_SADDLE`, `STRATOS_COLLAR`, `STRATOS_RETURN`, `STRATOS_END_CLAMP`, `STRATOS_COVER_RIBS`) locked by SHA-256 in `tests/validation/packaging_freeze.json`.
- **Phase 04 (Kinematics)** can now proceed immediately using the frozen suspension hardpoints (`hardpoints.json`) and rear-steer rack/tie-rod geometry (`packaging_freeze.json`) to sweep and plot full-travel camber, toe/bump-steer, Ackermann, roll centers, anti-dive/anti-squat, motion ratios, axle migration, shaft plunge, and bump/limit-strap travel limits.
