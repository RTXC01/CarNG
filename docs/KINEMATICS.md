# Phase 04 Kinematics • Suspension, Articulation, Steering & Travel Limits • 26 December 2026

This document closes **Phase 04 (Kinematics)** for the 2026 Stratos Prerunner **BeamNG.drive vehicle mod**, completing full-travel kinematic sweeps, cross-articulation maps, steering/bump-steer/Ackermann characterization, shaft plunge & CV envelopes, 3D travel-limit hardware, and the Phase 05 BeamNG JBeam suspension parameter handoff against the frozen Phase 03 chassis (`hardpoints.json`, `packaging_freeze.json`, `STRATOS_MASTER.blend` `e1eb1eba`, and `STRATOS_PACKAGING_FREEZE.blend`).

See [kinematics.json](../engineering/suspension/kinematics.json), [validated kinematic report](../tests/validation/kinematics.json), [3D mesh & sweep report](../tests/validation/kinematics_mesh.json), [front kinematics chart](../renders/kinematics/front_kinematics.png), [rear kinematics & clearance chart](../renders/kinematics/rear_kinematics.png), [editable travel-limit source](../blender/master/STRATOS_KINEMATICS_SOURCE.blend), and [baked production asset](../blender/production/STRATOS_KINEMATICS.blend).

> **Scope guardrail.** Consistent with [AGENTS.md](../AGENTS.md) and [ROADMAP.md](../ROADMAP.md), Phase 04 focuses strictly on suspension kinematics, moving clearances, game-ready travel-limit geometry, and BeamNG JBeam parameter handoff — zero off-scope real-world manufacturing or micro-FEA studies.

---

## 1. Travel-Limit Production Hardware & 3D Articulated Verification

Added **16 closed-manifold travel-limit meshes** (**1,216 triangles**, **656 vertices**, **0** non-manifold edges, single UV layer `"Kinematics"` at **47.90%** atlas coverage and **0** out-of-bounds UVs, **9.604 kg** steel/nylon hardware: `4.974 kg` front budgeted inside `107.0 kg` `stratos_suspension_F` and `4.630 kg` rear budgeted inside `192.0 kg` `stratos_suspension_R`, programmatically asserted) registered to `STRATOS_MASTER.blend` + `STRATOS_PACKAGING_FREEZE.blend`:

| Subsystem | Parts | Mounting & Travel Stop Role | Verified 3D Clearances |
|---|---|---|---|
| **Front limit straps & clevises** | `stratos_limit_strap_front_L/R`, `strap_clevis_front_upper_L/R`, `strap_clevis_front_lower_L/R` (6 parts) | Upper clevises on `Shock bridge` fore leg (`[±0.460, −0.295, 1.049] → pin [±0.550, −0.255, 1.040]`), lower clevises on `lower A arm` (`t = 0.36 → pin [±0.555, −0.245, 0.425]`). Taut at **`−240 mm`** droop (`722.09 mm` pin-to-pin, `9.30 mm` / `1.29%` elastic stretch to `−260 mm` hard droop), holding front inner plunging CV at **`29.045° < 30.0°`**. | `33.20 mm` min static (`Bumper mount`), `19.29 mm` min moving (`upper_A arm`), `28.94 mm` full-bump bowed ribbon (`30 mm` bow) across **468** front poses (`0` overlaps) |
| **Rear limit straps & clevises** | `stratos_limit_strap_rear_L/R`, `strap_clevis_rear_upper_L/R`, `strap_clevis_rear_lower_L/R` (6 parts) | Upper clevises on `Shock tower tie` fore leg (`s = 0.65 → pin [±0.591, 2.544, 1.234]`), lower clevises on `Box trailing arm` (`t = 0.55 → pin [±0.668, 2.587, 0.553]`). Taut at **`−325 mm`** dual droop (`866.28 mm` pin-to-pin, `14.01 mm` / `1.62%` stretch to `−350 mm` hard droop) while remaining slack (`808.88 mm`) during single-side cross-articulation. | `20.74 mm` min static (`Shock tower tie`), `140.67 mm` min moving (`Upper link`) across all **392** rear poses (`0` overlaps, no subsampling) |
| **Front & rear hydraulic bump-stop striker pads** | `stratos_bump_striker_front_L/R`, `stratos_bump_striker_rear_L/R` (4 parts) | Hardened flat steel striker plates welded onto front `upper A arm` (`[±0.500, +0.192, 0.662]`, top `Z = 0.668 m`, striker MR `0.2908`, contacts at **`+92.8 mm`** bump) and rear `Axle housing` (`[±0.467, 3.200, 0.584]`, top `Z = 0.590 m`, contacts at **`+245.1 mm`** bump) directly beneath the Phase 03 2.5" hydraulic air-bump shafts. | Front: **`41.78 mm`** engagement, **`+30.22 mm`** canister clearance (`+240 mm` bump). Rear: **`54.80 mm`** engagement, **`+25.20 mm`** canister clearance (`+300 mm` bump). |

All **16** parts passed BVHTree screening against **1,002** parent objects (`970` master + `32` packaging freeze) with **zero unintended overlaps**, **12/12** confirmed chassis/arm/axle physical mates, **8/8** confirmed internal clevis-to-strap connections (`kinematics_internal_mates`), full-bump bowed front-strap ribbon clearance (`28.94 mm`), exact `< 0.05 mm` agreement between Blender 3D sweeps and analytical solver, and a passing synthetic front-strap-to-`upper A arm` intrusion negative control.

Inspect articulated visual verification renders: [full cross-articulation hero](../renders/kinematics/hero_articulation.png), [front full-bump + lock striker contact](../renders/kinematics/front_bump_lock.png), [front droop taut limit strap](../renders/kinematics/front_droop_strap.png), [front grazing/raking light](../renders/kinematics/front_raking.png), [rear 4-link cross-flex](../renders/kinematics/rear_cross_flex.png), [rear grazing/raking light](../renders/kinematics/rear_raking.png), [side orthographic articulation](../renders/kinematics/side_articulation.png), and [front orthographic cross-flex](../renders/kinematics/front_ortho_flex.png).

---

## 2. Front Double-Wishbone & Rear-Steer Kinematics (`500 mm` Travel)

Swept across **51** heave stations (`10 mm` step, `−260..+240 mm`), **16** ride-height Ackermann angles (`2°..32°`), and **5** coupled steered bump-steer curves (`−32°, −16°, 0°, +16°, +32°`, unified `+ = toe-in / − = toe-out` sign):

| Metric | Ride (`0 mm`) | Full Bump (`+240 mm`) | Strap Droop (`−240 mm`) | Hard Droop (`−260 mm`) | Assessment |
|---|---:|---:|---:|---:|---|
| **Camber (SAE, − = top in)** | `0.000°` | **`−2.333°`** | `−0.940°` | `−1.264°` | Progressive negative bump camber gain |
| **Total track width delta** | `0.00 mm` | `−65.87 mm` | `−128.92 mm` | `−150.89 mm` | Symmetric arc, zero scrub jump |
| **Bump steer (`0°` straight, toe-in +)** | `0.000°` | `−0.202°` | `−0.116°` | `−0.158°` | **`≤ 0.202°`** across 500 mm (`< 0.50°` gate) |
| **Shock motion ratio (`dL/dz`)** | **`0.5051`** | `0.4725` | `0.5458` | `0.5528` | Smooth `253.96 mm` stroke (`242.98 mm` to strap) |
| **Front Roll Center Z (above ground)** | **`+88.9 mm`** | `−191.9 mm` | `+390.8 mm` | `+414.2 mm` | Crosses ground @ `+72.6 mm` bump (typical long-travel IFS) |
| **Front outer CV (`±32°` lock worst)** | `31.56°` | `35.31°` | **`41.61°`** | `43.24°` | `< 45.0°` high-angle bell CV limit |
| **Front inner plunging CV (`±32°` worst)** | `4.76°` | `18.46°` | **`29.05°`** | `31.29°` | Strap holds `< 30.0°` continuous limit; `15.59 mm` plunge |

- **Steering & Ackermann**: Rear-steer rack (`L0 = 659.03 mm`, `149.24 mm` lock-to-lock stroke) delivers **`83.52%`** progressive Ackermann at `32°` inner lock (`25.22°` outer vs `23.88°` ideal) and a **`7.88 m`** curb-to-curb turning radius. Coupled steered bump-steer across full 500 mm travel stays within `0.93° / 1.78°` at `±16°` cornering lock (reaching `1.72° / 5.96°` at extreme `±32°` full-lock droop).
- **Front Air-Bump Onset Note (Phase 05 JBeam)**: Because `stratos_bumpstop_front` strikes `upper_B` inboard at `X = 0.500 m` (striker motion ratio **`0.2908`**), the `72 mm` visual shaft (`28.0 mm` ride tip gap) contacts at **`+92.8 mm`** wheel bump (`39%` of bump stroke) and compresses `41.78 mm` at `+240 mm` bump. In Phase 05 JBeam, set the active air-bump beam precompression/contact offset to **`~+155 mm`** wheel bump (`~18 mm` shorter active pressure onset) so desert ride stays plush until the final `85 mm` of bump stroke.
- **Phase 05 Caster Alignment Finding (`KNOWN_ISSUES.md` handoff)**: Frozen nominal `hardpoints.json` has `KPI = 5.870°`, `Scrub radius = 94.33 mm`, and **`0.000°` caster** (`0.00 mm` trail, yielding `+0.556°` positive outer-wheel camber at full lock). Preserving `hardpoints.json` SHA-256 unchanged, applying **`+5.5°` caster** via the Phase 05 JBeam upper-arm alignment variable (`+20.61 mm` aft upper-ball-joint offset) restores **`38.61 mm`** mechanical trail for crisp steering self-centering, improves straight bump steer to **`≤ 0.042°`**, and flips outer-wheel cornering camber at full lock to **`−1.777°`**. Across **both** lock signs (`±32°`), worst-case `-32°` outer/inner CV angles under `+5.5°` caster reach **`43.95° / 29.28°`** at `−240 mm` strap droop (`< 45° / 30°`) and **`45.67° / 31.54°`** at `−260 mm` hard droop — so Phase 05 JBeam should pair `+5.5°` caster with either a `~1.5°` steering lock trim (to `30.5°`) or stiffer front limit-strap stretch (`< 5 mm`) to keep hard-droop outer CV strictly `< 45°`.

---

## 3. Rear Triangulated 4-Link & Cross-Articulation (`650 mm` Travel)

Swept across **66** symmetric heave stations (`10 mm` step, `−350..+300 mm`), the exact **`−325 mm`** strap-droop station, and **729** full 2D cross-articulation poses (`27 × 27`, `25 mm` step, max constraint residual `9.9 × 10⁻⁸ mm`). Anti-squat uses live heave-adjusted CG height above ground (`cg_z − dz`), and 3D Roll Center Z is measured above the live ground plane (`rc_z_chassis − dz`):

| Metric | Ride (`0 mm`) | Full Bump (`+300 mm`) | Strap Droop (`−325 mm`) | Hard Droop (`−350 mm`) | Assessment |
|---|---:|---:|---:|---:|---|
| **Heave lateral migration (`dX`)** | `0.000 mm` | `0.000 mm` | `0.000 mm` | `0.000 mm` | Zero Panhard shift (symmetric triangulated 4-link) |
| **Longitudinal migration (`dY`)** | `0.00 mm` | `−17.68 mm` | `−62.02 mm` | `−70.54 mm` | Clean forward arc at droop |
| **Pinion pitch change** | `0.000°` | `+3.683°` | `+0.353°` | `+0.594°` | Tight pinion angle control |
| **Shock motion ratio (`dL/dz`)** | **`0.8331`** | `0.8452` | `0.8371` | `0.8386` | Nearly linear `543.23 mm` trailing-arm shock stroke |
| **Anti-squat (SVIC vs live `cg_z − dz`)** | **`40.87%`** | `−7.84%` | `68.00%` | `69.34%` | Textbook desert prerunner anti-squat (`35–60%` ride band) |
| **3D Roll Center Z (above ground)** | **`647.4 mm`** | `694.1 mm` | `597.7 mm` | `593.1 mm` | Tight, well-behaved `101 mm` RC band across 650 mm travel |
| **Roll-steer (`+` OS / `−` US)** | `+0.033 °/°` | **`−0.197 °/°`** | `+0.292 °/°` | `+0.314 °/°` | Neutral at ride, stabilizing roll understeer in bump |
| **Rear pinion / transfer CV** | `16.75° / 16.75°` | `22.53° / 25.21°` | `32.48° / 32.18°` | **`34.40° / 33.88°`** | `2.60°` margin below `40°` RCV limit (`3°` allowance) |
| **Rear prop shaft length** | `761.31 mm` | `783.49 mm` | `787.70 mm` | `792.60 mm` | **`51.79 mm`** slip (`10.81 / 27.40 mm` stop reserves) |

- **Extreme Cross-Articulation (`729` poses)**: Reaches **`±17.97°`** axle roll (`±17.25°` at `−325 mm` strap droop, **`35.94°`** full articulation sweep), `±45.61 mm` axle lateral shift during extreme twist, `≤ 1.666°` peak yaw, and geometric single-axle RTI-20° ratings of **`438.6`** (front) and **`571.1`** (rear). Rear air-bump striker contacts cleanly at **`+245.1 mm`** bump (`54.80 mm` final compression over the last `55 mm` of travel).

---

## 4. Full-Travel Interference Matrix (`0` Overlaps)

Uniting **468** front poses and all **392** rear poses (zero subsampling) across `STRATOS_MASTER.blend`, `STRATOS_PACKAGING_FREEZE.blend`, and `STRATOS_KINEMATICS.blend`:

- **Total static & moving unintended overlaps**: **`0`**
- **Tightest moving clearances**: Front tire → `Wheel tub` **`7.37 mm`** (`+240 mm` bump + lock; Phase 07/10 inner liner `~10 mm` relief noted), front tire → `upper_A` **`9.70 mm`** (`−260 mm` droop + lock), front tie-rod static **`15.03 mm`** / moving **`93.82 mm`**, front limit strap moving **`19.29 mm`** / full-bump bowed ribbon **`28.94 mm`** / static **`33.20 mm`**, rear limit strap static **`20.74 mm`** / moving **`140.67 mm`**, rear damper → rail **`22.32 mm`**, rear tire → body **`22.50 mm`**, rear air-bump canister over striker **`25.20 mm`**, front air-bump canister over striker **`30.22 mm`**, rear prop → V8 sump **`31.20 mm`**, rear axle → spares **`32.88 mm`**, and rear axle → exhaust **`150.15 mm`**.

---

## 5. Phase 05 BeamNG JBeam Suspension Parameter Handoff

Derived directly from the reconciled Phase 03 sprung corner masses (`390.33 kg` F / `518.83 kg` R) and verified Phase 04 ride motion ratios (`0.5051` F / `0.8331` R), benchmarked against official SP Dunekicker TT2 (`racetruck`, `2,793.19 kg`):

| Parameter | Stratos Front (Phase 05 Target) | Stratos Rear (Phase 05 Target) | Official SP Dunekicker TT2 Benchmark |
|---|---:|---:|---|
| **Target ride natural frequency** | **`1.15 Hz`** | **`1.25 Hz`** | Long-travel Trophy Truck |
| **Wheel rate (`k_wheel`)** | `20.38 kN/m` | `32.00 kN/m` | — |
| **Effective series coilover rate** | `79.88 kN/m` | `46.11 kN/m` | `41.18 kN/m` F/R initial tender |
| **Dual-rate JBeam Primary / Helper** | **`167,500 / 152,500 N/m`** | **`97,000 / 88,000 N/m`** | `100,000 / 70,000 N/m` F/R |
| **Coilover Bump / Rebound (`45%`)** | **`3,200 / 5,800 N·s/m`** | **`1,800 / 3,300 N·s/m`** | `3,000 / 5,000` F, `4,000 / 7,000` R |
| **Bypass Tube Bump / Rebound (`55%`)** | **`3,900 / 7,100 N·s/m`** | **`2,300 / 4,000 N·s/m`** | Position-sensitive multi-zone bypass |
| **Air-bump pressure & onset** | `200 psi` (visual `+92.8 mm` / JBeam tune `~+155 mm`) | `200 psi` (`+245.1 mm` onset, `54.8 mm` stroke) | `200 psi` F/R |
| **Limit strap taut / stretch length** | `0.7221 m` (`+9.3 mm` stretch) | `0.8663 m` (`+14.0 mm` stretch) | `|ANISOTROPIC` rear strap |
| **Steering hydro half-stroke / caster** | `±0.07462 m` / **`+5.5°` caster** (trim lock `~1.5°` for `< 45°` hard-droop CV) | Solid axle | Rack-and-pinion hydro |
