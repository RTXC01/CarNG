# Phase 06 Driveable Prototype • Live Rear-Mid 6.2L SC V8, 6-Speed Auto, 2WD/4WD, Cooling & Failure Verification • 27 December 2026

This document closes **Phase 06 (Driveable prototype)** for the 2026 Stratos Prerunner **BeamNG.drive vehicle mod**, replacing the Phase 05 powertrain ballast with a complete 17-device live BeamNG.drive 0.41 powertrain — rear-mid `6.2 L` Roots-supercharged V8 (`855.8 hp` / `1,052.0 N·m`, `16.37 psi` boost), `6-speed` heavy-duty automatic with `1.9:1` torque converter and `PRNDSM` manual override (`M1–M6`), selectable `2WD / 4WD` transfer case (`driveModes` + `4wd` controllers), front/rear LSDs, chromoly/CV driveshafts and front halfshafts, active front liquid cooling (`18 L` coolant, electric fan, oil cooler), forward `47 L` FIA safety fuel cell, and twin stainless center-channel exhaust — verified live on **Gridmap V2** across acceleration, reverse, braking, all six forward gears, manual override, both drive modes, sustained liquid cooling, three failure paths, and `rolling_chassis.pc` backward compatibility.

See [driveable_prototype.json](../engineering/powertrain/driveable_prototype.json), [validated BeamNG & static report](../tests/validation/driveable_prototype.json), [powertrain DAE mesh report](../tests/validation/driveable_prototype_mesh.json), [4-panel live telemetry summary](../renders/driveable_prototype/telemetry_summary.png), [production Blender assembly](../blender/production/STRATOS_DRIVEABLE_PROTOTYPE.blend), [in-game Gridmap V2 rear chase view](../renders/driveable_prototype/ingame_gridmap_rear.png), [in-game Gridmap V2 3/4 detail view](../renders/driveable_prototype/ingame_gridmap_3q.png), and [Blender studio/raking renders](../renders/driveable_prototype/hero_3q_front.png).

> **Scope guardrail.** Consistent with [AGENTS.md](../AGENTS.md) and [ROADMAP.md](../ROADMAP.md), Phase 06 advances the in-game BeamNG.drive mod directly — all frozen Phase 01–05 hardpoints (`hardpoints.json`, `vehicle_spec.json`, `STRATOS_MASTER.blend` `e1eb1eba`, `stratos_rolling_chassis.dae`) remain cryptographically unchanged.

---

## 1. Original Modular Powertrain JBeam & Dual-DAE Architecture

Generated deterministically via [generate_driveable_prototype.py](../scripts/automation/generate_driveable_prototype.py) and [driveable_prototype_dae.py](../scripts/blender/driveable_prototype_dae.py) into `mod/vehicles/stratos/` (`29` JSON/JBeam/PC files + `stratos_rolling_chassis.dae` + `stratos_powertrain.dae`, deployed strictly to `mods/unpacked/stratos/vehicles/stratos`):

| Module | File | Key Geometry & Physics Design | Mass (`kg`) |
|---|---|---|---:|
| **6.2L SC V8 Engine & ECU** | `stratos_engine.jbeam` | Rear-mid longitudinal 8-node V8 block (`e1..e4`, `torqueReactionNodes: ["e1l","e2l","e4r"]`, `breakTriggerBeam: "engine_mount"`), 3.0L twisted-lobe Roots supercharger (`gearRatio: 1.85`, `16.37 psi` peak boost, `Supercharger_05` whine), `6,800 rpm` race ECU, `V8_cross_02` engine/exhaust audio, full liquid thermals & durability thresholds (`135 °C` block / `145 °C` cyl wall). | `274.00` |
| **6-Speed Auto & Converter** | `stratos_transmission.jbeam` | `automaticGearbox` with frozen Phase 02/03 ratios `[-2.80, 0, 3.10, 2.10, 1.52, 1.16, 0.94, 0.77]`, `PRNDSM` modes (Park/Reverse/Neutral/Drive/Sport/Manual override `M1–M6`), `1.9:1` locking billet torque converter (`0.326 m`). | `111.00` |
| **Selectable 2WD/4WD Transfer Case** | `stratos_transfercase.jbeam` | Locked-center gear-driven transfer case + disconnecting front dog-clutch shaft (`transfercase_F`) driven by BeamNG `driveModes` (`transfercaseControl`) and `4wd` controllers (`2wd` Prerunner RWD vs `4wd` Locked Center). | `93.22` |
| **Front Diff, Prop & CV Halfshafts** | `stratos_differential_F.jbeam` | `torsionReactorF`, front LSD (`$finaldrive = 5.13`, tunable `3.55–5.88`), chromoly front prop shaft (`breakTriggerBeam: "driveshaft_F"`), 300M CV halfshafts (`halfshaft_FL/FR`), and `wheelaxleFL/FR`. | `45.00 + 32.00` |
| **Rear Diff & Slip-Yoke Driveshaft** | `stratos_differential_R.jbeam` | `torsionReactorR`, 10-inch rear LSD (`$finaldrive = 5.13`), rear CV slip driveshaft (`breakTriggerBeam: "driveshaft_R"`, `±35%` travel margin for `650 mm` rear stroke), and `wheelaxleRL/RR`. | `22.00` |
| **Front Radiator & Oil Cooler** | `stratos_radiator.jbeam` | Front aluminum core (`0.56 m²`, `24,000` effectiveness, `18 L` coolant, `88 °C` thermostat, `96 °C` electric fan) + oil cooler (`0.20 m²`, `105 °C` thermostat) + tunnel coolant plumbing + `radiator_damage` deformGroup. | `63.00` |
| **47 L Forward FIA Fuel Cell** | `stratos_fueltank.jbeam` | `mainTank` gasoline `energyStorage` (`47.0 L` usable, tunable `$fuel`), `20.76 kg` dry structure + `35.25 kg` live gasoline = `56.01 kg` wet at exact frozen `[0, 0.47, 1.005]`, `containerBeam: "fuelTank"`. | `56.01` (wet) |
| **Twin Center-Channel Exhaust** | `stratos_exhaust.jbeam` | Twin headers and stainless rear-exit tailpipes along frozen `packaging_freeze.json` corridor (`isExhaust: "mainEngine"` chain from `e1l/r` to `ex3l/r` tips with afterfire acoustics). | `35.00` |
| **Body/Interior/Spares Ballast** | `stratos_frame.jbeam` (`stratos_ballast_body`) | Carries remaining Phase 07–10 body, interior, bumpers, and upright spares mass (`485.0 kg`) so total curb weight holds exact `2,324.34 kg` (`43.90% F / 56.10% R`). | `485.00` |
| **Powertrain Collada `.dae`** | `stratos_powertrain.dae` | 12 named `Z_UP` powertrain flexbody meshes (`4,016` triangles, `2,276` vertices, `549 KB`), loaded alongside untouched `stratos_rolling_chassis.dae` (`37` meshes) for `49` total meshes (`48` active in `driveable_prototype.pc`, `0` missing flexbodies/materials). | — |

Static pre-spawn audit verified `191` explicit + `256` `pressureWheels` nodes (`449` live BeamNG nodes incl. 2 cameras), `1,144` explicit / `2,820` live beams, `2` roll-only `torsionbars`, `17` connected powertrain devices, `10/10` verified `breakTriggerBeam`s, `4/4` verified `deformGroup`s, `1/1` verified `containerBeam` (`"fuelTank"`), `min_beam_length = 88.0 mm`, max nodal stiffness eigenvalue `6.53 × 10⁶ s⁻²`, and max damping eigenvalue `1,126.8 s⁻¹`.

---

## 2. Live BeamNG.drive 0.41 Gridmap V2 Verification Matrix

Tested live in BeamNG.drive 0.41 on `/levels/gridmap_v2/main.level.json`: **`4.92 ms`** vehicle load time, **`0`** JBeam warnings, **`0`** flexbody errors, **`0`** Lua errors, and **`0`** instability events across all runs.

### 2.1 Live Dyno, Curb Mass & 4-Corner Scale Balance

- **Live BeamNG `mainEngine` dyno**: peak torque **`1,052.01 N·m @ 4,500 rpm`** (`+0.19%` vs `1,050 N·m` target), peak power **`855.78 hp (638.15 kW) @ 6,500 rpm`** (`+0.68%` vs `850 hp` target), peak Roots supercharger boost **`16.37 psi`**, smooth idle **`780.5 rpm`**, redline **`6,800 rpm`**.
- **Live curb mass & balance**: **`2,324.34 kg`** (`-0.02 kg` vs `2,324.36 kg` frozen Phase 03 ledger; `46.99 L` live fuel); corner scales `FL 5,019.8 N / FR 4,990.0 N / RL 6,402.6 N / RR 6,387.9 N` (**`43.90% F / 56.10% R`**, **`50.10% L / 49.90% R`**).

### 2.2 Acceleration, Reverse, Braking, Six Gears, Manual Override & Drive Modes

| Live Gridmap V2 Test | Mode / Control | Key Measured Results | Damage / Instability |
|---|---|---|---|
| **4WD WOT Acceleration** | `4wd`, Auto `D`, `1.0` throttle (`22 s`) | **`0–60 km/h: 2.88 s`**, **`0–100 km/h: 4.36 s`** (`3.54 s` rolling from 1st engage), **`0–160 km/h: 7.46 s`**, **`0–200 km/h: 10.47 s`**, **`1/4 mile: 12.00 s @ 216.5 km/h`**, peak **`244.49 km/h`** at `t = 16.0 s` (`660 m` apron edge, then scrubbed smoothly to `~180 km/h` on soft off-grid terrain with `5→4` kickdown), max boost **`16.37 psi`**. | `0 / 0` |
| **Six Forward Gears (Auto `D`)** | `4wd`, Auto `D`, `0.42` throttle (`15 s`) | Clean sequential shifts **`1→2 @ 43.8 km/h`**, **`2→3 @ 61.7 km/h`**, **`3→4 @ 79.6 km/h`**, **`4→5 @ 98.1 km/h`**, **`5→6 @ 116.5 km/h`**; cruised cleanly in **6th gear** to **`160.66 km/h @ 3,372 rpm`**. | `0 / 0` |
| **Manual Override (`PRNDSM`)** | `4wd`, `realistic` `M` (`16.5 s`) | Held all six manual forward gears **`M1 → M2 → M3 → M4 → M5 → M6`** (`203.6 km/h @ 4,264 rpm`) without unwanted auto-upshift; verified crisp manual downshift **`M6 → M4`** (`6,303 rpm`) and active gearbox over-rev guard blocking unsafe `M4→M2` at `197.3 km/h`. | `0 / 0` |
| **Reverse Gear (`R`)** | `4wd`, `realistic` `R` (`gearIndex = -1`) | Accelerated cleanly in Reverse to **`72.11 km/h`** (`6,938 rpm`, `90.75 m`) and braked stably. | `0 / 0` |
| **Braking (`100 → 0 km/h`)** | `4wd`, full `brake = 1.0` from `102.43 km/h` | **`57.34 m`** normalized `100→0` distance (`60.15 m` raw from `102.43 km/h`), **`3.97 s`**, **`0.686 g`** average deceleration on non-ABS 39" desert tires. | `0 / 0` |
| **Selectable `2WD` vs `4WD`** | `transfercaseControl`: `2wd` vs `4wd` | In **`2wd`**: `transfercase_F = disconnected` (`tc_state = 1`), front axle torques dropped **`98.1%`** (`82 / 112 N·m` parasitic vs `5,067 / 5,020 N·m` in `4wd`), rear axles surged to **`9,863 / 10,118 N·m`**, `0–100 km/h` **`6.15 s`** (`1.78 s` slower than `4wd`), peak **`175.96 km/h`**. | `0 / 0` |
| **Phase 05 `rolling_chassis.pc`** | Backward-compatibility spawn | **`5.98 ms`** load, **`0`** JBeam/flexbody errors, exact **`429` nodes / `2,696` beams / `2,324.34 kg`**. | `0 / 0` |

### 2.3 Normal Liquid Cooling & Verified Failure Paths

1. **Normal sustained liquid cooling (`22 s` continuous `856 hp` WOT)**: Coolant rose from `80.65 °C`, thermostat opened fully (`1.0` at `88 °C`), electric radiator fan activated, and temperatures stabilized at **`91–99.90 °C`** coolant, **`96.97 °C`** oil, **`94.39 °C`** block (`< 135 °C`), and **`128.22 °C`** cylinder wall (`< 145 °C`) with **zero thermal damage**.
2. **Failure Path 1 — Radiator Damage & Thermal Overheat**: Triggering `applyDeformGroupDamageRadiator(1.0)` under full load activated **`radiatorLeak = true`** at **`9.85 kg/s`**, draining coolant mass from **`18.0 → 1.50 kg`** in `2.1 s`; cylinder wall temperature spiked to **`202.67 °C`** (well past the `145 °C` threshold), triggering live BeamNG **`pistonRingsDamaged = true`** at `t = 5.57 s` with **`0` instability**.
3. **Failure Path 2 — Rear Driveshaft Break (`driveshaft_R`) & 4WD Limp-Home**: Physically breaking JBeam beam `driveshaft_R` (`cid = 1135`) via `obj:breakBeam` set **`driveshaft_R.isBroken = true`**; in `2wd`, the engine revved freely (`3,814 rpm`) with no sustained propulsion (`3.44 km/h` max); switching to **`4wd`** immediately sent **`3,869.9 N·m`** to the front axles (`182.3 N·m` rear residual) and drove the vehicle forward cleanly to **`27.24 km/h`** in front-wheel limp-home mode with **`0` instability**.
4. **Failure Path 3 — Fuel Starvation (`mainTank` empty)**: Draining `mainTank` to `0 L` cleanly starved and stalled `mainEngine` (`785.6 → 0.0 rpm`, **`isStalled = true`**) within `3.5 s` with **`0` instability**.

---

## 3. Phase 07 Handoff (Exterior)

Phase 06 is closed. The Stratos Prerunner is now a fully driveable, thermally active, selectable-4WD BeamNG.drive 0.41 vehicle prototype matching all frozen mass, hardpoint, and powertrain targets. **Next gate is Phase 07 (Exterior)**: author production game-ready exterior body panels (orange shoulders, lit angular nose, black intake roof, fenders, hood, bed sides, tailgate/rear guards, glazing, trim, hinges, and front wheel-tub liner relief), verify six production views and grazing reflections in Blender, and inspect panel gaps and thickness.
