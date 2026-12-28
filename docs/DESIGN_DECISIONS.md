# Design decisions • 2026-12-15

## Reading the concept
Preserved the 2000 × 1125 JPEG unchanged. The five individual crops are under references/orthographic, including the perspective for artistic checks only. The four registered images under references/calibrated use 160 px/m with a common ground datum or plan centerline. The calibration script stores exact boxes and landmarks. Line width, shading and perspective contamination imply several pixels of uncertainty.

| Observation in original pixels | Interpretation |
|---|---|
| Side wheel centers approximately (738,419) and (1246,419), diameter 159 px | A 990.6 mm casing implies 160.51 px/m and 3.165 m wheelbase. The 508 px spacing at 3.2 m gives 158.75 px/m longitudinally. |
| Side nose to tail about 821 px, intake to ground 323 px | Using tires alone gives about 5.115 × 2.012 m. Preserve the 5.15 m package and 2.05 m intake. |
| Front outer tires at 115 and 513, rear near 115 and 514 | Width estimates near 2.48–2.49 m. Normalize to 2.45 m. The drawing shows different apparent tracks front to rear. |
| Rear intake to ground about 335 px, front 323 px | Rear height would be 2.087 m at side tire scale. Normalize rear Y to the height target. Retain the tire-based vertical scale at the front. |
| Plan length 820 px, width 370 px and wheel diameter roughly 145 px | The plan is compressed transversely and its axle centers disagree with the side. Use independent 159.22 and 151.02 px/m scales and prioritize side-view axle stations. |
| Rear tires in the bed sit higher in the rear view than in the profile | Preserve both upright spares. A modest lift and revised cradle protect the differential at bump. |

The calibrated planes retain genuine drawing discrepancies. There is no local image warping to force coincidence. Kept the uninterrupted black roof, forward intake, split front light graphics, pronounced shoulders, sail intake and cross-braced open bed. Narrowed the outer shoulder profile after overlay inspection. Raised the arches for tire clearance. The side view remains the primary silhouette reference.

## Rear-mid architecture
The SP Dunekicker is a benchmark, not a layout constraint. Local files put its engine near the front axle, with the transmission extending rearward and the heat exchanger behind the cab. The owner chose a different layout. Git tag study-front-mid preserves the original generated study in source form.

There is only about 1.2 m from the new firewall to the rear axle. A 6.2 L engine and conventional inline automatic in series would consume that distance before accounting for the axle and propeller shaft. The current proposal stacks the automatic under the left bank, places the converter at the forward end of the reversed longitudinal engine and reserves a gear housing to transfer torque down to the transmission. A forward splitter and offset rear output provide room for a longer shaft. This is a custom packaging hypothesis. Gear mesh, bearings, cooling, torque rating and service access still require design. Retain the behind-seat requirement if the arrangement needs revision.

The front radiator uses the vacated nose and helps distribute mass. No cooling performance is assumed. The transmission casing is teal in the review model to distinguish it from the V8. The spare straps and bumpers are geometry studies only.

## Review pass • calibrated landmarks
Use the original stroke and rendered silhouette at the same 160 px/m registration. Read edges to about ±3 pixels. Plan widths include projected corner guards and step tubes. The rear spare hides some bed detail.

| Landmark | Concept px | Model px | Decision |
|---|---:|---:|---|
| Side front opening lower lip at column 212 | 203 | 210 | Retain the lower edge for 34 mm nominal crown gap and verify moving clearance. |
| Side rear lip at column 724 | 207 | 191 | Raised about 100 mm in projection for the 300 mm bump and crossed-axle case. |
| Roof silhouette at column 452 | 99 | 94 | Preserve helmet space. |
| Spare crown at column 805 | 132 | 127 | Lowered 42 mm and moved 18 mm aft after checking both spares. |
| Plan nose extent at column 102 | 109–381 | 96–383 | Width difference down from 43 to 15 px after tapering the cheeks and wrapping the lamps. |
| Plan waist at column 455 | 72–416 | 69–410 | Within 6 px per side. |
| Plan tail at column 868 | 88–391 | 87–392 | Width difference down from 26 to 2 px with a tighter return. |

[Layered plan](../renders/comparison/top_layers.png) separates body and lamp panels in cyan from guards and slider tubes in red. Black crosses mark the measured reference. [Scan lines](../tests/validation/plan.json) record the outermost covered row at each column. The guard spans alone differ by +11, −3 and −8 px at the nose, waist and tail. The front opening and high spares remain compromises for travel. The thinner skid, recessed mesh and narrower hoop retain recovery hardware. The front bumper ends moved forward after a lock and bump collision. The final exposed tube gap needs loaded verification.

Shape-preserving cubic sections replace linear shoulder interpolation. The new headlight uses separate continuous corner and horizontal guides. Straps run tangent to the tire from the fore crossmember to the rear hoop, with buckle and clevis geometry. The front pack moved forward to clear the pickup bridges. Both the under-bank automatic and the V8 remain behind the seats.

## 2026-12-16 • Phase 03

Keep the engine and automatic behind the seats. Package the forward cell aft of the front suspension to shift load forward and retain both vertical spares. Validate the choice against frontal impact and heat tests. Keep the 22-tooth transfer with 56 mm face provisional pending rating. Reserve a high pinion with fixed CVs plus a sliding shaft. The [engineering record](PACKAGING.md) distinguishes catalog dimensions, modeled travel and loads from unverified capability.

The separate 64 mm transfer candidate uses a 36 mm idler bore after [testing the web and shaft together](IDLER.md). Accept the estimated 0.766 kg increase for this study while targeting greater stiffness. Revisit after checking the actual bearing pressure and cover support. Keep the original vehicle master and its provisional 56 mm pitch model separate.

## 2026-12-16 · Cover joints

Retain the primary and gearbox planes. Recess eight ties into the forward cover and tighten on the bench before installing the primary and dog hardware. Disconnect the cooling run before withdrawing the cover. The [plate trial](HOUSING.md) rules out signing off the split rim from bolt clearance alone. Prioritize a perimeter load path and outer seat reinforcement before revisiting the idler bore.

## 2026-12-18 · Output support

Keep the output stop removable from below. Straddle the rear joint and use the two existing negative-X service screw stations. A centered stop would intrude into the rotating CV envelope. Preserve both shaft centers and the gearbox planes. Carry forward the [four-pad trial](SADDLE.md) for a coupled restraint study. High elastic peel and footprint rotation preclude freezing the seam or assigning loaded gear clearance.

## 2026-12-18 · Perimeter load spread

Keep the [idler rails](FLANGE.md) as a removable study in separate Blender files. The trial models each rail as integral with one cover. Retain the eight internal ties and four-pad fork. Install before the primary. Do not assume the 28 mm bolt pitch participates uniformly. The narrower footprint nearly erases the intact benefit and leaves higher traction alongside a defect than the full pitch. The revised hardware screen rejects setting a torque until the nut has more bearing area and fit is controlled. Resolve pressure distribution, motion near the output and the weight penalty before freezing the rails.

## 2026-12-25 · Output-end perimeter clamping

Add a standardized 6-bolt collared rail along the flat vertical `X-` output end (`X = −331.0 mm`, `Z ∈ [505.5, 673.5] mm`, `28 mm` pitch) as a separate [candidate assembly](END_CLAMP.md) while keeping all earlier assemblies as controls. Retain the `15.2 mm` integral bearing collars, `14 mm` half-depth and `19 mm` radial height so all 16 perimeter fasteners share identical hardware and tooling. Shifting the 6-bolt span `8.0 mm` below case mid-height clears `Main longeron` by `17.70 mm`, clears `Cooling run`, gives `≥ 5.00 mm` single-arm `-Z` ratchet handle clearance on all 12 tool positions even with `primary` installed, cuts positive global elastic peel from `128.32` to `52.12 MPa` (`52.61 MPa` with a `60 mm` missing-film defect directly on `X-`) and cuts `X-` reverse peel from `82.84` to `60.16 MPa`. Reject adding a separate 6-bolt `Z+` output rail (`0.54 MPa` gain for `~0.32 kg` and six more primary-blocked bolts), and reject discrete vertical M6 shoe hold-down screws at `Y₀ ± 5 mm` calibrated to `2.5 kN` preload (`171.74 MPa` unloaded, `185.14 MPa` reverse, `201.78 MPa` positive prying across the un-clamped split). Carry `±2 µm` machined flatness (`≥ 662.75 N` minimum pitch compression across all 16 pitches at `4.5 kN` uniform draw, `8.557 kN` hot bolt) forward alongside integral cover ribbing and split-clamped lower-corner restraint before casting freeze.

## 2026-12-26 · Integral internal cover ribs and inward lower-corner gusset

Package symmetric 34-bar `6 × 16 mm` internal cover ribs inside the `22 mm` axial gear cavity of both covers (`|dY| ∈ [38, 54] mm`, `5.9998 mm` 96-phase gear clearance) rather than exterior ribs (blocked flush by `primary` fore and `gearbox` / `CV housing` aft), paired with a `+6 mm` inward lower-left corner gusset wrapping the `R_inner = 37 mm` corner (`9.0700 mm` output-gear clearance, avoiding `Cassette bracket` below) and overlapping the `[−264, −256] mm` stepped-return ramp as a separate [candidate assembly](COVER_RIBS.md) while preserving all earlier assemblies as controls. Controlled ablations confirm both features are strictly required together: the gusset alone leaves positive peel at `52.13 MPa` and fore idler tilt at `10.50 mrad`, while ribs alone leave an `88.55 MPa` reverse corner spike (`85.11 MPa` on `X-`). Combined, they cut positive global peel to `18.35 MPa`, reverse global peel to `26.58 MPa` (`26.64 MPa` under `60 mm` `X-` void), fore idler tilt to `2.06 mrad` (`1.42 mrad` at `50/50`, `4.44 mrad` uncoupled lower bound), reverse pad lift to `0.222 mm`, and eliminate 36-element full-pitch waviness unloading even at `±5 µm` flatness (`286.23 N` at `4.5 kN`, `648.53 N` at `5.0 kN`; `1,113.29 / 1,503.44 N` at `±2 µm`). Keep out of the vehicle mass ledger pending 3D solid rib-junction FEA, cast fillet/draft merge, compliant sealing evaluation and Phase 03 freeze.


## 2026-12-26 · Phase 03 BeamNG Packaging Freeze

Close **Phase 03 (Packaging and chassis)** for the BeamNG.drive vehicle mod scope and freeze `engineering/vehicle_spec.json`, `engineering/hardpoints.json`, `blender/master/STRATOS_MASTER.blend` (`e1eb1eba`), and all seven transfer-case/cell sub-assemblies by cryptographic SHA-256 in [packaging_freeze.json](../engineering/chassis/packaging_freeze.json). Package the remaining vehicle-level chassis hardware as a separate 32-part closed-manifold assembly ([STRATOS_PACKAGING_FREEZE.blend](../blender/production/STRATOS_PACKAGING_FREEZE.blend)):

1. **Rear-steer billet rack-and-pinion (`Y = +0.375 m, Z = 0.485 m`)** rather than front-steer: clears `Front prop` (`104.46 mm` surface clearance), avoids `front_diff` completely, mounts solidly onto `Belly pan` pedestals with lateral braces to `Main longeron`, mates `Knuckle` directly (`[±0.926, 0.038, 0.438]`), achieves **`≤ 0.202°`** bump steer across the full 500 mm vertical wheel stroke, and delivers **`83.52%`** progressive Ackermann at `32°` inner lock (`25.22°` outer, `149.24 mm` rack stroke) without brake-rotor/barrel interference.
2. **Chassis-mounted radiator cradle** suspended from `Main longeron` (rather than body-armor `Bumper mount`) plus **twin front shock-tower cross-braces** (`Y = −0.174 / +0.185 m, Z = 1.269 m`) so cooling mounts and tower triangulation remain intact during frontal bumper deformation in BeamNG.
3. **Twin center-channel V8 exhaust** routing inboard aft of the rear-mid V8 (`Y = 3.095 m`) and exiting down the `183.1 mm` center corridor between `ReserveL/R` with `45 mm` recessed hollow tips, clearing `Final drive` by `150.15 mm` at full `+300 mm` bump and `ReserveL/R` by `33.33 mm`.
4. **2.5" hydraulic bump-stop canisters** front and rear (`Main longeron` mounts) and a **reconciled 21-group BeamNG JBeam mass ledger** (`2,324.36 kg` curb, `42.64% F / 57.36% R`, `50.21% L / 49.79% R`, `78.23%` sprung / `21.77%` unsprung, `59.220 kg` frozen transfer case) ready for Phase 04 Kinematics and Phase 05 Rolling chassis. See [PACKAGING_FREEZE.md](PACKAGING_FREEZE.md).

## 2026-12-26 · Phase 04 Kinematics & Travel-Limit Hardware

Close **Phase 04 (Kinematics)** while keeping `engineering/hardpoints.json` (`4b630be8`), `engineering/vehicle_spec.json`, `STRATOS_MASTER.blend` (`e1eb1eba`), and `STRATOS_PACKAGING_FREEZE.blend` cryptographically frozen:

1. **Front & rear quad-wrap limit straps + welded bump-stop striker pads (`STRATOS_KINEMATICS.blend`, 16 manifold parts, 1,216 tris, `9.604 kg`)**: Front straps mount from `Shock bridge` fore leg (`s = 0.42`, pin `[±0.550, −0.255, 1.040]`, above `Bumper mount`/`Bulkhead`/`Diff strut`) to `lower A arm` (`t = 0.36`, pin `[±0.555, −0.245, 0.425]`, inboard of `Lower shock saddle`), going taut at `−240 mm` droop (`722.09 mm`) to cap front inner plunging CV at `29.05° < 30.0°` with `9.30 mm` (`1.29%`) elastic stretch to `−260 mm` hard droop. Rear straps mount from `Shock tower tie` fore leg (`s = 0.65`) to `Box trailing arm` (`t = 0.55`), going taut at `−325 mm` symmetrical droop (`866.28 mm`, `14.01 mm` stretch to `−350 mm`) while staying slack (`808.88 mm`) during single-side cross-articulation (`±17.25°` roll). Hardened striker plates on `upper_B` and rear `Axle housing` deliver `41.78 / 54.80 mm` full-bump air-bump striker engagement with `30.22 / 25.20 mm` canister clearance.
2. **Phase 05 JBeam `+5.5°` caster alignment & front air-bump onset recommendation**: Rather than reopening frozen `hardpoints.json` (`0.00°` nominal caster / `0.00 mm` trail), carry `+5.5°` caster (`+20.61 mm` aft upper-ball-joint offset) as the default Phase 05 JBeam upper-arm alignment variable, restoring `38.61 mm` mechanical trail, improving straight bump steer to `≤ 0.042°`, and flipping full-lock outer cornering camber from `+0.56°` to `−1.78°` — paired with a `~1.5°` steering lock trim (`30.5°`) or stiffer strap stretch (`< 5 mm`) so worst-case `−32°` outer CV (`43.95°` strap droop, `45.67°` hard droop) stays strictly `< 45°`. Because the inboard front air-bump striker (`MR = 0.2908`) contacts at `+92.8 mm` bump with the `72 mm` visual shaft, set Phase 05 JBeam air-bump active precompression onset to `~+155 mm` wheel travel for late-stroke progressive bottoming protection.
3. **Dual-rate coilover & bypass handoff (`1.15 Hz F / 1.25 Hz R`)**: Derived `167.5 / 152.5 kN/m` front and `97.0 / 88.0 kN/m` rear dual-rate JBeam coilover rates (with `45% / 55%` coilover/bypass damping split and `200 psi` air-bumps) directly from Phase 03 reconciled sprung corner masses and Phase 04 motion ratios (`0.5051` F / `0.8331` R). See [KINEMATICS.md](KINEMATICS.md).

## 2026-12-27 · Phase 07 Production Exterior Surfacing, Closure Hinges & Wheel-Tub Relief

Close **Phase 07 (Exterior)** while preserving frozen `STRATOS_MASTER.blend` (`e1eb1eba`), `vehicle_spec.json`, `hardpoints.json`, `stratos_rolling_chassis.dae`, and `stratos_powertrain.dae`:

1. **External CNC billet A-pillar barrel door hinges (`X = ±1.042, Y = 0.686 m`) & cowl-contoured rear hood edge:** Positioning the door hinge axis slightly outboard of the `1.035 m` A-pillar shoulder peak guarantees mathematically collision-free `0° → 62°` full-assembly door opening (`door + doorglass + sculpted mirror + door-mounted handle/latch`: `0` overlaps vs `fender_FL` `6.14 mm`, `eyebrow_FL` `48.18 mm`, `rocker_L` `0.96 mm`, while `stratos_door_striker_L/R` stays bolted on the chassis B-pillar); contouring the hood trailing edge (`Y = 0.316 + 0.098 u² ≤ 0.414 m < Y_pivot = 0.438 m`, bridged to the windshield base by matte carbon `stratos_cowl_panel`) guarantees `0° → 50°` full-assembly hood opening clears windshield (`50.94 mm`), seal/wipers (`33.23 mm`), cowl (`9.40 mm`), and both fenders (`7.37 / 5.44 mm`) with `0` overlaps.
2. **Front inner wheel-tub radial relief (`+32 mm`) & `+12 mm` front arch lip lift:** Resolves `KNOWN_ISSUES.md` item 1b by expanding worst-case front tire-to-tub clearance across all 468 full-lock/travel poses from `7.37 mm` to `21.26 mm` (`19.16 mm` overall min at eyebrow, `0` collisions), giving generous margin for deformable BeamNG `pressureWheels` sidewalls.
3. **Nose silhouette narrowing (`+52 mm/side`) & tucked front bumper corners:** Reduces the calibrated `160 px/m` plan-view nose width offset from `+15 px` in the Phase 02/03 blockout down to `+4 px` (waist `+3 px`, tail `-2 px`).
4. **Smooth per-loop corner normals, Smart-UV mirroring & sRGB PBR v1.5 calibration (`stratos_exterior.dae`, `exterior.materials.json`):** Exporting deduplicated Blender `corner_normals` preserves Class-A glossy clear-coat reflections in Torque3D at `4.90 MB` (`66,584` tris across `67` meshes, `0` non-manifold, `44.58%` mean Smart-UV coverage, `0.0%` L/R asymmetry across all 25 paired meshes). Converting Blender linear base colors to sRGB (`(0.9113, 0.4002, 0.1121)` orange) and sourcing `stratos_glass_lens` `beamng_override` (`opacityFactor: 0.14`) from `exterior_spec.json` resolved live BeamNG daylight color drift and lens washout. See [EXTERIOR.md](EXTERIOR.md).
