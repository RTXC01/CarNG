# Phase 08 · Production Mechanical Geometry & Live BeamNG.drive Verification

> **BeamNG.drive mod scope.** Phase 08 delivers the complete game-ready LOD0 mechanical geometry and animated powertrain/cooling props for the **2026 Stratos Prerunner** in Blender 5.3.1 and live BeamNG.drive 0.41, while preserving all frozen Phase 01–07 engineering specs (`vehicle_spec.json`, `hardpoints.json`, `packaging_freeze.json`, `kinematics.json`, `rolling_chassis.json`, `driveable_prototype.json`, `exterior_spec.json`), `STRATOS_MASTER.blend`, `STRATOS_EXTERIOR.blend`, and all 33 Phase 05–07 mod files byte-for-byte untouched.

## Deliverables & Asset Separation

| Artifact | Path | Purpose |
| :--- | :--- | :--- |
| Mechanical specification | [engineering/mechanical/mechanical_spec.json](../engineering/mechanical/mechanical_spec.json) | Subsystem parameters, 18 PBR materials, LOD0 budgets & clearance gates |
| Deterministic Blender builder | [scripts/blender/mechanical.py](../scripts/blender/mechanical.py) | Builds editable source, baked production, smooth-normal DAE, 3D clearances & 12 Cycles plates |
| Editable non-destructive source | [blender/master/STRATOS_MECHANICAL_SOURCE.blend](../blender/master/STRATOS_MECHANICAL_SOURCE.blend) | 7 organized collections (`01_Engine_Charge` – `07_Frame_Underside_Fasteners`) with 10 live `BEVEL` modifiers |
| Baked production assembly | [blender/production/STRATOS_MECHANICAL.blend](../blender/production/STRATOS_MECHANICAL.blend) | 77 baked smooth-normal watertight meshes, Smart-UV mapped with `0.0%` L/R asymmetry |
| Smooth-normal Collada DAE | [mod/vehicles/stratos/stratos_mechanical.dae](../mod/vehicles/stratos/stratos_mechanical.dae) | `7.38 MB`, `Z_UP`, 70 world-shifted flexbodies + 7 local-pivot animated props |
| Additive BeamNG mod generator | [scripts/automation/generate_mechanical_mod.py](../scripts/automation/generate_mechanical_mod.py) | Emits `mechanical.materials.json`, `stratos_mechanical.jbeam`, `mechanical_chassis.pc`, `mechanical_preview.pc` & info JSONs |
| Phase 08 audit & unit tests | [scripts/automation/mechanical_audit.py](../scripts/automation/mechanical_audit.py), [tests/test_mechanical.py](../tests/test_mechanical.py) | Cryptographic SHA-256 verification, DAE/JBeam/material checks & 9 unit tests |
| Reports | [tests/validation/mechanical_mesh.json](../tests/validation/mechanical_mesh.json), [tests/validation/mechanical.json](../tests/validation/mechanical.json) | Complete per-mesh topology/UV ledger, 3D clearances & BeamNG live telemetry |

## Subsystem Inventory (77 Meshes: 70 Flexbodies + 7 Animated Props)

1. **Engine & Charge Circuit (`01_Engine_Charge`)**
   - `stratos_mech_engine_block` & `stratos_mech_engine_heads`: Rear-mid 6.2L 90° V8 (flywheel forward at `Y = 2.183 m`) with ribbed aluminum block skirt, freeze plugs, baffled dry-sump oil pan with perimeter hex bolts, dry-sump filter/scavenge pump, solid billet motor mounts to `bearer` rails, 90° cylinder heads, orange-anodized CNC billet valve covers with 12 perimeter bolts, 8 red coil-on-plug packs, billet fuel rails & injectors, alternator/water-pump housings, and serpentine drive belt.
   - `stratos_mech_supercharger` & `stratos_mech_charge_circuit`: 3.0L twisted-lobe Roots blower housing, ribbed water-to-air intercooler lid with CNC cooling fins & 12 perimeter bolts, aft billet snout, forward 105 mm throttle body, silicone coupler + stainless T-bolt clamps, carbon cold-air intake duct rising cleanly into the rear roof scoop plenum, auxiliary front water-to-air charge-cooler heat exchanger (HX), and twin braided AN-10 charge-cooling lines.
   - **4 spinning pulley props (`rpmspin`)**: `stratos_mech_pulley_crank` (`1.0×`), `stratos_mech_pulley_sc` (`2.0×`), `stratos_mech_pulley_alt` (`3.0×`), and `stratos_mech_pulley_wp` (`-2.0×`) — integer multipliers ensure seamless 360° wrap in BeamNG's `[0, 360)` `rpmspin` channel while the exact `1.85` mechanical supercharger ratio remains simulated in `stratos_engine.jbeam`.
2. **Cooling & Fuel Circuits (`02_Cooling_Fuel`)**
   - `stratos_mech_radiator` & `stratos_mech_coolant_circuit`: Front dual-pass aluminum radiator with TIG-welded end tanks, orange pressure cap, frozen CNC side brackets & lower cradle with rubber pads, stacked lower oil/trans cooler, dual contoured fan shrouds, twin aluminum coolant tunnel hard-lines with blue silicone couplers & chrome T-bolt clamps, and rear billet aluminum expansion tank.
   - **2 spinning 7-blade electric fan props (`radiatorFanSpin`)**: `stratos_mech_fan_L` & `stratos_mech_fan_R`.
   - `stratos_mech_fuelcell`: Forward 47 L FIA aluminum safety fuel cell with 12-bolt billet top inspection plate, red dry-break filler neck, dual retention straps, braided AN-8 fuel feed line, inline anodized red fuel filter, and billet fuel pressure regulator.
3. **Gearbox & Driveline (`03_Gearbox_Driveline`)**
   - `stratos_mech_transmission` & `stratos_mech_primary_drop`: Ribbed cast-aluminum 6-speed automatic case under left bank with deep finned orange billet oil pan (12 perimeter bolts), shift linkage, AN-8 cooler fittings, and vertical machined split-case primary drop-gear box with perimeter fasteners.
   - `stratos_mech_transfercase`: Production exterior representation of the frozen Phase 03 split-case 2WD/4WD transfer case with three bearing-carrier boss domes, 16-bolt collared perimeter flanges (5 upper + 5 lower + 6 output-end hex bolts), stepped lower saddle cradle, selectable orange billet dog-clutch housing & shift actuator, and companion flanges.
   - `stratos_mech_diff_F`, `stratos_mech_driveshaft_F` + **spinning `stratos_mech_driveshaft_F_spin` (`driveshaft_F`)**, `stratos_mech_driveshaft_R`, and `stratos_mech_halfshaft_FL/FR`: Front LSD housing with 8-bolt orange cover, tunnel carrier-bearing pillow block & spinning chromoly front prop shaft with 4-bolt U-joint yokes, articulating rear high-angle 40° CV slip driveshaft with convoluted neoprene boots & clamps, and 300M front CV halfshafts with 5-rib inner plunging & outer Rzeppa boots.
4. **Suspension, Travel Limits & Steering (`04_Suspension_TravelLimits`)**
   - `stratos_mech_lowerarm_FL/FR`, `stratos_mech_upperarm_FL/FR`, `stratos_mech_hub_FL/FR`: Boxed/tubular front double wishbones with double-shear shock tabs, billet uniball cups, hardened chrome bump-stop striker pads, and CNC billet knuckles.
   - `stratos_mech_coilover_FL/FR/RL/RR` & `stratos_mech_bypass_FL/FR/RL/RR`: Smooth-normal 3.0" dual-rate coilovers (orange main + dark steel helper coils, red crossover ring, piggyback nitrogen reservoir) and 3.5" **5-tube external red anodized bypass shocks** with billet clicker caps, with upper eyelets seated cleanly inside the welded shock-tower gussets.
   - `stratos_mech_airbump_FL/FR/RL/RR` & `stratos_mech_limitstrap_FL/FR/RL/RR`: Finned 2.5" orange nitrogen air-bump cans with pinch clamps, chrome shafts & Delrin strike pads, plus quad-wrap flat nylon webbing limit straps with steel eyelets and Grade-8 clevis bolts.
   - `stratos_mech_axle_R`, `stratos_mech_trailingarm_RL/RR`, `stratos_mech_upperlink_RL/RR`, `stratos_mech_rack_body`, `stratos_mech_tierod_FL/FR`, and `stratos_mech_swaybar_F/R`: Fabricated diamond-truss 10" rear live axle with finned 12-bolt orange diff cover, dimple-die boxed trailing arms, chromoly upper links, billet rear-steer rack with convoluted boots & intermediate steering shaft, 7075 hex tie rods, and splined orange front/rear torsion anti-roll bars.
5. **Brakes, Wheels & Spares (`05_Brakes_Wheels`)**
   - **Spinning vented rotors** (`stratos_mech_rotor_FL/FR/RL/RR`, `304 mm` F / `298 mm` R with anodized hat & 10 orange floating bobbins, bound to `wheel_*`) paired with **fixed 6-piston forged orange monobloc calipers** (`stratos_mech_caliper_FL/FR/RL/RR` with 3 hex bridge bolts & braided brake hoses, bound to `hub_FL/FR` and `axle_R`).
   - Upgraded smooth-normal 17×9 forged 6-spoke beadlock wheels (`24` perimeter beadlock bolts + `8` chrome lug nuts per wheel), sculpted low-profile knobby `39×13.5R17` Baja desert tires, and matching paired vertical rear spares (`stratos_mech_spares`).
6. **Exhaust (`06_Exhaust`)**
   - `stratos_mech_exhaust_headers` & `stratos_mech_exhaust_system`: Twin 4-into-1 swept tubular primary headers with 16 port flange bolts, 4-into-1 collectors, V-band clamps, O2 bungs, compact cylindrical race mufflers, titanium heat-wrapped center-channel tailpipes between the upright spares, billet dual-pin elastomeric hangers, and dual-wall recessed hollow chrome tips.
7. **Spaceframe, Underside Armor & Fasteners (`07_Frame_Underside_Fasteners`)**
   - `stratos_mech_frame`, `stratos_mech_underside_skids`, `stratos_mech_firewall_shield`, `stratos_mech_fasteners_chassis`: Smooth-normal chromoly tubular spaceframe with shock-tower gussets and orange front cross-braces, multi-piece 8 mm ribbed aluminum underside belly skid pan (`Z_min = 0.382 m >= 0.380 m` belly datum) with wear strips, oil/transfer service hatches, front diff bash plate, rocker/trailing-arm skid guards & 20 countersunk skid bolts, corrugated aluminum thermal firewall + carbon center tunnel shroud, and high-visibility chassis/suspension pivot fasteners.

## 3D Topology, UV & Clearance Verification (Blender 5.3.1)

| Metric | Measured | Gate | Status |
| :--- | :---: | :---: | :---: |
| Production meshes | `77` (`70` flex + `7` props) | `>= 55` | PASS |
| Editable source live modifiers | `10` (`BEVEL`) | `>= 10` | PASS |
| Total LOD0 triangles / vertices | `98,792` / `53,065` | `[30,000, 105,000]` | PASS |
| Non-manifold edges | **`0`** | `0` | PASS |
| Out-of-bounds UVs | **`0`** | `0` | PASS |
| Mean Smart-UV coverage | **`54.62%`** | `>= 25.0%` | PASS |
| Max L/R UV asymmetry (24 pairs) | **`0.0%`** | `<= 2.0%` | PASS |
| Non-mating mechanical & exterior overlaps (22 pairs) | **`0`** | `0` | PASS |
| Underside belly minimum Z | **`0.3820 m`** | `>= 0.380 m` | PASS |
| Exhaust-to-spares / rear-axle clearances | **`31.41 mm` / `442.21 mm`** | `>= 18 / 100 mm` | PASS |
| Swaybar clearances (F→coolant / R→V8 / R→spares) | **`84.58 / 449.83 / 106.65 mm`** | `> 20 / 100 / 20 mm` | PASS |
| Bowed upper A-arm to coilover / bypass (FL & FR) | **`31.86 mm` / `85.74 mm`** | `>= 10.0 mm` | PASS |
| Spinning fan to radiator clearance (L & R) | **`3.46 mm`** | `>= 2.0 mm` | PASS |
| Headers-to-frame & firewall-to-plumbing clearances | Headers `29.06 mm`, coolant `47.15 mm`, charge `26.10 mm`, fuel `> 10 mm` | `> 10.0 mm` | PASS |
| Caliper-to-wheel-barrel (FL/FR & RL/RR) | **`11.19 mm` / `13.74 mm`** | `>= 8.0 mm` | PASS |
| Caliper-to-rotor pad gap (FL/FR & RL/RR) | **`3.00 mm` / `3.00 mm`** | `>= 2.0 mm` | PASS |
| Cross-assembly exterior clearances | SC→roof `415.80 mm`, Charge→backlight `126.86 mm`, Charge→roof `113.66 mm`, Skids→`skidplate_F` `24.59 mm`, Rad→hood `36.84 mm`, FuelCell→hood `220.31 mm`, TowerBrace→hood `141.94 mm` | `>= 10–20 mm` | PASS |

## Live BeamNG.drive 0.41 Verification (Gridmap V2)

Verified live via native BeamNG MCP on `/levels/gridmap_v2/main.level.json` after hot-reloading all 18 PBR v1.5 materials (`mechanical.materials.json`):

- **Naked inspection (`mechanical_chassis.pc`)**: Loaded in **`4.25 ms`** (`0.170 s` GE load, `77 of 77` DAE meshes loaded), **`70` live flexbodies + `7` animated spinning props**, `449` live nodes, `2,820` beams, exact **`2,324.34 kg`** mass, **`0`** JBeam warnings, **`0`** flexbody/prop errors, **`0`** missing materials, **`0`** Lua errors, **`0`** instability events. Neutral rev check (`792.9 → 6,727.4 rpm`) confirmed live rotation of `rpmspin` (`183.45° → 246.30°`) and `radiatorFanSpin` (`82.94° → 92.94°`) with `0` damage / `0` broken beams.
- **Live visual prop-axis verification**: Initial live inspection caught Torque3D's prop basis `+90°` X convention (`idX × idY` axis mapping) on the 4 pulleys, front prop shaft, and dual fans; updating `baseRotation` (`{"x": -90}` for pulleys, `{"x": -89.44, "y": 0, "z": 2.35}` for the axis-aligned front prop shaft, and `{"x": 0}` for radiator fans) aligned all 7 spinning props concentrically inside their shrouds, belt loop, and driveline tunnel, verified visually in [ingame_mech_engine_pulleys.png](../renders/mechanical/ingame_mech_engine_pulleys.png), [ingame_mech_cooling_fans.png](../renders/mechanical/ingame_mech_cooling_fans.png), [ingame_mech_driveline_tunnel.png](../renders/mechanical/ingame_mech_driveline_tunnel.png), and [ingame_mech_chassis_front3q.png](../renders/mechanical/ingame_mech_chassis_front3q.png).
- **Complete clothed preview (`mechanical_preview.pc`)**: Loaded in **`5.54 ms`** (`0.231 s` GE load) with **`137` live flexbodies** (`70` mechanical + `67` Phase 07 exterior) + **`7` animated props** (`144` live visual elements), `449` nodes, `2,820` beams, **`2,324.34 kg`** mass, `0` warnings/errors/instability. Live 4WD acceleration test to **`119.71 km/h`** (`6,688.5 rpm`, 2nd gear) verified live rotation of `rpmspin` (`259.92° → 28.05°`), `driveshaft_F` (`357.92° → 178.96°`), `driveshaft_R` (`11.26° → 123.61°`), and `radiatorFanSpin` (`129.33° → 225.58°`) with `0` broken beams and `0` instability.
- **Backward compatibility (`exterior_preview.pc`)**: Spawned in **`4.36 ms`** with `0` JBeam warnings, `0` flexbody errors, and `0` instability events.

## Visual Inspection Plates (12 Blender Cycles + 6 Live BeamNG 1080p)

- Overall & orthographics: [hero_3q_front.png](../renders/mechanical/hero_3q_front.png), [hero_3q_rear.png](../renders/mechanical/hero_3q_rear.png), [side_ortho.png](../renders/mechanical/side_ortho.png), [top_ortho.png](../renders/mechanical/top_ortho.png), [underside_ortho.png](../renders/mechanical/underside_ortho.png), [underside_3q_driveline.png](../renders/mechanical/underside_3q_driveline.png)
- Subsystem close-ups & cutaway: [detail_engine_charge.png](../renders/mechanical/detail_engine_charge.png), [detail_cooling_front.png](../renders/mechanical/detail_cooling_front.png), [detail_front_susp_brakes.png](../renders/mechanical/detail_front_susp_brakes.png), [detail_rear_axle_exhaust.png](../renders/mechanical/detail_rear_axle_exhaust.png), [detail_transfer_gearbox.png](../renders/mechanical/detail_transfer_gearbox.png), [raking_mechanical_clothed.png](../renders/mechanical/raking_mechanical_clothed.png)
- Live BeamNG.drive 0.41 Gridmap V2 captures: [ingame_mech_chassis_front3q.png](../renders/mechanical/ingame_mech_chassis_front3q.png), [ingame_mech_engine_pulleys.png](../renders/mechanical/ingame_mech_engine_pulleys.png), [ingame_mech_cooling_fans.png](../renders/mechanical/ingame_mech_cooling_fans.png), [ingame_mech_driveline_tunnel.png](../renders/mechanical/ingame_mech_driveline_tunnel.png), [ingame_mech_underside_rear.png](../renders/mechanical/ingame_mech_underside_rear.png), [ingame_mech_clothed_preview.png](../renders/mechanical/ingame_mech_clothed_preview.png)
