# Phase 10 · Stratos deformable body physics

The [body physics configuration](../mod/vehicles/stratos/body_physics.pc) replaces the Phase 05–09 static `stratos_ballast_body_mech` (`485.00 kg`) and rigid frame-bound exterior shell with ten independently deformable, detachable panel assemblies (`183` body nodes, `936` beams, `152` collision/aero triangles, exact `485.00 kg` mass conservation) and six independently breakable laminated safety glass panes. Earlier configurations (`rolling_chassis`, `driveable_prototype`, `exterior_preview`, `mechanical_chassis`, `mechanical_preview`, `interior_preview`, `interior_cutaway`) and all frozen Phase 01–09 parent assets remain untouched.

![Intact Stratos with live deformable body physics](../renders/body/ingame_intact_3q.png)

## Damage-split meshes and Blender verification

Running [body_parts.py](../scripts/blender/body_parts.py) against frozen [STRATOS_EXTERIOR.blend](../blender/production/STRATOS_EXTERIOR.blend) (`is_dirty: false`) extracts **22 watertight smooth-normal meshes** (`4,198` vertices, `8,160` triangles, `0` non-manifold edges, `0` out-of-bounds UVs, `0` collapsed serialized UV triangles, `0` name collisions across all six `.dae` libraries) saved to [STRATOS_BODY.blend](../blender/production/STRATOS_BODY.blend) and exported in `Z_UP` Collada 1.4.1 to [stratos_body.dae](../mod/vehicles/stratos/stratos_body.dae):

- **Rear bar / cage split:** `stratos_bumper_R` splits into frame-mounted `stratos_bp_rack` (tubular spare carrier cage) and detachable `stratos_bp_rearbar`, so a rear impact drops the bumper bar while leaving the cage and twin vertical spares bolted to the spaceframe.
- **Fender vent / quarter scoop split:** `stratos_side_intake_L/R` split into `stratos_bp_vent_L/R` (bound to front fenders) and `stratos_bp_scoop_L/R` (bound to rear quarters).
- **B-pillar belt & weatherstrip split:** `stratos_belt_reveal_L/R` and `stratos_glass_seals` split cleanly at the B-pillar using geometric component classification (`7` connected components verified) into `stratos_bp_moving_belt_L/R` + `stratos_bp_moving_seal_L/R` (traveling with the doors) and `stratos_bp_fixed_belt_L/R` + `stratos_bp_fixed_seal_L/R` (remaining on the cab), eliminating floating strips across empty door openings when a door detaches or is removed. The single-piece centered backlight surround (`32` verts) is intentionally assigned to `stratos_bp_fixed_seal_L` only (`134` verts vs `102` on `R`) so it is not duplicated.
- **Continuous-UV breakable glazing:** All six panes (`stratos_bp_windshield`, `stratos_bp_backlight`, `stratos_bp_doorglass_L/R`, `stratos_bp_quarterglass_L/R`) receive continuous planar/curved UVs for branching spiderweb fracture artwork (`stratos_fracture.png` + `stratos_fracture_mask.png`, `stratos_bp_fracture` material in [body.materials.json](../mod/vehicles/stratos/body.materials.json), with all secondary crack branches terminated within their parent ray).
- **Phase 07 exterior polish closure:** Added recessed `stratos_bp_returns_L/R` carbon backing returns tucked cleanly behind the lower headlamp pocket lip and front eyebrow-tip/fascia corner seam without protruding onto the curved orange cheek (verified up close in [ingame_headlamp_returns.png](../renders/body/ingame_headlamp_returns.png)).

![Blender raking overlay of panel collision triangles over exterior shell](../renders/body/raking_overlay.png)

[body_views.py](../scripts/blender/body_views.py) rendered six diagnostic views ([front](../renders/body/front.png), [rear](../renders/body/rear.png), [plan](../renders/body/plan.png), [side](../renders/body/side.png), [nose](../renders/body/nose.png), [tail](../renders/body/tail.png)) plus the raking overlay above and measured every outer skin + mirror contact node against the production exterior meshes in [body_fit.json](../tests/validation/body_fit.json) (`max <= 42.16 mm`, `< 1.0 mm` bilateral L/R asymmetry across fenders, quarters, and doors; minimum body-collision-node to spaceframe-node clearance `>= 80.0 mm`).

## Deformable panel architecture & mass ledger

[generate_body.py](../scripts/automation/generate_body.py) builds `stratos_body` (`200.00 kg` interior/spare payload ballast + frame-mounted rack, hinges, strikers, rockers, front skidplate) plus **10 modular `slots2` deformable panels** totaling exact **`485.00 kg`** (vehicle-level CG shift vs `stratos_ballast_body_mech`: `dX = 0.0 mm`, `dY = -9.1 mm`, `dZ = +7.9 mm`):

| Slot / Part | Nodes | Beams | Tris | Mass (kg) | Max skin fit (mm) | Detachable mounts / glazing |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `stratos_body` | 4 | 22 | 0 | 200.00 | — | Frame payload, `bp_rack`, hinges, strikers, rockers, skid |
| `stratos_bp_hood` | 14 | 70 | 12 | 24.00 | 32.90 | Front pins (`6.5 kN`), L/R rear hinges (`14.5 kN`) |
| `stratos_bp_barF` | 10 | 51 | 6 | 44.00 | 5.11 | L/R chassis mounts (`19.5 kN`), active spine collision |
| `stratos_bp_barR` | 10 | 51 | 6 | 27.00 | 15.23 | L/R chassis mounts (`19.5 kN`), active spine collision |
| `stratos_bp_fenderL/R` (each) | 18 | 89 | 16 | 19.50 | 36.39 | Nose (`7.9 kN`), tower (`9.1 kN`), cowl (`8.4 kN`) |
| `stratos_bp_bedL/R` (each) | 24 | 125 | 24 | 31.50 | 40.39 | Pillar, shock tower, tail mounts (`9.2 kN`; stiffened `13.5 kN` composite skin) |
| `stratos_bp_doorL/R` (each) | 16 | 79 | 12 | 25.00 | 42.16 | Upper/lower hinges (`10.9 kN`), latch (`7.8 kN`), `doorglass`, door card, mirror |
| `stratos_bp_cab` | 29 | 156 | 24 | 38.00 | 41.17 | Cage mounts (`45.0 kN`), windshield, backlight, L/R quarterglass |
| **Total** | **183** | **936** | **152** | **485.00** | **42.16** | **27 `breakGroup`s, 6 independent glass `deformGroup`s** |

## Gridmap V2 verification · 29 December 2026

BeamNG.drive `0.41.0.0.332972` Direct3D11, native MCP, `/levels/gridmap_v2/main.level.json`, real-time physics. Full telemetry and hashes are recorded in [body_live.json](../tests/validation/body_live.json) and audited by [body_audit.py](../scripts/automation/body_audit.py). **Zero vehicle errors and zero physics instability events across every run.**

| Scenario / Config | Load (ms) | Nodes | Beams | Flexbodies | Mass (kg) | Broken | Deformed | Damage | Instability |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `body_physics` static settle | 6.17 | 618 | 3,688 | 174 | 2,324.37 | 0 | 0 | 0.00 | 0 |
| `body_physics` 87.8 km/h drive + brake | — | 618 | 3,688 | 174 | 2,324.37 | 0 | 0 | 0.00 | 0 |
| Side impact (`pickup` @ 50.0 km/h) | — | 618 | 3,688 | 174 | 2,324.37 | 24 | 8 | 348.75 | 0 |
| Rear wall impact (`wall` @ 55.0 km/h) | — | 618 | 3,688 | 174 | 2,324.37 | 100 | 62 | 2,895.38 | 0 |
| Frontal wall (`body_physics` @ 50.0 km/h) | — | 618 | 3,688 | 174 | 2,324.37 | 84 | 72 | 3,576.57 | 0 |
| Frontal benchmark (`racetruck` `tt2_spec` @ 50.0 km/h) | 18.62 | 1,093 | 6,003 | 191 | 2,793.20 | 7 | 81 | 1,381.56 | 0 |
| Modular stripped (5 panels removed) | 6.85 | 552 | 3,358 | 152 | 2,179.36 | 0 | 0 | 0.00 | 0 |
| `interior_preview` backward compat | 4.56 | 449 | 2,820 | 164 | 2,324.36 | 0 | 0 | 0.00 | 0 |

### Key live findings & visual inspections

- **Deformable-door wing mirrors preserved:** Moving both wing mirror housings, glass, and dynamic mirror definitions onto `stratos_bp_doorL/R` preserved exact driver-camera (`55°` FOV) visibility of a D-Series pickup `8.0 m` rear and `±3.5 m` lateral on both sides ([ingame_door_mirrors.png](../renders/body/ingame_door_mirrors.png)).
- **Clean door detachment (`50.0 km/h` D-Series side impact):** All three left door mount groups (`bp_doorL_upper`, `bp_doorL_lower`, `bp_doorL_latch`) released cleanly, carrying the door skin, glass, mirror, door card, moving belt trim, and moving weatherstrip onto the concrete (`min_z = 99.89 m`, `centroid_z = 100.06 m` on `100.00 m` apron) while leaving the fixed A-pillar hinges, B-pillar striker, fixed trim, and two-seat cockpit cleanly exposed with zero floating strips ([before](../renders/body/ingame_side_before.png), [after](../renders/body/ingame_side_detached_door.png)).
- **Rear bar vs spare rack separation (`55.0 km/h` rear barrier):** `stratos_bp_rearbar` (`bp_barR_l/r`, resting cleanly on the concrete at `z = 100.08 m`) and both stiffened composite rear quarters (retaining their fiberglass contour and nested `bp_scoop_L/R` intakes with zero poke-through) detached cleanly while `stratos_bp_rack` and the paired 39" vertical spares remained bolted to the tubular frame and left door glass fractured ([ingame_rear_impact.png](../renders/body/ingame_rear_impact.png)).
- **Frontal barrier benchmark (`50.0 km/h`, Stratos vs official SP Dunekicker TT2):** Under identical `50.0 km/h` barrier impact from `(-122, -172)`, Stratos shed its front recovery bar, front fenders, hood pins, and left door while **retaining both rear hood hinges (`14.5 kN`)** and exposing the front radiator and long-travel shock towers with zero mesh spikes or explosions; official `racetruck` `tt2_spec` (one-piece trophy front clip, `2,793.20 kg`) popped `hood_FL` and deformed `81` beams ([ingame_frontal_benchmark.png](../renders/body/ingame_frontal_benchmark.png)).
- **All 6 independent breakable glass panes:** Verified live `deformGroup` fracture triggers on `windshield` (`0.0027`), `backlight` (`0.0065`), `doorglass_L` (`0.0033`), `doorglass_R` (`0.0049`), `quarterglass_L` (`0.0060`), and `quarterglass_R` (`0.0060`). Exterior ([ingame_windshield_fracture.png](../renders/body/ingame_windshield_fracture.png)) and driver POV ([ingame_driver_pov_fracture.png](../renders/body/ingame_driver_pov_fracture.png)) confirm clear spiderweb fracture lines with full cockpit and horizon readability.
- **Modular part stripping & backward compatibility:** Removing `stratos_bp_doorL/R`, `stratos_bp_hood`, and `stratos_bp_barF/R` via `setPartsTreeConfig` reduced live mass by exact `-145.01 kg` (`2,324.37 -> 2,179.36 kg`), dropped mirror count `3 -> 1`, and loaded cleanly with `0` errors ([ingame_modular_stripped.png](../renders/body/ingame_modular_stripped.png)). `interior_preview` reloaded cleanly (`4.56 ms`, `0` errors).

![50 km/h frontal barrier benchmark: Stratos vs official SP Dunekicker TT2](../renders/body/ingame_frontal_benchmark.png)

## Reproduction

```powershell
blender-launcher.exe -b "$PWD/blender/production/STRATOS_EXTERIOR.blend" --factory-startup --python-exit-code 1 -P "$PWD/scripts/blender/body_parts.py"
py scripts/automation/generate_body.py --deploy
blender-launcher.exe -b "$PWD/blender/production/STRATOS_EXTERIOR.blend" --factory-startup --python-exit-code 1 -P "$PWD/scripts/blender/body_views.py"
py scripts/automation/body_audit.py --write
py -m unittest tests/test_body.py -v
py scripts/automation/evidence.py
```

Phase 11 advances to production PBR texture/wear maps and daylight/night material verification (including night-lighting review of glass fracture glare). Multi-speed crash/rollover/drop deformation tuning (including finer hood leading-edge creasing and detached-panel ground rest margins) continues in Phase 14.
