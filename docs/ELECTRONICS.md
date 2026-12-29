# Phase 12 · Stratos Production Electronics, Lighting, Live HTML5 Displays & DSE

Phase 12 delivers the complete **BeamNG.drive 0.41 electronics suite** for the 2026 Stratos Prerunner via the additive `stratos_electronics_pack` (`stratos_mod` slot) paired with ABS-enabled front/rear brakes (`stratos_brake_F_elec`, `stratos_brake_R_elec`) in [electronics_baja.pc](../mod/vehicles/stratos/electronics_baja.pc) (Factory PBR) and [electronics_wear.pc](../mod/vehicles/stratos/electronics_wear.pc) (Baja Desert Weathered PBR). All frozen Phase 01–11 parent `.blend` files, `.dae` libraries, `*.materials.json` files, dimensions, hardpoints, rear-mid V8 + gearbox packaging, and earlier configurations (`materials_factory`, `materials_wear`, `body_physics`, `interior_preview`, `mechanical_preview`, `exterior_preview`, `driveable_prototype`, `rolling_chassis`) remain byte-for-byte untouched.

![Night High Beams, 24-LED Roof Lightbar & Independent Right Indicator in BeamNG.drive 0.41](../renders/electronics/ingame_night_highbeam_lightbar.png)

## Additive Blender 5.3.1 Electronics Assets & Clearances

[electronics.py](../scripts/blender/electronics.py) builds [STRATOS_ELECTRONICS_SOURCE.blend](../blender/master/STRATOS_ELECTRONICS_SOURCE.blend) (editable non-destructive source with live `BEVEL` modifiers), [STRATOS_ELECTRONICS.blend](../blender/production/STRATOS_ELECTRONICS.blend), smooth-normal Collada 1.4.1 export [stratos_electronics.dae](../mod/vehicles/stratos/stratos_electronics.dae) (`Z_UP`, `-1.60 m` BeamNG longitudinal shift), [electronics_mesh.json](../tests/validation/electronics_mesh.json), and 6 Cycles studio & UV verification plates under [renders/electronics/](../renders/electronics/studio_night_lights_front3q.png):

- **`29` watertight meshes (`4,528` triangles, `0` non-manifold edges, `0` OOB UVs, `0` collapsed UVs, `0` prior-DAE name collisions):**
  - `19` per-circuit exterior LED optics bound directly to Phase 10 deformable panels (`stratos_bp_fenderL/R`, `stratos_bp_doorL/R`, `stratos_bp_bedL/R`, `stratos_bp_cab`) proud `+1.5–2.5 mm` of the silenced static Phase 07 backing inside the polycarbonate lenses: L/R signature white DRL blades, outer twin matrix low-beam projectors, inner high-beam boosters, front wrap-around + lower-brow amber turn signals, deformable-door wing-mirror amber repeaters, rear ruby C-guide running/brake lamps, dedicated horizontal amber rear turn bars, white LED reverse optics, 24-LED forward roof lightbar, center 12-LED roof ruby CHMSL, and outer 6+6 roof Baja amber dust chase pods.
  - `2` exact-fit upright `[0,1] × [0,1]` UV live HTML5 display planes (`stratos_elec_screen_cluster`, `stratos_elec_screen_nav`, `1.67 / 1.69 mm` proud of `stratos_int_dash_displays`, verified in [studio_uv_screens_check.png](../renders/electronics/studio_uv_screens_check.png)), `1` 7-channel progressive RPM shift-light strip (`stratos_elec_shift_bar`), and `1` 7-channel center-dash switch status LED & start-button halo kit (`stratos_elec_switch_leds` aligned flush to the angled `-10° X / +6° Z` switch pod).
  - `6` local-pivot animated cockpit switch & steering-column stalk `props` (`stratos_elec_stalk_signal`, `stratos_elec_stalk_aux`, `stratos_elec_knob_lights`, `stratos_elec_knob_drivemode`, `stratos_elec_switch_lightbar`, `stratos_elec_button_hazard`) with **`0` BVH overlaps** across all 9 audited cockpit pairs (`48.10 / 45.86 mm` steering wheel clearance, `53.24 mm` gauge-pod clearance, `2.00 mm` dash dial clearance, `1.27 / 1.28 mm` console waterfall clearance).

## Functional Lighting, Indicators, Crash Outage & Horn

[generate_electronics.py](../scripts/automation/generate_electronics.py) deterministically authors `61` additive PBR v1.5 materials ([electronics.materials.json](../mod/vehicles/stratos/electronics.materials.json), `0` key collisions, `0` missing textures) and `9` modular JBeam parts ([stratos_electronics.jbeam](../mod/vehicles/stratos/stratos_electronics.jbeam)) featuring **`36` `glowMap` circuits**, **`21` dynamic `SPOTLIGHT` emitters**, `6` lightweight (`100 N/m`) crash-breakage `deformGroup` sensor beams (`stratos_hl_L/R_break`, `stratos_tl_L/R_break`, `stratos_lightbar_F/R_break`), official heavy off-road dual-tone horn (`soundscape_horn_126` -> `event:>Vehicle>Electrics>Horns>horn_26`), and full cabin `soundscape` (indicator relay click/clack, light switch clicks, handbrake lock/unlock).

- **Independent lighting states verified live at post-sunset twilight (`time = 0.27`, `-5.6°` sun) and daylight (`time = 0.12`):**
  - DRL only ([ingame_night_drl_only.png](../renders/electronics/ingame_night_drl_only.png), [ingame_day_baja_drl.png](../renders/electronics/ingame_day_baja_drl.png)): signature white angular blades only, zero backing bleed.
  - Low Beam + Left Turn Signal ([ingame_night_lowbeam_leftsig.png](../renders/electronics/ingame_night_lowbeam_leftsig.png)): outer twin matrix projectors + US cutoff beam + left front amber & deformable left wing-mirror repeater illuminated while right side stays off.
  - High Beam + 24-LED Roof Lightbar + Right Turn Signal ([ingame_night_highbeam_lightbar.png](../renders/electronics/ingame_night_highbeam_lightbar.png)): inner high-beam boosters + 150,000 cd paired roof lightbar (`280 m` desert throw) + right front amber signal while left stays off.
  - Rear Brake + CHMSL + Reverse + Hazards + Baja Chase ([ingame_night_rear_brake_rev_haz.png](../renders/electronics/ingame_night_rear_brake_rev_haz.png)): intense crimson C-guides + center 12-LED roof CHMSL (`brakelights = 1`), white LED reverse lamps (`gear = "R"`), dedicated amber rear indicators (`hazard_enabled = 1`), and outer amber roof chase pods with zero cockpit rollcage light spill.
  - Crash Light Breakage ([ingame_night_crash_hl_break.png](../renders/electronics/ingame_night_crash_hl_break.png)): physically breaking the `stratos_hl_L_break` sensor beam (`1` broken beam) cleanly extinguishes all left headlamp optics & spotlights while the right headlamp and roof lightbar remain lit.

## Live HTML5 Digital Instruments, Shift Bar & Animated Switches

Driven by [stratosElectronics.lua](../mod/vehicles/stratos/lua/controller/stratosElectronics.lua) and dual `gauges/genericGauges` instances (`gauge` @ 60 FPS, `navGauge` @ 30 FPS) with zero external JS dependencies:

![Live 12.3-inch HTML5 Digital Cluster & 7-LED Shift Bar at 6,755 RPM / 11.8 PSI Boost](../renders/electronics/ingame_cockpit_baja_rev_shift.png)

- **Driver 12.3" Telemetry Cluster ([gauges_screen.html](../mod/vehicles/stratos/ui/gauges_screen.html), `1024 × 352`, `@stratos_gauges_screen`, `360 nits`):** Live 35-segment RPM bar, big digital speed & gear readout, live Roots supercharger PSI bar (`11.8–13.5 PSI` verified on rev), coolant temp & FIA fuel cell bars, dynamic color-coded Drive Mode & `4WD LOCKED / 2WD RWD` pills, live telltales (`◀/▶`, `ABS`, `TCS`, `ESC`, `PARK`, `LOW`, `HIGH`, `L-BAR`, `HAZARD`, `CHECK ENG`, `HORN`), odometer, and dark `IGNITION OFF` standby screen ([ingame_cockpit_ignition_off.png](../renders/electronics/ingame_cockpit_ignition_off.png)). Paired with the live **7-LED progressive RPM shift-light strip** (3 green → 2 amber → 2 red + 12 Hz redline strobe above `6,550 rpm`) and backlit analog tachometer dial.
- **Co-Driver Baja 1000 Rally GPS & Systems Display ([nav_screen.html](../mod/vehicles/stratos/ui/nav_screen.html), `1024 × 472`, `@stratos_nav_screen`, `320 nits`) + Center Switch Bank ([ingame_cockpit_nav_switches.png](../renders/electronics/ingame_cockpit_nav_switches.png)):** Live scrolling vector compass & breadcrumb trail, real-time pitch/roll artificial-horizon inclinometer, G-force friction circle, and drivetrain/DSE/lighting status pills, verified alongside all 6 backlit center toggle status LEDs (`IGN`, `LIGHTS`, `L-BAR`, `HAZARD`, `4WD`, `ESC`), glowing start-button halo ring, knurled rotary headlight & drive-mode dials, console waterfall lightbar rocker & flashing red hazard push-button, and dual steering-column stalks.

## Live BeamNG.drive 0.41 ABS, TCS, ESC & Selectable Drive Modes

Verified live on `/levels/gridmap_v2/main.level.json` (`Direct3D11`, native MCP) via [phase12_dyn_runner.lua](../scripts/beamng/phase12_dyn_runner.lua) with **`0` vehicle/Lua/material errors, `0` missing textures, and `0` physics instability events**. Full telemetry traces and SHA-256 capture hashes are archived in [electronics_live.json](../tests/validation/electronics_live.json) and [electronics_dyn_traces.json](../tests/validation/electronics_dyn_traces.json):

![4-Panel Live BeamNG.drive 0.41 ABS, TCS, ESC & Drive-Mode Telemetry Summary](../renders/electronics/telemetry_summary.png)

| Dynamic / System Test | Config / Mode | Key Live BeamNG.drive 0.41 Result | Structural Integrity |
| --- | --- | --- | --- |
| Spawn & idle baseline | `electronics_baja` (`baja`, `4wd`) | `5.72 ms` load, `618` nodes, `3,694` beams, `197` flexbodies, `41` props, `3` mirrors, `2,324.34 kg`, CMU `normal`, `hasABS/TCS/ESC = true` | `0` broken / `0.0` dmg |
| **4-Wheel ABS ON** (95 → 0 km/h + 0.18 steer) | `realistic` 100 Hz ABS (`0.16 F / 0.18 R`) | **`70` active ABS frames**, `64.56 m` / `4.90 s`, `+99.0°` steer-under-braking authority, `32.6%` locked frames (`0` lock above 50 km/h) | `0` broken / `0.0` dmg |
| **4-Wheel ABS OFF** (control baseline) | `wheels.setABSBehavior("off")` | **`0` ABS frames**, immediate wheel lockup (`slip = -0.957`), **`62.0%`** locked brake frames (nearly 2× `ABS ON`), `19` ESC frames | `0` broken / `0.0` dmg |
| **TCS + ESC ON** (2WD RWD WOT + slalom) | `STREET` (`tcs 0.12`, `esc 0.40`) | **`190` TCS frames** (`7` TC brake), **`86` ESC frames** (`45` YC brake), peak slip `3.97`, peak yaw rate **`1.12 rad/s`** | `0` broken / `0.0` dmg |
| **TCS + ESC OFF** (control baseline) | `ALL OFF` (`2wd`) | **`0` TCS / `0` ESC frames**, peak slip **`13.84`** (`-71.3%` cut with TCS), peak yaw **`2.33 rad/s`** (`-51.8%` cut with ESC) | `0` broken / `0.0` dmg |
| **5 Drive Modes + 2WD/4WD Transfer Case** | `baja / street / sport / crawl / off` | All 5 modes cycle cleanly (`S/D/S/M1/S`, dial `0.00→1.00`, live cluster banner `#FF6B1A/#2997FF/#FFCC00/#34C759/#999999`, [STREET+2WD](../renders/electronics/ingame_cockpit_street_2wd.png)); `transfercase_F` toggles `connected <-> disconnected` | `0` broken / `0.0` dmg |
| Baja Wear + Electronics | `electronics_wear` | `9.90 ms` load, Phase 11 Baja patina + full Phase 12 electronics ([wear](../renders/electronics/ingame_day_electronics_wear.png)) | `0` broken / `0.0` dmg |
| Phase 11 Backward Compatibility | `materials_factory` | `7.29 ms` load, exact `618` nodes / `3,688` beams / `174` flexbodies / `14` props | `0` broken / `0.0` dmg |

## Reproduction

```powershell
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/electronics.py"
py scripts/automation/generate_electronics.py --deploy
py scripts/automation/electronics_plots.py
py scripts/automation/electronics_audit.py --write
py -m unittest tests/test_electronics.py -v
py scripts/automation/evidence.py
```

Phase 13 advances to powertrain and sound calibration across load, boost, coast, and damage.
