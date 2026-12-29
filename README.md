# Stratos Prerunner

Phase 12 is complete. Select `electronics_baja` (or `electronics_wear` for the Baja desert-weathered finish) in BeamNG.drive for the complete deformable two-seat Stratos with functional multi-circuit LED lighting (day/night-dimming DRLs & 150,000 cd roof lightbar), dual-tone horn & cabin soundscape, unobstructed live HTML5 cockpit cluster & Baja GPS/inclinometer displays, animated switches, speed-matched 4-wheel ABS, TCS/ESC, and 5 selectable prerunner drive modes + 2WD/4WD. [Electronics & DSE verification](docs/ELECTRONICS.md) · [Materials](docs/MATERIALS.md) · [Body physics](docs/BODY.md) · [Cockpit](docs/INTERIOR.md) · [Roadmap](ROADMAP.md) · [Known issues](docs/KNOWN_ISSUES.md)

## Reproduce Phase 12 electronics, live displays & lighting

Use Python 3 (Matplotlib + Pillow) and Blender 5.3.1 on Windows. Editable electronics source lives in `blender/master/STRATOS_ELECTRONICS_SOURCE.blend`; baked production meshes live in `blender/production/STRATOS_ELECTRONICS.blend` and `mod/vehicles/stratos/stratos_electronics.dae`. Preserve any hand edits before overwriting generated files.

```powershell
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/electronics.py"
py scripts/automation/generate_electronics.py --deploy
py scripts/automation/electronics_plots.py
py scripts/automation/electronics_audit.py --write
py -m unittest tests/test_electronics.py -v
py scripts/automation/evidence.py
```

## Reproduce Phase 11 PBR materials & UV audit

Use Python 3 (NumPy + Pillow) and Blender 5.3.1 on Windows. Editable texture masters live in `textures/source/`; baked game-ready PBR maps live in `textures/production/` and `mod/vehicles/stratos/textures/`. Preserve any hand edits before overwriting generated files.

```powershell
py scripts/automation/generate_materials.py --deploy
py scripts/automation/materials_uv_audit.py
py scripts/automation/materials_swatches.py
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/materials_views.py"
py scripts/automation/materials_audit.py --write
py -m unittest tests/test_materials.py -v
py scripts/automation/evidence.py
```

## Reproduce Phase 10 deformable body physics

Use Blender 5.3.1 and Python with Pillow on Windows. All 22 damage-split meshes are derived non-destructively from frozen `STRATOS_EXTERIOR.blend`, saved to `blender/production/STRATOS_BODY.blend`, and exported to `mod/vehicles/stratos/stratos_body.dae`. Preserve any hand edits before overwriting generated files.

```powershell
blender-launcher.exe -b "$PWD/blender/production/STRATOS_EXTERIOR.blend" --factory-startup --python-exit-code 1 -P "$PWD/scripts/blender/body_parts.py"
py scripts/automation/generate_body.py --deploy
blender-launcher.exe -b "$PWD/blender/production/STRATOS_EXTERIOR.blend" --factory-startup --python-exit-code 1 -P "$PWD/scripts/blender/body_views.py"
py scripts/automation/body_audit.py --write
py -m unittest tests/test_body.py -v
py scripts/automation/evidence.py
```

## Reproduce the cockpit (Phase 09)

Use Blender 5.3.1 and Python with Pillow on Windows. The registered Blender MCP add-on was offline and its CLI could not resolve `blender`, so these runs used the installed launcher. Use `--stage` after the builder's `--` to inspect isolated Blender output first. Preserve any hand edits before overwriting generated files. The deployed destination is restricted to the Stratos unpacked user mod.

```powershell
py scripts/automation/interior_graphics.py
blender-launcher.exe -b --factory-startup -t 5 --python-exit-code 1 -P "$PWD/scripts/blender/interior.py" -- --render
Get-Content builds/interior/run.log
blender-launcher.exe -b --factory-startup -t 2 --python-exit-code 1 -P "$PWD/scripts/blender/check_interior.py"
py scripts/automation/interior_overlay.py
py scripts/automation/generate_interior_mod.py --deploy
```

For an existing checkout, run `py scripts/automation/interior_audit.py`, `py -m unittest tests/test_interior.py` and `py scripts/automation/evidence.py`. After changes, repeat the [live checks](docs/INTERIOR.md), refresh the captures and `interior_live.json`, then run `py scripts/automation/interior_audit.py --write` and update the evidence manifest. The audit never launches the simulator.

## Phase 08 Exit · Production Mechanical Geometry (Blender 5.3.1 + BeamNG.drive 0.41)

Start with the [mechanical verification record](docs/MECHANICAL.md), [mechanical spec](engineering/mechanical/mechanical_spec.json), [3D mesh/clearance report](tests/validation/mechanical_mesh.json), and [Phase 08 audit report](tests/validation/mechanical.json).

Rebuild the editable source (`STRATOS_MECHANICAL_SOURCE.blend`), baked production assembly (`STRATOS_MECHANICAL.blend`), smooth-normal `stratos_mechanical.dae`, 12 studio/detail/underside/cutaway renders, additive Phase 08 BeamNG mod files, deployment to `mods/unpacked/stratos/vehicles/stratos`, and Phase 08 audit & unit tests:

~~~powershell
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/mechanical.py" -- --render
Get-Content builds/mechanical/run.log
py scripts/automation/generate_mechanical_mod.py --deploy
py scripts/automation/mechanical_audit.py --write
py -m unittest tests/test_mechanical.py tests/test_exterior.py tests/test_driveable_prototype.py tests/test_rolling_chassis.py -v
~~~

## Phase 07 Exit · Production Exterior (Blender 5.3.1 + BeamNG.drive 0.41)

Start with the [exterior verification record](docs/EXTERIOR.md), [exterior spec](engineering/exterior/exterior_spec.json), [3D mesh/gap/clearance report](tests/validation/exterior_mesh.json), [Phase 07 audit report](tests/validation/exterior.json), and [calibrated 4-view overlay](renders/exterior/overlay_4view.png).

Rebuild the editable source (`STRATOS_EXTERIOR_SOURCE.blend`), baked production assembly (`STRATOS_EXTERIOR.blend`), smooth-normal `stratos_exterior.dae`, 10 studio/grazing/zebra/detail renders, calibrated 4-view overlay, additive BeamNG visual preview files, deployment to `mods/unpacked/stratos/vehicles/stratos`, and Phase 07 audit & unit tests:

~~~powershell
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/exterior.py" -- --render
Get-Content builds/exterior/run.log
py scripts/automation/exterior_overlay.py
py scripts/automation/generate_exterior_preview.py --deploy
py scripts/automation/exterior_audit.py --write
py -m unittest tests/test_exterior.py tests/test_driveable_prototype.py tests/test_rolling_chassis.py -v
~~~

## Phase 06 Exit · Driveable Prototype (BeamNG.drive 0.41)

Start with the [driveable prototype record](docs/DRIVEABLE_PROTOTYPE.md), [powertrain spec](engineering/powertrain/driveable_prototype.json), [live BeamNG validation report](tests/validation/driveable_prototype.json), and [4-panel telemetry chart](renders/driveable_prototype/telemetry_summary.png).

Regenerate the unified Phase 05+06 mod, build the 12-mesh powertrain Collada `.dae` + 6 Blender renders, deploy to BeamNG's unpacked mod folder (`mods/unpacked/stratos/vehicles/stratos`), and run the Phase 06 audit & unit tests:

~~~powershell
py scripts/automation/generate_driveable_prototype.py
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/driveable_prototype_dae.py" -- --render
py scripts/automation/generate_driveable_prototype.py --deploy
py scripts/automation/driveable_prototype_audit.py --write
py -m unittest tests/test_rolling_chassis.py tests/test_driveable_prototype.py -v
~~~

## Phase 05 Exit · Rolling Chassis (BeamNG.drive 0.41)

Start with the [rolling chassis record](docs/ROLLING_CHASSIS.md), [rolling chassis spec](engineering/chassis/rolling_chassis.json), [live BeamNG validation report](tests/validation/rolling_chassis.json), and [4-panel telemetry chart](renders/rolling_chassis/telemetry_summary.png).

Regenerate the unified mod (which preserves `rolling_chassis.pc` alongside `driveable_prototype.pc`), build the rolling-chassis Collada `.dae` + 6 Blender renders, deploy to BeamNG's unpacked mod folder (`mods/unpacked/stratos/vehicles/stratos`), and run the Phase 05 audit & unit tests:

~~~powershell
py scripts/automation/generate_driveable_prototype.py
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/rolling_chassis_dae.py" -- --render
py scripts/automation/generate_driveable_prototype.py --deploy
py scripts/automation/rolling_chassis_audit.py --write
py -m unittest tests/test_rolling_chassis.py -v
~~~

## Phase 04 Exit · Kinematics, Articulation & Travel Limits

Start with the [kinematics engineering record](docs/KINEMATICS.md), [kinematics spec](engineering/suspension/kinematics.json), [front kinematics chart](renders/kinematics/front_kinematics.png), and [rear kinematics & clearance chart](renders/kinematics/rear_kinematics.png). Install the [kinematics travel-limit production hardware](blender/production/STRATOS_KINEMATICS.blend) (or [editable source](blender/master/STRATOS_KINEMATICS_SOURCE.blend)) alongside `STRATOS_MASTER.blend` (`e1eb1eba`) and `STRATOS_PACKAGING_FREEZE.blend`.

Rebuild and audit the Phase 04 Kinematics travel-limit hardware, articulated renders, and 6-panel plots on a clean checkout with Blender 5.3.1, Windows Arial, Python 3.14 and `OPENBLAS_NUM_THREADS=1`:

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/kinematics.py" -- --render
Get-Content builds/kinematics/run.log
py scripts/automation/kinematics_audit.py --write --stage
py scripts/automation/kinematics_plots.py --stage
py scripts/automation/kinematics_audit.py --stage --compare
py -m unittest tests/test_kinematics.py -v
~~~

## Phase 03 Exit · BeamNG Packaging Freeze

Start with the [packaging freeze study](docs/PACKAGING_FREEZE.md), [freeze spec](engineering/chassis/packaging_freeze.json) and [calibrated summary](renders/packaging_freeze/summary.png). Install the [packaging freeze production hardware](blender/production/STRATOS_PACKAGING_FREEZE.blend) (or [editable source](blender/master/STRATOS_PACKAGING_FREEZE_SOURCE.blend)) alongside `STRATOS_MASTER.blend` (`e1eb1eba`), `STRATOS_CELL.blend`, and the frozen transfer-case assemblies.

Rebuild and audit the Phase 03 Packaging Freeze hardware against the saved master on a clean checkout with Blender 5.3.1, Windows Arial, Python 3.14 and `OPENBLAS_NUM_THREADS=1`:

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/packaging_freeze.py" -- --render
Get-Content builds/packaging_freeze/run.log
py scripts/automation/packaging_freeze_audit.py --write --stage
py scripts/automation/packaging_freeze_overlay.py --stage
py scripts/automation/packaging_freeze_audit.py --stage --compare
py -m unittest tests/test_packaging_freeze.py -v
~~~

## Historical Phase 03 Transfer-Case Studies (Frozen for BeamNG Scope)

Start with the [integral internal cover ribs and lower-corner gusset](docs/COVER_RIBS.md) and [calibrated elevation summary](renders/cover_ribs/fit.png). Add the [cover ribs production set](blender/production/STRATOS_COVER_RIBS.blend) (or [editable source](blender/master/STRATOS_COVER_RIBS_SOURCE.blend)) alongside the [output-end rail production set](blender/production/STRATOS_END_CLAMP.blend), [stepped return production set](blender/production/STRATOS_RETURN.blend), [collared production set](blender/production/STRATOS_COLLAR.blend), production transfer and remaining saddle hardware. No torque is specified.

Rebuild the cover ribs and lower-corner gusset against the saved master, transfer, saddle, collar, lower-return and output-end rail assemblies with one BLAS thread, Blender 5.3.1, Windows Arial, Python 3.14 and the [local SciPy](docs/IDLER.md). Inspect all nine images before promotion.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/cover_ribs.py" -- --render
Get-Content builds/cover_ribs/run.log -Tail 10
python scripts/automation/cover_ribs_load.py --stage
python scripts/automation/cover_ribs_overlay.py
python scripts/automation/cover_ribs_audit.py --stage --compare
python tests/test_cover_ribs.py -v
~~~

Also review the [output-end collared rail (16-bolt perimeter)](docs/END_CLAMP.md) and [calibrated elevation summary](renders/end_clamp/fit.png). Add the [output-end rail production set](blender/production/STRATOS_END_CLAMP.blend) (or [editable source](blender/master/STRATOS_END_CLAMP_SOURCE.blend)) alongside the [stepped return production set](blender/production/STRATOS_RETURN.blend), [collared production set](blender/production/STRATOS_COLLAR.blend), production transfer and remaining saddle hardware. No torque is specified.

Rebuild the output-end collared rail against the saved master, transfer, saddle, collar and lower-return assemblies with one BLAS thread, Blender 5.3.1, Windows Arial, Python 3.14 and the [local SciPy](docs/IDLER.md). Inspect all nine images before promotion.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/end_clamp.py" -- --render
Get-Content builds/end_clamp/run.log -Tail 10
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/end_clamp_seats.py" -- --stage
python scripts/automation/end_clamp_load.py --stage
python scripts/automation/end_clamp_overlay.py
python scripts/automation/end_clamp_audit.py --stage --compare
python tests/test_end_clamp.py -v
~~~

Also review the [stepped shoe and tapered lower return](docs/RETURN.md) and [calibrated elevation overlay](renders/return/fit.png). Substitute the [stepped return production set](blender/production/STRATOS_RETURN.blend) (or [editable source](blender/master/STRATOS_RETURN_SOURCE.blend)) for `stratos_shoe` alongside the [collared production set](blender/production/STRATOS_COLLAR.blend), production transfer and remaining saddle hardware. No torque is specified.

Rebuild the lower return candidate against the saved master, transfer, saddle and collared assemblies with one BLAS thread, Blender 5.3.1, Windows Arial, Python 3.14 and the [local SciPy](docs/IDLER.md). Inspect all nine images before promotion.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/lower_return.py" -- --collar --render
Get-Content builds/return/run.log -Tail 10
python scripts/automation/return_load.py
python scripts/automation/return_overlay.py
python tests/inspect_return_grid.py --stage
python scripts/automation/return_audit.py --stage --compare
python tests/test_return.py -v
python tests/inspect_return_grid.py --check
~~~

Also review the [bearing collar trial](docs/COLLAR.md) and [pressure overlay](renders/collar/pressure.png). Use the [collared production set](blender/production/STRATOS_COLLAR.blend) or its [editable source](blender/master/STRATOS_COLLAR_SOURCE.blend) in place of the plain flanges. Retain the plain set for comparison. No torque is specified.

Rebuild in order against the saved master, transfer, saddle and original flange control. Use Blender 5.3.1, Windows Arial, Python 3.14 and the same [local SciPy](docs/IDLER.md) as the previous trials. Wait for each launcher and check all three logs for a final OK before proceeding. Inspect all eleven images before promotion. The standalone comparison checks regenerated geometry, service, masks and RGB values against the saved assets. The staged audit repeats the 364 joint cases, 780 uniform fit cases and 840 spatial fit cases. Keep one BLAS thread for exact solver replay.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange.py" -- --collar --render
Get-Content builds/collar/run.log -Tail 9
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --collar --render
Get-Content builds/collar/service.log -Tail 3
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --collar --motion
Get-Content builds/collar/motion.log
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/collar_seats.py" -- --collar
python scripts/automation/collar_load.py --stage
python scripts/automation/collar_window.py --stage
python scripts/automation/collar_spatial.py --stage
python scripts/automation/collar_overlay.py
python scripts/automation/collar_audit.py --stage --compare
python tests/test_collar.py -v
python tests/inspect_collar_grid.py
~~~

Run the separate 18-case refinement against the committed evidence after promotion. The motion report records the actual tooling settings and the digests of the probe, layout and inputs. Rerun the motion command after changing them. The 4.5 kN spatial calculation compares 48 uniform controls with the fine flexible-collar results.

For an intentionally changed candidate omit `--compare` until promotion. Use the [file mapping](scripts/automation/collar_audit.py) in `files()`. The complete staged audit below also requires these collar outputs in builds/collar. The original seat maps use the saved control hardware. The combined evidence audit requires matching identities for the parent master, transfer, saddle and original flange assembly, plus identical control geometry, service and load reports. When changing a parent, validate that control and align its staged and saved copies before rebuilding both collar libraries and their reports. A scratch rebuild with different Blender file identities can be checked separately with the standalone comparisons.

Inspect the [bolted idler flanges](docs/FLANGE.md) and [tool paths](renders/flange/access.png). Open the [editable rails](blender/master/STRATOS_FLANGE_SOURCE.blend) or the [production set](blender/production/STRATOS_FLANGE.blend) at the saved transfer coordinates. The trial remains sensitive to bolt load spread and lost adhesive.

To recheck just this addition against the committed assemblies, run the commands below. Inspect all ten views and the overlay. Use the same Blender, Python, Windows fonts and solver as the saddle. The flange replay permits up to 1e−12 J absolute variation in the work residual across BLAS thread settings. All other fields must match exactly.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 5 --python-exit-code 1 -P "$PWD/scripts/blender/flange.py" -- --render
Get-Content builds/flange/run.log -Tail 9
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --render
Get-Content builds/flange/service.log -Tail 3
python scripts/automation/flange_overlay.py
python scripts/automation/flange_audit.py --render
python scripts/automation/flange_load.py
~~~

Start with the [removable saddle](docs/SADDLE.md), [installed view](renders/saddle/installed.png) and [CV clearance](renders/saddle/clearance.png). Open the [editable fork and shoe](blender/master/STRATOS_SADDLE_SOURCE.blend) or the [production set](blender/production/STRATOS_SADDLE.blend). The output now has a second reaction path in the paired model. High tensile stress at the seam keeps the housing open.

To recheck this assembly alone with the saved vehicle and transfer, use Blender 5.3.1, Windows Arial and the [local solver](docs/IDLER.md). Regeneration writes only to builds. Inspect all nine views and the clearance overlay before promoting a new candidate.

~~~powershell
$env:OPENBLAS_NUM_THREADS=1
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/saddle.py" -- --render
Get-Content builds/saddle/run.log -Tail 10
python scripts/automation/saddle_overlay.py
python scripts/automation/saddle_audit.py --render
python scripts/automation/saddle.py
~~~

The [reinforced cover trial](docs/BOND.md) and [bond and carrier view](renders/transfer/lands.png) describe the baseline. Run `python scripts/automation/bond.py` with one BLAS thread for the 48 paired cases.

See the earlier [fastened cover study](docs/HOUSING.md), [closed cover](renders/transfer/closed.png) and [withdrawal view](renders/transfer/unfastened.png). The ties fit, but the outer seats and perimeter need more restraint. Run `python scripts/automation/housing.py` with one BLAS thread for 40 global plate cases.

The [coupled support study](docs/SUPPORT.md) and [carrier detail](renders/transfer/carrier.png) explain the local bearing model. The revised washers and flared carriers remain provisional. Run `python scripts/automation/support.py` for 17 detailed cases and the 162-case combined sweep.

The [idler stiffness and travel study](docs/IDLER.md) covers the 36 mm bore, two grooved thrust washers and elastic calculations. View the [isolated idler](renders/transfer/idler.png) and [exploded stack](renders/transfer/thrust.png). The numerical replay uses SciPy 1.18.1 as described in the study.

The [transfer hardware study](docs/TRANSFER.md) adds an [editable driven assembly](blender/master/STRATOS_TRANSFER_SOURCE.blend) and a [separate production mesh](blender/production/STRATOS_TRANSFER.blend) registered to the vehicle master. Inspect the [open case](renders/transfer/open_case.png), [supports](renders/transfer/exploded.png) and [pitch overlay](renders/transfer/overlay.png). The vehicle master retains the baseline pitch model. Run `python -m unittest discover -s tests -v` for the whole suite and `python scripts/automation/transfer_replay.py --render` to replay the transfer alone.

Inspect the [bare frame](renders/progress/frame.png), [cooling and fuel routes](renders/progress/systems.png), and [engineering record](docs/PACKAGING.md). Collections 24–26 hold frame fittings, forward cell and line envelopes. Open [STRATOS_CELL.blend](blender/production/STRATOS_CELL.blend) for the single UV-mapped part or see the [production render](renders/comparison/cell_production.png). Its material slots still use studio shaders. The master remains editable. Run `python tests/test_packaging.py -v` for nine fast checks on the promoted reports.

## Inspection
The first two collections hold running wheels and spares. Collections 20–23 hold the frame, suspension, powertrain and seats. Hide 30–35 to expose the package. Individual wire travel guides in 90 are hidden in the viewport and excluded from renders. Unhide selected guides in the Outliner. Collection 91 exposes journals, hollow return, bearings, seals and dog clutch. Collection 92 contains occupant guides. See the [occupant section](renders/progress/fit.png), [pitch train](renders/progress/gears.png), [dimensioned drive](renders/comparison/drive_section.png) and [panel and guard overlay](renders/comparison/top_layers.png). Camera and studio objects are hidden to declutter modeling.

For overlays select an orthographic camera in the Outliner, set it active and enable Background Images in Camera Data. Match output aspect to its width and height properties. Front and rear use 560 × 480, side and top 960 × 480. The baked [comparison folder](renders/comparison) uses a cyan model boundary at 160 pixels per metre.

## Build from project root
Use PowerShell with Python 3, Pillow, NumPy, Matplotlib and the Microsoft Store Blender launcher. The generator clears a separate background process and stages a candidate in builds. It never writes directly into the master. The render and comparison commands refresh review PNGs. Commit or preserve any manual work first.

~~~powershell
python scripts/automation/calibrate.py
blender-launcher.exe -b --factory-startup -t 10 --python-exit-code 1 -P "$PWD/scripts/blender/build.py"
Get-Content builds/build.log
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" --python-exit-code 1 -P "$PWD/scripts/blender/check.py"
Get-Content builds/check.log
python scripts/automation/driveline.py
python scripts/automation/section.py
python scripts/automation/package.py --stage
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" --python-exit-code 1 -P "$PWD/scripts/blender/production.py"
Get-Content builds/production.log
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 9 --python-exit-code 1 -P "$PWD/scripts/blender/part_preview.py" -- --stage
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 11 --python-exit-code 1 -P "$PWD/scripts/blender/render.py" -- renders/progress 100 22 hero side front rear top chase packaging raking layout fit gears cell systems frame
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 11 --python-exit-code 1 -P "$PWD/scripts/blender/render.py" -- builds/masks 100 4 side front rear top side-body side-guards top-body top-guards front-body front-guards rear-body rear-guards
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 11 --python-exit-code 1 -P "$PWD/scripts/blender/render.py" -- builds/order 40 2 hero-baseline layout hero-layout packaging hero-packaging raking hero-raking fit hero-fit gears hero-gears cell hero-cell systems hero-systems frame hero-frame
python scripts/automation/compare.py --stage
python scripts/automation/transfer_replay.py --stage
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 3 --python-exit-code 1 -P "$PWD/tests/inspect_annulus.py" -- --stage
Get-Content builds/annulus.log
python scripts/automation/idler.py --stage
$env:OPENBLAS_NUM_THREADS=1
python scripts/automation/support.py --stage
python scripts/automation/housing.py --stage
python scripts/automation/bond.py --stage
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/saddle.py" -- --stage --render
Get-Content builds/saddle/run.log -Tail 10
python scripts/automation/saddle_overlay.py
python scripts/automation/saddle.py --stage
blender-launcher.exe -b --factory-startup -t 5 --python-exit-code 1 -P "$PWD/scripts/blender/flange.py" -- --stage --render
Get-Content builds/flange/run.log -Tail 9
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --stage --render
Get-Content builds/flange/service.log -Tail 3
python scripts/automation/flange_overlay.py
python scripts/automation/flange_load.py --stage
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange.py" -- --collar --stage --render
Get-Content builds/collar/run.log -Tail 9
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --collar --stage --render
Get-Content builds/collar/service.log -Tail 3
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/flange_service.py" -- --collar --stage --motion
Get-Content builds/collar/motion.log
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/collar_seats.py" -- --collar --stage
python scripts/automation/collar_load.py --stage
python scripts/automation/collar_window.py --stage
python scripts/automation/collar_spatial.py --stage
python scripts/automation/collar_overlay.py
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/lower_return.py" -- --collar --stage --render
Get-Content builds/return/run.log -Tail 10
python scripts/automation/return_load.py
python tests/inspect_return_grid.py --stage
python scripts/automation/return_overlay.py
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/end_clamp.py" -- --stage --render
Get-Content builds/end_clamp/run.log -Tail 10
blender-launcher.exe -b --factory-startup -t 3 --python-exit-code 1 -P "$PWD/scripts/blender/end_clamp_seats.py" -- --stage
python scripts/automation/end_clamp_load.py --stage
python scripts/automation/end_clamp_overlay.py
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/cover_ribs.py" -- --stage --render
Get-Content builds/cover_ribs/run.log -Tail 10
python scripts/automation/cover_ribs_load.py --stage --stage-parents
python scripts/automation/cover_ribs_overlay.py
blender-launcher.exe -b --factory-startup -t 6 --python-exit-code 1 -P "$PWD/scripts/blender/packaging_freeze.py" -- --stage-parents --render
Get-Content builds/packaging_freeze/run.log
python scripts/automation/packaging_freeze_audit.py --write --stage --stage-parents
python scripts/automation/packaging_freeze_overlay.py --stage
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/kinematics.py" -- --stage-parents --render
Get-Content builds/kinematics/run.log
python scripts/automation/kinematics_audit.py --write --stage --stage-parents
python scripts/automation/kinematics_plots.py --stage
python scripts/automation/evidence.py --stage
~~~

As with the collar, return and end-clamp assemblies, `cover_ribs.py --stage` binds to the staged parent `.blend` files under `builds/` and requires matching parent identities when refreshing the combined evidence manifest.

The staged audit also replays the 396 flange cases. After inspection promote both Blender files from builds/flange to the corresponding master and production directories, the ten PNG views and access.png to renders/flange and flange.json and flange_load.json to tests/validation. Promote service.json as tests/validation/flange_service.json. Preserve hand edits and check the ordinary audit and unit tests after promotion.

The staged evidence audit requires [SciPy](docs/IDLER.md) and independently replays the coupled cases, combined sweep, both housing solutions and all 138 fork cases before updating tracked masks, render-order files and the manifest. The ordinary audit uses the saved manifest. For an accepted saddle candidate copy the two staged Blender files to the corresponding master and production directories, the ten PNGs to renders/saddle and both saddle JSON reports to tests/validation. Confirm the ordinary audit afterward.

The transfer stage reads builds/STRATOS_MASTER.blend and builds/check.json. Inspect builds/transfer before running the staged evidence command. Promote both transfer binaries, checked.json as tests/validation/transfer.json and the reports idler.json, support.json, housing.json, bond.json and annulus.json to tests/validation/, then the 21 PNGs to renders/transfer along with the other reviewed assets. The committed manifest checks all of them. A transfer replay overwrites those staged outputs.

Recheck the shared restraint radius and all-angle radial bounds against the promoted assembly in background Blender. Require a fresh OK after four 360-ray groups and five radial bounds in builds/annulus.log. The stage command above records hashes and measurements in builds/transfer/annulus.json. This command compares the actual geometry to the saved record.

~~~powershell
blender-launcher.exe -b "$PWD/blender/master/STRATOS_MASTER.blend" -t 3 --python-exit-code 1 -P "$PWD/tests/inspect_annulus.py"
Get-Content builds/annulus.log
~~~

Require fresh OK logs for build, check and production. Review builds/check.json and the renders before promoting a new candidate and its report. The geometry modules are evaluated in build.py's shared Blender namespace. Windows Arial supplies the comparison type. See [progress](PROGRESS.md) and [measured results](docs/TEST_RESULTS.md).

## Audit
Run `python scripts/automation/evidence.py` for the committed master without regenerating anything. The staged audit needs both the mask and order-test renders. After visual inspection promote builds/STRATOS_MASTER.blend and builds/check.json together to blender/master/STRATOS_MASTER.blend and tests/validation/blockout.json. Promote builds/STRATOS_CELL.blend to blender/production/STRATOS_CELL.blend and builds/production.json to tests/validation/production.json with the same candidate. Protect any hand edits first. The JSON inputs use CRLF on checkout. For collection 91 turn off the case meshes in 22 and unhide the pitch geometry in the Outliner. No auto-run scripts are required. The packed JSON texts are snapshots. Edit the external JSON files for regeneration.


## Reproduction from a clean Git index
The read-only evidence command checks the committed masks, source files, JSON, reports and manifests, and compares all eight repeated hero images. To repeat the entire build in a **new disposable checkout** use the following from the project root. The reproduction script rewrites reference crops, analytical reports and comparisons in that copy. Allow a few minutes on CPU. The replay opens both production files in background Blender, compares transforms, vertices, triangles, UV corners, corner normals and material bindings, then compares the production preview and 14 master views pixel by pixel. It checks intentional changes on a temporary in-memory mesh. Exact RGB is specific to the recorded Blender, CPU and denoiser environment.

~~~powershell
$repro = "builds/repro-$(Get-Date -Format yyyyMMddHHmmss)"
git checkout-index --all --prefix="$repro/"
if ($LASTEXITCODE) { throw 'Checkout failed' }
Push-Location $repro
try { python -u scripts/automation/reproduce.py } finally { Pop-Location }
~~~

To regenerate the overlays from the committed masks in a disposable checkout, run `python scripts/automation/compare.py` without the staging flag. Test both hardpoint JSON files and rebuild the master and evidence together after changing dimensions. Artistic stations in the shell and trim remain hand-authored in metres. The code does not automatically redesign the shell when wheelbase changes.
