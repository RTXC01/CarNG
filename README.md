# Stratos Prerunner
Phase 02 • editable, full-scale rear-mid blockout for a future BeamNG.drive mod.

Open [STRATOS_MASTER.blend](blender/master/STRATOS_MASTER.blend) in Blender 5.3.1. The file includes four packed reference plates, six cameras and a studio. Start with [front perspective](renders/progress/hero.png), [rear perspective](renders/progress/chase.png), [powertrain](renders/comparison/powertrain.png) or [bare chassis](renders/progress/packaging.png). The mod directory remains empty until the rolling chassis phase.

## Inspection
The first two collections hold running wheels and spares. Collections 20–23 hold the frame, suspension, powertrain and seats. Hide 30–35 to expose the package. Individual wire travel guides in 90 are hidden in the viewport and excluded from renders. Unhide selected guides in the Outliner. Camera and studio objects are hidden to declutter modeling.

For overlays select an orthographic camera in the Outliner, set it active and enable Background Images in Camera Data. Match output aspect to its width and height properties. Front and rear use 560 × 480, side and top 960 × 480. The baked [comparison folder](renders/comparison) uses a cyan model boundary at 160 pixels per metre.

## Build from project root
Use PowerShell with Python 3, Pillow, NumPy and the Microsoft Store Blender launcher. The generator clears a separate background process and stages a candidate in builds. It never writes directly into the master. The render and comparison commands refresh review PNGs. Commit or preserve any manual work first.

~~~powershell
python scripts/automation/calibrate.py
blender-launcher.exe -b --factory-startup -t 10 --python-exit-code 1 -P "$PWD/scripts/blender/build.py"
Get-Content builds/build.log
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" --python-exit-code 1 -P "$PWD/scripts/blender/check.py"
Get-Content builds/check.log
python scripts/automation/driveline.py
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 11 --python-exit-code 1 -P "$PWD/scripts/blender/render.py" -- renders/progress 100 22 hero side front rear top chase packaging raking layout
blender-launcher.exe -b "$PWD/builds/STRATOS_MASTER.blend" -t 11 --python-exit-code 1 -P "$PWD/scripts/blender/render.py" -- builds/masks 100 4 side front rear top
python scripts/automation/compare.py
~~~

Require fresh OK logs for build and check. Review builds/check.json and the renders before promoting a new candidate and its report. The geometry modules are evaluated in build.py's shared Blender namespace. Windows Arial supplies the comparison type. See [progress](PROGRESS.md) and [measured results](docs/TEST_RESULTS.md).
