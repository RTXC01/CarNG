# Checkpoint • 2026-12-15
Phase 02 is complete at blockout level. Next is Phase 03, mechanical packaging and chassis architecture.

**Owner decision** — both the V8 and gearbox belong behind the seats. Preserve this across sessions. The current [master](blender/master/STRATOS_MASTER.blend) and [layout](engineering/hardpoints.json) supersede the earlier front-mid study. Use [vehicle specification](engineering/vehicle_spec.json) as the root, scripts/blender/build.py for staging, scripts/blender/check.py for geometry and scripts/automation for comparison and shaft estimates. Follow README.md before regenerating. Check for manual master edits first.

Delivered workspace, calibrated plates, TT2 measurements, full-scale frame, cabin, running wheels, spares, suspension guides, engine, automatic and drive volumes, body and trim. Reviewed six camera renders, alternate light, exposed chassis, powertrain plate and four overlays. The master reopened through Blender MCP. BeamNG was returned to the menu.

Latest static checks measured 5149.66 × 2450.00 × 2049.79 mm. All 48 sampled road tire cases and four axle/shaft cases passed the specified filters. Front and rear full-bump crown gaps were 28.37 and 26.15 mm. No Stratos game tests yet. See [results](docs/TEST_RESULTS.md), [known issues](docs/KNOWN_ISSUES.md) and [roadmap](ROADMAP.md).

**Immediate next task** — lay out the converter, primary gears, under-bank automatic and transfer internals at scale. Check shaft articulation and at least the sampled 96 mm length range with a moving pinion. Define mounts, heat separation and service removal paths. Reconcile rear-biased mass and the 2300 kg target before freezing the tube frame. Re-run the blockout gate after changes. Keep the master separate from production and the game installation untouched.
