# Checkpoint • 2026-12-15
Phase 02 is complete at blockout level. Next is Phase 03, mechanical packaging and chassis architecture.

**Owner decision** — both the V8 and gearbox belong behind the seats. Preserve this across sessions. The current [master](blender/master/STRATOS_MASTER.blend) and [layout](engineering/hardpoints.json) supersede the earlier front-mid study. Use [vehicle specification](engineering/vehicle_spec.json) as the root, scripts/blender/build.py for staging, scripts/blender/check.py for geometry and scripts/automation for comparison and shaft estimates. Follow README.md before regenerating. Check for manual master edits first.

Delivered workspace, calibrated plates, TT2 measurements, full-scale frame, cabin, running wheels, spares, suspension guides, engine, automatic and drive volumes, body and trim. Reviewed six camera renders, alternate light, exposed chassis, powertrain plate and four overlays. The master reopened through Blender MCP. BeamNG was returned to the menu.

Revised blockout after review. Verified 5149.49 × 2450.00 × 2049.79 mm. All 48 fixed road tire cases, 468 front and 392 rear moving wheel positions passed the specified filters. Static full-bump crown gaps were 34.37 and 48.15 mm. The separate 729-position linkage sweep measured a 68.05 mm shaft span. See [results](docs/TEST_RESULTS.md), [known issues](docs/KNOWN_ISSUES.md) and [roadmap](ROADMAP.md).

**Immediate next task** — resolve the 0.5 mm net axial reserve and rate the gear and bearing load cases in [the drive section](renders/comparison/drive_section.png), validate available joints at 34.6°, check tools and spline disengagement during service, reserve cooling and fuel paths and reconcile the rear-biased mass with the 2300 kg target. Re-run the blockout gate after changes. Keep master and production assets separate.

## Second correction pass
Reopened and inspected the 997-object master 84782d4f. Collections 90–92 contain solved travel, drive and occupant studies. The new tests cover service extraction, control reach, front barrel screens and the input sleeve. All 11 full renders reproduced from Git, and all five mode comparisons had zero RGB difference. See docs/TEST_RESULTS.md for scope and docs/KNOWN_ISSUES.md for risks. Keep the rear-mid layout and retain this checkpoint during review.
