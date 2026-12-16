# Checkpoint • 2026-12-16

## Phase 03 · Coupled idler supports

Resumed 2d5fb7d. Checkpoints ae8f34e, fd85368 and 7a55407 led to the [production insert](blender/production/STRATOS_TRANSFER.blend) and [driven source](blender/master/STRATOS_TRANSFER_SOURCE.blend) at c98a089. Inspect the [carrier](renders/transfer/carrier.png), [thrust stack](renders/transfer/thrust.png), [coupled study](docs/SUPPORT.md) and [measurements](tests/validation/support.json). The vehicle master e1eb1eba, rear-mid V8 and gearbox, styling and hardpoints remain unchanged.

Both support feet now reach 82 mm radius and the one-sided gap is 325 ± 20 µm. The earlier fit predicted binding under load. Minimum modeled hot gap across 162 combined trials is 53.71 µm. The first review of 641e580 scored 8.6/10. The corrected refined circle fit gives **0.764 mrad** versus a 0.5 mrad reference. The material mean is 0.432 mrad and the local surface slope is 1.404 mrad. Distant restraint gives 1.953 mrad by circle fit. Staged evidence now requires a full coupled replay. The subtotal is 54.488 kg, 5.488 kg over allocation. The second and final review of 7a6a8c7 scored 9.0/10. Subsequent corrections check both seal track edges, combine tolerances and defer tracked writes until validation passes. The provisional lip has 45.8 µm axial reserve. All 39 tests passed. No third review. Replayed the numerical and geometry results. Both MCP services answered. BeamNG at the menu with zero vehicles. No deployment.

Keep Phase 03 open. Next, establish restraint with actual cover joints and all three bearing reactions. Obtain roller and ring geometry, verify the impact of the new float, retention, lubrication and loaded tip clearance. Continue the [open hardware, mass and chassis checks](docs/KNOWN_ISSUES.md). Use [README](README.md) for reproduction. Earlier washer, support and mass figures below are historical.

## Earlier Phase 03 · Idler stiffness and stops

The second and final review of 12680d6 scored 9.0/10. The follow-up fixes validation of the severe result even when the summary is rebuilt. The 36 mm candidate still exceeds the reference under the severe pressure assumption. No third review.

Resumed e929b13 and revised the [idler and grooved thrust facings](docs/IDLER.md) to a 36 mm bore after the first 8.4/10 review of 3f964df. The 40 mm candidate at eb4f6d4 is superseded. Inspect the [idler](renders/transfer/idler.png), [stack](renders/transfer/thrust.png), [source](blender/master/STRATOS_TRANSFER_SOURCE.blend), [production file](blender/production/STRATOS_TRANSFER.blend), [fit report](tests/validation/transfer.json) and [elastic results](tests/validation/idler.json). The master e1eb1eba, rear-mid V8, gearbox, styling and hardpoints are unchanged. Both MCP services answered. The game was at the menu with zero vehicles. No deployment.

The 25 meshes retain 39,764 triangles. The 36 mm bore reaches 0.457 mrad with a smooth outward pressure bias and **0.519 mrad in the severe case**. No housing tilt budget is established. Checked 192 near-stop poses plus 768 at the cold limits and an assumed 320 µm travel envelope. The estimated subtotal is 54.024 kg, 5.024 kg over its allocation. Keep Phase 03 open. Next, resolve the bearing pressure distribution and relative housing motion, cover fastening, washer retention and hot lubrication. Check actual tooth deflection and web fatigue, thermal speed limits, remaining thrust support, prop ratings, high pinion and mass. Read [current issues](docs/KNOWN_ISSUES.md) and run the [audit and tests](README.md). Historical transfer figures below describe earlier revisions.

## Earlier Phase 03 · Transfer hardware

Second and final review of 73d2ef2 scored 9.0/10. The subsequent corrections extend torsion checks to the smaller shaft ends, refine both covers and add three inspection views. The revised production cover leaves **0.417 mm** estimated tip reserve after stack. Check under-load deflection before accepting this clearance. No third review.

First review scored 8.5/10. The revised return uses NK95/26R bearings and steps down to the original 92 mm gearbox land. A full-pitch sweep checks the 18 turning support pairs, including seal envelopes. The replay now checks quantized corner normals and rejects an altered unit normal. Use the revised [measurements](tests/validation/transfer.json) for the insert. The master’s 20° pitch study remains the unchanged baseline.

Start with the [open case](renders/transfer/open_case.png), [transfer record](docs/TRANSFER.md), [source](blender/master/STRATOS_TRANSFER_SOURCE.blend), [production assembly](blender/production/STRATOS_TRANSFER.blend) and [tests](tests/validation/transfer.json). Checkpoints 4e9cb9d through 3e1df52 preserve the signed drivetrain layout and master e1eb1eba. The new insert is a separate candidate with a driven 22–22–22 train, split covers and six catalog-sized radial supports. The live master and its earlier pitch geometry are unchanged. No road or suspension hardpoints changed. Both MCP services responded. No Stratos simulation or deployment.

The insert clears both gear pairs and both covers at 96 sampled positions per pitch. Measured tip clearance is 1.422 mm before allowances. The 25° design screens at 1.819 GPa and the idler at 464 basic rating hours. The measured-volume subtotal is 53.258 kg against 49 kg allocated. Phase 03 stays open. Prioritize idler web and support deflection, thermal and speed limits under load, gear fatigue, axial retention, clamping, mass and service. Obtain torque at angle and speed for both CV systems and verify the high pinion and front steering limits before freezing the chassis. Run the evidence audit and complete suite in [README](README.md) first.

## Earlier architecture baseline

Phase 03 architecture pass delivered at d198fd8 with audit correction 96775f8. The [master](blender/master/STRATOS_MASTER.blend) e1eb1eba reopened through Blender MCP. The owner selected the rear-mid V8 **and automatic behind the seats**. Keep the two seats, orange shoulders, lit nose, dark intake roof, long travel and two upright spares. Preserve hand edits and use [README](README.md) to stage builds before promotion.

The front cell is editable in collection 25 and baked separately as [STRATOS_CELL.blend](blender/production/STRATOS_CELL.blend), 2,740 triangles, one UV set. See the [production image](renders/comparison/cell_production.png), [frame](renders/progress/frame.png), [routes](renders/progress/systems.png), [engineering notes](docs/PACKAGING.md), [results](docs/TEST_RESULTS.md) and [issues](docs/KNOWN_ISSUES.md). The master retains studio materials. No game mesh deployment, JBeam or vehicle simulation. Native BeamNG MCP reported the menu and zero vehicles. The original Phase 02 checkpoint is b6c2a7c. Its 24-tooth output and face-to-face shaft figures are obsolete.

Tests passed for 48 nominal wheel cases, 468 front and 392 rear moving wheel positions, 729 rear shaft poses, 28 geometric support checks, four socket corridors and a five-volume cassette drop. The updated 22-tooth transfer retains 1.996 mm after assumed stack and heat. A high-pinion proposal lowers shaft span to 51.79 mm at 34.401° peak. The full estimate is 2,314.14 kg and 57.31% rear. The clean Windows checkout reproduced the geometry report apart from binary hash and all 14 full master renders at zero RGB difference. Run `python scripts/automation/evidence.py` and `python tests/test_packaging.py -v` before changes.

The original 92/112 mm sleeve reservation and 1.97 GPa contact estimate remain the comparison baseline. Use the [roadmap](ROADMAP.md) for the open work.

## Phase 03 review corrections · 16 December

The first review scored 8.7/10. Checkpoints 72e9c4d and 24dea24 address all three findings. Current stops and working angle must fit the measured extrema. Blender and the separate evidence audit now share a sided list of required connections and allowed fluid contacts. The clean replay checks both reopened cell meshes and the complete preview. Nine fast tests pass. Master and production geometry are unchanged. Keep the hardware and in-game limitations above open.
