# Checkpoint · 2026-12-19

## Phase 03 · Final collar review corrections

The second and final GPT-6.2 Sol review scored 5b6e158 at 9.0/10. Checkpoint 6c96f0a addresses spatial fit and stale tool evidence. The [840 spatial cases](tests/validation/collar_spatial.json) retain only 1.36 N at the worst pitch. In the [18 refinement checks](tests/inspect_collar_grid.py), a repeating ±5 micrometre wave unloads the full lower-center pitch at 24 elements even with 1.626 kN bolt tension. **Withdraw the uniform-fit reserve as a design assumption.** Keep 4.5 kN as a comparison only. No torque release. Retest the wave when redesigning the negative-X return and shoe. See [measurements](docs/COLLAR.md) and [remaining work](docs/KNOWN_ISSUES.md).

The motion audit now rejects mismatched tooling inputs and probe code. A 90 mm reach and 12 mm radius failed against the fork in Blender. Both nominal sweeps reproduced the 0.470 mm minimum handle bound. The interactive Blender MCP was unavailable on this correction pass. Used the installed Blender 5.3.1 background launcher. Native BeamNG MCP responded at the menu with no vehicles. All 99 tests, the separate refinement checks, full staged replay, ordinary audit and image comparison passed. No deployment, asset changes or third review.

## Earlier checkpoint · 2026-12-18

## Phase 03 · Continuous idler rails and bearing collars

The first GPT-6.2 Sol review scored 2b24450 at 8.7/10. Checkpoint d69ed34 adds [780 independent fit and draw cases](tests/validation/collar_window.json) with collar flex, [indexed service clearance](tests/validation/collar_motion.json) and rejection of mixed assembly baselines. All 97 tests, the staged replay, ordinary audit and image comparison passed. At 4.5 kN nominal draw and −5, 0 and +5 micrometre fit, each pitch retains at least 336 N across the sampled cases. Every case still has open points. At ±20 micrometres every tested draw loses a pitch in some conditions. No torque release. The one-arm envelope clears the bulkhead by at least 0.470 mm in the indexed screen. Check real ratchet operation, local warp, thread engagement and full sealing. The original 364 cases below use rigid collars.

Resumed clean 49ff28a. Checkpoints c1c0606, 8f93eba, 515f52f, 4c03d1c and 8c2f3cc add a [separate editable set](blender/master/STRATOS_COLLAR_SOURCE.blend), [production alternative](blender/production/STRATOS_COLLAR.blend), [installed view](renders/collar/assembly.png), [pressure overlay](renders/collar/pressure.png) and [364 coupled cases](docs/COLLAR.md). Use one flange set at a time. Preserve vehicle master e1eb1eba, rear-mid V8 and gearbox, styling and hardpoints. The original rails remain a control.

All 93 tests, the staged replay and ordinary audit passed. Two Blender builds matched 24 geometry digests and ten RGB views. The 10,776-triangle assembly weighs an estimated 0.525 kg, up 0.021 kg. A single arm pointing toward negative X clears all twenty service positions with the primary absent. Keep the bench sequence. Blender 5.3.1 and native BeamNG MCP responded, game at menu with zero vehicles. No deployment.

**Keep Phase 03 open.** With damaged film, positive torque and hot proud fit, the main fine-grid peak pressure drops from 217.78 to 88.46 MPa. Peak tension rises from 8.70 to 10.36 kN. The cold recessed upper split can lose all compression. Do not select a torque. Nominal damaged reversal still reaches 173.89 MPa near the lower output and 10.51 mrad at the fore idler. Next, integrate the negative-X return and shoe. Check fork and anchor clearance, real roots, collar flex, preload, thermal sealing, bearing contact and mass before freeze. See [issues](docs/KNOWN_ISSUES.md), [tests](docs/TEST_RESULTS.md) and [reproduction](README.md).

## Phase 03 · Bolted perimeter at the idler

The second and final GPT-6.2 Sol review scored 562798c at 9.0/10. Checkpoint 2ae0618 corrects the three remaining findings. The [mesh pressure check](docs/FLANGE.md) exceeds the trial nut-seat limit even at nominal hot fit on the reduced draw. The earlier 180 N reserve applies to nominal average area only. The [disconnected state](tests/validation/flange_service.json) clears both cover sweeps. Lower front handle envelopes still overlap the belly pan and bulkhead. Replay allows 1e−12 J variation only for the work diagnostic. All 84 tests and the default-thread flange replay passed. No third review.

Resumed clean 63808e6. Checkpoints deb7b9b, aefcf19, 1122508 and 6bf3bcf add the [editable rails](blender/master/STRATOS_FLANGE_SOURCE.blend), [production assembly](blender/production/STRATOS_FLANGE.blend), [installed view](renders/flange/assembly.png), [service overlay](renders/flange/access.png) and [396 joint cases](docs/FLANGE.md). Preserve the vehicle master e1eb1eba, original transfer and saddle, rear-mid V8 and gearbox, styling and hardpoints.

Two Blender builds matched all 24 part digests and nine RGB images. Two further service renders matched independently. The 8,216 triangles add 0.504 kg. Five front tool paths cross the primary. Bench assembly is proposed. Blender 5.3.1 MCP inspected both libraries. Native BeamNG 0.41 responded twice at the menu with no vehicles. No deployment or simulation claim.

The first GPT-6.2 Sol review scored a9e1552 at 8.7/10. Checkpoint ec1604e separates bolt pull and two clamp pressures, couples rail stiffness to pressure width and tests 396 cases. The [bench sequence](docs/FLANGE.md) needs a corner-relieved driver. Both 21-piece packs clear the stationary rotors on the bench. In the vehicle, remove the fixed dog, cooling run and aft mating hardware first. All 82 tests, full staged replay, visual comparison and ordinary audit passed.

**Keep Phase 03 open.** Full-pitch intact positive peel falls from 133.93 to 83.46 MPa locally. The narrow patch leaves 132.73 MPa. Reverse loading still peaks near the output and fore idler rotation exceeds 10 mrad. The nut seat overloads with hot scatter and proud fit even after reducing trial preload to 2.8 kN. Increase bearing area and verify fit before specifying torque. Next, resolve continuous rail load spread, negative-X return and lower shoe geometry together. Check large deformation, root and bearing compliance, preload, full thermal field, leakage and combined service sweep before accepting the weight. See [tests](docs/TEST_RESULTS.md), [known issues](docs/KNOWN_ISSUES.md) and [reproduction](README.md).

## Previous trial · 2026-12-18

## Phase 03 · Removable output saddle

Resumed clean 1051fc7. Checkpoints 043fd3b, 6f33ced, b57117e and f6e8b1e add an [editable saddle](blender/master/STRATOS_SADDLE_SOURCE.blend), [production assembly](blender/production/STRATOS_SADDLE.blend), [registered fit](renders/saddle/installed.png) and [clearance diagram](renders/saddle/clearance.png). The rear-mid V8, gearbox, styling, hardpoints, vehicle master e1eb1eba and transfer assembly are unchanged.

The first GPT-6.2 Sol review scored 4caf41f at 8.8/10. Checkpoint 3c25c1f verifies both vertical seats and the recessed film, adds matched engagement controls to the [138 paired trials](docs/SADDLE.md) and checks the regenerated diagram. Both Blender files were rebuilt and the six mesh digests and ten RGB images matched. Verified 5,002 triangles, 280 toe rays, 153 underside pairs and 13 sweep volumes. Gross mass 1.834 kg.

At 55/45 on the fine grid, the largest retained displacement falls from 2.072 to 0.997 mm for positive torque and from 2.458 to 1.021 mm for negative torque. Both controls include the shoe. At 50/50 positive torque the fork stays disengaged. The reverse load lifts both modeled vertical seats by about 0.67 mm. Check actual preload and gravity before relying on the assumed contact state. Blender 5.3.1 and native BeamNG MCP responded. The game was at the menu with zero vehicles. No deployment.

All 72 tests, full staged replay, standalone image comparison and ordinary audit passed. Keep Phase 03 open. Elastic peel still reaches 174 MPa and the idler footprint exceeds 10 mrad. Next, test perimeter restraint and damaged adhesive under large displacement, fit and thermal variation, actual mounts, welds and bearing contact. Check [remaining work](docs/KNOWN_ISSUES.md) and [reproduction](README.md). Earlier estimates exclude this saddle.

## Previous checkpoint • 2026-12-17

## Phase 03 ? Reinforced transfer split

The first GPT-6.2 Sol review scored 5eb2375 at 8.8/10. Checkpoint e9952a3 addresses all three findings. The [probe record](tests/validation/annulus.json) binds the shared 60 mm radius and radial bounds to the assets. The revised [study](docs/BOND.md) separates adhesive strain, physical bare gap and plate movement. Added 3,840 checks at displaced idler positions. All 61 tests passed and the rebuilt files preserve the geometry digest and RGB values of all 21 images. The prior 58-test count describes the first review checkpoint.

Resumed clean 84d0bc9. Checkpoints 37c74c2, 4f1a080, 0c12cc9 and d327304 add the [driven source](blender/master/STRATOS_TRANSFER_SOURCE.blend), [production assembly](blender/production/STRATOS_TRANSFER.blend), [rear land view](renders/transfer/lands.png), [withdrawal](renders/transfer/unfastened.png) and [paired study](docs/BOND.md). The master e1eb1eba, rear-mid V8 and gearbox, styling and hardpoints remain unchanged.

Both outer feet now reach 67.5 mm. The split holds a 200 ?m trial film. Reviewed 21 images and reopened 50 meshes with 50,396 triangles. The full staged replay, read-only audit, annulus probe and 58 tests passed. Blender 5.3.1 and native BeamNG MCP responded. The game was at the menu with zero vehicles. No deployment.

Keep Phase 03 open. Wider feet reduce rotation but raise film traction. The 55/45 hypothesis drives 5.45 mm common movement on 6 mm panels. Loss of 60 mm of adhesive produces bare contact in one direction and a 116 MPa elastic peak on reversal. These screens cannot qualify the joint. Partial mass is 55.468 kg. Provide mechanical support near the output and shear transfer across the split. Test nonlinear curved walls, actual attachments and bearing contact before relying on loaded clearances. Revisit [service, shaft and mass issues](docs/KNOWN_ISSUES.md). Reproduce with [README](README.md). Earlier measurements below are historical.

## Earlier Phase 03 · Fastened transfer covers

Resumed d4335f2. Checkpoints 194f7a3, b5363b0, 9ac2bd6 and a25d5c6 add eight recessed ties, sixteen split posts and the drilled cover to the [driven source](blender/master/STRATOS_TRANSFER_SOURCE.blend) and [production assembly](blender/production/STRATOS_TRANSFER.blend). Inspect the [closed cover](renders/transfer/closed.png), [withdrawal view](renders/transfer/unfastened.png), [registered overlay](renders/transfer/overlay.png), [measurements](tests/validation/transfer.json) and [housing study](docs/HOUSING.md). The rear-mid V8, automatic, styling, hardpoints and master e1eb1eba are unchanged.

The first review of 4590476 scored 8.7/10. Checkpoint 71a9960 adds initial rim mismatch, swept tool volumes, external cover extraction and a [front raking view](renders/transfer/closed_raking.png). Even with the primary removed the front assembly reaches the fixed dog at 34 mm and a cooling run at 76.31 mm. Bench removal needs both disconnected. The [40 plate cases](tests/validation/housing.json) apply three bearing reactions in both torque directions. Do not approve the split rim. Free and contact-only edges move beyond small-deflection validity. Reduced preload loses compression at up to two ties. A hypothetical joined edge still gives 1.46–1.48 mrad idler foot tilt, distinct from the earlier local circle fit. Six screw paths meet the primary drive. Plan bench assembly. Partial mass is 55.150 kg, 6.150 kg over allocation. The 49 tests and evidence audits passed before final review. The revised build matched the original geometry and 19 images, and adds a twentieth inspection image. Blender and native BeamNG MCP responded, game at menu with zero vehicles. No deployment.

The second and final GPT-6.2 Sol review scored 261ffb4 at 9.0/10. After review, made swept volumes authoritative for screw and tool obstructions and pinned the small-deflection failure across all three fits and both directions. The [matched light comparison](renders/comparison/transfer_reflections.png) isolates the output reflection. All 51 tests passed. No third review.

Keep Phase 03 open. Design a perimeter load path and reinforce both outer seats. Resolve actual joint stiffness and clamp loss with both housings, the mating drive, real bearing geometry and local contact before relying on the loaded gaps. Verify bench service, mass, shaft ratings and [remaining issues](docs/KNOWN_ISSUES.md). Reproduce with [README](README.md). Older geometry totals and mass figures below are historical.

## Earlier Phase 03 · Coupled idler supports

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
