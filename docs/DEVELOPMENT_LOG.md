# Development log
## 2026-12-15 • Phases 00–02
- Started from an empty workspace. Initialized local Git, checked hardware, Blender 5.3.1 and BeamNG 0.41.0.0.332972. Queried native MCP, benchmarked stationary SP Dunekicker on Gridmap V2, read the installed archive without extracting assets and returned to menu.
- Preserved the original JPEG, SHA-256 67A5043D9CA367085A7738EBC2BA91054412AFBA9C6469E18C428503B4225756. Extracted five views and registered four with the model cameras.
- Created a parametric shell, wheel assemblies, chassis, package volumes and studio. First visual and dimensional pass exposed excessive width from tire ribs, bumper hook length, low rear arch clearance and partially hidden trim. Corrected and retested.
- The owner selected rear-mid engine and gearbox. Archived the first layout at study-front-mid. Added front cooling and moved the powertrain behind the seats. Resolved backlight, frame, cradle and static damper interference. Added translated axle and rear prop tests. Narrowed the flares after comparing plan and end elevations.
- Verified the new file through Blender MCP and rendered the six views, alternate lighting, chassis and isolated mechanical elevation. Saved the final validation reports. The next phase must substantiate the proposed folded drive. No game files edited or mod deployed.

## 2026-12-15 • Independent review and correction
Reopened Phase 02 after the first independent critique. Found the continuous shaft-length minimum, solved front upright and rear link motion, corrected travel restrictions and frame collisions, separated the two gear planes and created an inspectable pitch model. Refined corners, arch clearance, shoulders and spare restraint, rerendered six cameras and supplemental views. Added independent render-mode comparisons, JSON and master digests, camera evidence and a calibrated landmark table. Rechecked the promoted master and kept the original phase-02-rear-mid tag intact.

## 2026-12-15 • Motion, occupant and service studies
Reworked the front wishbones, dampers, bumper, skid, LED mask and plan taper. Replaced nominal guides with solved wheel positions. Checked rim, knuckle, CV, web and damper proxies. Added helmet, grip and pedal studies, a paired dog coupling with support and seal envelopes, a combined removal sweep and an updated dimensioned section. Reviewed the six exterior images, five supplemental views and registered comparisons. Confirmed the reopened file over MCP and reproduced the results from a clean Git index. Native game remained at the menu. The release work and Stratos simulation remain ahead.

## 2026-12-16 • Mechanical packaging

Preserved five existing changes in f8b2694. Verified the clean Phase 02 binary and both live MCPs. Promoted d198fd8 with triangulated supports, high pinion and fixed CV envelopes, separate sliding shaft study, four tool corridors, forward fuel module, cooling and fuel reservations and load and mass calculations. Resolved differential tie and bulkhead crossings, close prop and line approaches, a 3 mm register gap, boot clearance and unconnected tail ends. Staged and reopened the separate UV mesh, corrected its cropped preview and reviewed the full image record. Blender now has the promoted master open. BeamNG remained at the menu. No deployment.

The first disposable checkout flagged the mass budget LF/CRLF difference. Rebound the digest in 96775f8. The fresh index replay matched measured geometry and all fourteen full master views. Production was regenerated from the candidate and checked for topology, UV integrity and matching part counts. Known issues and rating requirements remain in PACKAGING.md and KNOWN_ISSUES.md.

## 2026-12-16 • Review corrections

Reproduced the independent review failures with deliberately impossible stops and false mating parts. Shared the shaft margin calculation between the sweep and load analysis. Shared explicit contact names between Blender and the evidence reader. Expanded production replay to compare reopened mesh data and decoded pixels. A negative test moves one vertex or UV coordinate in a disposable process and restores it without saving. The fast suite includes a one-pixel image mutation. Additional guards check object family membership and all four tool names. The re-evaluated master produced the same parsed report, with the contact entries serialized in the new check order. Both Blender binaries are unchanged.

## 2026-12-16 • Transfer hardware

Resumed d889929. Checked MCP status and the baseline evidence. Transcribed NTN radial data at 4e9cb9d. At 7bd81bc the geared insert included relief for the evaluated case rounds and a correction for folded face triangles. At dacd00e the split covers forced a shorter return and a separate opening for the primary input. Reopened and checked the complete assembly and reviewed all images. The first disposable checkout exposed Windows line ending and housing UV ordering differences. Corrected both at 3e1df52. A clean checkout then matched the full transfer report apart from binary identities, plus all ten images at zero maximum decoded RGB difference. Added an explicit candidate build path for future vehicle master changes. The model remains separate from the hand-editable vehicle. Key limits are the small tip reserve, web, load-dependent speed rating and 4.225 kg overage before ancillary parts. See [engineering follow-up](TRANSFER.md).

## 2026-12-16 • Transfer review corrections

The first independent review scored 8.5/10. Checkpoint 994179c addresses three findings in the original 2d24339 assembly. The shaft support meshes now clear a rotating journal, the 95 mm return seat steps down to the original 92 mm connection, and the saved digest includes quantized corner normals. Revised the cover shading and preserved custom normals through baking. Inspected all nine revised views and overlay. The partial subtotal is now 53.283 kg. The 25 µm graphics gap does not prescribe bearing clearance or the physical seal interface. See [measured limits](TRANSFER.md). Both live MCPs remained accessible. No game files changed.

The second and final review scored 9.0/10 on 73d2ef2. Corrected the two remaining findings at 0d7b5e0. Rated the smaller end sections at full torque, refined the corner profiles inside the original envelope, removed the folded inner surfaces of a trial bevel, and added satin inner walls and three cover checks. The measured clearance now leaves 0.4173 mm after allowances. The partial subtotal is 53.258 kg. The clean geometry replay and 18 tests passed. Phase 03 remains open. No further review requested.

## 2026-12-16 • Idler stiffness and axial stops

Started at e929b13 with clean status and both MCPs available. Checked the baseline audit and 18 tests. Built the elastic solver at 7e1fe92. The 56 mm bore failed the surface slope screen, and the 48 mm bore had little allowance for housing tilt. Changed to 40 mm at 7df05bf and added two grooved bronze facings. Reused the triangle budget by removing redundant rings from flat surfaces. Promoted both reopened assets at eb4f6d4 after 192 shifted poses, backing checks, intentional faults and visual inspection. The clean replay in builds/repro-idler-20261216182703 matched all nine numerical cases. See [measurements](IDLER.md) and [test results](TEST_RESULTS.md). The vehicle master remains clean. No deployment.

## 2026-12-16 • Idler review corrections

The first review of 3f964df scored 8.4/10. At 2bf061d added normalized inward and outward pressure ramps and smooth profiles. Identical total load gave very different slopes. The 40 mm candidate reached 0.483 mrad on the outward ramp and 0.505 mrad on the smooth outward profile. Changed the production bore to 36 mm. The severe outward trial still reached 0.519 mrad. Withdrew the housing allowance and retained this failure in the evidence. The 320 µm proxy covers the calculated 317.65 µm travel and the sampled carrier clearance falls to 1.680 mm. The original 2 mm seal band is restored. Its triangles came from a buried bearing proxy bevel. The budget remains 39,764 triangles. The mass subtotal is now 54.024 kg. Reviewed the 15 revised images and promoted 88706f6 after the staged audit. All 26 tests passed. Rechecked both MCPs and left the live master unchanged. No deployment.

The second and final review of 12680d6 scored 9.0/10. Reproduced the altered 0.35 mrad result passing with regenerated margins. Added independent pressure superposition bounds and a regression for three altered values with regenerated summaries. Reran all 20 cases with identical values and margins. All 27 tests and both evidence audits passed. The severe 0.51893 mrad result remains open. Production geometry unchanged. No further review.

## 2026-12-16 · Coupled idler supports

Resumed clean 2d5fb7d. Verified the paths, 466 GB free disk, 13.8 GiB usable RAM with about 2.9 GiB free initially, Python 3.14.3, Blender 5.3.1 and BeamNG 0.41.0.0.332972. The baseline audit and 27 tests passed. Blender MCP reported the clean 1,084-object master. Its separate CLI helper could not locate the Store executable under the name blender. Used the project launcher for background builds and the interactive MCP for read-only inspection of the production library. Both MCP services responded again at the end. No level or vehicles, no deployment.

At ae8f34e coupled the idler to a deformable support and compression-only bearing. At fd85368 built the first flared carriers. The 80 mm foot and 150 µm nominal gap still exceeded the axis reference and showed possible hot binding. At 7a55407 widened the foot to 82 mm, moved the flare start to 34.5 mm and reduced washer thickness to 1.675 mm. Verified and promoted c98a089. Visual review covered 15 production renders and the overlay, including carrier detail and raking light. The broad carrier transition is visible from above. The bearing is still a smooth envelope. See [loaded support results](SUPPORT.md). Kept the case restraint and local distortion failures open.

## 2026-12-16 · First coupled support review

The 8.6/10 review of 641e580 identified ambiguity in the inclination metric and an unchecked axial field during manifest refresh. Added a radial circle fit and a full-turn least-squares regression. Withdrew the inclination conclusion. All flared circle fits exceed the reference. Required complete solver replay for coupled evidence refresh and verified rejection of the 80 µm alteration with a rebuilt summary. The corrected audit and 36 tests pass. Production geometry unchanged.

## 2026-12-16 · Second and final coupled support review

7a6a8c7 scored 9.0/10. Checked the full proposed seal track at both edges against the reopened mesh. Added 162 combined assumptions and refined the most restrictive gap case. Deferred publication of order images, masks and their manifests until after replay, with rollback on write failure. The fault injection rejected edited axial fields before any tracked write. All 39 tests passed. Blender MCP confirmed the clean master, BeamNG MCP reported zero vehicles. No geometry changes, deployment or third review.

## 2026-12-16 · Transfer housing

Started from clean d4335f2. Baseline audit and 39 tests passed. Laid out ties at 194f7a3 and added drilled geometry, 16 posts and eight recessed screws at b5363b0. Corrected the cutter material, object ray return handling and a validation name collision during staging. At 9ac2bd6 measured removal paths and solved the plate response. The primary obstructed six paths. The contact-only rim trial exceeded small-deflection assumptions, so added a joined boundary comparison and a reduced-preload check. Keep these limitations open. Promoted a25d5c6 with a separate driven source, production copy and 19 reviewed images. Fresh geometry and pixels reproduced. All 45 tests passed. Both MCP services answered. The master stayed clean and the game stayed at the menu.

## 2026-12-16 · First housing review

GPT-6.2 Sol scored 4590476 at 8.7/10. At 71a9960 added rim fit sensitivity, projected cylinder intersections and continuous triangle sweeps. The driver requires additional access. The fixed dog blocks extraction even with the primary removed. Disconnect the cooling line and remove dog hardware before attempting cover withdrawal on the bench. Inspected both flat panels and added a grazing light view of the forward shell. See [measurements](TEST_RESULTS.md).

## 2026-12-17 ? Revised housing verification

The full staged calculation replay, ordinary audit and all 49 tests passed. Blender 5.3.1 MCP inspected the saved libraries without disturbing the new unsaved startup scene. The master has 1,084 objects. Both transfer files have 49 meshes including eight screws and sixteen post halves. Native beamng-game MCP 1.0.0 on loopback 29292 returned no level or vehicles on BeamNG 0.41.0.0.332972. No deployment or simulation.

## 2026-12-17 ? Final housing review

GPT-6.2 Sol scored 261ffb4 at 9.0/10. Corrected the service validator to retain continuous obstructions independent of ray agreement. Added tests for a missed tab and for the invalid small-deflection range. Kept loaded clearances unverified. Captured six matched renders to isolate the shaft reflection. All 51 tests passed. No third review.

## 2026-12-17 ? Two-cover trial

Resumed 84d0bc9. Checked the game and user roots, 481.54 GiB free disk and 1,103,816 KiB free of 14,459,512 KiB RAM. Used Python 3.14.3, the local SciPy 1.18.1 wheel and Blender 5.3.1. Baseline audit and 51 tests passed. Native BeamNG MCP answered twice with no level or vehicles on 0.41.0.0.332972. No deployment. Blender MCP inspected the saved libraries without disturbing the live startup scene.

Built the [bonded land and outer feet](BOND.md) through d327304. Added unilateral aluminum contact after a missing strip closed in the first calculation. Corrected the exploded front group and updated the idler regression for the six named carriers. The 21 inspection images, 48 new paired cases, previous studies, 58 tests, four mating planes and both audits were checked. Keep the candidate unapproved for hardware freeze.

## 2026-12-17 ? Reinforced housing review corrections

GPT-6.2 Sol scored 5eb2375 at 8.8/10. At e9952a3, extended axial travel to the film and outer flares, shared the restraint radius and bound the probe to the asset hashes. Separated physical bare gap and adhesive deformation from plate movement. Rebuilt and reopened both transfer files with the revised joint input. Verified the same geometry digest and identical RGB values across all 21 views. The independent annulus check and 61 tests passed. No vehicle changes or deployment. Keep the hardware design open.

## 2026-12-18 · Mechanical support at the output

Resumed clean 1051fc7. Rechecked game and user paths, 511.69 GB free disk and 1,607,560 KiB available RAM. Used Python 3.14.3, local SciPy 1.18.1 with one BLAS thread, Git 2.53.0.windows.1 and Blender 5.3.1. Baseline audit and 61 tests passed. Native BeamNG 0.41.0.0.332972 MCP reported menu and zero vehicles twice. No deployment. The registered Blender CLI helper could not resolve blender. Live MCP inspected the saved libraries and final production objects. Used the project launcher for isolated Blender builds.

At 043fd3b and 6f33ced established the fork around the CV, aligned the replacement shoe to the bracket and drilled the mounting stack. Corrected an empty material slot, overlapping UVs and a bridge bevel that crossed a coplanar edge. At b57117e proved triangle coverage of the descending boxes and shortened the bridge at both ends for tube clearance. Added inclined return flexibility, film shear and lift-off at the pads. At f6e8b1e promoted the inspected assets, ten images, solver regressions and full results. See [measurements and remaining risks](SADDLE.md). No change to the master or original transfer files.

## 2026-12-18 · Output seat review corrections

The first GPT-6.2 Sol review scored 4caf41f at 8.8/10. Checkpoint 3c25c1f addresses the three findings. Measured vertical shoe contact, verified film relief and included both zero-gap vertical reactions in the curved return model. Bracketed first engagement in both directions and added matched balanced and near-balanced controls. The standalone replay now checks the regenerated clearance diagram. The fresh PNGs matched in RGB but differed in file metadata. Promoted the exact staged files for the hash audit. Full replay, ordinary audit and 72 tests passed. Keep Phase 03 open.

## 2026-12-18 · Idler flange trial

Resumed clean 63808e6. Verified paths, 510.54 GB free disk and 1,063,692 KiB available RAM before heavy work. Used Git 2.53.0.windows.1, Python 3.14.3, NumPy 2.4.4, local SciPy 1.18.1 with single-thread BLAS and Blender 5.3.1 background builds. Blender MCP inspected the scene data and both staged libraries without marking the scene dirty. BeamNG 0.41.0.0.332972 native status returned no level and zero vehicles twice. No game edits or deployment.

Located the intact torque peaks on the idler flats and lower output edge. At deb7b9b and aefcf19 laid out a split casting with ten cross bolts. Replaced an overconservative 1 mm film box with signed separation against the actual 0.85 mm recess. At 1122508 reduced 23,320 triangles to 8,216, added access projection and tested clamp preload and missing adhesive. A free clamp over a void is kinematically dependent on the two lips. Check positive definiteness after adding rail flex. At 6bf3bcf saved the inspected [assemblies and tests](FLANGE.md). Rebuilt both files, compared all RGB images and checked independent bare slit recovery. Corrected the new JSON input to project CRLF and refreshed its hashes. The saddle replay changed only the recorded solver hash. No earlier mesh was regenerated into a tracked file.

## 2026-12-18 · Flange review corrections

GPT-6.2 Sol scored a9e1552 at 8.7/10. At ec1604e separated bolt and face resultants with two flexible roots. Tested both load widths with damage, temperature, scatter, fit and clamp loss. Added nominal proof, thread shear and seat pressure checks. The hot nut seat exceeds its trial limit. The earlier 132 cases are superseded by [396 cases](FLANGE.md). Keep Phase 03 open.

Built original service tooling. The sharp bit met the beveled corners. Relieving it resolved all ten entries. Swept both packs against stationary rotors, the opposite pack and external obstacles. Inspected primary interference and bench removal renders. The native BeamNG connector was no longer listed after the earlier successful checks. No change to deployment or simulation state was requested in review.

## 2026-12-18 · Final review corrections

The second and final GPT-6.2 Sol review scored 562798c at 9.0/10. At 2ae0618 added twenty measured seat footprints, recovered pressure under tilted rail roots, tested handle envelopes with 41 objects disconnected and isolated the BLAS summation tolerance. The 100 µm seating grid changed one area by 0.505 mm². Refined to 50 and 25 µm. Both new service renders matched the previous RGB pixels. No changes to the saved master, production geometry or vehicle state. Do not select a torque from this study. No third review.

## 2026-12-18 · Continuous rail and integral collars

Resumed clean 49ff28a. Checked project, game and user locations, Git 2.53.0, Python 3.14.3, Blender 5.3.1 and BeamNG 0.41.0.0.332972. About 1 GiB physical memory was free initially, 5.7 GiB virtual and 478.54 GiB disk. Used three Blender threads, one BLAS thread and batched condensation. Blender MCP inspected the untouched three-object startup scene and both new libraries. Native get_status answered twice at the menu with zero vehicles. No deployment.

Checkpoints c1c0606, 8f93eba and 515f52f established the alternate hardware, identified socket and gearbox interference and added arm and beam flexibility. The one-arm envelope clears. At 4c03d1c the two-dimensional contact maps replaced preliminary radial strips. At 8c2f3cc saved the [assets and 364 cases](COLLAR.md). Kept master e1eb1eba, the plain hardware and prior evidence as controls. Reviewed ten views twice by RGB comparison and inspected the registered pressure overlay. The original socket reaches the collar and full cold clamp retention still fails. No design release.

The first cross-variant comparison incorrectly required identical submicrometre seating measurements on changed parts. Replaced that check with explicit 0.25 micrometre seat and 0.02 micrometre bore-change limits. The long replay had hashed the earlier audit source before the change. Added a pre-publication check for changed scripts, engineering inputs and tests. The final staged replay, ordinary audit, image comparison and 93 tests passed.

## 2026-12-18 · First collar review and correction

GPT-6.2 Sol scored 2b24450 at 8.7/10. At d69ed34 added the flexible spoke model, independent tolerance matrix, two-tool indexing and helical clearance bounds and a combined baseline audit. Rechecked software paths and memory. Blender MCP reported 5.3.1 with the startup scene unchanged. Native BeamNG get_status again returned zero vehicles. The original 364 cases matched the earlier results. The 780 supplemental cases reject full contact at all tested draws. The 4.5 kN reference and ±5 micrometres are a candidate for further study. Keep the 5 kN thread sensitivity and output return issues open. A unit probe exactly on the micrometre rounding boundary floored to 399 instead of 400. Moved the synthetic plane to 400.5 micrometres and kept the conservative floor. All 97 tests, the staged replay, ordinary audit and image comparison passed.

## 2026-12-19 · Final collar review and corrections

The interrupted second review resumed on unchanged 5b6e158 and returned 9.0/10. No third cycle. Rechecked Git, Python 3.14.3, the launcher, game 0.41.0.0.332972 and both roots. About 1.42 GiB physical memory was free and 468 GiB disk. Native BeamNG get_status returned zero vehicles at the menu. The interactive Blender MCP could not reach port 9876 and the registered background tool could not resolve its executable. The installed Blender 5.3.1 launcher ran the probes in isolated background sessions. No game changes or deployment.

At 6c96f0a the motion evidence captures the active tool settings, stations and normalized source digests. The first hash helper imported Pillow, unavailable in Blender. Replaced that dependency with standard-library hashing. The oversized control overlapped stratos_fork. Both nominal reports matched at all ten stations. Preserved the original 24-part meshes, vehicle master and design.

The 840 spatial cases vary individual screw loads, local offsets and face slopes. The 4.5 kN reference cannot establish a viable ±5 micrometre tolerance. All 18 additional resolution checks passed and confirmed loss of lower-center compression under a repeating wave. Keep the 24-element case as the regression for the next lower return and shoe design. All 99 tests, the 1,984-case collar replay, full staged audit, ordinary audit and image comparison passed.

## 2026-12-25 · Stepped shoe and tapered lower return

Resumed from `3f61e68` through `aea7e11`, `c036cf4` and `1a5d9cc` (`return.json`, variable-section virtual-work strip condensation preserving all 1,984 collar control cases, initial stepped shoe and tapered 6 mm lower return). Caught unmodeled contact on the raised negative-X bracket buttress (coplanar at `Z = 460.0 mm` with `stratos_shell_fore` and `stratos_shell_aft` outside the modeled seat) and across the flat pocket floor outside the modeled 64 × 6 mm seats.

At `7e501f5` relieved the bracket buttress by 0.80 mm (`0.800 mm` minimum vertical clearance to both shells while retaining all 54 `Cassette bracket` end-plane vertices flush within 1 µm), recessed the pocket floor by 1.50 mm and machined two defined `64 × 6 mm` beveled contact pads centered at `Y₀ ± 5.0 mm` (`1.500 mm` aft/outboard relief, `2.350 mm` film-channel clearance, `10.6456 mm` minimum M12 blind-hole roof). Removed both transfer shells and `stratos_return_film` from allowed shoe overlaps in `lower_return.py` and added explicit relief and bracket-vertex checks plus negative tests in `return_audit.py` and `test_return.py`. Two independent Blender 5.3.1 builds matched all four mesh digests (1,072 triangles, 66.76% UV coverage, 0 overlaps, `0.651069 kg`, 46.95 g lighter than `stratos_shoe`) and all nine inspected RGB views at zero pixel difference.

Promoted and audited the 1,446-case translated-wave grid (`tests/inspect_return_grid.py`, `tests/validation/return_grid.json`), confirming that while raising both center screws to 5.0 kN holds `222.54 N` at phase 0, shifting the 56 mm wave by 180° (`phase4`) collapses adjacent 4.5 kN pitch compression to `9.07 N` (damaged) and `9.23 N` (intact) at 36 elements per pitch with ~25% dry stations. Regenerated `return_cases.json` under `OPENBLAS_NUM_THREADS=1` after full staged replay flagged a 0.01 nJ `work_nJ` BLAS rounding mismatch on four `wave2` cases. Verified live Blender 5.3.1 MCP (via the installed background MCP command) inspecting `STRATOS_MASTER.blend`, `STRATOS_RETURN_SOURCE.blend` and `STRATOS_RETURN.blend`, and native BeamNG 0.41 MCP at the menu with zero vehicles. Full staged evidence replay (`evidence.py --stage`), read-only audit (`evidence.py`), `return_audit.py --compare`, `inspect_return_grid.py --check` and all 106 unit tests passed. Keep Phase 03 open with no torque release or game deployment.

## 2026-12-25 · First lower return review corrections

Gemini 4 Neon over Antigravity scored `41b8a59` at `8.5/10`. Addressed all six findings: aligned the aluminum return loft end planes directly to `[A, LEFT, RIGHT, B]` over `z ∈ [-6, 0] mm` (matching modeled `depth(x)` to `0.000 mm`, `4.0968 mm` horizontal bracket separation, `0.652291 kg`, 45.73 g lighter than `stratos_shoe`, `67.13%` UV coverage); lowered the scene Z cull floor to `-1.0 m`, extended root gauges out to `y = 15.8 mm` (`510` pairs/half), added inboard (`1.4172 mm`) and step-wall (`2.800 mm`) relief checks, retained `stratos_stepped_shoe` in both 22-piece cover-pack obstacles, and raised `seat.png` lift (`+38 mm`) so both machined pads render unobstructed; added `inputs` SHA-256 provenance and exact expected key-set validation to all three primary load JSONs, added `--stage` path resolution to `inspect_return_grid.py`, wired full 1,446-case grid replay into `return_audit.audit(..., replay=True)` / `evidence.py --stage`, extended `evidence.py`'s mid-replay mutation check to `tests/inspect_*`, added negative tests for stale primary inputs, missing keys and tampered non-`phase4` grid entries; updated `renders/return/fit.png` with explicit `phase 0` labeling and the `180°` shifted (`phase4`) `9.23 / 9.07 N` callout; appended `collar` and `return` staging commands to `README.md`; and documented world vs local coordinates, thickened-plateau (`56.99 MPa`) vs `-264.09 mm` step-off (`105.64 MPa`) behavior, integral-casting root-fillet intent and the `2.36%` inboard-lip compliance approximation. Two independent Blender 5.3.1 builds matched all four mesh digests and all nine RGB PNGs at zero pixel difference. Full staged evidence replay (including all 500 primary cases and 1,446 grid cases), ordinary audit and all 106 tests passed. Keep Phase 03 open.

## 2026-12-25 · Second and final lower return review corrections

Gemini 4 Neon over Antigravity scored `1144dc3` at `8.8/10`, catching extrapolated aluminum bevel beaks outside `[A, B]` and a `0.850 mm` unbonded ramp gap caused by projecting `z = +BREAK` onto the `z0 = 0` plane. Replaced the single-plane loft with an oriented 4-station manifold solid (`loft_return`) across `[A, LEFT, RIGHT, B]` so the top root spans `[A, B]`, the bottom seat spans `[LEFT, RIGHT]`, and the inner metal face matches `stratos_return_film` across both ramps and the plateau with zero beaks outside `[A, B]` (`56` zero-error `ramp_film` pairs per half, `4.5218 mm` horizontal bracket separation, `1,128` triangles, `66.86%` UV coverage, `0` overlaps, `0.652211 kg`, 45.81 g lighter than `stratos_shoe`). Also added `--stage` parent-path switching to `lower_return.py` and `README.md`, added transitive provenance (`transfer.json`, `vehicle_spec.json`, `section.py`, `linkage.py`) to `return_load.py` and `inspect_return_grid.py`, enforced exact `sub=36` worst-case key-set validation in `inspect_return_grid.validate()` with negative tests in `test_return.py`, and updated the cover-sweep comment. Two independent Blender 5.3.1 builds matched all four mesh digests and all nine RGB PNGs at zero pixel difference. Full staged evidence replay, ordinary audit, `return_audit.py --compare`, `inspect_return_grid.py --check` and all 106 unit tests passed. Keep Phase 03 open. No third review.
