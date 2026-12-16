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
