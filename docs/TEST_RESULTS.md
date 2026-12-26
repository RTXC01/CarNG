# Phase 03 · Integral internal cover ribs and lower-corner gusset · 26 December 2026

[Study](COVER_RIBS.md) · [Fit report](../tests/validation/cover_ribs.json) · [74 primary, ablation and convergence cases](../tests/validation/cover_ribs_cases.json) · [1,812-case 16-bolt wave grid](../tests/validation/cover_ribs_wave.json) · [Calibrated elevation](../renders/cover_ribs/fit.png)

Rechecked environment before staging: Windows 11, Python 3.14.3, Git 2.53.0.windows.1, NumPy 2.4.4, local SciPy 1.18.1 with `OPENBLAS_NUM_THREADS=1`, Pillow 12.2.0, Matplotlib 3.10.9, Blender 5.3.1, and ~397 GB free on `C:`. Live Blender 5.3.1 MCP inspected `STRATOS_MASTER.blend` (1,084 objects), `STRATOS_END_CLAMP.blend` (14 objects), `STRATOS_COVER_RIBS_SOURCE.blend` (5 objects, 6 texts) and `STRATOS_COVER_RIBS.blend` (5 baked meshes, 0 texts, 1 UV layer `"Cover ribs"`, 3,276 triangles) read-only without disturbing the active scene (`is_dirty: false`). BeamNG was not launched for this packaging/structural milestone; no game files modified or mod deployed.

Two independent Blender 5.3.1 builds (staged and standalone against saved parents) matched all 5 part geometry digests (`3,276` triangles: `2 × 1,500` rib grids, `2 × 108` corner gussets, `60` corner film; `26.49%` UV coverage, `0` overlaps, `1.122100 kg`) and all nine RGB PNGs (`installed`, `elevation`, `fore_inside`, `aft_inside`, `corner_detail`, `raking`, `section`, `exploded`, `fit`) at zero pixel difference. Against `1,096` screened objects in the registered vehicle scene, all 5 parts passed with zero unintended overlaps, `194` opposed root pairs per rib grid (`0.24 µm` fore, `0.00 µm` aft), `216` opposed gusset/film pairs per side (`432` total: `44` `z_wall` at `−0.03 µm`, `24` `x_wall` at `0.00 µm`, `40` `arc_wall` across all 5 `INNER_CORNER_XZ` shell facets at `−0.08` to `+0.27 µm`, `50` `film`, `18` `x_film`, and `40` `arc_film` all at `0.00 µm`), 96-phase two-sided full-pitch rotating gear clearances of `5.9998 mm` (ribs) and `9.0700 mm` (gussets), synthetic `+7 mm` inward gear intrusion detection, and clear 25-piece fore and aft cover-pack `90 mm` bench extraction sweeps after 44 external disconnects.

Across all **1,886 coupled 16-bolt states** (`74` primary/ablation/convergence cases in `cover_ribs_cases.json` plus `1,812` 8-phase `56 mm` waviness cases across 6 symmetric cold/hot scatter corners in `cover_ribs_wave.json`, including `84` worst-case refinements at 36 elements/pitch across all 6 extrema), maximum residuals were `0.0 N` assembled, `0.0 N` plate axial balance, `0.04 nJ` Clapeyron work error and `0.0 pm` recovery error. The internal zero-rib control (`ctrl_end16`) reproduced `end_clamp_cases.json` (`52.12 MPa` positive / `104.59 MPa` reverse / `10.43–10.50 mrad` fore idler tilt) to `< 0.001 MPa`. Combining the 34-bar rib truss with the inward corner gusset (`ribbed16`, `b_eff = 42 mm`) cut nominal damaged positive peel from `52.12` to `18.35 MPa` (`18.13 MPa` on `1.5 mm` plate, `18.35 MPa` on 100 patches), cut reverse peel from `104.59` to `26.58 MPa` (`26.70 MPa` on `1.5 mm` plate, `26.64 MPa` under `60 mm` `X-` void), cut fore idler tilt from `10.43 / 10.50` to `2.04 / 2.06 mrad` (`1.44 / 1.42 mrad` at `50/50`), cut fore output tilt from `9.05` to `2.02 mrad`, and halved reverse shoe pad lift from `0.456` to `0.222 mm`. Ablations confirmed necessity (`gusset_only`: `52.13 MPa` pos / `10.50 mrad` tilt; `ribs_only`: `88.55 MPa` rev corner spike / `85.11 MPa` `X-`), and conservative stiffness bounds (`narrow_flange`: `27.63 MPa` rev / `2.21 mrad`; `uncoupled` zero-flange lower bound: `38.97 MPa` rev / `4.44 mrad`) preserved monotonic ordering. Hot proud peak bolt tension stayed at `9.999–10.003 kN` (`90.48–90.50 MPa` seat, `499.82 MPa` combined). In the 1,812-case wave grid at 36 elements/pitch, cover stiffening eliminated full-pitch waviness unloading even at `±5 µm` flatness (`286.23 N` minimum at `4.5 kN` uniform, `547.34 N` on `X-`, `8.783 kN` hot bolt, `14.34%` max dry; `648.53 N` at `5.0 kN` uniform, `8.98%` max dry), while `±2 µm` flatness raised minimum pitch compression to `1,113.29 N` (`1,302.43 N` on `X-`, `8.516 kN` hot bolt, `227.31 MPa` thread shear, `76.76 MPa` seat, `3.45%` max dry) at `4.5 kN` uniform and `1,503.44 N` (`1,626.89 N` on `X-`, `2.76%` max dry) at `5.0 kN` uniform. All **124 unit tests** (including 9 tests in `tests/test_cover_ribs.py` covering layout invariants, all 3 plate rigid-body modes, `dual_strip`/`inward_strip` identity, zero-rib control reproduction, live coarse solver replay, overlay tamper and mesh/load fault injection), standalone comparator (`cover_ribs_audit.py --stage --compare`), full staged evidence replay (`evidence.py --stage`) and read-only audit (`evidence.py`) passed. No Stratos JBeam or in-game simulation exists.

# Phase 03 · Output-end collared rail (16-bolt perimeter) · 25 December 2026

[Study](END_CLAMP.md) · [Fit report](../tests/validation/end_clamp.json) · [25 µm seat masks](../tests/validation/end_clamp_seats.json) · [66 primary cases + hold-down control](../tests/validation/end_clamp_cases.json) · [1,803-case wave grid](../tests/validation/end_clamp_wave.json) · [Calibrated elevation](../renders/end_clamp/fit.png)

Rechecked environment before staging: Windows 11, Python 3.14.3, Git 2.53.0.windows.1, NumPy 2.4.4, local SciPy 1.18.1 with `OPENBLAS_NUM_THREADS=1`, Pillow 12.2.0, Matplotlib 3.10.9, Blender 5.3.1, and 397.29 GB free on `C:`. Live Blender 5.3.1 MCP inspected `STRATOS_MASTER.blend` (1,084 objects), `STRATOS_COLLAR.blend` (24 objects), `STRATOS_RETURN.blend` (4 objects), `STRATOS_END_CLAMP_SOURCE.blend` (14 objects, 4 JSON texts) and `STRATOS_END_CLAMP.blend` (14 baked meshes, 0 texts, 1 UV layer `"Output end rail"`, 6,448 triangles) read-only without disturbing the active scene (`is_dirty: false`). BeamNG was not launched for this packaging/CAD milestone; no game files modified or mod deployed.

Two independent Blender 5.3.1 builds (including the standalone `README.md` sequence against saved parents) matched all 14 part geometry digests (`6,448` triangles, `41.12%` UV coverage, `0` overlaps, `0.316618 kg`), all six `25 µm` bearing seat masks (`207,056–207,144` pixels, `129.41–129.47 mm²` common flat area per joint) and all nine RGB PNGs (`installed`, `elevation`, `detail`, `raking`, `nuts`, `end`, `exploded`, `access`, `fit`) at zero pixel difference. Against `1,091` screened objects (Z cull floor `-1.0 m`, Y band `Y₀ ± 220 mm`), all 14 parts passed with zero unintended overlaps, `17.702 mm` minimum clearance to `Main longeron`, `849.99 µm` global `X-` relief to `stratos_bond`, `210` opposed root pairs per rail half (`0.00` to `0.36 µm` error), `72` opposed clamp-face pairs per joint (`< 1 µm`), `> 0.39 mm` rail and `> 0.09 mm` nut radial bore clearances, and `+2.00 mm` protrusion. All six `X-` bolts passed `80 mm` straight access prisms, `42 mm` continuous SAT triangle sweeps (driver, collared socket, co-moving `nut + keyed socket` against obstacles including the opposed driver, and screw) and `480`-stroke indexed ratchet bounds (`≥ 5.000 mm` single-arm `-Z` handle clearance on all 12 positions, `1.999 mm` shaft and rotating-nut clearance, `52 µm` driver, `103 µm` socket, `40 µm` bore) **with `primary` installed**, with finite fore `Cooling run` withdrawal ceilings of `66.15–135.52 mm` (`end_5..end_0`), while negative controls caught sharp-bit and deep-socket collisions at `0.0 mm`. All 10 idler bolts reproduced `collar_motion.json` identically with `primary` removed; both 23-piece cover packs cleared `90 mm` bench extraction with `stratos_stepped_shoe` retained after 44 disconnects; all saddle drop sweeps (`70 mm` anchors/rings, `220 mm` fork) cleared; and a synthetic `X-` shell intrusion was detected.

Across all **1,872 coupled 16-bolt states** (`66` primary cases and `3` secant-calibrated `2,500.0 N` hold-down control states with per-rail-row force/twist balance verification in `end_clamp_cases.json` plus `1,803` 8-phase `56 mm` waviness cases across 6 symmetric cold/hot scatter corners in `end_clamp_wave.json`, including `75` worst-case refinements at 36 elements/pitch across all 6 extrema), maximum residuals were `0.0 N` assembled, `1e-7 N` plate axial balance, `0.08 nJ` Clapeyron work error and `0.0 pm` recovery error. The internal `10-bolt` control reproduced `return_cases.json` (`105.64 MPa` reverse / `128.32 MPa` positive) to `< 0.001 MPa`. Adding the 6-bolt `X-` rail cut positive global peel from `128.32` to `52.12 MPa` (`52.53 MPa` on `1.5 mm` plate, `47.58 MPa` on `X-`) and cut `X-` reverse peel from `82.84` to `60.16 MPa`, while surviving a `60 mm` missing-film defect directly on `X-` (`52.61 MPa`, `52.63 MPa` dual-void). Fore idler tilt stayed `10.43–10.50 mrad` (`10.22–10.52 mrad` across all damage states). Hot proud peak bolt tension stayed at `10.043 kN` (`90.98 MPa` seat, `507.10 MPa` combined). The equilibrium-verified discrete vertical shoe hold-down control (`holddown_control`, `hd_draw = 257.40 µm`, `2,500.0 N` exact mean unloaded preload, `0.0 N` balance, `≤ 0.03 nJ` work error) confirmed local split prying (`171.74 MPa` unloaded, `185.14 MPa` reverse, `201.78 MPa` positive). In the 1,803-case wave grid at 36 elements/pitch, `±5 µm` waviness still collapsed idler pitch compression to `0.00 N` (`4.5 kN` uniform) and `9.09 N` (`5.0 / 4.5 kN` center-boosted), whereas `±2 µm` flatness retained `662.75 N` minimum across all 16 pitches (`1,175.92 N` on `X-`) at `4.5 kN` uniform draw (`8.557 kN` hot bolt, `228.41 MPa` thread shear, `77.35 MPa` seat, `6.22%` max dry) and `1,050.15 N` (`1,566.46 N` on `X-`) at `5.0 kN` uniform draw (`9.099 kN` hot bolt, `4.49%` max dry). All **115 unit tests** (including 9 tests in `tests/test_end_clamp.py`), standalone comparator (`end_clamp_audit.py --stage --compare`), full staged evidence replay (`evidence.py --stage`) and read-only audit (`evidence.py`) passed. No Stratos JBeam or in-game simulation exists.

# Phase 03 · Stepped shoe and lower return · 25 December 2026

[Study](RETURN.md) · [Fit report](../tests/validation/return.json) · [500 primary cases](../tests/validation/return_cases.json) · [1,446-case wave grid](../tests/validation/return_grid.json) · [Calibrated elevation](../renders/return/fit.png)

Rechecked environment before staging: Windows 11, Python 3.14.3, Git 2.53.0.windows.1, local SciPy 1.18.1 with `OPENBLAS_NUM_THREADS=1`, Blender 5.3.1, BeamNG 0.41, 3,538,284 KiB free of 14,459,512 KiB RAM, and 414.81 GB (386.32 GiB) free on `C:`. Live Blender 5.3.1 MCP inspected `STRATOS_MASTER.blend` (1,084 objects), `STRATOS_RETURN_SOURCE.blend` (4 objects, 3 texts) and `STRATOS_RETURN.blend` (4 baked meshes, 0 modifiers, 1 UV layer `"Output return"`, 1,128 triangles). Native BeamNG MCP on `http://127.0.0.1:29292/mcp` responded at the menu with zero vehicles (`level: ""`, `vehicleCount: 0`). No game files modified or mod deployed.

Two independent Blender 5.3.1 builds matched all four part geometry digests (1,128 triangles, 66.86% UV coverage, 0 overlaps, `0.652211 kg`, 45.81 g lighter than `stratos_shoe`) and all nine RGB PNGs at zero pixel difference. Against 1,077 screened objects (with the Z cull floor lowered to `-1.0 m`), `stratos_stepped_shoe` passed with zero unintended overlaps (with both transfer shells and return film disallowed), `0.800 mm` minimum buttress clearance below both shells, all 54 `Cassette bracket` end-plane vertices flush within 1 µm, `4.5218 mm` horizontal X gap to the 4-station return extensions (bounded strictly within `[A, B] = [-264.0, -114.0] mm`), `68` zero-error ray pairs per machined `64 × 6 mm` pad, `1.500 mm` aft and outboard pad relief, `1.4172 mm` inboard bevel clearance, `2.800 mm` step-wall clearance, `2.350 mm` center film-channel clearance, `510` root pairs per half (out to `y = 15.8 mm`), `231` plateau film-land pairs per half, `56` zero-error ramp film-land pairs per half (with verified absence of metal below the film ramp edge), `33` ramp/plateau film-height pairs (`-0.0281` to `+0.0234 µm`), `10.6456 mm` minimum M12 blind-hole roof and `0.0991 mm` minimum radial anchor fit. Vertical removal sweeps cleared for anchors, rings and fork (with a 1 mm upward fork intrusion detected), both 22-piece cover packs cleared 90 mm bench extraction with `stratos_stepped_shoe` included among the obstacles after 41 removals, and all ten indexed collared-fastener stations reproduced `collar_motion.json` (`0.470 mm` minimum handle bound).

Across all 500 primary coupled cases (`return_cases.json` 160, `return_sensitivity.json` 196, `return_paired.json` 144 — all carrying `inputs` SHA-256 provenance and validated against exact expected key sets), maximum residuals were `0.0 N` assembled, `1e-7 N` plate balance, `0.06 nJ` work error and `0.0 pm` recovery error. Nominal damaged reverse peel dropped from 173.89 to `56.99 MPa` inside the thickened plateau (world `X = -226.24 mm`) and `105.64 MPa` at the un-thickened `-264.09 mm` step-off (`104.79 MPa` on 1.5 mm plate), positive peel rose from 125.49 to `128.32 MPa` (`127.48 MPa` on 1.5 mm plate), reverse pad lift remained `0.458–0.460 mm` and fore idler tilt remained `10.43–10.50 mrad`. Under the 5.0 / 4.5 kN paired-center draw, the 1,446-case translated-wave grid (`1,428` at 12 elements + `18` worst-case refinements at 36 elements, now replayed in full inside `evidence.py --stage` with staged path binding) confirmed a collapse to `9.07 N` (damaged) and `9.23 N` (intact) minimum pitch compression at `phase4`, up to `25.41%` dry stations and `9.478 kN` peak bolt tension. All **106 unit tests** (including 7 tests in `tests/test_return.py` covering taper, zero-drop identity, virtual work, rigid shift and fault injection on mesh reliefs, stale primary inputs, missing keys, altered non-`phase4` grid entries and lost reserves), the full staged replay (`scripts/automation/evidence.py --stage`), ordinary read-only audit (`evidence.py`), standalone comparator (`return_audit.py --compare`) and grid validator (`inspect_return_grid.py --check`) passed. No Stratos JBeam or in-game simulation exists.

# Phase 03 · Final collar corrections · 19 December 2026

The [840 spatial tests](../tests/validation/collar_spatial.json) cover ten gap fields and seven per-screw draw patterns at three temperatures with intact or damaged film and both torque directions. All 48 common controls agree with the fine uniform run to 0.00011 in the reported units. All 99 unit tests passed. Changing the handle reach, bar radius, socket clearance, probe or input fingerprint causes the motion audit to reject the earlier report. The 90 mm reach and 12 mm radius failed against the fork in Blender. Two nominal runs reproduced the saved bounds.

All [18 resolution checks](../tests/inspect_collar_grid.py) passed. Under the 56 mm wave, the coarse positive reaction declines to zero at both fine seat resolutions. The lower-center screw remains in tension. This is a failing design condition captured by a passing regression test. See the [refinement table](COLLAR.md#spatial-fit-and-individual-screw-loads). No torque or game validation.

# Phase 03 · Collar review corrections · 18 December 2026

All 97 tests, the staged replay, ordinary audit and image comparison passed. Additional regressions check a spoke against analytic tip compliance, 780 combinations and a missing grid case, a 480-stroke indexing schedule, a deliberately coarse ratchet, separating projections, penetration and mixed master, transfer, saddle, flange and control-report identities. The [supplemental study](COLLAR.md) uses 540 factorial cases plus 240 refinements. Maximum changes between matched resolutions were 5.995 N bolt load and 0.569 MPa seat pressure. The original 364 load case outputs remain identical. The nominal helical sweep preserves 40 micrometres at the smooth bore proxy and at least 470 micrometres at the handle. No loaded thread or ratchet mechanism has been validated.

# Phase 03 · Integral collars · 18 December 2026

[Reproduction](../README.md) · [Decision and inspected views](COLLAR.md) · [Assembly measurements](../tests/validation/collar.json) · [Contact sweep](../tests/validation/collar_load.json)

All 93 unit tests passed with one BLAS thread. The nine new tests cover rigid rail modes, analytic cantilever response, both moment axes, quadrature, direct versus condensed root equilibrium, artifact integrity, invalid tool and solution records and a damaged replay. The staged calculation includes 160 paired runs per hardware set, 32 shank-stiffness variants and 12 patch refinements. All 24 digests and ten RGB images matched on two builds. The one-sided handle clears the five lower-front positions and the aft gearbox restriction after removing the primary. No BeamNG spawn, dynamics or deformation claim. Cold face separation and reverse peel remain open.

# Phase 03 reinforced transfer evidence ? 17 December 2026

[Geometry](../tests/validation/transfer.json) and [two-plate results](../tests/validation/bond.json) passed staged and committed audits. The [study](BOND.md) records method and limits. Checked 576 flare seating rays, 288 gear-to-film pairs, 768 neighboring gear-to-flare pairs and the prior travel, joint, driver, seal and withdrawal checks. No sampled rotor clash. Rigid after-stack tip reserve remains 0.4173 mm. The [annulus check](../tests/inspect_annulus.py) found 1,440 mating face hits within 0.24 ?m. All 58 tests passed, including a face exchange and a closed-form contact case. Reviewed 21 PNGs, including alternate light and overlay. The unfastened view now moves the complete 19-piece assembly. The narrow film UVs require finishing. No BeamNG vehicle test.

# Phase 03 idler evidence • 2026-12-16

Resumed a clean e929b13. Verified both roots, 458.15 GiB free disk, 2,644,812 KiB free of 14,459,512 KiB, Blender 5.3.1, BeamNG 0.41.0.0.332972, Python 3.14.3, NumPy 2.4.4 and Git 2.53.0.windows.1. SciPy 1.18.1 was installed under ignored builds/solver. The live Blender MCP read the clean master and the production library. Its CLI helper could not locate the Store executable under the name blender. Used the project launcher for isolated Blender builds. Native get_status returned no level and zero vehicles throughout the checks. No game files changed. No Stratos JBeam exists for driving, damage or matched benchmark tests.

Review correction at 2bf061d, promoted at 88706f6. All 26 unit tests and the read-only evidence audit passed. The [updated study](IDLER.md) evaluates 20 cases and records the severe pressure failure for the 36 mm bore. The extended motion check adds 768 poses with 130, 150, 170 and 320 µm strokes on both sides. Rechecked the 2 mm material band on all six seal faces. The 320 µm case is an assumed envelope. No hot hardware was tested.

The [latest assembly](../tests/validation/transfer.json) has 25 manifold meshes, 19,880 vertices, 39,764 triangles and 68.90% atlas coverage. Inspected 14 rendered views including the separate idler and exploded supports plus the overlay. Checked five driver poses, 96 pitch samples at center, 192 shifted poses, 20 local rotor/support pairs, 192 land and backing probes, intentional overtravel both directions and the prior fault tests. See [elastic cases and fit assumptions](IDLER.md). Earlier evidence below applies to historical binaries.

Replayed 2bf061d in builds/repro-revised-20261216183839 against the revised staged binaries and reports. All 20 numerical results, the reopened geometry digest, materials, UVs, mass, driver, contact and travel measurements matched. Inspected the new renders directly. The pixel replay below pertains to the earlier revision.

The clean checkout of eb4f6d4 reproduced all nine elastic cases. Blender rebuilt both transfer files with the same geometry digest and measurements, and every one of the 15 decoded RGB comparisons matched exactly. The replay excludes binary file identities.

## Earlier Phase 03 transfer evidence • 2026-12-16

Started from a clean d889929. Rechecked the game and user paths, BeamNG 0.41.0.0.332972, Blender 5.3.1, Python 3.14.3, Git 2.53.0.windows.1, 1,965,360 KiB free of 14,459,512 KiB and 473.28 GiB free disk. Used seven threads for background Blender. Live Blender MCP at both inspections showed the unmodified e1eb1eba master, 1,084 objects. Native BeamNG get_status before and after the asset work returned no level, zero vehicles, time scale 1. No deployment, simulation, telemetry, damage, stability test or new official comparison.

The [transfer report](../tests/validation/transfer.json) covers both reopened files. The production copy has 23 manifold meshes, 19,880 vertices, 39,764 triangles, seven studio materials and 72.46% shared UV tile coverage without detected overlap. Five commanded driver angles, 128 input rays, 192 mesh-pair, 1,728 rotor-to-support and 576 rotor-to-cover samples passed. The half-pitch error was detected at both meshes. See [loads and limits](TRANSFER.md). Reviewed [assembled](../renders/transfer/hero.png), [front](../renders/transfer/face.png), [rear](../renders/transfer/aft.png), [top](../renders/transfer/top.png), [bare train](../renders/transfer/train.png), [exploded](../renders/transfer/exploded.png), [closed](../renders/transfer/case.png), [open](../renders/transfer/open_case.png), [raking](../renders/transfer/raking.png) and [overlay](../renders/transfer/overlay.png) views.

After deterministic face ordering, clean replay of 3e1df52 matched the geometry record and decoded RGB for all ten images. Local log in builds/repro-transfer-20261216130213/builds/transfer-replay.log. Eighteen fast tests cover both the master and the transfer. No rerun of vehicle suspension poses was needed for an independent insert at unchanged stations. The previous master checks remain in the audit.

## Transfer review corrections

The final corrections at 0d7b5e0 passed the clean checkout audit, all 18 tests and the geometry replay in builds/repro-final-20261216181143. The revised covers have zero detected non-adjacent self-crossings, with 288 carrier seating rays on the expected planes. The separate end stress test checks the return land and both output necks. Measured tip margin after stack is 0.4173 mm. Inspected both [closed](../renders/transfer/case_raking.png) and [open](../renders/transfer/open_raking.png) under grazing light, and the [inside wall](../renders/transfer/inside.png). The eight images that omit the covers matched the preceding revision at zero RGB difference. The five cover views were visually checked and hashed. The final clean checkout replay omitted rerendering.

The clean checkout of 994179c passed all 17 tests, the evidence audit and the revised geometry replay including normal vectors. All ten rendered and annotated PNGs matched at zero maximum decoded RGB difference. The local log is builds/repro-review-20261216175718/builds/transfer-replay.log.

After resuming, both MCPs responded and the master was still clean. Free memory was 1,346,388 KiB and disk space 506,996,436,992 bytes. The gearbox coupling in both files agreed with the 60 mm bore, 92 mm land and 25 mm engagement measured against the original master. Each of the 96 steps now covers 18 additional rotating interfaces. Equal-radius proxy faults were detected on all 12 affected parts. The original cases and the revised [overlay](../renders/transfer/overlay.png) use unchanged shaft axes.

The cover shading now uses rounded-box normals. The production bake preserves existing custom normals. Reopened source and production corner vector components agreed within the 0.0003 limit, with zero measured maximum difference at seven decimal places. The production digest includes all corner components rounded in units of 0.0001. A negative test substituted a perpendicular unit vector in memory and detected the change. The master’s coarse corner silhouette is still visible.

# Phase 03 evidence • 2026-12-16

The [geometry report](../tests/validation/blockout.json) and [audit](../tests/validation/evidence.json) now refer to master e1eb1eba. The earlier Phase 02 measurements below are historical. See b6c2a7c for their files.

- Blender MCP 5.3.1 reopened 1,084 objects across 20 collections, 905,416 evaluated vehicle triangles and four packed references. Confirmed the signed pinion station, 22-tooth transfer, 27 editable fuel module objects and rear-mid powertrain. The live master remained clean. Native BeamNG get_status returned the menu, zero vehicles, time scale 1 at both checks. Verified game 0.41.0.0.332972, Windows game and user paths, Python 3.14.3 and Git 2.53.0.windows.1. Initial free RAM 969,592 KiB of 14,459,512 KiB, C drive 509,712,039,936 bytes free. Used limited-thread CPU rendering. No Stratos simulation, deployment or game-file changes.
- Exterior bounds and crown gaps held at Phase 02 values. Passed all 48 fixed cases and 468 front and 392 rear moving wheel screens, with no tested surface overlaps. Front and rear damper-to-rail minima were 41.198 and 22.316 mm. Rear tire-to-damper reached 47.095 mm. Shaft-to-sump and shaft-to-link reached 31.198 and 205.771 mm. Roof braces reduced helmet clearance to 61.55 mm. See [shaft report](../tests/validation/rear_shaft.json) and [load model](../tests/validation/packaging.json).
- No reported obstructions in the four bolt access boxes or the combined pack drop. Required contact checks and fluid clearance screens passed. The two coolant runs and fuel feed reached 18.145, 16.923 and 13.313 mm. See [interpretation and limits](PACKAGING.md).
- Inspected all six exterior views, raking light, cutaways, four overlays and separated layers. Fourteen master views at 22 samples. Eight hero repeats at 40% and two samples showed zero maximum decoded RGB difference. The [production bake](../tests/validation/production.json) was reopened and rendered in the same studio. It has 1,424 vertices, 2,740 triangles, five slots and one UV set covering about 60% of the tile. The bake checked manifold edges, nonzero geometric and UV triangle areas, in-bounds coordinates and triangle UV overlap.
- Nine fast tests cover replay, mounting centers, adverse shaft stops and angles, stale allowances, the legacy stack, mass balance, preview changes and deliberate clearance, connection and tool errors. Run `python tests/test_packaging.py -v` and `python scripts/automation/evidence.py`.

A clean checkout of 96775f8 reproduced the calibrated crops, comparisons, analytical reports and saved geometry (excluding the binary digest), matched production counts and rendered all 14 full master views with zero maximum RGB difference. The replay log is local in builds/repro-p3-20261216122719/builds/replay.log. Exact pixels are host-specific.

## Phase 03 review regression

Clean replay of 72e9c4d in builds/repro-p3-20261216123520/builds/replay.log matched all 14 full master views and the production preview at zero maximum decoded RGB difference. The reopened fuel modules matched exactly in transform, 1,424 positions, 2,740 triangles, 8,220 UV corners, 8,220 corner normals, five slot names and 2,740 material indices. Blender detected both deliberately changed mesh coordinates and UVs. The nine-test suite rejects a one-pixel preview error, a 744 mm compression stop, a 790 mm extension stop, stops inside the design allowance, a false torque-stay connection and a false fuel route. The subsequent 24dea24 check of the master reproduced the same parsed geometry data under stricter object inventory checks. A clean checkout of that revision passed the fast suite and evidence audit.

# Phase 00–02 evidence • 2026-12-15

## Environment
Windows 11 Home 10.0.26300, Ryzen 7 8845HS, 16 logical processors, Radeon 780M driver 32.0.32029.2010. System reported 14,459,512 KiB visible RAM and 1,826,788 KiB free at initial inspection. C drive free 301,669,371,904 bytes. Used CPU Cycles with limited threads. Python 3.14.3, Pillow 12.2.0, NumPy 2.4.4, Git 2.53.0.windows.1, Node 24.13.1. Both game paths in AGENTS.md exist.

Blender Store 5.3.1 live MCP and background launcher both executed Python. No JBeam Editor module or extension found. [Official v0.2.6 release](https://github.com/BeamNG/Blender-JBeam-Editor/releases/tag/v0.2.6) lists 5.3 as tested and flags configuration import issues. Local interoperability untested. No installation made.

BeamNG 0.41.0.0.332972 executable and running game. HTTP initialize confirmed beamng-game 1.0.0, protocol 2025-03-26. Inspected the 102 registered native tools including status, configuration, vehicle files, tree, damage, instability, screenshots and both Lua VMs.

## TT2 engineering sample
Native Gridmap V2, racetruck / tt2_spec, normal time and running physics, no driver commands. Loaded from the menu, replaced the stock spawn, sampled after settling, returned to the menu. Reference only, no impact run. [Data record](../references/engineering/tt2.json) and [sampling code](../scripts/beamng/benchmark.lua).

| Observation | Result |
|---|---:|
| Position XYZ at first stationary snapshot, m | −122.01243, −187.99464, 100.76702 |
| Speed at snapshot | 0.000124 m/s |
| Mean front minus mean rear hub Y magnitude | 3.19435 m |
| Nodes / beams / triangles in vehicle data | 1,093 / 6,003 / 1,481 |
| Sum of live node masses | 2,793.19 kg |
| JBeam file entries / chosen slot paths | 46 / 100 |
| Damage sum / instability events in buffer | 0 / 0 |

The initial vector at spawn was not recorded. No durability conclusion follows from an idle snapshot. Native screenshot retrieval first showed loading, then the stationary truck and paired spares. Visual inspection only, no official screenshots bundled. Log excerpt included a missing Gridmap track-builder items path and a vehicle-favourite metric error. No Stratos vehicle was loaded.

## Native evidence
Log started 2026-12-15 18:58:11 +0100, spawn at +1277.64873 s, stationary screenshot at +1414.77843 s. The [local log](C:/Users/audiu/AppData/Local/BeamNG/BeamNG.drive/current/beamng.log) may rotate. [Native screenshot](C:/Users/audiu/AppData/Local/BeamNG/BeamNG.drive/current/screenshots/mcp/wire_1797358906_2.jpg) is referenced locally and hashed in the TT2 record. Exact initial transform and velocity were not captured. No Stratos game run has occurred.

## Revised Blender master
See [saved-scene checks](../tests/validation/blockout.json), [render digests](../renders/progress/render_manifest.json) and [artifact verification](../tests/validation/evidence.json). The reports identify the exact master using SHA-256. Verified reopening in Blender 5.3.1 via MCP, including the two JSON texts and four packed view plates.

| Check | Result |
|---|---:|
| Objects / collections | 997 / 17 |
| Evaluated vehicle triangles | 878,148 |
| Overall L × W × H | 5,149.49 × 2,450.00 × 2,049.79 mm |
| Flare width | 2,328.76 mm |
| Wheelbase / track | 3,200.0 / 2,107.1 mm |
| Six tire diameters / widths | 990.423 / 342.900 mm |
| Lowest tread / belly pan above zero | 0.089 / 380.000 mm |
| Free span between spare sections | 183.1 mm |
| Static vertical crown gap at full bump, front / rear | 34.37 / 48.15 mm |
| Fixed-XY road wheel intersections | 0 of 48 cases |
| Fixed-XY rear axle and prop checks | 0 flagged contacts at −350, 0, +150, +300 mm |
| Static package surface checks | 9 volumes, zero contacts outside the mating-pair list |

## Motion tests
The original virtual vertical sweep missed a travel limit in the upper wishbone, a rear wheel-to-flare contact in crossed articulation and a link-to-bearer contact. Repositioned upper and lower pivots, adjusted rails, raised the envelope, moved the bearer and retested.

| Moving test | Worst sampled clearance |
|---|---:|
| 26 front heights × 9 steering angles × both wheels | 468 tire poses |
| 14 × 14 independent rear wheel heights × both wheels | 392 tire poses |
| Tire to body vertices, front / rear | 7.37 / 22.50 mm |
| Tire to damper proxy, front / rear | 76.53 / 45.83 mm |
| Wishbone centerline minus tube radius to tire annulus | 9.70 mm |
| Upper arm to shocks | 14.29 mm |
| Web to casing / barrel | 34.82 / 43.03 mm |
| Arm / knuckle to barrel | 25.95 / 33.30 mm |
| Outer CV to barrel radial clearance | 145 mm |
| Rear shaft to sump / links | 73.25 / 214.49 mm |
| Rear links to sump | 96.28 mm |
| Rear housing to spares / sump | 32.88 / 128.91 mm |

No tested moving surface pairs intersected. Maximum constraint residual below 0.000001 mm is numerical closure only. Distances are sampled proxies. The tightest front result needs a tire deflection and rim barrel check.

[Driveshaft report](../tests/validation/rear_shaft.json) includes a separate 27 × 27 rear articulation grid. Length ranges from 790.946 to 858.994 mm, 68.048 mm sampled plunge, ride 815.261 mm. The pinion joint reaches 34.612° and transfer joint 34.080°. Treat 40° and 100 mm in the script as provisional screening limits only. Joint selection and durability remain open.

## Renders and provenance
The special-mode sequence rendered a baseline, repeated that camera after layout, packaging, raking light, occupant fit and gear isolation, and compared decoded RGB at 40% and two samples. All five maximum differences were zero. Full set rendered at 100%, 22 samples. Reviewed six design views, alternate illumination, exposed chassis and isolated drive with four model contours registered against the drawing.


## Second review corrections
- Replaced fixed-axis guides with 12 steered front and eight rear heave and cross-axle guides. Evaluated the saved centers and axial widths against their stored poses. The fixed cylinder omits the outer CV, which sits inside the wheel. The solved test checks moving CVs, upright, arm web and pickup bridge proxies separately. The lower web intentionally meets its own pivot supports. The barrel screen uses a 194 mm minimum bore radius over the modeled barrel width. Peak outer CV angle 43.237°, hub shaft center distance 586.05–601.63 mm. No supplier capability assumed.
- [Occupant cutaway](../renders/progress/fit.png) represents one mirrored seating position. Minimum helmet clearances to frame, roof and head restraint were 76.29, 114.94 and 13.00 mm. Knee clearances after a 66 mm radius allowance were 41.37 mm driver and 81.81 mm passenger. The driver reaches both rim centers with 437–440 mm shoulder-to-grip span and 79.5–80.1° elbow angles. Hand targets are 18.02 mm inside the rim surface, foot targets 16.5 mm inside the pedal face. Both knees bend to an included 112.55°. Both horizontal forward eye rays cleared the tested objects. First downward hit at 6.7° in 0.1° increments on the hood extractor gives an approximate ground intercept 12.37 m ahead of the front axle. Peripheral vision and occupant dynamics remain open.
- [Drive section](../renders/comparison/drive_section.png) and [load screen](../tests/validation/drive_section.json) reflect the 24-tooth output train. The combined cassette sweep found zero contacts with 757 fixed objects after six removals. Check the [service assumptions](ENGINEERING.md) before interpreting this as an assembly procedure.
- A clean rebuild of bf2e82f matched its geometry report apart from master hash and matched front, side and top rendered RGB. The current audit now includes masks, order images, sources and reports. Scripts normalize CRLF to LF for hashing. Engineering JSON uses exact bytes.


## Clean index replay • 84782d4f
On this host the disposable checkout reproduced all eleven 100% 22-sample views at zero maximum decoded RGB difference. The measured report matched in full after excluding the Blender binary SHA-256. Regenerated calibration, comparisons and both analytical reports passed the manifest. The verifier rejected six corrupted report variants, each missing a guide, wheel, interference entry, occupant, or packed image, or carrying a false master hash. See the [replay script](../scripts/automation/reproduce.py).

## 2026-12-16 · Loaded carrier candidate c98a089

The staged and committed audits and 34 tests passed. The [coupled report](../tests/validation/support.json) covers 15 solutions with independently checked pressure compatibility and resultant. All 20 [prescribed cases](../tests/validation/idler.json) were also recomputed. Replaying the coupled study reproduced the report. A separate Blender geometry replay matched the promoted materials, normals, UVs, driver, positions, mass and contact results. Visual review of the 16 production images included the overlay and alternate lighting. No pixel replay claimed for this revision.

The [reopened mesh report](../tests/validation/transfer.json) has zero atlas overlaps, zero swept clashes and 39,764 triangles. The support checks include 192 outside foot probes, 384 neighboring gear comparisons, 192 near-stop positions and 768 limiting positions. The 750 µm extension leaves 1.250 mm sampled carrier gap. The [engineering record](SUPPORT.md) distinguishes those geometric checks from the failed distant-restraint and soft-foundation calculations. No in-game testing.

## Coupled support review corrections

The full-circumference regression confirms the first radial harmonic to within 0.0000051 mrad for all 15 cases. An 80 µm offset to the no-ring backing displacements with recomputed summary raised the indicated gap from 58.8546 to 138.8546 µm. A real rerun rejected the altered report. The genuine staged and ordinary audits and all 36 tests passed.

## Combined tolerances and seal edges

Blender reopened both promoted inserts. The only report additions were the axial seal track results. Both radial edge samples retain the 25 µm graphics gap and the full-width working track retains 45.8 µm axial reserve under the assumed stack. The combined grid minimum was 53.7104 µm and refinement gave 53.8202 µm. The full staged audit rejected a reconstructed 80 µm offset including its matching grid entry before publication. Every validation file retained its digest. A separate regression exercises rollback on a write failure. Genuine staged and committed audits and 39 tests passed.

## 2026-12-16 · Recessed cover ties

From d4335f2 verified the project, read-only game and current user paths, 518,267,584,512 free disk bytes and 3,051,524 free of 14,459,512 KiB RAM. Python 3.14.3, NumPy 2.4.4, SciPy 1.18.1 in builds/solver and one BLAS thread. Blender 5.3.1 MCP reported the clean metric vehicle master with 1,084 objects. Read-only library inspection confirmed 49 meshes including 16 post halves and eight screws in each insert. Four engineering snapshot texts in source, none in production. BeamNG 0.41.0.0.332972 responded on loopback 29292 with no level or vehicles. No Stratos JBeam or comparable in-game experiment yet. No deployment, driving, damage or stability claim.

The [housing study](HOUSING.md) and [reports](../tests/validation/housing.json) record 26 trials including both torque senses, four perimeter models, three discretizations and two lower-preload cases. Positive minimum post compression at nominal preload alone is insufficient to establish joint integrity. Six withdrawal paths encounter the primary housing. The [mesh report](../tests/validation/transfer.json) retains zero atlas overlaps, zero swept clashes, 4,608 additional gear/post checks and a minimum 4.2679 mm post-to-gear allowance after stack. Inspected 18 production renders and the overlay including alternate lighting, interior, extraction and isolated hardware.

The staged audit replayed the local fields, combined grid and plate solution before refreshing the manifest. The ordinary audit and all 45 tests passed. Rebuilding the transfer independently matched the entire inspection report apart from binary identities. All 19 images matched at decoded RGB level. A disposable index checkout of a25d5c6 passed the ordinary audit, all 45 tests and the fresh housing calculation with the solver directory on PYTHONPATH.

## Housing review corrections

At 71a9960 extended the housing report to 40 cases. Included six unloaded installations plus eight new loaded cases at ±50 µm total mismatch. The tighter trial gave 9.47 kN installed rim reaction and only 0.87 kN residual compression at the worst post under negative torque. Reduced preload lost one or two joints across every trial fit. Treat those results as warnings under the linear assumptions.

Checked external screw and driver cylinders and swept 12,256 triangles on 19 front parts together over 90 mm against external obstacles after removing the primary drive. The initial ray study missed tool conflicts with cockpit and bulkhead and assembly conflicts with the dog and cooling line. See [service study](HOUSING.md) for exclusions. Added regressions for a small obstacle between ray rings, full slab intersection, moving triangles including coplanar misses and corrupted service evidence.

Measured the reopened flat panels at |Y − 2.170| = 54 and 60 mm within 1 µm. For each triangle entirely on a panel, the angle between a corner normal and the unsigned Y axis was at most 0.00456° inside and 0.0191° outside on the front (321 and 319 triangles), 0.00306° and 0.00382° on the rear (102 each). Explicit planar normals gave the same packed geometry digest as before. The [raking view](../renders/transfer/closed_raking.png) still shows a local reflection at the projecting shaft. No visible improvement claimed. All 19 common images matched at decoded RGB level.

## 2026-12-17 ? Revised housing verification

The full staged calculation replay, ordinary audit and all 49 tests passed. Blender 5.3.1 MCP inspected the saved libraries without disturbing the new unsaved startup scene. The master has 1,084 objects. Both transfer files have 49 meshes including eight screws and sixteen post halves. Native beamng-game MCP 1.0.0 on loopback 29292 returned no level or vehicles on BeamNG 0.41.0.0.332972. No deployment or simulation.

## Final housing corrections

The service regression now allows a narrow obstruction between rays even when all eight ray bundles report clear. An unknown obstacle still fails validation. A second regression confirms that the maximum one-sided displacement exceeds plate thickness in every fine nominal-preload contact case and that reduced preload unloads a post at every fit and direction. The housing remains rejected for freeze. The [paired glossy-ray comparison](../renders/comparison/transfer_reflections.png) found maximum absolute channel differences of 79, 104 and 120 levels across the three light positions. The projecting shaft accounts for the nearby bright patch. All 51 tests passed.

## 2026-12-17 ? Reinforced housing review corrections

The [displaced-idler checks](BOND.md) cover 768 poses and 3,840 new pairs. Closest sampled distances were 30.019 mm to the film, 21.848 mm to the return carriers and 27.891 mm to the output carriers. A separate [radial check](../tests/validation/annulus.json) bounds the film above 30.018 mm and the four carrier gaps above 17.774 mm throughout rotation. The promoted-file Blender probe reproduced the saved measurements and hashes. All 21 images matched the previous checkpoint pixel for pixel in RGB. All 61 tests passed, including damaged clearance, annulus and contact records. The defect gives zero remaining bare gap locally in positive torque and at least 272.44 ?m in negative torque on the 2 mm grid. See [measurements](../tests/validation/bond.json).

## 2026-12-18 · Output saddle

The [geometry record](../tests/validation/saddle.json) and [60 paired trials](../tests/validation/saddle_load.json) accompany the [study](SADDLE.md). Two builds matched all six part digests. Inspected nine final views and the dimensioned rear projection. The fork passed manifold, nonadjacent surface, UV, shaft, socket and withdrawal checks. The injected aft intrusion was detected. Minimum sampled tapped-envelope reserve is 0.099 mm. The 1,926 fork triangles are covered by eleven descending volumes. Both 32 mm tool corridors clear.

The 32-interval quarter arc missed the 0.1% stiffness check. Using 128 intervals passed against 256. All 16 contact patterns are tested. The largest assembled residual was 4.5e−8 N or Nm, plate imbalance 3.27e−7 N and work discrepancy 2e−10 J. Minimum tie compression was 4.969 kN. All 40 earlier housing and 48 bonded cases reproduced with only the plate source hash changed. All 68 unit tests passed with SciPy enabled. These are geometric and numerical tests. The project still has no in-game vehicle.

## 2026-12-18 · Output seat review corrections

At 3c25c1f all 72 tests passed, including 64 synthetic contact sets, symmetry of the vertical terms, deliberate mismatched controls, invalid signed gaps and a stale staged diagram. Both rebuilt Blender assets retained their six geometry digests. All nine rendered images and the overlay matched in RGB. The [138 cases](../tests/validation/saddle_load.json) supersede the 60-case study. Maximum residual 8.5e−8 N or Nm, plate imbalance 3.27e−7 N, work discrepancy 2e−10 J and minimum tie compression 4.970 kN. Both full staged replay and ordinary audit passed with the matching regenerated PNGs. See [matched onset results](SADDLE.md).

## 2026-12-18 · Idler flange trial

The [fit report](../tests/validation/flange.json) covers four rail roots, 30 bore sections, 720 opposed fastener face pairs and 20 tool prisms. The deliberate fore wall intrusion was detected. Two builds matched all 24 mesh digests and nine images in RGB. Inspected both lighting setups, the exploded row, service projection, installed set, lower face, nuts and end view.

The [132 cases](../tests/validation/flange_load.json) include six intact controls matching the earlier fork results. Maximum assembled residual was 3.23e−8 N or Nm, plate imbalance 4.81e−8 N, work difference 3.26e−11 J and independent bare gap discrepancy 2.21e−17 m, rounded up. Verified mixed contact with known forces, temperature response, irregular integration widths and rejection of changed fit and load evidence. The full staged replay and ordinary audit passed. All 80 tests passed locally and in a fresh checkout from the index with the local solver. The latter also passed the ordinary audit and independent flange replay. No vehicle physics test was possible at this packaging stage. See the [limitations](FLANGE.md).

## 2026-12-18 · Separate clamp and face reactions

Checkpoint ec1604e supersedes the earlier single-force flange calculation. All 82 tests passed, including pressure moment, width sensitivity, mixed unilateral forces and corrupted service evidence. The 396-case replay, staged evidence audit, ordinary audit and standalone image comparison passed. Maximum assembled residual 4.05e−8 N or Nm, plate imbalance 4.79e−8 N, work difference 4.72e−11 J and independent bare gap discrepancy 3.16e−17 m. See the [revised limits](FLANGE.md).

The [service replay](../tests/validation/flange_service.json) reproduced both new RGB images and all measured contacts. Checked 40 straight strokes with the primary removed and retained the blocked sharp bit as a negative control. The modified fore pack has 13,744 triangles and the aft pack 13,672. Both sweep 90 mm in isolation. Obstructions in the vehicle still require disconnections.

## 2026-12-18 · Seat and service corrections

All 84 tests passed at 2ae0618. Uniform contact reproduces force divided by sampled area. A large imposed tilt lifts part of the footprint and reversing the sample order and tilt reflects the centroid. All 396 cases replayed under the default BLAS setting. The comparator accepts the observed 6.4e−14 J discrepancy, rejects 1e−11 J and rejects even a 1e−14 change in a displacement. The work residual must also remain below 1e−6 J independently. The [service record](../tests/validation/flange_service.json) retains all 20 full-turn and restricted envelopes and the disconnected cover checks. The [study](FLANGE.md) records the local pressure limits and residual service risks.
