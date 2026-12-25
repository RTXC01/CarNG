# Phase 03 · Stepped shoe and tapered lower return

[Installed assembly](../renders/return/installed.png) · [Calibrated elevation and load summary](../renders/return/fit.png) · [Machined pads and relief](../renders/return/exploded.png) · [Editable geometry](../blender/master/STRATOS_RETURN_SOURCE.blend) · [Production assembly](../blender/production/STRATOS_RETURN.blend) · [Fit report](../tests/validation/return.json) · [Primary cases](../tests/validation/return_cases.json) · [Wave sensitivity](../tests/validation/return_sensitivity.json) · [Paired-center screen](../tests/validation/return_paired.json) · [Translated-wave grid](../tests/validation/return_grid.json)

**Retain the stepped shoe and tapered lower return for development. Keep Phase 03 open. Do not assign a torque specification or freeze the casting.** Dropping the lower split by 6 mm into a recessed shoe lowers modeled reverse elastic peel inside the thickened plateau (`X ∈ (-264, -114) mm`) from `173.89` to **`56.99 MPa`** (at world `X = -226.24 mm`), leaving a **`105.64 MPa`** step-off peak just `0.093 mm` fore of the run-in termination (`X = -264.09 mm`), while positive peel at the opposite edge rises slightly from `125.49` to `128.32 MPa`. Relieving the bracket buttress by `0.80 mm` and machining two `64 × 6 mm` contact pads removes unmodeled contact with the original covers and aligns physical bearing with the `5 mm` modeled offsets. Raising only the center fastener pair to `5.0 kN` holds at least `222.54 N` at phase 0, but a 180° phase-shifted `56 mm` wave reduces minimum pitch compression on adjacent `4.5 kN` stations to **`9.07 N`** at 36 elements per pitch while opening up to `25.4%` of face stations. Reverse seat lift (`~0.46 mm`) and fore idler footprint tilt (`>10.4 mrad`) remain open. No structural rating, adhesive life, sealing claim or BeamNG vehicle test follows from this study.

## Hardware and clearance

This trial substitutes `stratos_stepped_shoe` for `stratos_shoe` in the [output saddle](SADDLE.md) and adds two tapered cast extensions (`stratos_return_fore`, `stratos_return_aft`) plus a matching `0.20 mm` lower film (`stratos_return_film`). Use it alongside the [collared rail assembly](COLLAR.md), production transfer insert and remaining saddle hardware. Preserve vehicle master `e1eb1eba`, the rear-mid V8 and gearbox behind the seats, exterior styling and all chassis hardpoints.

[Profile](../renders/return/profile.png) · [End section](../renders/return/section.png) · [Seat detail](../renders/return/seat.png) · [Split lands](../renders/return/split.png) · [Raking light](../renders/return/raking.png) · [Underside](../renders/return/underside.png)

The [layout](../scripts/automation/return_layout.py) derives all stations from [return.json](../engineering/powertrain/return.json) and existing vehicle datums:

* **Tapered lower return.** Each cast extension drops `6.0 mm` below the original underside plane (`Z = 460.0` to `454.0 mm`). Aluminum end planes are projected directly from `z = 0` to `z = -6.0 mm`, aligning the top root flat exactly with `[A, B] = [-264.0, -114.0] mm` and the bottom seat flat exactly with `[LEFT, RIGHT] = [-261.0, -130.0] mm` (`3.0 mm` negative-X run-in, `16.0 mm` positive-X run-out, `14.0 mm` lateral depth, `2.0 mm` root fillet, `0.55 mm` edge breaks), matching the modeled `depth(x)` profile to `0.000 mm`. The recessed adhesive film uses its own `[+0.85, -5.15] mm` end planes, widening the active lower bond from `4.30` to `10.30 mm` while preserving the `0.85 mm` lower recess above `Z = 454.0 mm`. The separate `stratos_return_fore` and `stratos_return_aft` solids represent **integral cast extensions** of `stratos_shell_fore` and `stratos_shell_aft` (modeled separately to keep `STRATOS_TRANSFER.blend` untouched as a control); their tangential `2.0 mm` root fillet (`7.5°` discrete tangent edge) will be merged into the parent cover castings rather than cast as stand-alone wedges.
* **Relieved bracket buttress.** Because the `Cassette bracket` end plane reaches `Z = 458.38 mm` (only `1.62 mm` below the transfer shell underside at `Z = 460.0 mm`), a full-width drop would leave the upper bracket unsupported. The shoe retains its inclined bracket face and steps down at `X = -266.0 mm`, leaving **`4.0968 mm`** horizontal X separation between the bracket and the lower return extensions (`2.800 mm` from the step wall to the left ramp). The top of that raised buttress is relieved by **`0.80 mm`** (`Z = 459.20 mm`): all **54** bracket end-plane vertices stay flush on the flat inclined shoe face (`< 1 µm`), while the buttress clears `stratos_shell_fore` and `stratos_shell_aft` by **`0.800 mm`** vertically.
* **Machined 64 × 6 mm contact pads.** An earlier un-relieved pocket allowed unmodeled contact across the full `77 × 25 mm` floor. The revised pocket is recessed an additional **`1.50 mm`** (`Z = 452.50 mm`), leaving two raised, beveled contact pads whose flat bearing tops span `X ∈ [-260.0, -196.0] mm` (`64 mm`, `1.000 mm` inside the `-261.0 mm` aluminum seat edge) and `|Y − Y₀| ∈ [2.0, 8.0] mm` (`6 mm`, centered at `±5.0 mm`), matching the modeled vertical seat exactly. Outside those pads, vertical clearance to `stratos_return_fore` and `stratos_return_aft` is **`1.500 mm`** aft and outboard and **`1.4172 mm`** inboard (`|Y − Y₀| = 1.1 mm`), while vertical clearance from the recessed center channel to `stratos_return_film` increases from `0.85 mm` to **`2.350 mm`**.

Blender 5.3.1 reopened four editable and four baked manifold parts totaling **1,072 triangles** (`stratos_stepped_shoe` 964, `stratos_return_fore` 48, `stratos_return_aft` 48, `stratos_return_film` 12), with **67.13%** shared UV tile coverage and zero measured UV triangle overlaps. Two independent builds matched all four geometry digests and all nine RGB images (eight Cycles views plus the calibrated elevation overlay) at zero pixel difference.

| Part | Triangles | Estimated kg | Material density |
|---|---:|---:|---:|
| `stratos_stepped_shoe` | 964 | 0.588167 | 2,700 kg/m³ |
| `stratos_return_fore` | 48 | 0.031961 | 2,700 kg/m³ |
| `stratos_return_aft` | 48 | 0.031961 | 2,700 kg/m³ |
| `stratos_return_film` | 12 | 0.000202 | 1,200 kg/m³ |
| **Combined 4-part set** | **1,072** | **0.652291** | **−0.045732 kg vs original shoe** |

The four parts weigh **45.73 g less** than the `0.698023 kg` original `stratos_shoe` alone. Keep this candidate out of the vehicle mass ledger until Phase 03 hardware freeze.

### Assembly fit and service checks

Against **1,077** screened objects in the registered vehicle scene (with the Z cull floor lowered to `-1.0 m` to cover the full `220 mm` fork descent to `Z = 0.171 m`), [lower_return.py](../scripts/blender/lower_return.py) verifies:

* Zero unintended mesh overlaps, with `stratos_shell_fore`, `stratos_shell_aft` and `stratos_return_film` strictly disallowed from touching `stratos_stepped_shoe`.
* Opposed planar ray gauges within `1 µm`: **68 pairs per pad** (`0.0 µm` error), **510 root pairs per half** (`-0.3576` to `-0.0596 µm`, extending across the outer fillet flare to `y = 15.8 mm`), **231 film-land pairs per half** (`0.0 µm`) and **33 film-height pairs** across both ramps and the plateau (`-0.0281` to `+0.0234 µm`).
* Non-pad relief clearances: `0.800 mm` buttress-to-shell, `1.500 mm` aft and outboard of the pads, `1.4172 mm` inboard bevel channel, `2.800 mm` horizontal step-wall-to-ramp gap and `2.350 mm` center channel beneath `stratos_return_film`.
* Minimum tapped-bore roof above both M12 blind threads (sampled at center and perimeter across the beveled rim) is **10.6456 mm** (`> 10 mm`), with **0.0991 mm** minimum radial anchor clearance.
* Vertical removal sweeps clear for both anchors (`70 mm`), both rings (`70 mm`) and `stratos_fork` (`220 mm`); a deliberate `1 mm` upward fork intrusion is detected against `stratos_stepped_shoe`.
* Both 22-piece cover packs (`fore` and `aft`, each including its new cast return extension) clear `90 mm` bench withdrawal with `stratos_stepped_shoe` retained among the obstacles, after removing the 41 previously documented external obstructions.
* All ten indexed collared-fastener service positions reproduce the exact [collar motion bounds](COLLAR.md#simultaneous-tool-motion) (`0.470 mm` minimum front handle bound to `Bulkhead.009`) with the primary absent. Keep the bench assembly sequence.

## Coupled model and variable-section return

The [calculation](../scripts/automation/return_load.py) extends the [flexible-collar plate model](COLLAR.md#flexible-collars-and-the-fit-window) with per-strip variable lower-return sections (`strip(corner, extra, stiff)`). For each lower edge tributary where `depth(x) > 0`, virtual work integrates the curved quarter-arc plus straight terminal leg of thickness `T + extra` (`extra ∈ (0, 6] mm`, film width `b = T + extra − 2·bevel`) and shifts the resultant and seat reactions (`Y₀ ± 5 mm`) to the lowered film centroid. A `soft` control widens the film and shifts the centroid without stiffening the aluminum leg (`stiff = False`). Setting `extra = 0` matches `saddle.section` to `1e-10` in unit tests; applying the unit seat load over the full half-strip (inherited from `saddle.py` to preserve exact zero-drop equivalence) overstates local vertical strip compliance `G` by `2.36%` (`0.21%` on `U` and `restore`) at `extra = 6 mm`, which is negligible relative to the `100 MN/m` vertical mount compliance.

All three primary load JSONs (`return_cases.json` 160, `return_sensitivity.json` 196, `return_paired.json` 144) carry an `inputs` SHA-256 provenance map validated against exact expected key sets, and the staged evidence audit (`evidence.py --stage`) replays all 500 primary cases plus all 1,446 translated-wave grid cases (`inspect_return_grid.py`). Across all 500 primary cases, maximum equilibrium residuals are `0.0 N` assembled, `1e-7 N` plate balance, `0.06 nJ` work discrepancy and `0.0 pm` recovery error. All 1,984 earlier collar control cases remain unchanged.

### Elastic peel comparison

Values below use the fine `2 mm` plate, 12 elements per pitch, 64 seat patches, 65% continuous rail stiffness, `60 mm` missing idler film, `4.0 kN` reference draw and `55/45` fore/aft load split. Coordinates are given in both **world X** (`X_world = X_local − 31.0 mm`, matching the hardware datums `A = -264.0 mm` to `B = -114.0 mm`) and **case-centered local station** (`X_local` relative to `CENTER[0] = -31.0 mm`, or `Z_local` on the `X−` edge).

| Torque sense | Variant | Peak peel, MPa | Peak edge & world / local location | Thickened-zone peak, MPa | Fore idler tilt, mrad | Vertical shoe pads |
|---|---|---:|---|---:|---:|---|
| Reverse (−1) | Original (`stock`) | 173.89 | `Z−`, world `X = −226.24 mm` (local `−195.24 mm`) | 173.89 | 10.51 | Lift (0, 0 N) |
| Reverse (−1) | Stepped (`step`) | **105.64** | `Z−`, world `X = −264.09 mm` (local `−233.09 mm`) | **56.99** (`X = −226.24 mm`) | 10.50 | Lift **0.458–0.460 mm** |
| Reverse (−1) | Soft leg (`soft`) | 113.00 | `Z−`, world `X = −264.09 mm` (local `−233.09 mm`) | — | 10.50 | Lift 0.589–0.591 mm |
| Positive (+1) | Original (`stock`) | 125.49 | `X−`, local `Z = −3.94 mm` | — | 10.44 | 1,691 / 2,004 N |
| Positive (+1) | Stepped (`step`) | **128.32** | `X−`, local `Z = −5.91 mm` | 35.49 (`Z−` lower) | 10.43 | 2,226 / 2,813 N |
| Positive (+1) | Soft leg (`soft`) | 126.13 | `X−`, local `Z = −3.94 mm` | 21.19 (`Z−` lower) | 10.43 | 1,843 / 2,170 N |

Inside the thickened `10.30 mm` return (`X ∈ (-264.0, -114.0) mm`), stepped reverse peel drops by **67.2%** from `173.89` to **`56.99 MPa`** (at world `X = -226.24 mm`). The headline **`105.64 MPa`** reverse peak (`output_x_mm = -264.093 mm`) occurs **`0.093 mm` fore of `A = -264.0 mm`** on the very first un-thickened `4.30 mm` strip (`drop = 0.00 mm`, jumping abruptly from `53.11 MPa` at `X = -262.10 mm`). Because the `3.0 mm` (`63.4°`) negative-X run-in spans only 1.5 elements on the `2 mm` grid (and is under-resolved on the `5 mm` coarse grid, giving non-monotone `99.10 MPa` at `X = -268.23 mm`), and the uncoupled 1D strip model omits longitudinal shear lag across the transition, treat `105.64 MPa` as an abrupt-termination screening peak rather than a converged 3D fillet stress. Refining the plate spacing from `2.0` to `1.5 mm` shifts stepped nominal peaks by less than `0.9 MPa` (`104.79 MPa` reverse, `127.48 MPa` positive). Under hot proud conditions (`+100 K`, `115%` draw, `−20 µm`), stepped peak peel is `105.65 MPa` reverse and `128.33 MPa` positive, with peak bolt load `10.041 kN`, seat pressure `90.95 MPa` and combined stress `507.09 MPa`.

### Repeating 56 mm wave and center-screw draw

* **Geometry change alone does not cure the 56 mm wave.** At `4.5 kN` nominal draw, cold `−50 K`, `85%` draw, intact film and 24 elements per pitch (`step/24/64/0/-1/wave5`), the lower-center pitch still unloads completely (`0.00 N`). Reducing wave amplitude from `±5 µm` to `±2 µm` (`wave2`) restores `663.88 N`.
* **Single-screw boost fails in positive torque.** In the 192-case phase-clocked sensitivity study (`return_sensitivity.json`), raising only the lower-center screw by `+500 N` (to `5.0 kN`) restores `224.35 N` in reverse at phase 0, but leaves just **`1.20 N`** at the upper-center pitch in positive torque (`0/5/500/low/1`) and **`10.03–11.18 N`** when shifted to phase 4.
* **Paired-center boost (`5.0 kN` on `[2, 7]`, `4.5 kN` elsewhere).** Across the 144 phase-0 and localized-recess cases in `return_paired.json` (12, 24 and 36 elements/pitch; 64 and 100 seat patches), minimum pitch compression stays at **`222.54 N`** (`222.80 N` lower reverse and `242.88 N` upper positive at 36 elements / 100 patches), while peak bolt tension reaches `9.456 kN` (`471.84 MPa` combined, `85.50 MPa` seat). Even there, **31 lower** or **30 upper** transverse face stations open locally.
* **Phase-shifted wave cross-check (`1,446` cases).** [inspect_return_grid.py](../tests/inspect_return_grid.py) tests the `5.0 / 4.5 kN` paired-center draw across both film states, three temperatures (`−50, 0, +100 K`), both torque senses, all 7 individual draw scatter patterns, and 17 gap fields including all 8 phases of the `56 mm` wave (`1,428` cases at 12 elements/pitch plus `18` worst-case refinements at 36 elements/pitch):

| Film state | Elements / pitch | Cases | Minimum pitch compression | Controlling case | Peak bolt, kN | Peak combined, MPa | Peak seat, MPa | Max dry fraction |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| Intact (`0`) | 12 | 714 | 17.37 N | `0/12/-50/1/phase4/low` | 9.453 | 471.69 | 85.50 | 25.41% |
| Intact (`0`) | 36 | 7 | **9.23 N** | `0/36/-50/1/phase4/low` | 9.445 | 471.27 | 85.40 | 25.14% |
| Damaged (`1`) | 12 | 714 | 17.22 N | `1/12/-50/1/phase4/low` | 9.478 | 479.58 | 85.93 | 22.95% |
| Damaged (`1`) | 36 | 11 | **9.07 N** | `1/36/-50/1/phase4/low` | 9.469 | 479.14 | 85.82 | 24.03% |

Shifting the `56 mm` wave by 180° (`phase4`) places the `+5 µm` recess over the neighboring `4.5 kN` fasteners instead of the `5.0 kN` center pair, collapsing the apparent `222.8 N` reserve down to **`9.07 N`** (damaged) and **`9.23 N`** (intact) at 36 elements per pitch, with ~24–25% of all rail face stations dry. Peak bolt tension reaches **`9.478 kN`** (about `253 MPa` nominal thread shear on `5 mm` engagement) in hot proud alternating scatter.

## Open limitations

1. **No torque release or sealing qualification.** Raising selective screws does not eliminate phase-sensitive pitch unloading (`9.07 N` at `phase4`) or local face lift (`~25%` dry stations). Achieving positive sealing across arbitrary waviness requires tighter machined flatness (e.g. `±2 µm` scale), compliant sealing geometry or redesigned perimeter clamping.
2. **Abrupt `-264 mm` transition, remaining elastic peel, reverse lift and idler tilt.** Positive peel remains `128.32 MPa` (`X−`) and reverse peel peaks at `105.64 MPa` just `0.093 mm` fore of the abrupt `3.0 mm` (`63.4°`) negative-X step-off (versus `56.99 MPa` inside the thickened plateau). Both remain well beyond linear adhesive validity, and the uncoupled 1D strip model omits longitudinal shear lag across the transition. Reverse loading still lifts both vertical shoe pads by `~0.46 mm`, and fore idler footprint rotation remains `10.43–10.50 mrad`.
3. **Modeling idealizations.** The strip model uses rigid root offsets, linear small-deflection plates, homogenized rail drilling loss, smooth thread envelopes, no friction on the machined pads, the `2.36%` inboard-lip seat compliance approximation inherited from `saddle.py` and no 3D fillet stress concentration at the tapered run-in/run-out or pad roots.
4. **Hardware and vehicle scope.** Real weld/bracket stiffness, thermal gradients, bearing raceway compliance, integral casting merge/draft, UV texel density, game shaders and lower LODs remain open. No Stratos JBeam or BeamNG simulation exists yet. See [known issues](KNOWN_ISSUES.md) and [reproduction](../README.md).
