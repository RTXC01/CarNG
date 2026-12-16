# Phase 03 · Transfer hardware candidate

[Open cover](../renders/transfer/open_case.png) · [exploded supports](../renders/transfer/exploded.png) · [registered front elevation](../renders/transfer/overlay.png) · [measurements](../tests/validation/transfer.json)

This subassembly uses the signed coordinates, case, ratio and 22-tooth centres from [hardpoints](../engineering/hardpoints.json). The master retains its original 20° pitch study. The [candidate](../engineering/powertrain/transfer.json) changes the internal gear, journal and support profiles only. The V8 and folded automatic stay behind the seats. Collection 91 in the master remains useful for comparing the drop drive, input shaft, dog clutch and the old stack. Do not combine the two sets of transfer solids.

## Inspect or rebuild

Open [editable source](../blender/master/STRATOS_TRANSFER_SOURCE.blend) in Blender 5.3.1. Change Scene Properties → Custom Properties → `turn_radians` to drive the return, idler and output at +1, −1 and +1 about Y. Both case halves start hidden in the viewport. Toggle their eyes in Housing for the closed or cutaway view. The [production candidate](../blender/production/STRATOS_TRANSFER.blend) retains object pivots, custom split normals and one shared atlas. It omits drivers and packed engineering notes. The rotors integrate their journals. Six bearing envelopes, carriers and seal reservations are separate objects. The covers can be used without the high-detail internals for later exterior LOD work. Neither file is a BeamNG export.

Run from the root with the Store Blender launcher on PATH.

~~~powershell
python scripts/automation/evidence.py
python -m unittest discover -s tests -v
python scripts/automation/transfer_replay.py --render
~~~

Omit `--render` for the geometry replay. The runner writes under builds/transfer and compares against the promoted files. Keep any staged hand edits elsewhere before replay. Build, check and render logs must end with OK. Fresh binary digests can vary. The comparison covers geometry, transforms, UVs, material assignments, calculated margins, swept contacts and optionally all nine rendered views plus the overlay at decoded RGB level. Pixel equality is specific to this machine. The master digest is a dependency. To promote a changed vehicle master, regenerate and review its matching insert and refresh the paired reports and manifest together. A stale insert fails the evidence audit.

## Load path and bearing selection

The previous 92 × 112 × 20 mm sleeve reservation provided no catalog rating. A direct-running 90 mm raceway with 60 mm bore leaves a 15 mm radial section. The 54 mm primary input passes through a 58 mm front opening. The sleeve now ends 2 mm short of the front inner wall. The two output journals grow to 80 mm, stepping back to 75 mm at the interfaces. A 48 mm bore reduces idler mass. The pitch centres remain 187.607 mm apart.

[NTN Needle Roller Bearings 2300E](https://www.ntnglobal.com/en/products/catalog/pdf/2300E_all.pdf), consulted 16 December 2026. See printed B-65 and B-66 for boundary dimensions, abutments and ratings, A-36 for the speed caveat, A-40 for shaft requirements. The [input record](../engineering/powertrain/transfer.json) stores the catalog hash and transcribed data. All geometry is original. The entries below are per support, using the higher-loaded side of an assumed 55/45 split.

| Shaft | NTN candidate | Fw × D × C, mm | Cr / C0r, kN | Required, kN | Basic L10, h |
|---|---|---|---|---|---:|
| Return | NK90/25R | 90 × 110 × 25 | 71.5 / 128 | 60.68 / 81.02 | 691 |
| Idler | RNA5916 | 90 × 110 × 40 | 115 / 223 | 110.00 / 146.86 | 464 |
| Output | RNA4914R | 80 × 100 × 30 | 85.5 / 156 | 60.68 / 81.02 | 1,254 |

The [calculation](../scripts/automation/transfer.py) retains the [prior spectrum and peak factors](PACKAGING.md). Equal end reactions would be 49.10 kN and the ideal idler reaction 89.01 kN per side. Increasing the assumed heavier share to 60% fails the dynamic idler screen. The journal slope calculation treats a uniform shaft carrying a central point load between simple supports, with both reactions conservatively increased by 10%. Peak estimates under 0.074 mrad exclude housing motion, web deflection and mount loads. The NTN guidance is 0.5 mrad. The representative shafts require bearing-grade raceways, 58–64 HRC, appropriate depth, accuracy and finish. Actual roller diameter, case depth, fits and running clearance are open.

**Speed remains unverified.** NTN lists oil limits of 4,400 or 5,000 rpm for ordinary temperatures and loading at P ≤ 0.09 Cr. Even the 2,400 rpm light bin exceeds that load threshold at all three stations. The 400 h basic rating calculation cannot authorize these speeds. Obtain load-dependent thermal, lubrication and cage limits. The selected spectrum also leaves road speed, overspeed and low-load skidding untested.

## Fit and contact

With both supports ending 49 mm from the centre plane, recessed carriers leave 44, 14 and 34 mm of web. Nominal axial and radial pocket gaps are 2 mm. Applying the existing 1.0042 mm allowance independently leaves 0.996 mm. This is a conservative sensitivity check. Drawings must establish actual radial, axial and gear backlash stacks separately.

At 25° the radial force increases to 41.50 kN per mesh. The 64 mm face carries a 2 mm tip relief over the last 4.5 mm at each end. Using only the central 55 mm in the elastic pitch screen gives 1,819 MPa versus 1,968 MPa at 20° and 56 mm. Transverse contact ratio is 1.426. The involute has 0.40 mm nominal circumferential backlash per pair. Its root transition is simplified. Do not reuse the previous 20° Lewis figure for this candidate. Confirm tool fillet, reversed idler bending, thin web fatigue, tooth contact stress, loss and temperature under load.

The old 4.669 mm rectangular tip margin overstates clearance near the case rounds. Against 98 evaluated face planes offset by 6 mm, square tips leave 0.430 mm, relieved tips 1.593 mm. Sampling both edges of the relief every half degree against the actual split covers gives 1.590 mm, or about **0.586 mm after allowance**. The production check includes 128 through rays at 28 mm radius and 96 rotation samples over one repeating pitch for both gear meshes and six rotor-to-cover pairs. A half-pitch idler error produces clashes at both meshes. At the reference pose, a phase offset equivalent to ±0.12 mm stays free and ±0.32 mm reaches both flanks. These are unloaded triangle intersection tests. Deformation, runout, tooth accuracy and the real oil film remain unknown.

## Mass and remaining parts

Closed mesh volume gives 41.685 kg for the three steel rotors at 7,850 kg/m³, 1.351 kg for the carriers and 6.844 kg for covers at 2,700 kg/m³. Six catalog bearings add 3.346 kg. The unrounded subtotal gives 53.225 kg, exceeding the provisional 49 kg splitter allocation by 4.225 kg. Replacing just that line moves the full estimate from 2,314.14 to about 2,318.37 kg. The [base inventory](../engineering/chassis/budget.json) remains unchanged pending selection. Reconcile dog and shaft boundaries, seals, retention, fluid, mounting bosses and fasteners before updating the complete CG estimate. The two covers currently split at the gear midplane. They need clamp hardware, positive axial retention, seal details, service access and oil galleries. Oil feed, bolted joint strength, carrier support and the 14 mm idler web require verification before freeze.
