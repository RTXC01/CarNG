# Phase 03 · Integrated bearing collars

[Registered assembly](../renders/collar/assembly.png) · [Seat maps and pressure trace](../renders/collar/pressure.png) · [Editable geometry](../blender/master/STRATOS_COLLAR_SOURCE.blend) · [Baked assembly](../blender/production/STRATOS_COLLAR.blend) · [Fit](../tests/validation/collar.json) · [Service](../tests/validation/collar_service.json) · [Footprints](../tests/validation/collar_seats.json) · [364 load cases](../tests/validation/collar_load.json)

**Retain the collars for development. Do not assign a torque or freeze the casting.** The extra flat area reduces modeled bearing pressure at every matched condition. Under hot growth and proud fit, the stiffer stack transfers more load to the threads. A cold recessed split can unload an entire row. The largest reverse peel remains near the output.

## Hardware and handling

Use this assembly in place of the [plain flange set](FLANGE.md). Keep the [saddle](SADDLE.md), production transfer, shaft centers, rear-mid V8, gearbox, vehicle master and the original mounting exclusions. The four casting extensions have the original envelope, holes and root planes. The [new geometry](../engineering/powertrain/collar.json) puts a 15.2 mm diameter, 1.6 mm thick collar inside each existing 6 mm head and nut depth. Each outer break is 0.21 mm. The integrated shoulders leave the shank end and driver depth unchanged. Thread envelopes still have smooth walls. Cast roots need joins, draft and fillets.

[Head side](../renders/collar/detail.png) · [Raking light](../renders/collar/raking.png) · [Nut side](../renders/collar/nuts.png) · [Axial stack](../renders/collar/end.png) · [Exploded row](../renders/collar/exploded.png) · [Underside](../renders/collar/lower.png) · [Front elevation](../renders/collar/elevation.png)

Blender 5.3.1 reopened 24 editable and 24 corresponding baked parts. The candidate uses 10,776 triangles and 27.51% of the shared UV square with zero measured triangle overlaps. The original set used 8,216 triangles and 35.42%. Repack small bevel islands, check mips and texel density, create game shaders and simplify distant hardware before export. The solid estimate is 0.524822 kg, up 0.020630 kg, at the existing aluminum and steel densities. The earlier partial 55.468 kg becomes about 55.993 kg before saddle reconciliation. Do not count both sets. No mass credit has been entered in the vehicle ledger.

Against 1,022 other objects the root, drill, projection and access checks passed. The minimum sampled radial reserves remain 0.392 mm in the rail and 0.098 mm in the nut proxy. All 700 root pairs match the original. The 720 opposed land probes include a 0.2384 micrometre difference at the new fasteners. The comparison allows less than 0.25 micrometre there and less than 0.02 micrometre change in sampled bore reserve.

1. The [primary](../renders/collar/blocked.png) blocks upper drivers at 2.000 to 3.605 mm. Remove it first. Retain the relieved 4.9 mm hex bit from the original study. The sharp bit and the original deep socket both intersect their respective mates at zero travel. Start the new 15.8 mm OD, 10.2 mm across-flats socket 2 mm out from the rail face, with 0.4 mm nominal clearance to the collar. Nominal axial overlap with the nut is 4 mm before chamfers.
2. Hold the head, back off the nut with its socket, remove the driver, then withdraw the screw. In the [bench view](../renders/collar/bench.png) both tools are visible. All 40 axial triangle sweeps clear over 42 mm with the primary absent. Use the existing 2 micrometre starting separation only at intended bearing interfaces for extraction.
3. The old outward handle envelope still reaches the belly pan and bulkhead below. For a short handle, bound an 8 mm radius hub and a 5 mm radius bar reaching 45 mm from the axis, centered horizontally with ±4° swing. The box half-height is 8.14 mm. Sweep the entire 12 mm axial handle slab, starting 44 mm from the rail face, over the same 42 mm travel. With only the primary absent, a double-ended bar overlaps the gearbox envelope at the aft end of the upper bolt at X = 25 mm. A single arm pointing toward negative X clears at all 20 positions. The diameter, angular stroke and clearances define a packaging envelope only. Ratchet indexing, load capacity, finger access and actual unlocking are open.
4. Keep the [bench sequence](FLANGE.md) for the two 21-piece packs. The real cover sweeps still reach the fixed dog at 34 mm, the cooling run at 76.31 mm and the aft register and gearbox at the initial 0.002 mm. After removing the 41 listed objects the 90 mm strokes clear, including the stationary rotors and opposite pack. Disconnecting those objects and moving the whole cassette still need proof.

## Coupled model

The [calculation](../scripts/automation/collar_load.py) keeps the two saddle plates, compliant returns, eight internal ties, annular restraint, pad and shoe contacts and prescribed bearing couples. Repeat the same torque senses, centroid and fore/aft hypotheses. Remove a 60 mm strip centered under the idler for the damaged variant. This is a fixed void. It has two unilateral edges at a 200 micrometre bare gap. No bare edge closes in the new 364 cases. The saddle and joint work checks cover force balance on each plate, axial force and twist balance on each rail pair, equilibrium residuals, contact complementarity, gap reconstruction and incremental work.

* Each pair of rails has a free-ended beam along X for the relative axial motion, bending slope and twist. Two identical arms share the displacement, so relative beam stiffness is half the single-rail value. Use Timoshenko bending with 5/6 shear correction and rectangular Saint-Venant torsion. Scale both by 0.65 for the main trial and 0.25 and 1.00 for sensitivity. These multipliers approximate section loss and remain uncalibrated. Transverse arms use a separate drilled-width fraction of 1 − 6.8/28. Split the plate tributaries at rail ends, pitches, missing film and beam nodes. Integrate the linear connection fields at two Gauss points per subinterval.
* For wall flexibility W, film flexibility F and free jump b, set M = I − W(W + F)⁻¹ on the film and M = I on a dry strip. The jump is M times (b − W times the applied line resultant). Transfer to the screw line with the 13 mm arm. Condense that relation and paired transverse compliance into a force and moment spring connecting beam and plate. Restore film traction separately on each intact subinterval. Face compression acts 4.75 mm either side of the screw line at every beam node and can lift independently. The face areas homogenize the drilled loss over a rectangular pitch. They omit the end tapers, bevels and local deformation around the holes.
* [Blender sampling](../scripts/blender/collar_seats.py) intersects the opposing flat maps on a 25 micrometre grid. Require common support on both sides for this symmetric approximation. The original head overhang outside the nut footprint contributes no stiffness. At lower center the supported area changes from 40.68 to 129.42 mm². The individual new lands change by less than 0.25 mm² from 50 to 25 micrometres. The mask stores rows from inward to outward, columns in increasing world X, compressed with zlib after NumPy bit packing.
* Partition occupied columns then occupied rows on each radial half. Average motion and twist lever over every pixel in a patch. Each unilateral patch transmits a force. Their sum loads the 20.1 mm² tensile area and both first moments bend the screw. The flexibility between patches i and j includes common axial stretch L/(EA), bending L times the dot product of their offsets divided by EI, and local indentation for i = j. Use 28 mm grip, 210 GPa steel and a 4.77 mm core. Repeat with the bending stiffness of a 6 mm shank. Recover maximum tensile stress at the same trial core in both runs. Split the 28 mm compressed aluminum path equally between the face springs and paired seat indentation at 70 GPa. This division and rigid collar faces are modeling assumptions.
* Apply the same nominal 4 kN installation force to each variant by calculating draw from its rigid, uniformly compressed reference stack. Actual cold and hot tensions are solved. Add free differential expansion over the grip, with aluminum and steel at 23 and 12 micrometres per metre per kelvin. The hot and cold corners combine +100 K with 115% draw and −50 K with 85%. Proud adds −20 micrometres to the hot gap and recess adds +20 micrometres to the cold gap. Relaxed uses 50% draw at −50 K. Nominal, balanced and aft use zero temperature change and 55%, 50% and 45% fore share. All other cases use 55%.

## Decision evidence

Values below are maxima across the ten bolts at 2 mm plate spacing, 12 elements per pitch and 64 seat patches per bolt. The continuous rail uses 65% beam stiffness. All four runs have missing film and positive torque. The original hardware is recalculated with this same model. Historical fixed-width peaks used different contact assumptions.

| Fit | Hardware | Seat MPa | Tension kN | Local peel MPa |
|---|---|---:|---:|---:|
| Nominal | Original | 111.76 | 4.38 | 29.19 |
| Nominal | Collared | 41.32 | 4.51 | 28.92 |
| Hot and proud | Original | 217.78 | 8.70 | 34.13 |
| Hot and proud | Collared | 88.46 | 10.36 | 33.16 |

The primary sweep uses 5, 3 and 2 mm maximum plate spacings with 4, 8 and 12 elements per pitch and 16, 36 and 64 seat patches. Damaged nominal positive local peel is 31.44, 29.31 and 28.92 MPa. Holding the fine plate and beam fixed, increasing to 100 patches changes peak pressure by at most 1.02 MPa in the twelve refinement cases. Moving from gross to weak beam stiffness changes the nominal damaged positive peak bearing pressure from 38.46 to 50.34 MPa. A local stress concentration at a fillet or contact edge cannot be inferred from these averages.

The collared cases peak at 91.25 MPa seat pressure and 533.29 MPa combined axial and bending stress including the shank sensitivity. The maximum force of 10.434 kN implies about 279 MPa thread shear with the previous 5 mm engagement assumption. The 200, 830 and 300 MPa trial references remain provisional. In the weak recessed intact reversal one upper bolt carries just 27.7 N. The recessed damaged positive main case loses all upper face compression. Even nominal damaged positive torque leaves 28 of 244 face stations open. Sealing and preload retention remain unresolved.

In the nominal damaged reverse case the lower return peaks at 173.89 MPa near plate X = −195.24 mm, about world X = −226.24 mm. The fore idler footprint rotates 10.51 mrad. The positive case reaches 10.44 mrad. Do not equate this rotation with a bearing rating. Resolve the negative-X return and shoe as a unit, then test nonlinear deformation, casting restraint, collar bending and local yielding, full thermal field, slip, fatigue, actual bearing load distribution and leakage before accepting the mass. No simulated vehicle result follows from this component trial.

## Flexible collars and the fit window

The [supplemental calculation](../scripts/automation/collar_window.py) adds bending and transverse shear of the two collars to the same contact matrix. Split each collar into radial cantilevers of constant root width. Clamp at the 5.80 mm head radius and the hex nut apothem of about 5.00 mm. Keep 1.60 mm thickness. Distribute each patch force over its actual 25 micrometre pixels. Bin them by sector and reach. For a strip of width b and thickness t, the bending compliance between two reaches a ≤ c is 2a²(3c − a)/(Ebt³). Add a/(5Gbt/6) for shear. Use steel at 210 GPa with Poisson ratio 0.30. Project forces to the bins and displacements back by the transpose. This allows pressure redistribution within the modeled seat. Adjacent sectors transfer no circumferential load and the real hex support, edge breaks and yielding will change stiffness.

Keep the original reference draw displacements so changes in measured load include the added compliance. Nominal kN here identifies the reference stack, before growth and operating load. The [780 cases](../tests/validation/collar_window.json) use the fine 2 mm plates, 12 beam elements per pitch, 65% rail stiffness, a 4.77 mm bolt core and 55/45 fore/aft split.

* Cross 4.0, 4.5 and 5.0 kN with −20, −5, 0, +5 and +20 micrometres fit, −50, 0 and +100 K, and 85%, 100% and 115% draw independently. Both signs and both film states give 540 cases with 36 patches per bolt, 48 angular sectors and 32 radial bins.
* Repeat all four extreme temperature and scatter combinations for every fit, draw, sign and film state. These 240 checks use 64 patches, 96 sectors and 64 radial bins. Across matching cases the maximum changes are 6 N in peak bolt force, 0.57 MPa in peak seat pressure and one open face point.
* The table restricts fit to −5, 0 and +5 micrometres and includes both resolutions. Sum both pressure lines over each 28 mm pitch, splitting shared boundary reactions equally. The smallest pitch sum tests whether a whole fastener region has unloaded. Local opening in any of the 244 face points is a separate, stricter screen. The stress comparisons retain the provisional references of 200 MPa seat, 830 MPa combined and 300 MPa thread shear. Each column gives its own extreme.

| Nominal draw | Minimum pitch compression | Peak bolt | Seat | Axial + bending | Thread shear | Most open points |
|---|---:|---:|---:|---:|---:|---:|
| 4.0 kN | 31.8 N | 8.392 kN | 76.2 MPa | 425.6 MPa | 224.0 MPa | 151 |
| 4.5 kN | 336.0 N | 8.935 kN | 81.1 MPa | 452.5 MPa | 238.5 MPa | 121 |
| 5.0 kN | 704.3 N | 9.478 kN | 86.0 MPa | 479.4 MPa | 253.0 MPa | 97 |

**Use 4.5 kN and ±5 micrometres only as a control for the spatial tests below.** This middle setting retains over ten times the minimum pitch compression of the lower setting and leaves more thread reserve than 5 kN. Establish whether the casting and assembly can maintain that fit. No continuous tolerance interval follows from five sampled gaps. Every case has at least two open points. At ±20 micrometres each draw has a condition with zero compression over an entire pitch. With hot proud fit and 5 kN, thread shear reaches 297.1 MPa with flexible collars. A matched rigid-collar run reaches 306.4 MPa. This change in modeled stiffness reverses the conclusion against the 300 MPa reference. No setting qualifies for full contact, leak tightness or torque release.

### Rigid comparison at increased draw

Rechecked the reviewer's high-draw case using 64 seat patches, the fine plate, damaged film and positive torque. At 5 kN the cold +20 micrometre case opens 112 of 122 upper contact points, and the hot −20 micrometre case reaches 11.480 kN. At 4.5 kN and ±5 micrometres the cold case retains 397 N minimum pitch compression with 53 upper points open, and the hot case reaches 9.214 kN and 245.9 MPa thread shear. These four spot checks are separate from the 780-case table. To repeat them from the project root with one BLAS thread, run this Python snippet.

~~~python
import sys
sys.path[:0] = ['scripts/automation', 'builds/solver']
from collar_window import load, assemble, contacts, C, run, metrics, np
base = load('tests/validation/flange_load.json')
pair = assemble(2, base['corner'], True, 12, .65)
seats = load('tests/validation/collar_seats.json')['collar']['seats']
rigid = contacts(pair, seats, 64, C['core_diameter'])
for draw, gap in ((5000, 20), (4500, 5)):
    for temp, scatter, fit in ((-50, .85, gap), (100, 1.15, -gap)):
        inputs = temp, draw / C['trial_draw_N'] * scatter, fit * 1e-6, .55
        v = run(pair, rigid, base['centroid'], 1, None, inputs=inputs)
        print(draw, fit, metrics(v), np.count_nonzero(np.array(v['face_N'])[1] == 0))
~~~

## Spatial fit and individual screw loads

**Reject the ±5 micrometre band as a basis for specifying 4.5 kN.** A positive pitch sum under uniform fit does not ensure support when neighboring stations are proud. The [spatial sweep](../scripts/automation/collar_spatial.py) uses the fine plate, 12 elements per pitch and 64 seat patches. The [840 results](../tests/validation/collar_spatial.json) cross both signs, intact and damaged film, −50, 0 and +100 K, ten fit fields and seven draw patterns. The reference draw is 4.5 kN per screw with a 55/45 fore/aft split of the bearing reactions. Each array lists the five lower fasteners then the five upper fasteners, ordered by increasing X. The audit compares 48 uniform cases to the preceding window calculation.

* The three uniform gaps are −5, 0 and +5 micrometres. Four localized fields recess the upper or lower center to +5 micrometres. Follow a half cosine to −5 micrometres at 14 or 28 mm either side and hold the remaining lands at −5. The other fields put opposite signs across the inner and outer lines, twist this difference linearly from end to end, or apply a 56 mm wavelength cosine of amplitude 5 micrometres on both rails, centered at the idler. These are imposed fit errors, without evidence of actual production flatness.
* Three common draws apply 85%, 100% or 115% to all screws. Two patterns alternate high and low draw with exchanged phase. Two further patterns put the lower or upper center at 85% and the other nine at 115%. No inference about correlated assembly scatter or thermal distortion follows from this sample.

At 12 elements per pitch, the minimum retained compression across the 840 cases is 1.36 N. Peak screw load reaches 8.935 kN, with 81.03 MPa seat pressure and 238.50 MPa estimated thread shear as separate maxima. The controlling compression case uses intact film, reverse load, −50 K and uniform 85% draw. The middle screw on the lower row stays in tension. A wave along X moves the pressure to its neighbors.

The [separate refinement test](../tests/inspect_collar_grid.py) repeats the controlling case and two controls with 96 sectors and 64 radial bins per collar. Each cell gives the summed lower-center face reactions in N for 64 and 100 seat patches respectively.

| Elements per pitch | Uniform +5 µm | Local recess, 28 mm half-width | Repeating wave |
|---|---:|---:|---:|
| 12 | 336.86 / 337.31 | 21.14 / 21.14 | 1.3618 / 1.3516 |
| 18 | 337.53 / 337.97 | 13.60 / 13.60 | 0.0357 / 0.0309 |
| 24 | 336.96 / 337.39 | 13.00 / 12.99 | 0 / 0 |

At 24 elements, both pressure lines report zero across the complete pitch at the stored 0.00001 N resolution. The bolt carries 1.626 kN. Do not book a positive reserve from the coarser sweep. Keep this waveform as a rejection case when revising the root, seal and lower output interface. The location and magnitude of lift remain model dependent. No manufacturing tolerance, joint strength or installed torque follows from this calculation.

## Simultaneous tool motion

The motion report stores its actual tooling dimensions, assembly coordinates, mesh identities and SHA-256 digests of the input and probe files with normalized line endings. Changing the handle, tool construction or clearance algorithm invalidates the report. A Blender negative control with 90 mm handle reach and 12 mm bar radius overlapped the saddle fork. Restoring 45 mm and 5 mm reproduced the ten nominal stations.

The [indexed service check](../scripts/automation/collar_motion.py) and [ten station results](../tests/validation/collar_motion.json) extend the axial insertion study. Keep the primary absent and other hardware installed. Assume a right-handed 1 mm lead, an ideal 60-tooth ratchet and a fixed counterhold. Each 6° forward stroke advances the nut and socket 1/60 mm. Hold output angle on the return. After 480 strokes the nut has moved 8 mm and clears the shank end. Continue straight to 42 mm total withdrawal. The ±4° handle envelope contains both strokes. No measured thread lead, backlash or pawl geometry is available.

Bound all socket and nut angles over the entire axial interval, including intermediate and return positions. Use the 16 mm square envelope on each shaft, the negative-X handle prisms and the 12 mm handle thickness. Test triangle projections along box axes, surface normals and cross products of edge directions. Report a conservative minimum separating projection in whole micrometres, capped at 5 mm. The enclosure deliberately includes rotations the tool never reaches. Check the keyed pairs separately in their fixed relative orientations with triangle projections. Exclude the intended initial nut seat contact from the external sweep. Its separation increases with helix travel.

| Interface | Lower bound |
|---|---:|
| Front handle to Bulkhead.009 | 0.470 mm |
| Aft handle to fixed assembly | 5.000 mm or more |
| Shaft envelopes and turning nut to unrelated solids | 1.999 mm |
| Driver to centered recess | 0.052 mm |
| Centered socket to nut | 0.103 mm |
| Rotating nut bore to stationary shank | 0.040 mm |
| Opposing tool bodies | 32.799 mm |

The 40 micrometre figure compares the inscribed 16-sided nut proxy with the shank circumradius for arbitrary relative angles. Real thread flanks would engage. The centered hex reserves disappear on the loaded flanks during torque delivery. These bounds cover ideal motion with the output keyed to the nut and the driver keyed to the head. They cannot establish real thread release, hand access, allowable backlash or torque capacity. The 480 strokes reinforce the bench recommendation.
