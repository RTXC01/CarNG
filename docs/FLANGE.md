# Phase 03 · Bolted idler flanges

[Assembly](../renders/flange/assembly.png) · [Service overlay](../renders/flange/access.png) · [Exploded row](../renders/flange/exploded.png) · [Editable rails](../blender/master/STRATOS_FLANGE_SOURCE.blend) · [Production meshes](../blender/production/STRATOS_FLANGE.blend) · [Cold measurements](../tests/validation/flange.json) · [Load cases](../tests/validation/flange_load.json)

**Keep the casting open for redesign.** Bolts directly above and below the idler can unload the adhesive locally if the rails spread load effectively. They barely change rotation of the idler foot or the reverse peak under the output. A narrow patch leaves high peel beside a void. Hot loading exceeds the assumed nut seat limit. Retain the geometry for fit and contact development. Do not book a strength benefit.

## Assembly and inspection

Register the two [transfer covers](TRANSFER.md), [output saddle](SADDLE.md) and flange set at their saved world transforms. The vehicle master retains its original envelope and pitch study. Hide those and use the saddle's replacement list. Each new rail represents a cast extension of its corresponding shell. The four solids meet at the existing split and touch the outside flats. Keep the roots separate for parameter edits. A final casting needs merged geometry, fillets and draft. A loose rail would have no attachment. The screw heads face forward. Hex sockets, plain shanks and rear hex nuts represent the hardware. Resolve threads, locking, material grade and the clamping process before release.

The [layout](../scripts/automation/flange_layout.py) reads the [trial](../engineering/powertrain/flange.json) and checks the idler center against both shaft centers. Each row has five 6 mm through screws on 28 mm centers. The 140 mm bases extend 19 mm beyond the case flats. Each half is 14 mm deep. The screw axes are 10 mm outside the shell. The 36 mm shanks project 2 mm beyond the nuts. See the [front detail](../renders/flange/detail.png), [alternate light](../renders/flange/raking.png), [end](../renders/flange/end.png), [nut faces](../renders/flange/nuts.png) and [underside](../renders/flange/lower.png).

Reopening the editable and baked versions checked the post-modifier vertices, triangles and corner normals. The 24 closed meshes have 8,216 triangles. A first pass used 23,320. The lighter set has 16-sided shanks and holes, one bevel segment and 35.42% measured atlas coverage with no triangle overlaps. The three studio materials still need game shaders and texel checks. The trial adds 0.504 kg at 2,700 kg/m³ for the rails and 7,850 kg/m³ for the hardware. The separate 55.468 kg partial insert therefore reaches about 55.972 kg before the saddle and remaining hardware. Leave the vehicle inventory unchanged until mounting allowances are reconciled.

The [registered inspection](../scripts/blender/flange.py) screens 1,022 other objects. A box padded by at least 1 mm around each row clears unrelated geometry. The two shells and film use separating planes instead. The film is recessed about 850 µm. Across 700 opposed root pairs and 720 fastener and split face pairs the measured seating errors are below 1 µm. At 128 azimuths on each of three sections per fastener, the minimum sampled shank reserves are 0.392 mm in the rail and 0.098 mm in the nut proxy. These are geometric values, without machining, thermal growth or deflection.

## Proposed bench sequence

The [projection](../renders/flange/access.png) uses 16 mm square access over 80 mm from each bearing face. All ten rear paths and five lower front paths clear. See the [primary obstruction](../renders/flange/blocked.png), [bench tooling](../renders/flange/bench.png), [continuous triangle sweeps](../scripts/blender/flange_service.py) and [measured contacts](../tests/validation/flange_service.json).

1. Remove the primary before accessing the upper row. From the engaged position the driver reaches the primary after 2.000 to 3.605 mm. A sharp 4.9 mm across-flats hex tip interferes with the corner breaks in the production socket. That interference is a retained negative test. Relieve all six axial edges by 0.30 mm. Keep 3.2 mm engagement. The rear tool has a 15.8 mm OD and a 10.2 mm across-flats socket.
2. With the primary absent, sweep the relieved driver and socket over 42 mm at each station. Hold the head while the nut and socket leave aft. Withdraw the driver and pull the screw forward. All 40 straight sweeps clear. Fasteners start 2 µm off their seats to exclude intended bearing contact. Reverse this path for assembly. No ratchet handle, torque application, helical thread motion or actual unlocking has been proved.
3. For cover separation remove the saddle, all ten cross screws, eight internal ties and released adhesive. Each 21-part pack includes both cast rail extensions. With a 2 µm initial separation, each pack clears the opposite pack and three stationary rotors over 90 mm in isolation. Against vehicle geometry the fore pack reaches the fixed dog at 34.000 mm and cooling run at 76.311 mm. The aft pack meets the gearbox and CV register at the initial 0.002 mm. Disconnect these interfaces first. Still verify handling, seal release, disconnection order and removal of the cassette as a unit.

### Disconnected states and tool handles

The [service record](../tests/validation/flange_service.json) enumerates 41 disconnected objects. In addition to the primary, gearbox and interfering cooling run, suppress both sets of twelve dog lugs, both flanges, the sliding sleeve and front dog input. Disconnect the CV boot, housing, register, six sockets and stub. With these groups absent, the updated 90 mm sweeps clear both ways. This tests the resulting state. The motions needed to disconnect those groups are still unverified.

At each station bound a handle by a 105 mm radius disk at the end of the extension, 12 mm thick and swept through the same 42 mm tool travel. All twenty full-turn envelopes reach a cover. A restricted outward stroke uses a 60 mm radius disk centered 45 mm radially out from the screw axis. All rear and upper front envelopes clear with the groups above disconnected. The five lower front envelopes overlap the belly pan and Bulkhead.009. Keep the bench sequence. The envelopes are conservative and do not establish the available ratchet angle or hand clearance.

## Revised load model

The [calculation](../scripts/automation/flange_load.py) reuses the saddle's bending plates, rigid carrier feet, three applied bearing couples, return springs, curved walls, adhesive, eight ties, four toes and two unilateral shoe seats. A 55/45 fore/aft split is the main hypothesis. Positive and negative denote torque senses. In all six intact controls without the rails, pad and shoe forces, displacements, tilts and peak tractions reproduce the earlier saddle results at report precision.

* At each strip use relative radial displacement, axial opening and relative rotation at the film midplane. Each screw now has three independently unilateral forces. Bolt tension acts 13 mm outside the wall midplane. Two compressive resultants act 4.75 mm either side of that line. Their difference times 4.75 mm gives the local prying moment. Each resultant is distributed over a trial patch along X. No fixed pressure ratio is imposed.
* Integrate bending and shear compliance between each pair of force stations on two 14 mm deep Timoshenko cantilevers, starting at the wall midplane. Use the patch width minus the 6.8 mm hole as the effective root width. Changing from the 28 mm pitch to the 11.6 mm head width changes both pressure distribution and rail flexibility. Adjacent bolts interact through the plates and returns. Continuous rail bending across stations, actual fillets and material failure need further study.
* For wall compliance C, film compliance F and free kinematic jump b, a bonded strip under extra load q carries film resultant (C + F)⁻¹(b − Cq). A missing strip instead has jump b − Cq. The missing region spans 60 mm of the lower idler seam centered at X = −31 mm. Each of its two land edges can close the initial 200 µm bare gap and carry compression only. Reconstruct both gaps from plate motions and line loads. Split tributaries at patch and void ends. Recover peaks on each sub-strip before averaging.
* Model draw by the nominal preload times summed axial bolt and compressed annulus compliances. Add differential free growth across the 28 mm grip. Nominal 6 kN draw corresponds to 4.758 and 8.484 kN in the rigid-root reference at −50 K and +100 K. The recorded preload_N is this input reference. Read tension_N for actual modeled bolt force. Half the annulus stiffness acts at each pressure line. A recessed face has +20 µm initial clearance, a proud one −20 µm. Solve active sets with the fork, seats and bare ends. Check complementary work, both plate balances and the incremental work identity. The solver excludes full thermal gradients and installation history.

## Hardware screen

These provisional reference stresses are assumptions for sizing. No material grade or proof certificate has been selected. Use the peak screw tension within each case for all four demands. Nominal average bearing pressure omits pressure concentration and edge yielding. The effective nut engagement assumes 5 mm of the 6 mm depth after end allowances. Check actual pitch, thread runout and both mating materials before release.

| Check | Effective section | Trial reference | Load limit |
|---|---|---:|---:|
| Screw proof | 20.1 mm² tensile area | 830 MPa | 16.68 kN |
| Thread shear | π × 4.77 × 5 / 2 mm² | 300 MPa | 11.24 kN |
| Aluminum under head | 5.40 mm circular radius outside 3.85 mm relief | 200 MPa | 9.01 kN |
| Aluminum under nut | 4.75 mm hex apothem outside same relief | 200 MPa | 6.32 kN |

The hot maximum across the grids is 8.919 kN. With 15% positive assembly scatter it reaches 9.820 kN, giving 489 MPa axial, 262 MPa thread shear, 218 MPa under the head and 311 MPa under the nut. Subtracting hot differential expansion demand from the 6.319 kN controlling limit and dividing by 1.15 gives a preliminary 3.334 kN installation ceiling before drive load. Its loaded hot peak still reaches 6.753 kN. A 2.800 kN draw trial leaves 180 N at the hot high-scatter corner with nominal fit. Adding proud fit overloads that seat by 1.198 kN. Recessed fit at the cold low-scatter corner loses compression. **No preload specification is approved.** Increase supported bearing area and resolve machining tolerances before setting a torque.

### Local pressure on the baked seats

The 180 N result above covers nominal average area only. At each of the ten bolts, intersect the actual coplanar fore head and aft nut triangles with the corresponding rail face on 50 and 25 µm sample grids. All twenty areas change by less than 0.1 mm² on refinement. The finer overlap is about 57.92 mm² at the head and 40.72 mm² at the nut. Those measured flats differ from the conservative inscribed areas used for the average load limits.

Recover the relative rotation at the root by integrating the film rotation or the free lip rotation over each loaded patch. Include bare edge reactions. Add bending slope at the bolt line from all three signed reaction channels on both cantilevers. Split the relative tilt equally between the seats and hold the fastener square. Use a compression-only foundation of stiffness E divided by 14 mm under each sampled land. Adjust the common indentation until the integrated pressure equals the solved bolt tension. Record the worst peak on each side, its engaged fraction and pressure centroid for each hardware run. This one-way elastic check omits bolt bending, contact moment feedback, local yielding and permanent indentation.

For the fine-grid damaged positive case at 2.8 kN target draw, full pitch and high hot scatter, the lower center nut reaches **219.35 MPa** with nominal fit. Proud fit raises it to 255.89 MPa. In the cold low-scatter case the peak is 262.74 MPa. With recessed fit it rises to 275.52 MPa and only 64% of the land carries pressure. All four exceed the trial 200 MPa reference. Do not select a torque from the nominal area reserve.

## Decision evidence

The 396 cases cover 5, 3 and 2 mm maximum grid spacings, both torque senses, two film states, one control and sixteen runs at each pressure width. Both widths include 50/50 and 45/55 checks, nominal, hot, cold, 35% and 24% retained draw at −50 K, fit, scatter and bounded preload cases. Values below are tensile peaks in MPa on the 2 mm grid at nominal 6 kN draw. Local peaks use the upper and lower strips with midpoints within 60 mm of the idler in X. All images show intact film.

| Film and torque | Local control | Local 28 mm | Local 11.6 mm | Whole seam 28 mm |
|---|---:|---:|---:|---:|
| Intact positive | 133.93 | 83.46 | 132.73 | 125.51 |
| Intact negative | 132.54 | 80.01 | 130.12 | 173.86 |
| Missing positive | 179.95 | 84.38 | 130.68 | 125.42 |
| Missing negative | 130.76 | 80.58 | 126.73 | 173.89 |

Under reverse torque the critical lower station remains near world X = −226 mm. Fore idler footprint rotation changes from 10.37 to 10.26 mrad positive and 10.43 to 10.32 mrad negative. A bearing inclination rating requires flexible rings and roller contacts.

For the damaged positive case the maximum bare gap falls from 2.128 to 0.357 mm at full pitch. On reversal total bare reaction falls from 1.256 kN to 65 N. Positive full-pitch local peaks at 5, 3 and 2 mm are 90.88, 84.38 and 83.46 MPa intact and 92.19, 85.35 and 84.38 MPa damaged. Mesh dependence remains. The previous single-force trial at a9e1552 missed the pressure couple and overstated the intact benefit. Its 192 MPa damaged result also changes substantially. Treat the difference as evidence of model sensitivity. A prescribed defect cannot predict debond propagation, plasticity or leakage. Geometric nonlinearity, two-axis shear and actual frame, weld and bearing contact remain open. No BeamNG behavior is inferred.
