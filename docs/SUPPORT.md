# Phase 03 · Loaded idler supports

[Carrier detail](../renders/transfer/carrier.png) · [Exploded assembly](../renders/transfer/thrust.png) · [Production mesh](../blender/production/STRATOS_TRANSFER.blend) · [Editable source](../blender/master/STRATOS_TRANSFER_SOURCE.blend) · [Elastic results](../tests/validation/support.json) · [Blender measurements](../tests/validation/transfer.json)

The [fastened housing trial](HOUSING.md) extends this local study. Use its revised geometry counts and mass for the assembly. It retains these bearings, flares and thrust lands.

**Keep the transfer provisional.** The flared supports improve the calculated inclination and load distribution. The result depends strongly on where the cover is restrained. The refined raceway circle fit exceeds the 0.5 mrad catalog reference. No inclination, life or contact stress approval is established.

## Design change

Both aluminum carriers now grow from 61 mm radius at 34.5 mm off center to 82 mm at the cover, 54 mm off center. The conical transition replaces the old rear bevel. The larger footprint takes bending load into the cover. The bearing seat, shaft, pocket, gear teeth, centers, case envelope and gearbox remain fixed. Both bronze washers are now 1.675 mm thick. Maintain the groove on the rotor side. The selected cold gap per side is 0.325 ± 0.020 mm. Confirm whether this much end float is acceptable under reversal and impact.

Before the housing trial the 25 closed meshes totaled 39,764 triangles. The production estimate is 54.488 kg before fluid, seals, retention and ancillary hardware. It adds 0.464 kg over the last candidate and exceeds the provisional allocation by 5.488 kg. Keep the vehicle master and its 56 mm study separate.

## Calculated response

The [solver](../scripts/automation/support.py) uses the [existing idler solid](IDLER.md), 36 mm bore and 0.65 pitch tooth patches. Both sides see 110% load with mirror symmetry. Each bearing must return 97,906.82 N along the resultant. The solver now finds the pressure distribution and rigid lateral translation together. The former prescribed-pressure severe case remains a separate sensitivity.

| Model | Reaction center, mm | Circle fit, mrad | Material mean, mrad | Relative surface, mrad | Peak bin, MPa | Hot gap, µm |
|---|---:|---:|---:|---:|---:|---:|
| Rigid outer support | 28.06 | 0.228 | 0.244 | 0.310 | 43.4 | 225.5 |
| Straight, main | 39.00 | 3.324 | 3.293 | 3.172 | 109.1 | 54.5 |
| Straight, fine | 39.11 | 3.380 | 3.357 | 3.209 | 113.4 | 50.8 |
| Flare, main | 33.73 | 0.757 | 0.424 | 1.400 | 68.0 | 160.3 |
| Flare, fine | 33.75 | **0.764** | 0.432 | 1.404 | 69.5 | 160.5 |
| Clamp at 85 mm | 33.10 | 0.562 | 0.187 | 1.209 | 64.6 | 154.3 |
| Clamp at 115 mm | 36.71 | 1.953 | 1.820 | 2.255 | 86.5 | 125.8 |
| Half foundation stiffness | 32.30 | 0.999 | 0.589 | 1.899 | 55.1 | 162.8 |
| No steel ring contribution | 36.22 | 1.131 | 0.563 | 2.199 | 94.8 | 58.9 |

All rows use the revised gap. The center is the first moment of projected reaction measured from the web center. The three angular measures use outer-end minus inner-end motion for the shaft and housing, subtract the two signed differences and divide the magnitude by 40 mm.

* **Circle fit** measures relative geometric tilt to first order. Translating a circle by (dx, dy) changes the radius by dx cos θ + dy sin θ. The mean is uniform expansion. The first radial Fourier harmonic gives the fitted center, with the sine term zero by symmetry. A separate least-squares fit over 1,024 points checks this result for every case.
* **Material mean** tracks the mean Cartesian displacement of the original material points. It includes tangential motion through (radial cosine coefficient − tangential sine coefficient)/2 at harmonic one. The two measures coincide for rigid translation and can diverge under distortion.
* **Relative surface** uses the largest absolute relative change in radial displacement between ends sampled over ±90° to the resultant. It includes local distortion.

Every flared circle fit in the original one-factor study exceeds 0.5 mrad, including the stiff foundation trial at 0.543 mrad. The earlier conclusion based on the 0.432 mrad material mean is withdrawn. Confirm the supplier's inclination definition, effective contact span and load conditions before judging compliance.

### Assumptions and verification

* Use the 6 mm end plate and carrier as one continuous aluminum section, E = 70 GPa, ν = 0.30. Clamp a circular boundary at 95 mm radius. Approximate the center by a free 2 mm radius cutout to avoid a coordinate singularity. Ignore the nose break, old rear bevel, adjacent apertures, split joint and external loads. The clamp is a sensitivity parameter. No fastener circle or measured stiffness has been established.
* Represent the outer ring by a perfectly bonded 3 mm steel liner over 40 mm, E = 210 GPa, ν = 0.30. Assume an effective compressive stiffness of 10¹² N/m³ referred to the journal area and 10 µm radial clearance. These are exploratory values. The 25 µm polygon allowance is independent. Vary the liner, restraint, stiffness, clearance and parabolic end relief individually. The peak is averaged foundation pressure on the nominal cylinder. Actual roller geometry, spacing, crowning, press fit, slip, load-dependent stiffness and Hertz stress need supplier data.
* Use bilinear meridional solids, mapped quadrilaterals through the flare and 2 × 2 Gauss integration. Solve for unit loads integrated over each axial strip in each Fourier harmonic. Check reciprocity, equation residuals and the reaction at the temporary translation constraint. Couple the two surfaces using mirrored angular bins and work-conjugate average displacement. Find nonnegative bin forces by an active set solve with a prescribed Cartesian resultant. Clear bins carry zero force. Compressed bins carry stiffness times interference times bin area.
* Main and fine discretizations use respectively 1.5 and 1 mm nominal spacing, orders 24 and 32, 16 and 24 axial strips and 36 and 48 mirrored angular bins. The flared circle fit changes by 0.8%, the material mean by 1.8% and peak average pressure by 2.2% on refinement. The model omits actual teeth, friction, asymmetric housing loading, material yield and thrust contact. Refinement checks numerical sensitivity only.
* The report saves forces, translation and displacement coefficients. The fast audit independently integrates cosine over each arc using its endpoints, checks equilibrium and the compression law, then reconstructs pressure, centroids, inclination and gaps. The fast audit relies on the existing manifest for field integrity. Before refreshing that manifest, the staged audit reruns 17 detailed solutions and the 162-case grid and compares the entire report, including axial displacements. The [tests](../tests/test_support.py) include distorted element patches, force and moment reproduction, a rigid analytic contact case and invalid evidence.

## Thrust and packaging

At each of seven radii on each land and 721 angles from 0 to π, subtract cover backing displacement from rotor end displacement. Assume a thin facing follows the backing and use mirror symmetry for the other half. For the tight fit subtract the largest closure and 110 K steel and bronze growth against a cold cover. At fine resolution the old 150 µm nominal gap would close by 14.81 µm beyond contact. This indicates potential binding. The free solution loses validity once contact occurs. The new nominal gap leaves 160.54 µm by the same calculation. The single-parameter minimum of 58.85 µm falls to 53.71 µm in the combined grid. For the opposite extreme charge the full absolute displacement envelope plus hot aluminum growth against the loose fit. The largest flared estimate is 660.95 µm. Local thermal gradients, interactions outside the grid, washer flex, bond compliance, oil film, axial inertia and impact loads still need testing.

Measure each cold land in assembly. The Blender sweep checks ±315 µm near the nominal stops and ±305, 325, 345 and 750 µm at the selected and proxy limits. At 750 µm the smallest sampled carrier gap is 1.250 mm. Charging the full 1.0042 mm stack again leaves 0.246 mm, conservative because the stack already includes motion. The separate flare-to-face bound leaves 0.746 mm after that stack and proxy travel. The radial disk bound to a neighboring gear leaves 2.272 mm after stack. The reopened assembly checks 192 outer foot rays and 384 adjacent gear to flare pairs, in addition to the prior sweeps. These are unloaded checks. The 0.417 mm tip reserve still needs loaded verification.

### Combined tolerances

The report's `envelope` contains 162 combinations. Each row gives the mesh name, clamp radius (85, 95 or 115 mm), flare flag, equivalent bonded steel liner (0, 1.5 or 3 mm), foundation stiffness (0.5, 1 or 2 × 10¹² N/m³), clearance (0, 10 or 25 µm), and end relief (0 or 20 µm). Inputs are stored in SI. The final three columns give hot gap and maximum opening in µm and circle fit in mrad.

The limiting combination used a 95 mm clamp, no liner stiffness contribution, 10¹² N/m³ foundation, zero clearance and 20 µm end relief. Hot gap and opening were 53.7104 and 660.9531 µm on the main mesh, 53.8202 and 660.8433 µm on refinement. Circle fits across the grid span 0.310 to 2.771 mrad. Of 162 combinations, 147 exceeded 0.5 mrad. Counts describe a deterministic sample without probability weights. The 325 µm nominal gap remains provisional until fastener compliance, actual bearings and axial reversals are known.

### Seal track

The [proposed lip](../scripts/automation/seal_track.py) occupies 49.25–49.45 mm from the idler midplane on each side, within the 49–51 mm seal body. The shaft stays at full diameter from 7 to 51 mm. The reopened mesh check recovers both endpoints and tests both lip edges in both directions. Axial overlap is independent of rotation. The radial 25 µm value is only a graphics gap.

At 750 µm travel the retreating band has 1.250 mm of nominal straight land. Reserve 0.7542 mm by taking the existing 1.0042 mm stack and replacing its 0.25 mm travel term with the explicit stroke. The outer track edge then has 51 − 0.750 − 49.45 − 0.7542 = 0.0458 mm remaining. Within the seal body, the assumed ±0.15 mm lip location allowance leaves 0.10 mm to the nearer edge. The 0.20 mm width must include contact spread and wear. Verify these requirements on a real seal before selecting it. Neither working pressure nor sealing performance has been established.

## Next decision

Establish the load path through the fastened cover and case, including the other two bearing reactions. Repeat with measured ring and roller geometry and joint stiffness before accepting the axes or modifying the bore. Check hot thrust impact, pressure, retention and lubrication. The 115 mm clamp and soft foundation results rule out freezing this support today.

Run `python scripts/automation/support.py` with the [solver dependencies](IDLER.md) and one BLAS thread. Use `--stage` for a changed study, alongside the idler and transfer staging commands in the [README](../README.md).
