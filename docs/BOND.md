# Phase 03 · Reinforced transfer housing

[Rear land and carriers](../renders/transfer/lands.png) · [Withdrawal](../renders/transfer/unfastened.png) · [Closed under strip light](../renders/transfer/closed_raking.png) · [Editable source](../blender/master/STRATOS_TRANSFER_SOURCE.blend) · [Production mesh](../blender/production/STRATOS_TRANSFER.blend) · [Geometry report](../tests/validation/transfer.json) · [48 plate cases](../tests/validation/bond.json)

**Keep the split open for redesign.** Widening the outer feet reduces rotation under the same assumed restraints but increases normal traction in the bond. The biased load produces displacements on the scale of the plate thickness. The transverse model cannot establish survival, physical failure stress, bearing alignment or loaded gear clearance. The next design should give the output end a mechanical reaction path to the surrounding structure and carry shear across the split.

## Geometry and assembly

The return and output feet grow from 61.5 and 54 mm radii to 67.5 mm on each cover. The conical transitions start 34.5 mm from the split and reach the panel at 54 mm. They stay 2.5 mm axially beyond the nominal tooth face at the start of the flare. The idler retains its 82 mm foot. The shaft layout, bearing sizes, post lands, eight recessed screws, installation planes and vehicle master remain fixed. [Joint dimensions](../engineering/powertrain/joints.json) include the trial properties.

Machine 0.1 mm off each rim and retain the two 0.85 mm bevels. A continuous 0.20 mm film fills the space between the flat lands. In the inspection view it is picked out with the bronze material and displaced 56 mm to show both edges. Each reopened shell and film face has 48 matching boundary segments around the two loops. Straight sections measure 4.30 mm across. The mesh covers 7,109.392 mm² and displaces 1.422 cm³. Density 1,200 kg/m³ gives 1.71 g. The atlas has no detected triangle overlaps. The narrow film islands need a separate texel density decision before game export.

The 50 triangulated meshes use 50,396 triangles. The subtotal increased from 55.150 to **55.468 kg**, 6.468 kg over the splitter line. Substitution alone puts the vehicle at about 2,320.61 kg. Keep the vehicle inventory unchanged until the boundaries for seals, fluid and mounts are resolved.

On the bench, the proposed sequence is to dry-fit both sets of posts, control bond thickness, assemble and cure before installing the primary and dog. A cured seam would require separation and cleaning before repair. The [withdrawal image](../renders/transfer/unfastened.png) shows all 19 fore pieces after 90 mm of travel with the film left on the aft half. The [external sweep](HOUSING.md) assumes the bond has been released. The fixed dog and cooling run still interfere at 34.00 and 76.31 mm. Six screw paths still cross the primary. No release method, adhesive, clamping fixture or sealing process is qualified.

## Displaced geometry checks

At the 305, 325, 345 and 750 ?m one-sided stops, intersect the actual idler triangles with the film and each of the four outer carriers at 96 angles per pitch in each axial direction. The last stroke is a thermal proxy. All 3,840 added pairs clear. For the film, sample the midplane intercepts of the generators connecting full-height tooth tips. For each carrier, sample the full and relieved tooth-edge vertices within 120 mm of its axis on its side of the split. Report minimum sampled distances across both travel directions in the [geometry record](../tests/validation/transfer.json).

| Stroke, ?m | Film, mm | Return, mm | Output, mm |
|---:|---:|---:|---:|
| 305 | 30.019 | 21.848 | 28.116 |
| 325 | 30.019 | 21.848 | 28.106 |
| 345 | 30.019 | 21.848 | 28.096 |
| 750 | 30.019 | 21.848 | 27.891 |

The fore and aft minima agree to the displayed precision. An independent [geometry probe](../tests/validation/annulus.json) encloses the rotating idler and each stationary carrier in cylinders at their measured maximum radii. It also checks every film triangle against a separating X or Z plane outside the idler disk. These conservative radial bounds apply at all rotations and axial offsets with fixed axes. After 1 ?m for transform and reporting error the film retains at least 30.018 mm and the four carriers at least 17.774 mm. Neither bound includes load deformation. The probe and solver use the same restraint radius from the joint inputs. The record includes all three asset hashes and the measured radius range on each mating face.

## Two independent plates

The [earlier 40 cases](HOUSING.md) retain the old foot sizes and idealized rim variants as controls. Their geometry digest identifies the staged assembly. Only [bond.py](../scripts/automation/bond.py) uses the new foot sizes and measured land width for the two-cover trial. It reuses the 514 × 189 × 6 mm tangent plate, MITC4 elements, rigid disks, contact-limited post law and three eccentric bearing couples. The two outward coordinates have opposite global signs. Their **sum** gives relative displacement of the plate edges, including return deformation. The difference permits the covers to bend together. Evaluate both torque signs at 5, 3 and 2 mm nominal grid spacing. Compare the old and flared islands under identical biased loads at all three spacings. Also evaluate nine variations on the two finer grids.

Divide out the earlier common 1.10 load factor. Apply either 1.00 and 1.00 or 1.10 and 0.90 to nominal half reactions fore and aft. This preserves the pair sum and tests a hypothetical 55/45 load split. The model prescribes this split and does not determine it from shaft flexibility or bearing contact. Use the refined local idler pressure centroid. Check the [reduced preload](../tests/validation/bond.json) of 9.8 kN at each screw. The linear branch is accepted only while both tension and compression remain positive and reproduce the nonlinear law. No modeled post loses compression in these 48 cases. This cannot establish real clamp retention.

Represent the primary and gearbox at the return axis by independent, grounded circular distributions of axial springs. For total stiffness K and radius r the rotational stiffness about either diameter is Kr²/2. Test K of 0.1, 1 and 10 GN/m on both sides and soften each side separately. The [Blender probe](../tests/inspect_annulus.py) found both mating surfaces at all 360 azimuths on both 60 mm centerlines, within 0.24 µm. This only checks nominal surface coincidence. The circular attachments and stiffnesses are assumptions. No actual flange fasteners, preload, mount flexibility or freedom to lift are established.

Use normal springs over tributary edge lengths. For length L, aluminum thickness t, land width b, cover depth d, film modulus Ea and film thickness h, the series compliance is

    (2d − h)/(70 GPa × t × L) + h/(Ea × b × L)

The reduced rectangular perimeter represents 6,045.8 mm², about 85% of the actual land. Locations are **plate coordinates** relative to the case center. Do not locate a crack on the rounded casting using these coordinates. Trial Ea is 1.8 GPa, reduced to 0.18 GPa for sensitivity. Vary h linearly between 150 and 250 µm in both orientations, stress-free at cure. Remove 60 mm of adhesive centered under the output along the lower edge for a separate defect case. Integrate partial lengths at the ends. For missing strips, solve for compressive contact only after closure of the initial gap. The calculation condenses both plates onto the missing strips, solves nonnegative normal force and remaining gap with complementary work, then restores full displacements. The reported plate displacement includes elastic shortening of the returns. Check the assembled residual below 0.0001 N or Nm and the force and moment balance of each cover within 0.01 N and 0.001 Nm.

## Local split measurements

The [48 cases](../tests/validation/bond.json) distinguish three signed or nonnegative measurements, in ?m.

* `plate_edge_sum_um` is the minimum and maximum sum of the two outward displacements at the plate boundary.
* `film_change_um` is the change in adhesive thickness on bonded portions only, computed as local traction times initial film thickness divided by film modulus. Positive values mean extension.
* `bare_gap_um` is null on intact seams. In the missing strip it is the range of remaining free space. For positive compressive contact force F on a strip of length L, add the initial gap and F ? (2d ? h)/(70 GPa ? t ? L) to the plate-edge sum. The latter correction restores the elastic shortening of the two aluminum returns. Each `bare_strips` row records plate X in mm, missing length in mm, plate-edge sum in ?m, contact force in N and remaining gap in ?m. The audit reconstructs each gap and checks contact complementarity.

With the 60 mm defect on the fine grid, positive torque moves the plate edges by ?218.84 to +58.32 ?m. Adhesive thickness changes by ?10.20 to +4.84 ?m. The remaining bare gap is 0 to 80.39 ?m. Reversal gives a bare gap of 272.44 to 427.91 ?m and maximum film extension of 12.94 ?m. This distinction matters when interpreting contact and nominal strain.

## Reading the results

The table gives fore foot rotations in mrad, peak positive normal traction in MPa and maximum absolute transverse nodal displacement across both plates in mm. It uses the 2 mm grid and 1 GN/m mating restraints.

| Foot and load | Torque | Return | Idler | Output | Tension | Movement |
|---|---|---:|---:|---:|---:|---:|
| Old, 55/45 | + | 0.404 | 13.248 | 26.138 | 33.53 | 6.03 |
| Flared, 55/45 | + | 0.313 | 11.709 | 20.331 | 41.78 | 5.37 |
| Old, 55/45 | − | 0.401 | 13.685 | 28.426 | 32.87 | 6.36 |
| Flared, 55/45 | − | 0.289 | 12.068 | 21.739 | 47.92 | 5.45 |
| Flared, 50/50 | + | 0.320 | 1.397 | 0.821 | 41.78 | 0.11 |
| Flared, 50/50 | − | 0.295 | 1.345 | 2.114 | 47.92 | 0.24 |

Identical supports decouple common bending from relative plate-edge motion. The 55/45 split excites common bending strongly while leaving film deformation unchanged. The large movement is especially sensitive to the omitted in-plane shear transfer and sidewall bending. Values approaching the 6 mm thickness exceed a credible small-displacement range. Even balanced loading gives appreciable foot rotation. These angles describe rigid footprints and cannot be equated to the supplier's raceway inclination limit.

Under negative torque with flared feet and biased loading, peak tension is 53.59, 45.83 and 47.92 MPa on the three grids. The trend against the old feet persists. Magnitudes are mesh-sensitive. A 60 mm void under positive torque produces 1.59 kN of bare contact over 20 nodes on the fine grid versus 1.82 kN on the 3 mm grid. Reversal opens the gap and yields a local tensile peak of 116.47 MPa versus 116.36 MPa. Edge concentrations and 6.47% peak predicted film strain make a linear-elastic strength interpretation unreliable. With the weaker film, peak absolute strain exceeds 20% even without the void. No adhesive allowable or fatigue life has been assumed.

Retain the unloaded 0.4173 mm tip reserve only for rigid assembly checks. Resolve curved returns, apertures, local bearing compliance, in-plane forces, joint shear, large deformation, thermal movement, bond damage and measured mating restraint before accepting this design. See [other issues](KNOWN_ISSUES.md) and [reproduction](../README.md).
