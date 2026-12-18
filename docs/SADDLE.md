# Phase 03 · Removable output saddle

[Installed](../renders/saddle/installed.png) · [Radial clearance](../renders/saddle/clearance.png) · [Bench assembly](../renders/saddle/released.png) · [Editable geometry](../blender/master/STRATOS_SADDLE_SOURCE.blend) · [Production mesh](../blender/production/STRATOS_SADDLE.blend) · [Inspection](../tests/validation/saddle.json) · [Load cases](../tests/validation/saddle_load.json)

**Retain the fork for development. Keep the housing open.** Adding a second reaction path at the output cuts modeled transverse movement in both torque directions. Large idler rotation and high elastic peel stress remain. No structural rating, adhesive life, bearing alignment, loaded tooth gap or BeamNG behavior follows from this screen.

## Hardware

The fork bridges the negative-X cassette shoe. The bridge bolts up from below. Two arms reach around the lower corners of the split and each ends in opposed pads. A pad can push on its cover after closing its cold gap. The fork reacts through the bridge, the two anchors and the shoe into the existing angled cassette bracket. Retain the current rear-mid drive, split film, internal posts and shaft centers. No holes through the oil cavity.

Place both production assemblies at their saved world transforms. Suppress the master's transfer envelope and its collection 91 study. Replace only `Service shoe`, `Service bolt` and `Service bolt.001` at negative X. The opposite shoe stays. The [side elevation](../renders/saddle/side.png), [underbody](../renders/saddle/underside.png), [socket faces](../renders/saddle/anchor.png) and [front oblique](../renders/saddle/nose.png) show the interfaces. [Studio](../renders/saddle/fork.png) and [raking light](../renders/saddle/raking.png) show the edge returns.

The [layout](../scripts/automation/saddle_layout.py) reads the [trial dimensions](../engineering/powertrain/saddle.json) and existing vehicle stations. The replacement shoe face is inclined to match the bracket end plane. The registered check requires the two solids on opposite sides and coincident center rays within 1 µm. Verify weld preparation, material compatibility and actual tube engagement before sizing the attachment. The end face is a geometric datum. The bracket and the assumed foundation have no measured joint stiffness.

The source retains bevel, normal and triangulation modifiers, six editable base meshes and packed input snapshots. The production set has six closed meshes, 5,002 triangles and one shared atlas. Reopening compared source positions, triangles and corner normals and checked the baked UV triangles for overlap. The atlas occupies 40.61%. Small bevel islands still need texel and mip checks. The orange anodized finish is for studio review. The vehicle paint, lights, roof, spares and travel remain unchanged.

| Nominal solid | Estimated kg |
|---|---:|
| Fork | 1.005843 |
| Replacement shoe | 0.698023 |
| Two anchors and rings | 0.130108 |
| Complete saddle | 1.833974 |

Use 2,700 kg/m³ for both aluminum parts and 7,850 kg/m³ for the steel hardware. This is gross mass. The fork and hardware alone add 1.136 kg before crediting displaced parts. Do not double count the placeholder mounting allowance. The previous partial transfer remains 55.468 kg and the previous 20.61 kg vehicle overage excludes this substitution.

## Fit and removal

The 16 mm arms are centered 59 mm either side of the shaft. With the top 59 mm below the shaft, the minimum corner radius is √(51² + 59²) mm. Subtract the 74.0029 mm rotating housing radius for a **3.984 mm** bound. The [rear projection](../renders/saddle/overlay.png) is 4 pixels/mm. The circular overlay ignores boot motion, runout, articulated stubs, heat and compliance. Gauge the inner 12 × 6 mm of each toe with 35 opposed ray pairs. All 280 rays hit planar faces. The 80.109 µm result is consistent with the nominal 80 µm at Blender precision. This is a machining and shim target only. The block registration, clear holes and assembly process cannot alone locate the fork that precisely.

Remove the two anchors, then the rings. Lower the fork before disturbing the shoe and bracket. The 32 mm tool corridors clear the adjacent arms by 1 mm nominally. The 12 mm shank envelopes reach 21 mm into the 26 mm tapped reservations. At 144 azimuths the least sampled radial clearances were 0.545 mm at the rings, 0.595 mm through the bridge and 0.099 mm in the thread proxies. The hex recesses and external hex heads are modeled. Verify actual thread form, torque, seating, preload, slip and pullout.

The [inspection code](../scripts/blender/saddle.py) substitutes the production insert, screens 1,022 objects and tests the nearby evaluated geometry. Eleven descending boxes cover all 1,926 fork triangles by polygon clipping, with 0.5 µm box padding. Two further boxes reserve the socket paths. The fork sweep extends to Z = −1 m, including the installed CV and tube. Inflating each fork box by 0.35 mm still clears the tube. A deliberate aft shell intrusion is detected. The shoe and fastening stack have their own mating checks. This is a cold vertical extraction check with coaxial fasteners. The [earlier cassette sequence](PACKAGING.md) and [cover removal restrictions](HOUSING.md) still apply.

### Underside interfaces

The two cover flats intentionally bear on the existing shoe datum at Z = 460 mm. For each half the minimum casing Z minus maximum shoe Z is +0.060 µm over the entire triangulated parts. Across the 64 mm gauged width, probe 17 X stations and four offsets 2 to 8 mm from the split on each side. The 68 opposed pairs per cover give +0.089 to +0.119 µm fore and +0.268 to +0.387 µm aft. Treat values within 1 µm of zero as nominal touching. The recessed film must stay clear. Its signed lower bound is +850.052 µm with 17 matching centerline pairs and no triangle intersection. No external load is applied directly to the adhesive.

## Paired load model

The [calculation](../scripts/automation/saddle.py) retains the pressure centroid, three bearing couples, 9.8 kN initial tie preload, 60 mm return springs and 6 mm tangent plates of the [bond trial](BOND.md). Compare against the same curved model with the fork removed. Changing the return kinematics also changes the baseline.

Each edge station has two quarter-circle aluminum strips at 40 mm mean radius and straight terminal legs ending at the 0.20 mm intact film. Local coordinates are radial, aft and rotation in that plane. Integrate axial, shear and bending flexibility by unit loads at the film midplane. Use 128 midpoint intervals per arc and two Gauss stations per straight. Add radial membrane compliance equivalent to 100 mm of panel per side. Sum the two arms and the adhesive in series. The 4.30 mm film width carries normal force, radial shear and a moment by linear normal traction. Use E = 1.8 GPa and ν = 0.35. Include the moment contribution when finding the tensile edge peak. No circumferential shear, wall-to-wall membrane coupling, plasticity, debonding or geometric stiffening is represented. Corner stations receive half the adjacent length on each edge. The curved strips are an idealization of the rounded polygonal casting.

Average the 35 bilinear displacements over each measured toe. The arm is a uniform L-shaped compliance estimate with an 18 mm upright, 22 mm base, axial and bending deformation and upright shear. Foundation translation and pitch are shared with opposite signs at opposite covers. Trial stiffnesses are 30 MN/m and 80 kNm/rad. Assume a rigid bridge with no slip at the bolted base. The model omits torsion about Z, the actual taper, bracket flex distribution and welds.

Condense each lower return to the split and retain its local flexibility under vertical seat pressure. Use the 64 mm gauged width with tributary length weights. Each pressure acts at a 5 mm rigid offset from the split, approximating the center of the gauged patch. Recover film resultants with these reactions included. The two zero-gap seats can lift independently and share a vertical spring of 100 MN/m. They are frictionless against the case. Four axial toes and two vertical seats give up to 64 contact sets. Require nonnegative gaps and forces with zero complementary work. Check assembled residual, each plate's axial balance, tie compression and the work identity including initial gap take-up. This nonlinearity is limited to contact. All modeled ties remain on their clamped branch.

The seat reactions are incremental responses to the three prescribed couples. Gravity, complete bearing forces, the opposite cassette shoe, installed precompression, local pressure distribution and coupled frame motion are outside this model. Positive torque produces 1.67 and 2.03 kN on the output shoe with the fork installed. On reversal both patches lift by about 0.67 mm. Test vertical foundation stiffnesses of 10 and 1,000 MN/m for sensitivity. The positive peaks are 0.985 and 1.000 mm respectively. Removing both seats reproduces the earlier 2.029 and 0.967 mm positive results without and with the fork.

## Results and decision

For a 55/45 fore/aft split on the 2 mm grid, the table gives the largest absolute transverse displacement among retained translations on either cover. Rigid disk translations refer to their centers. No interpolation to all points on the disk or return is implied.

| Torque sense | Fork removed, mm | Fork seated with cold gap, mm | Pad thrusts, N in fore then aft pairs | Peak radial shear, MPa | Peak peel, MPa |
|---|---:|---:|---|---:|---:|
| Positive | 2.072 | 0.997 | 175, 0, 0, 0 | 0.502 | 133.9 |
| Negative | 2.458 | 1.021 | 455, 127, 120, 241 | 0.409 | 174.0 |

Within each pair, the more negative X comes first. The largest nominal equivalent upright bending stress is 54.74 MPa using a uniform rectangular reference section. The actual roots, shoe and welds require separate checks. The fore idler footprint still rotates 10.37 and 10.43 mrad. These are footprint rotations, distinct from bearing race alignment.

Each grid has 23 variants and both torque signs. Positive maxima on the 5, 3 and 2 mm grids are 1.085, 1.024 and 0.997 mm. Negative maxima are 1.109, 1.052 and 1.021 mm. Peak negative peel changes from 180.7 to 180.6 to 174.0 MPa. Mesh sensitivity remains. Removing radial film shear raises the fine-grid movements to 1.127 and 1.146 mm. Reversing the reaction bias exchanges the two covers. Balanced loads give zero radial shear. Also tested 20 and 240 µm gaps, a tenfold softer axial foundation and radial membrane lengths of 10 and 1,000 mm.

### When the fork engages

The 52% and 58% reductions apply only to the 55/45 comparison above. At 50/50 and positive torque, the toes stay clear and both peaks are 0.57195 mm. At 50/50 on reversal all four pads engage, yet the peak changes only from 0.58495 to 0.58446 mm. Positive torque at 50.15% fore share gives just 62.86 µm of free approach and no thrust. At 50.25% it reaches 92.99 µm and the first toe carries 1.58 N. All three grids bracket that transition.

At 55/45, solve the two seats with the fork removed. Their zero initial gaps allow linear scaling to first toe contact. Divide the 80 µm clearance by maximum free approach to estimate engagement at 5.248% of the positive load and 3.274% on reversal on the fine grid. Resolve both configurations at 99% and 101% of each threshold. Free approach is 79.2 and 80.8 µm respectively. Below onset, both configurations agree. Above it the first pad carries 0.097 N in either direction. These small forces locate a model transition. They do not predict the response of real machined gaps.

The remaining peel corresponds to nearly 10% nominal tensile strain at the modeled edge. A linear adhesive law is unreliable here. Do not approve the split. Next, add mechanical perimeter restraint and test an imperfect seam with lift-off and large deformation. Establish anchor slip, thermal gap, mount compliance and actual bearing flexibility before relying on loaded mesh or CV clearance. See [known issues](KNOWN_ISSUES.md) and [reproduction](../README.md).
