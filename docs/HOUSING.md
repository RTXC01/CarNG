# Phase 03 · Fastened transfer covers

[Closed](../renders/transfer/closed.png) · [Grazing reflection](../renders/transfer/closed_raking.png) · [Withdrawal](../renders/transfer/unfastened.png) · [Single tie](../renders/transfer/joint.png) · [Rear half](../renders/transfer/inside.png) · [Axes and ties](../renders/transfer/overlay.png) · [Geometry](../tests/validation/transfer.json) · [Plate calculation](../tests/validation/housing.json)

**Do not freeze this housing.** Eight recessed screws fit the available gear valleys and corners. A transverse plate calculation raises concerns about the outer bearings and separation of the perimeter. The eight ties alone do not establish adequate restraint. Assemble the transfer on the bench before installing the primary drive and dog hardware. Keep the cooling line detached during cover removal.

For the subsequent flared outer seats and bonded split, see the [two-cover trial](BOND.md). The geometry counts and transfer mass on this page refer to checkpoint 84d0bc9.

## Assembly

The [editable assembly](../blender/master/STRATOS_TRANSFER_SOURCE.blend) retains three driven rotors. Show the Housing collection objects for the closed case. The [production assembly](../blender/production/STRATOS_TRANSFER.blend) contains 49 closed, triangulated meshes with split normals and one checked atlas. The 50,204 triangles include 10,440 added for the drilled cover, screws and posts. These are inspection assets. Optimize the exterior and hidden internals separately before export. The prior 39,764-triangle geometry survives in the preceding checkpoint. The vehicle master, rear-mid engine and automatic, installation envelope and signed axes remain fixed.

[Joint parameters](../engineering/powertrain/joints.json) specify an M8 × 80 mm trial with 5 mm hex recess, 90° countersink, 0.30 mm head recess and 9 mm clearance bore. The machined fore cover and each pair of 18 mm posts meet at planar lands. Assume the posts are integral to each casting. Keep the land faces separate for inspection. Detail root fillets, manufacturing access and local reinforcement before accepting loads. The rear post has a 24 mm thread zone and a relief cavity behind it. The shank reaches 20.3 mm into that zone, leaving 3.7 mm to the relief. The 8.1 mm thread envelope gives visual clearance. Threads, tap lead, screw grade, seat yielding, thermal mismatch, preload loss, sealing, thread stripping and fatigue remain unverified. The screw is retained by the assumed thread in the mechanical model.

The [Blender check](../scripts/blender/transfer_check.py) measured all 576 head-to-seat samples within 0.165 µm, 384 post land and split probes and 4,608 post-to-rotor combinations over 96 angles. The cylindrical bound uses the largest reopened gear tip and post radii with the signed centers. The minimum nominal disk gap is 5.2721 mm at ties 2 and 6. The 1.0042 mm stack leaves 4.2679 mm. This bound holds at every gear angle. It does not include housing movement. The previous 0.4173 mm unloaded gear-to-case reserve still governs.

The covers now weigh an estimated 6.793 kg. Posts add 0.414 kg and screws 0.262 kg. Net change from the prior assembly is +0.662 kg after drilling. The partial subtotal reaches **55.150 kg**, 6.150 kg over the splitter line. Substitution alone puts the vehicle at 2,320.29 kg. Keep the base inventory unchanged pending complete boundaries for fluid, seals, retention, drive shafts and mounts.

## Removal access

For each screw the [master probe](../scripts/blender/transfer_insert.py) casts 49 forward rays through 100 mm, starting 0.5 mm inside the face to catch flush obstacles. Samples include the center, 4 mm radius and 8.5 mm radius. Include the dog parts from collection 91. Test the evaluated frame, suspension, powertrain except the superseded transfer, cockpit, fittings, cell and fluid objects in collections 20–26. All coordinates below are global X and Z in mm.

| Tie | X | Z | Rays blocked by primary |
|---|---:|---:|---:|
| 1 | 212 | 516.5 | 49 |
| 2 | 53 | 678.5 | 49 |
| 3 | 60 | 519.5 | 49 |
| 4 | 94 | 519.5 | 49 |
| 5 | −274 | 678.5 | 0 |
| 6 | −115 | 516.5 | 3 |
| 7 | −122 | 675.5 | 14 |
| 8 | −156 | 675.5 | 0 |

The rays missed the driver obstructions. The [continuous volume check](../scripts/automation/withdrawal.py) clips each obstacle triangle to the full swept axial slab and tests its XZ projection against the cylinder, including edge and interior hits. Bound the rotating screw by 8.5 mm radius over its full installed length and 90 mm withdrawal. Use a coaxial 24 mm OD extension, 80 mm long, moving the same distance. The tip includes a 0.5 mm face allowance. Compare only to surrounding master geometry. The envelope excludes the tool handle. Holes, threads and head contact are separate fit checks. This screen assumes no initial containment in another solid.

The swept cylinders determine tool and screw obstructions. The 100 mm rays are retained as a separate diagnostic and may miss obstacles between samples. The validator accepts additional contacts in either volume even when every ray misses. It checks previously confirmed conflicts against this master.

The six primary obstructions remain. Even with the primary unit removed, the extension meets the rear bulkhead at ties 2, 5, 7 and 8 and the cockpit floor at 5. For the cover itself, move all 19 fore pieces together including bearings and thrust washer. Intersect each moving triangle against external triangles over the entire 90 mm stroke using time intervals on face normals, edge cross products and coplanar edge normals. Exclude the primary unit and its integral input, replaced transfer and stationary insert internals. Include the separate dog and evaluate each obstacle independently. The [stored contacts](../tests/validation/transfer.json) show the fixed dog flange at 34.0 mm, lugs at 50.0 mm, sliding flange and sleeve at 66.0 mm and a cooling run at 76.31 mm. No other external surface crosses that stroke in this configuration.

Remove the cassette for bench access. Disconnect cooling and remove primary and dog hardware before withdrawing the forward assembly. The render illustrates order. Validate shaft and bearing disengagement, the removal of those obstacles, handle access, sealant release, dowels and the full sequence separately. The existing vehicle service box check covers the cassette mounts only.

## Load path

The [solver](../scripts/automation/housing.py) asks how the global cover bends when all three supports load it. Use two mirrored ends at the earlier peak factor of 1.10 on each balanced reaction. This magnifies both sides together. The sign labels reverse tangential force while keeping separation force unchanged. On the cover, return and output each receive half the biased tangential force and opposite radial forces. The idler carries the opposing tangential sum. The XZ forces balance and their sum of moments about Y vanishes. Magnitudes are 54.014, 97.907 and 54.014 kN in return, idler, output order. The recorded loads include global XZ vectors and their generalized couples.

Take moments from the 57 mm cover midplane to the 36 and 34 mm outer bearing centers and the [fine local idler solution](SUPPORT.md) at 33.7485 mm. A slope g moves a point an inboard distance e by e × g in plane, so the generalized load on g is e times the XZ reaction. Assume a rigid island over each foot. The flat panel extends to the 43 mm corner tangency of the master, for a 514 × 189 × 6 mm plate. Use rectangular four-node Mindlin elements with edge-interpolated transverse shear, 2 × 2 quadrature, E = 70 GPa, ν = 0.30 and shear factor 5/6. The three unknowns at each node are outward displacement and two gradients. Tie each rigid island to a plane through its center. The analysis retains the eccentric bending couples only. In-plane flexibility, distortion inside the islands, curved returns and the asymmetric shaft openings are omitted. Mirror symmetry also neglects the difference between the two tapped and clearance sides in plate deflection.

At the eight post locations impose the total relative movement 2w between cover lands. Model the bolt with 36.6 mm² effective area and E = 210 GPa through the midpoint of engagement. From that midpoint the unloaded tail connects in series to the rear cover. Integrate length divided by EA separately over the three post bore sizes. Equivalent stiffnesses for the bolt, clamped material and rear tail are 109.57, 210.24 and 249.60 MN/m. Assume 14 kN preload, with a second trial at 9.8 kN. Bolt tension and post compression act in parallel with opposite signs. Each force is limited below by zero. The active set updates both this law and rim contact. Check nodal force and moment residuals below 0.0001 N or Nm and global equilibrium within 0.01 N and 0.001 Nm. No joint shear, angular compliance, friction or bolt bending is resolved.

## Restraint sensitivity

The four reference alternatives use the same ties with **zero initial rim gap and zero installed rim compression**. Preload balances locally at the posts. The sensitivity below changes the stress-free edge fit. Free edges ignore the return entirely and can cross. Contact edges transfer compression alone through axial strips of wall thickness over 60 mm per side. Joined edges carry both signs through those strips. Clamped edges fix displacement and rotation. Joined and clamped edges are theoretical comparisons. The 2 mm results below report **foot rotation** in mrad, independent of the earlier local journal-to-raceway circle fit. Do not add these magnitudes to that fit or use them as a supplier pass/fail test.

| Edge | Sign | Return | Idler | Output | Minimum post compression, kN |
|---|---|---:|---:|---:|---:|
| Free | + | 70.60 | 13.68 | 29.87 | 6.24 |
| Free | − | 18.65 | 14.22 | 102.52 | 6.29 |
| Contact | + | 46.30 | 3.36 | 16.63 | 2.84 |
| Contact | − | 9.91 | 3.33 | 70.13 | 1.26 |
| Joined | + | 3.60 | 1.46 | 5.12 | 11.89 |
| Joined | − | 1.86 | 1.48 | 7.33 | 12.79 |
| Clamped | + | 2.22 | 0.57 | 2.41 | 13.30 |
| Clamped | − | 0.83 | 0.57 | 4.92 | 13.52 |

Contact-only edges predict 14–21 mm peak relative opening. This exceeds the small-deflection regime. Treat the large free and contact responses as warnings only. In the contact screen one or two joints lose compression at 9.8 kN preload. Peak nominal screw stress at 14 kN preload reaches 564 MPa. Neither preload is a torque specification. A hypothetical joined edge cuts motion substantially but asks for nearly 30 MPa peak tensile traction on a full 6 mm section. The actual bevel reduces the sealing land. No bonded joint has been selected.

### Installed rim fit

At 2 mm spacing solve zero load and both torque senses with nominal and reduced preload. Set the total initial mismatch to −50, 0 or +50 µm, as exploratory values. For signed gap g and outward movement w at one edge, the strip compresses when w + g/2 is negative. The recorded rim range is 2w + g. A negative value represents elastic shortening. Contact counts refer to nodes, with unequal lengths per node. The solver enforces combined equilibrium from the stress-free rim in each case.

With 50 µm interference, 489 of 708 edge nodes carry compression before torque, returning 9.47 kN in total. With a 50 µm gap the idle rim carries none. At full preload under positive torque, interference versus clearance changes active nodes from 233 to 199 and idler tilt from 3.13 to 3.57 mrad. Under negative torque the minimum remaining post force falls to 0.87 kN with interference. At 9.8 kN preload, two ties unload for positive torque and one for negative at all three fits. The same small-deflection limitation applies. This sweep does not justify choosing a joint from contact force alone.

The 5, 3 and 2 mm grids capture the same sensitivity. The positive contact idler rotation changes from 3.893 to 3.617 to 3.356 mrad. The last step changes the negative clamped idler estimate by about 9%. Stair-stepped footprint boundaries limit precision. The combined 40 trials give a design screen only. Actual bearing inclination, oil film, hot gaps and loaded tip clearance require coupled local and global motion.

## Next decision

Reject the eight-tie configuration for freeze. Across all six fine contact cases at full preload, even the one-sided outward displacement exceeds the 6 mm plate thickness. The regression records this as a reason to reopen the design. Neither the 0.4173 mm unloaded gear reserve nor the earlier local hot gap establishes a positive loaded clearance. Require a coupled large-displacement solution with measured or tolerance-derived spatial rim variation before claiming either clearance.

Design a perimeter load path and reinforce the outer bearing seats while preserving the gear envelope. Test restraint from the mating primary drive and gearbox explicitly. Model both covers, compliant joints, apertures and bearing contact together before adjusting the idler again. Resolve mass and access alongside stiffness. Keep the [other open checks](KNOWN_ISSUES.md) active.

Run the commands in [README](../README.md) with one BLAS thread. The staged audit repeats the housing calculation against the selected transfer geometry and the validated local solution. The [tests](../tests/test_housing.py) include element patches, reversal, separate joint states, tolerance failures and damaged records.

## Matched reflection check

The [paired crops](../renders/comparison/transfer_reflections.png) retain a fixed camera, exposure and shaft silhouette. The strip light moves from 320 to 190 to 60 mm below the case center. At each position the second column disables glossy-ray visibility of the output rotor alone. The patch beside the projecting shaft disappears in all three pairs. This identifies the main patch as a shaft reflection. Review the separate withdrawal-view streaks and aperture transitions again during surface finishing. The right column triples absolute RGB differences for visibility.

After staging the transfer, these commands reproduce the diagnostic under builds/transfer without changing the saved production file.

~~~powershell
blender-launcher.exe -b --factory-startup -t 4 --python-exit-code 1 -P "$PWD/scripts/blender/transfer_render.py" -- --reflections
python scripts/automation/reflections.py
~~~
