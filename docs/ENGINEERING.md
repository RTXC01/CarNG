# Engineering notes

## Benchmark
Installed archive content/vehicles/racetruck.zip, read in place. The TT2 default in info.json agrees with the native get_configs list. This truck is naturally aspirated and RWD. It uses a different drive layout and tire package.

* The frame owns structural nodes, beams, torsion bars, rails, slide nodes, triangles, camera references and flexbodies. The suspension parts include pressure wheels and separate coilover, bypass, air bump and rear limit strap parts. Steering uses front hydros. Distinguish travel management from structural stiffness in the Stratos parts tree.
* Sampled front suspension spring coefficients included 12, 13 and 25 MN/m. Shock files also use zero-spring entries. These values depend on node mass and topology. Tune the new structure independently.
* In local JBeam coordinates the small V8 block stations span Y −1.42 to −0.76 m, the transmission node lies at −0.02 and the radiator stations at +0.28 to +0.857. These are structural samples, not CAD dimensions. The live hub measurements are vehicle-relative displacements in world axes. Use distances, not their signed coordinates, for comparison.
* Node sums by part origin include 1,095 kg frame, 202 kg V8, 142 kg front suspension, 196 kg rear suspension and about 267 kg fuel tank group. Group attribution can absorb other components. Do not equate group totals to measured hardware weights. See [native measurements](../references/engineering/tt2.json).

## New package
The rear firewall is at Y 1.965. The V8 block spans Y 2.256–3.060. The upper intake fits below the rear X. The compact automatic spans Y 2.1705–2.7995 on the left. The converter, primary drive and transfer occupy the zone immediately aft of the firewall. The differential is on the solid axle at Y 3.2. The upper links have been moved outboard for casing room. Check lateral location and roll steer before retaining this geometry.

The driveshaft study uses horizontal displacement and height change from the rear output to the pinion. The reported angle is relative to vehicle +Y. It does not measure joint articulation against rotated input and pinion axes. Fixed-XY vertical displacement neglects the arc of the links. The actual plunge and working angles require a four-link solution. Shaft section is a clearance envelope with no yokes.

## Validation scope
The Blender checker reads evaluated, triangulated objects after modifiers and transforms. It tests surface overlap with 96-sided tire cylinders on both sides, samples wheel crown rays and translates the housing, rear cover and shaft through rear travel. Wheel interfaces such as uprights, arms, half shafts and axle tubes are excluded from tire intersections. Dampers remain at static geometry. The powertrain check filters intended interface contacts, including mated casings and accessories. An overlap check cannot detect all containment or establish a minimum gap in every direction.

The design scripts create surface stations, profiles and hardware in addition to the authoritative mechanical inputs. A large dimension change requires retuning those artistic stations. The resulting mesh is an editable scale study, unsuitable for direct flexbody export.

## Next verification
Design the torque route and shaft joints with actual working dimensions and verify a torsional load case at engine torque plus converter multiplication. Solve both upper and lower links with axle pitch and articulation. Re-run axle, spare, sump, rail and shock checks. Build a fuel, cooling and occupant mass budget against axle loads and rollover risk.
