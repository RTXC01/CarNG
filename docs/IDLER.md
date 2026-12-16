# Phase 03 · Idler stiffness and travel

[Idler and washers](../renders/transfer/idler.png) · [Exploded supports](../renders/transfer/thrust.png) · [Solid calculation](../tests/validation/idler.json) · [Reopened assembly](../tests/validation/transfer.json)

The [coupled support study](SUPPORT.md) supersedes the earlier cover, travel and mass assumptions. The prescribed loads below remain useful for comparison.

The 36 mm bore is a **candidate**. Retain the 90 mm journals, 14 mm web, bearing stations, 22 teeth, pitch radius and V8 layout. The 48 mm bore had little remaining inclination margin under uneven pressure. A 56 mm weight-saving trial exceeded the reference. Reducing the bore adds about 0.645 kg and two bronze washers add another 0.109 kg. The current transfer subtotal of 54.488 kg still excludes hardware and oil.

## Evidence behind the change

The [solver](../scripts/automation/idler.py) uses the [insert dimensions](../engineering/powertrain/transfer.json) and the existing 8,349 Nm load case. Steel is linear elastic with E = 210 GPa and ν = 0.30. Model the journal, web and rim to the tooth root as an axisymmetric solid with a non-axisymmetric load. The meridional mesh uses bilinear quadrilaterals, 2 × 2 Gauss integration and half the length with axial symmetry at the midplane. The axial coordinate in the solver corresponds to distance along the vehicle Y axis. Radial and axial displacements expand in cosines, circumferential displacement in sines. The first harmonic admits rigid lateral translation. Set the pressure-weighted mean journal center displacement to zero, then include the temporary constraint in the equilibrium residual.

The two contacts lie at ±90° to the resultant. Each applies 89.01 kN tangentially and 41.50 kN radially in the full model. Apply equal opposing torques through raised cosine patches at the root, normalized for force, uniform over the effective 55 mm face. This approximates the transfer of loads into the rim and omits the tooth lever arm. Each journal balances half the resultant with an inward cosine pressure over 180°. Along the bearing, let s increase from zero at the web end to one at the outer end. The symmetric multiplier is 1 + b cos(2πs). The linear ramp uses 1 + b(2s − 1) and the smooth profile uses 1 − b cos(πs). Two Gauss points per edge distribute pressure to the nodes. Normalize each profile to the same resultant for a given load level. At b = +0.5, the three reaction centroids are respectively 29.00, 32.33 and 33.05 mm from the web center. Negative b reverses the axial bias of the ramp and smooth profiles. Loads on the two journals remain mirror images. The narrow patch spans 0.65 pitch, the wide case 1.5. Biased cases increase **both** reactions by 10% to screen a high-side load. Actual asymmetric tilt needs a full-length model with elastic bearings and covers.

| Bore | Load and axial distribution | Journal center slope | Largest surface secant | Root motion |
|---|---|---:|---:|---:|
| 56 mm | Nominal, uniform | 0.340 mrad | 0.595 mrad | 43.20 µm |
| 48 mm | Nominal, uniform | 0.280 mrad | 0.429 mrad | 41.87 µm |
| 36 mm | Nominal, uniform | 0.232 mrad | 0.304 mrad | 40.84 µm |
| 48 mm | Symmetric edges, 110%, b = +0.5 | 0.314 mrad | 0.493 mrad | 48.06 µm |
| 40 mm | Symmetric edges, 110%, b = +0.5 | 0.273 mrad | 0.384 mrad | 47.23 µm |
| 40 mm | Outward ramp, 110%, b = +0.5 | 0.313 mrad | 0.483 mrad | 49.30 µm |
| 40 mm | Outward smooth, 110%, b = +0.5 | 0.322 mrad | 0.505 mrad | 49.71 µm |
| 36 mm | Inward smooth, 110%, b = −0.5 | 0.207 mrad | 0.211 mrad | 45.83 µm |
| 36 mm | Outward ramp, 110%, b = +0.5 | 0.296 mrad | 0.437 mrad | 48.90 µm |
| 36 mm | Outward smooth, 110%, b = +0.5 | 0.304 mrad | 0.457 mrad | 49.28 µm |
| 36 mm | Outward smooth, 110%, b = +0.75 | 0.329 mrad | **0.519 mrad** | 50.43 µm |

Compare the change in radial displacement between the bearing ends over 40 mm at half-degree intervals across the loaded half. This surface secant includes local deformation. It is an additional screen against the [NTN inclination reference](TRANSFER.md), distinct from shaft-axis inclination and resolving neither roller edge stress nor crowning. **No positive housing tilt allowance is established.** The previous 4.63 µm estimate described the 40 mm bore under symmetric edge loading alone. Moving the reaction outward made that bore exceed the 0.5 mrad reference. The 36 mm trial improves the result for the same pressure profile at a cost of 0.195 kg. It still crosses the reference in the severe 0.25× to 1.75× case. The latter is a sensitivity test without measured pressure data. Resolve the actual distribution, bearing deflection and relative cover tilt together before changing the bore again.

The 1 mm, order 48 edge case and 0.75 mm, order 64 repeat agree within 0.5% on the reported displacement, slope and energy quantities. The largest selected mid-web displacement at 54 mm radius was 22.96 µm, and the largest root displacement was 50.43 µm across these cases. No tooth flexure, contact redistribution, local fillet stress, fatigue, housing compliance, thermal gradient or bearing clearance enters the elastic solution. **Do not deduct the root motion from the 0.417 mm tip margin and claim clearance.** That minimum spans all three rotors and the root mesh ends before the teeth.

## Axial stops

The two 48 × 84 × 1.675 mm bronze rings have a 0.2 mm deep oil groove facing the rotor. Treat each as a stationary facing bonded to a solid inner cover, with bond and finish included in the installed thickness. The model omits the bond layer. Bond retention, anti-rotation, oil supply, axial loads, pressure × speed rating, wear and the ability to service the facings remain open. Other shafts still require their own restraints.

After assembly, selectively fit each side to 0.325 ± 0.020 mm about the design center, measured at the two lands. This is a required fit assumption. The generic housing tolerances alone cannot deliver it. The calculation charges 110 K expansion of a steel half-length and bronze ring against a cold cover, plus up to 11.03 µm of elastic axial motion. At 12 and 18 µm/m/K the remaining hot centered gap is **222.02 µm before cover deformation**. The opposite limit heats the aluminum case alone at 23 µm/m/K, allowing **492.65 µm** one-sided travel including flex. Replacing the 250 µm movement term where exceeded leaves 0.753 mm estimated pocket reserve. Confirm distortion and thermal state separately.

The nominal Blender sweep moves the idler to ±315 µm, 10 µm short of each stop, for 96 steps per pitch. Both meshes, the eight local support parts and two covers are checked. The rotor deliberately intersects each washer at ±375 µm. A total of 192 paired land and backing probes check the cold geometry. These checks do not model hot displacement or thrust contact forces.

The extended sweep adds 768 poses. It translates the idler in both directions to each listed limit for 96 angles per pitch. Each virtual facing is scaled axially at a fixed backing plane. At zero rotation, the rotor clears that stop 5 µm before it and overlaps 5 µm beyond. At the exact stop, intersection checks exclude the two intended thrust interfaces. The other six supports, two gears and both covers remain active. The 750 µm proxy covers the additional displacement from the coupled study and leaves all obstacles cold. It serves only as a travel check.

| One-sided stroke | Idler tip to cover | Return / output mesh | Carrier | Bearing / seal |
|---|---:|---:|---:|---:|
| 305 µm, tight | 18.931 mm | 0.185 / 0.185 mm | 1.695 mm | 25 / 25 µm |
| 325 µm, nominal | 18.913 mm | 0.185 / 0.185 mm | 1.675 mm | 25 / 25 µm |
| 345 µm, loose | 18.895 mm | 0.185 / 0.185 mm | 1.655 mm | 25 / 25 µm |
| 750 µm, thermal proxy | 18.529 mm | 0.185 / 0.185 mm | 1.250 mm | 25 / 25 µm |

These are sampled minima. The cover check uses the two tip envelope breaks every half degree. Each mesh check uses idler flank and tip vertices within 108 mm of the other axis against its triangles. The carrier check uses vertices in both directions, and the journal polygon is checked at the bearing midplane and both proposed [seal track edges](SUPPORT.md). The latter are graphics clearances. Distances can miss closer points between samples. Full triangle intersection checks ran at every pose. The 0.417 mm centered margin in the [transfer record](TRANSFER.md) applies to the whole train after allowances.

## Reproduction

The final review exposed a case where rebuilding the summary could hide a changed severe slope. The validator now cross-checks the three smooth profiles at identical resolution. With fixed total reaction and a linear elastic solid, each signed slope at bias +0.75 equals 1.25 times the slope at +0.5 minus 0.25 times the slope at −0.5. The translation reference cancels between journal ends. The triangle inequality and its reverse therefore bound the largest absolute slope, even if its angular location changes. The rounded surface data give a lower bound of approximately 0.51891 mrad including rounding tolerance. The severe case must also remain flagged for this baseline. These checks complement the numerical replay.

Use the ordinary evidence audit and unit tests without SciPy. To recompute the twenty numerical cases, use Python 3.14 and NumPy 2.4.4. Install the solver dependency in the ignored build directory if needed.

~~~powershell
python -m pip install --only-binary=:all: --no-deps --target builds/solver scipy==1.18.1
$env:OPENBLAS_NUM_THREADS=1
python scripts/automation/idler.py
~~~

For a changed design use `python scripts/automation/idler.py --stage` before the staged evidence audit. Promote builds/transfer/idler.json to tests/validation/idler.json after review. The calculation records the input digests. The [tests](../tests/test_idler.py) check displacement patches, the Lamé cylinder solution, force balance, failed fits and rejected evidence. Recompute the solver to verify all numerical values independently of the manifest.
