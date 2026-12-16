# Phase 03 · Idler stiffness and travel

[Idler and washers](../renders/transfer/idler.png) · [Exploded supports](../renders/transfer/thrust.png) · [Solid calculation](../tests/validation/idler.json) · [Reopened assembly](../tests/validation/transfer.json)

The 40 mm bore is a **candidate**. Retain the 90 mm journals, 14 mm web, bearing stations, 22 teeth, pitch radius and V8 layout. The 48 mm bore had little remaining inclination margin under uneven pressure. A 56 mm weight-saving trial exceeded the reference. Reducing the bore adds about 0.451 kg and two bronze washers add another 0.120 kg. The complete current transfer subtotal of 53.829 kg still excludes hardware and oil.

## Evidence behind the change

The [solver](../scripts/automation/idler.py) uses the [insert dimensions](../engineering/powertrain/transfer.json) and the existing 8,349 Nm load case. Steel is linear elastic with E = 210 GPa and ν = 0.30. Model the journal, web and rim to the tooth root as an axisymmetric solid with a non-axisymmetric load. The meridional mesh uses bilinear quadrilaterals, 2 × 2 Gauss integration and half the length with axial symmetry at the midplane. The axial coordinate in the solver corresponds to distance along the vehicle Y axis. Radial and axial displacements expand in cosines, circumferential displacement in sines. The first harmonic admits rigid lateral translation. Set the pressure-weighted mean journal center displacement to zero, then include the temporary constraint in the equilibrium residual.

The two contacts lie at ±90° to the resultant. Each applies 89.01 kN tangentially and 41.50 kN radially in the full model. Apply equal opposing torques through raised cosine patches at the root, normalized for force, uniform over the effective 55 mm face. This approximates the transfer of loads into the rim and omits the tooth lever arm. Each journal balances half the resultant with an inward cosine pressure over 180°. Along the bearing length, the pressure multiplier is 1 + b cos(2πs) at fractional station s, normalized over the band. The narrow patch spans 0.65 pitch, the wide case 1.5. Biased cases increase **both** reactions by 10% to screen a high-side load. Actual asymmetric tilt needs a full-length model with elastic bearings and covers.

| Bore | Load and axial distribution | Journal center slope | Largest surface secant | Root motion |
|---|---|---:|---:|---:|
| 56 mm | Nominal, uniform | 0.340 mrad | 0.595 mrad | 43.20 µm |
| 48 mm | Nominal, uniform | 0.280 mrad | 0.429 mrad | 41.87 µm |
| 40 mm | Nominal, uniform | 0.245 mrad | 0.335 mrad | 41.10 µm |
| 48 mm | Narrow patch, 110%, b = +0.5 | 0.314 mrad | 0.493 mrad | 48.06 µm |
| 40 mm | Narrow patch, 110%, b = +0.5 | 0.273 mrad | 0.384 mrad | 47.23 µm |

Compare the change in radial displacement between the bearing ends over 40 mm at half-degree intervals across the loaded half. This surface secant includes local deformation. It is an additional screen against the [NTN inclination reference](TRANSFER.md), distinct from shaft-axis inclination and resolving neither roller edge stress nor crowning. The largest sampled value for the selected bore leaves **0.11571 mrad**, equivalent to just **4.628 µm** across the bearing for all remaining relative tilt if additive. Measure both housing bores under load before accepting the support.

The 1 mm, order 48 edge case and 0.75 mm, order 64 repeat agree within 0.5% on the reported displacement, slope and energy quantities. The largest selected mid-web displacement at 54 mm radius was 20.40 µm, and the largest root displacement was 47.66 µm across these cases. No tooth flexure, contact redistribution, local fillet stress, fatigue, housing compliance, thermal gradient or bearing clearance enters the elastic solution. **Do not deduct the root motion from the 0.417 mm tip margin and claim clearance.** That minimum spans all three rotors and the root mesh ends before the teeth.

## Axial stops

The two 48 × 84 × 1.85 mm bronze rings have a 0.2 mm deep oil groove facing the rotor. Treat each as a stationary facing bonded to a solid inner cover, with bond and finish included in the installed thickness. The model omits the bond layer. Bond retention, anti-rotation, oil supply, axial loads, pressure × speed rating, wear and the ability to service the facings remain open. Other shafts still require their own restraints.

After assembly, selectively fit each side to 0.150 ± 0.020 mm about the design center, measured at the two lands. This is a required fit assumption. The generic housing tolerances alone cannot deliver it. The calculation charges 110 K expansion of a steel half-length and bronze ring against a cold cover, plus up to 9.33 µm of elastic axial motion. At 12 and 18 µm/m/K the remaining hot centered gap is **48.37 µm**. The opposite limit heats the aluminum case alone at 23 µm/m/K, allowing **315.95 µm** one-sided travel including flex. Replacing the 250 µm movement term where exceeded leaves 0.930 mm estimated pocket reserve. Confirm distortion and thermal state separately.

The nominal Blender sweep moves the idler to ±140 µm, 10 µm short of each stop, for 96 steps per pitch. Both meshes, the eight local support parts and two covers are checked. The rotor deliberately intersects each washer at ±200 µm. A total of 192 paired land and backing probes check the cold geometry. These checks do not model hot displacement or thrust contact forces.

## Reproduction

Use the ordinary evidence audit and unit tests without SciPy. To recompute the nine numerical cases, use Python 3.14 and NumPy 2.4.4. Install the solver dependency in the ignored build directory if needed.

~~~powershell
python -m pip install --only-binary=:all: --no-deps --target builds/solver scipy==1.18.1
$env:OPENBLAS_NUM_THREADS=1
python scripts/automation/idler.py
~~~

For a changed design use `python scripts/automation/idler.py --stage` before the staged evidence audit. Promote builds/transfer/idler.json to tests/validation/idler.json after review. The calculation records the input digests. The [tests](../tests/test_idler.py) check displacement patches, the Lamé cylinder solution, force balance, failed fits and rejected evidence. Recompute the solver to verify all numerical values independently of the manifest.
