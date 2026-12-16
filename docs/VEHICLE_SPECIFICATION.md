# 2026 Stratos Prerunner • Phase 03
Original two-door, two-seat desert pickup. The owner selected a rear-mid V8 **and transmission behind the seats**. This supersedes the first front-engine study. No production or game physics sign-off is implied.

[Phase 03 packaging](PACKAGING.md) records current working assumptions and estimates. The curb target is unchanged.

## Model datums
The authoritative entry point is [vehicle_spec.json](../engineering/vehicle_spec.json). It links [hardpoints.json](../engineering/hardpoints.json). All coordinates are metres. Positive X is vehicle left, positive Y points aft and positive Z up. The origin lies on the ground below the front axle center. Mirror side-specific hardpoints across X=0. Powertrain offsets are signed, never mirrored. The ground plane passes through unloaded nominal tire contact. Add loaded deflection in the simulation phase.

| Quantity | Design target |
|---|---:|
| Length including hook and rear tube | 5.150 m |
| Overall width including tires | 2.450 m |
| Highest point at intake | 2.050 m |
| Wheelbase | 3.200 m |
| Front / rear overhang | 0.900 / 1.050 m |
| Front and rear nominal track | 2.1071 m |
| Chassis belly datum | 0.380 m |
| Wheel diameter / section / bead | 0.9906 / 0.3429 / 0.4318 m |
| Front bump / droop | 0.240 / 0.260 m |
| Rear bump / droop | 0.300 / 0.350 m |
| Preliminary steering envelope | ±32° |

Center each road tire at X = ±(width − section)/2, Y = 0 or wheelbase, Z = diameter/2. Spares stand longitudinally with their axes transverse at X ±0.263, Y 3.705, Z 1.227. Belly clearance excludes the unsprung differential and control arms.

## Occupants and mechanical targets
Floor Z 0.675, hip Z 0.895, eyes Z 1.636, inner roof target Z 1.842. Left and right seat centers are 962 mm apart. Each cushion is 514 mm wide. Hip to heel longitudinal difference 735 mm. The mirrored occupant study uses a 278 × 324 × 324 mm helmet envelope, 453 and 440 mm leg segments and 326 and 357 mm shoulder-to-elbow and elbow-to-grip links. See [fit](../renders/progress/fit.png) and the sampled clearances in [results](TEST_RESULTS.md). Validate multiple occupant sizes and seat settings before fixing the cage.

Target 2,300 kg curb, 6.2 L supercharged V8, approximately 850 hp and 1,050 Nm, six-speed converter automatic with manual control, selectable 4WD and lockable differentials. Peak figures occur at different speeds unless dyno data establishes otherwise. Reserve space for double wishbones, four-link live rear axle, coilovers, bypass units and hydraulic stops. No rates, ratios, actual mass, cooling capacity, power curves, tire pressures or control laws have been validated.
