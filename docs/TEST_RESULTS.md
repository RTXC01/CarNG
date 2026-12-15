# Phase 00–02 evidence • 2026-12-15

## Environment
Windows 11 Home 10.0.26300, Ryzen 7 8845HS, 16 logical processors, Radeon 780M driver 32.0.32029.2010. System reported 14,459,512 KiB visible RAM and 1,826,788 KiB free at initial inspection. C drive free 301,669,371,904 bytes. Used CPU Cycles with limited threads. Python 3.14.3, Pillow 12.2.0, NumPy 2.4.4, Git 2.53.0.windows.1, Node 24.13.1. Both game paths in AGENTS.md exist.

Blender Store 5.3.1 live MCP and background launcher both executed Python. No JBeam Editor module or extension found. [Official v0.2.6 release](https://github.com/BeamNG/Blender-JBeam-Editor/releases/tag/v0.2.6) lists 5.3 as tested and flags configuration import issues. Local interoperability untested. No installation made.

BeamNG 0.41.0.0.332972 executable and running game. HTTP initialize confirmed beamng-game 1.0.0, protocol 2025-03-26. Inspected the 102 registered native tools including status, configuration, vehicle files, tree, damage, instability, screenshots and both Lua VMs.

## TT2 engineering sample
Native Gridmap V2, racetruck / tt2_spec, normal time and running physics, no driver commands. Loaded from the menu, replaced the stock spawn, sampled after settling, returned to the menu. Reference only, no impact run. [Data record](../references/engineering/tt2.json) and [sampling code](../scripts/beamng/benchmark.lua).

| Observation | Result |
|---|---:|
| Position XYZ at first stationary snapshot, m | −122.01243, −187.99464, 100.76702 |
| Speed at snapshot | 0.000124 m/s |
| Mean front minus mean rear hub Y magnitude | 3.19435 m |
| Nodes / beams / triangles in vehicle data | 1,093 / 6,003 / 1,481 |
| Sum of live node masses | 2,793.19 kg |
| JBeam file entries / chosen slot paths | 46 / 100 |
| Damage sum / instability events in buffer | 0 / 0 |

The initial vector at spawn was not recorded. No durability conclusion follows from an idle snapshot. Native screenshot retrieval first showed loading, then the stationary truck and paired spares. Visual inspection only, no official screenshots bundled. Log excerpt included a missing Gridmap track-builder items path and a vehicle-favourite metric error. No Stratos vehicle was loaded.

## Blender master
Verified the saved file in Blender MCP, checked four packed camera backgrounds and visually inspected the viewport. The checker reopened the byte-identical staged blend and measured evaluated geometry. [Full machine-readable report](../tests/validation/blockout.json).

| Check | Result |
|---|---:|
| Objects / collections | 846 / 15 |
| Evaluated vehicle triangles including tread, bevels and hardware | 842,416 |
| Overall L × W × H | 5,149.66 × 2,450.00 × 2,049.79 mm |
| Flare width | 2,328.64 mm |
| Wheelbase / track | 3,200.0 / 2,107.1 mm |
| Six tire diameters / widths | 990.423 / 342.900 mm |
| Lowest tread / belly pan above zero | 0.089 / 380.000 mm |
| Free span between spare sections | 183.1 mm |
| Full-bump crown to opening, front / rear | 28.37 / 26.15 mm |
| Sampled road wheel surface intersections | 0 of 48 cases |
| Rear axle and prop checks | 0 flagged contacts at −350, 0, +150, +300 mm |
| Package surface checks | 9 volumes, no unfiltered contacts |

The tire checker tested 4 heights × 5 steering angles × 2 sides forward, plus 4 heights × 2 sides rearward. Tire crown rays use 41 transverse samples. The spare check on the left found its buckle and retaining strap. See ENGINEERING.md for exclusions. All tests are geometric.

[Rear shaft approximation](../tests/validation/rear_shaft.json) gave 969.0, 873.0 and 897.5 mm at droop, ride and bump. Sampled span 96.0 mm. Maximum sampled angle to vehicle +Y was 29.67° at droop. This is a risk for joint selection. It is not a verified plunge specification.

## Visual review
Reviewed front, rear, side, top and both perspective renders, alternate grazing light, powertrain elevation, exposed chassis and four calibrated overlays. Initial geometry had 347 mm tire width, approximately 5.162 m length and just 5.18 mm rear bump crown gap. Corrected raised sidewall bands, hook position, arch crowns, rocker and lamp returns, cant rail glass, rear bulkhead, damper pickups and cradle. The revised silhouette keeps the higher spare and taller wheel openings. The top view still shows fuller end corners. No BeamNG visual or driving result for Stratos exists yet.
