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

## Native evidence
Log started 2026-12-15 18:58:11 +0100, spawn at +1277.64873 s, stationary screenshot at +1414.77843 s. The [local log](C:/Users/audiu/AppData/Local/BeamNG/BeamNG.drive/current/beamng.log) may rotate. [Native screenshot](C:/Users/audiu/AppData/Local/BeamNG/BeamNG.drive/current/screenshots/mcp/wire_1797358906_2.jpg) is referenced locally and hashed in the TT2 record. Exact initial transform and velocity were not captured. No Stratos game run has occurred.

## Revised Blender master
See [saved-scene checks](../tests/validation/blockout.json), [render digests](../renders/progress/render_manifest.json) and [artifact verification](../tests/validation/evidence.json). The reports identify the exact master using SHA-256. Verified reopening in Blender 5.3.1 via MCP, including the two JSON texts and four packed view plates.

| Check | Result |
|---|---:|
| Objects / collections | 997 / 17 |
| Evaluated vehicle triangles | 878,148 |
| Overall L × W × H | 5,149.49 × 2,450.00 × 2,049.79 mm |
| Flare width | 2,328.76 mm |
| Wheelbase / track | 3,200.0 / 2,107.1 mm |
| Six tire diameters / widths | 990.423 / 342.900 mm |
| Lowest tread / belly pan above zero | 0.089 / 380.000 mm |
| Free span between spare sections | 183.1 mm |
| Static vertical crown gap at full bump, front / rear | 34.37 / 48.15 mm |
| Fixed-XY road wheel intersections | 0 of 48 cases |
| Fixed-XY rear axle and prop checks | 0 flagged contacts at −350, 0, +150, +300 mm |
| Static package surface checks | 9 volumes, zero contacts outside the mating-pair list |

## Motion tests
The original virtual vertical sweep missed a travel limit in the upper wishbone, a rear wheel-to-flare contact in crossed articulation and a link-to-bearer contact. Repositioned upper and lower pivots, adjusted rails, raised the envelope, moved the bearer and retested.

| Moving test | Worst sampled clearance |
|---|---:|
| 26 front heights × 9 steering angles × both wheels | 468 tire poses |
| 14 × 14 independent rear wheel heights × both wheels | 392 tire poses |
| Tire to body vertices, front / rear | 7.37 / 22.50 mm |
| Tire to damper proxy, front / rear | 76.53 / 45.83 mm |
| Wishbone centerline minus tube radius to tire annulus | 9.70 mm |
| Upper arm to shocks | 14.29 mm |
| Web to casing / barrel | 34.82 / 43.03 mm |
| Arm / knuckle to barrel | 25.95 / 33.30 mm |
| Outer CV to barrel radial clearance | 145 mm |
| Rear shaft to sump / links | 73.25 / 214.49 mm |
| Rear links to sump | 96.28 mm |
| Rear housing to spares / sump | 32.88 / 128.91 mm |

No tested moving surface pairs intersected. Maximum constraint residual below 0.000001 mm is numerical closure only. Distances are sampled proxies. The tightest front result needs a tire deflection and rim barrel check.

[Driveshaft report](../tests/validation/rear_shaft.json) includes a separate 27 × 27 rear articulation grid. Length ranges from 790.946 to 858.994 mm, 68.048 mm sampled plunge, ride 815.261 mm. The pinion joint reaches 34.612° and transfer joint 34.080°. Treat 40° and 100 mm in the script as provisional screening limits only. Joint selection and durability remain open.

## Renders and provenance
The special-mode sequence rendered a baseline, repeated that camera after layout, packaging, raking light, occupant fit and gear isolation, and compared decoded RGB at 40% and two samples. All five maximum differences were zero. Full set rendered at 100%, 22 samples. Reviewed six design views, alternate illumination, exposed chassis and isolated drive with four model contours registered against the drawing.


## Second review corrections
- Replaced fixed-axis guides with 12 steered front and eight rear heave and cross-axle guides. Evaluated the saved centers and axial widths against their stored poses. The fixed cylinder omits the outer CV, which sits inside the wheel. The solved test checks moving CVs, upright, arm web and pickup bridge proxies separately. The lower web intentionally meets its own pivot supports. The barrel screen uses a 194 mm minimum bore radius over the modeled barrel width. Peak outer CV angle 43.237°, hub shaft center distance 586.05–601.63 mm. No supplier capability assumed.
- [Occupant cutaway](../renders/progress/fit.png) represents one mirrored seating position. Minimum helmet clearances to frame, roof and head restraint were 76.29, 114.94 and 13.00 mm. Knee clearances after a 66 mm radius allowance were 41.37 mm driver and 81.81 mm passenger. The driver reaches both rim centers with 437–440 mm shoulder-to-grip span and 79.5–80.1° elbow angles. Hand targets are 18.02 mm inside the rim surface, foot targets 16.5 mm inside the pedal face. Both knees bend to an included 112.55°. Both horizontal forward eye rays cleared the tested objects. First downward hit at 6.7° in 0.1° increments on the hood extractor gives an approximate ground intercept 12.37 m ahead of the front axle. Peripheral vision and occupant dynamics remain open.
- [Drive section](../renders/comparison/drive_section.png) and [load screen](../tests/validation/drive_section.json) reflect the 24-tooth output train. The combined cassette sweep found zero contacts with 757 fixed objects after six removals. Check the [service assumptions](ENGINEERING.md) before interpreting this as an assembly procedure.
- A clean rebuild of bf2e82f matched its geometry report apart from master hash and matched front, side and top rendered RGB. The current audit now includes masks, order images, sources and reports. Scripts normalize CRLF to LF for hashing. Engineering JSON uses exact bytes.


## Clean index replay • 84782d4f
On this host the disposable checkout reproduced all eleven 100% 22-sample views at zero maximum decoded RGB difference. The measured report matched in full after excluding the Blender binary SHA-256. Regenerated calibration, comparisons and both analytical reports passed the manifest. The verifier rejected six corrupted report variants, each missing a guide, wheel, interference entry, occupant, or packed image, or carrying a false master hash. See the [replay script](../scripts/automation/reproduce.py).
