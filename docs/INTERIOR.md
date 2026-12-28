# Phase 09 · Stratos cockpit

The [complete preview](../mod/vehicles/stratos/interior_preview.pc) pairs the rear-mid V8 and gearbox with a two-seat race cabin. The [cutaway](../mod/vehicles/stratos/interior_cutaway.pc) removes the shell, door cards and wing glass to expose both seats, the pedal box and the console. Both use the Phase 08 chassis physics. The delivery adds eight files and preserves the earlier configs.

![In-game cockpit](../renders/interior/ingame_cockpit_3q_controls.png)

## Asset inspection

[Source](../blender/master/STRATOS_INTERIOR_SOURCE.blend) and [production](../blender/production/STRATOS_INTERIOR.blend) were reopened in Blender 5.3.1. Both contain 34 meshes and the packed graphics atlas. The source retains 11 bevel modifiers. The production set has one UV layer per mesh, 22,283 vertices, 43,040 triangles, zero non-manifold edges and zero UV coordinates outside the unit square. Mean summed UV area capped per mesh was 63.03%, with 0.51% maximum paired area difference. This metric does not establish island separation or final texel density. Phase 11 covers finish maps and wear.

The [builder](../scripts/blender/interior.py) saves the two files separately, exports [Collada](../mod/vehicles/stratos/stratos_interior.dae) in Z-up coordinates with a -1.60 m longitudinal shift and preserves local origins for the seven props. The [specification](../engineering/interior/interior_spec.json) sets the driver and passenger positions and control pivots. The [generator](../scripts/automation/generate_interior_mod.py) retains the parent frame's nodes, beams and driver camera, adds separate seat and wheel slots, and groups the door trim with the two wing inserts. Six cabin panes get a local clear-glass override to reduce stacked tint. Earlier previews retain their own materials.

Inspected [driver](../renders/interior/cockpit_3q_driver.png), [passenger](../renders/interior/cockpit_3q_passenger.png), [plan](../renders/interior/cockpit_top_cutaway.png), [side](../renders/interior/cockpit_side_section.png), [eye](../renders/interior/driver_pov_eyeline.png), [raking light](../renders/interior/raking_interior_clothed.png), [restraints](../renders/interior/detail_seats_harnesses.png), [dash](../renders/interior/detail_dash_steering_vents.png), [console](../renders/interior/detail_console_shifter_pedals.png) and [header](../renders/interior/detail_mirrors_headliner.png) views. Two bucket seats have side mounts, pads, five-point harnesses, camlocks and a shared harness bar. The cabin includes four louvered vents, defrost slots, switch guards, handholds, door pulls, cage padding, visors and a fire extinguisher. The two digital panels show original static Stratos and roadbook artwork. Live digital instruments and switches remain Phase 12 work.

## Occupant and visibility checks

![Projected occupant and limiting sightlines](../renders/interior/occupant_overlay.png)

The [mesh report](../tests/validation/interior_mesh.json) uses three-dimensional proxies. The overlay projects the driver onto a side view, so lateral offsets disappear. Both helmets clear the roof by 133.21 mm, the cage by 78.93 mm, padding by 65.16 mm and the seat by 12.30 mm. Minimum side glass clearance is 142.69 mm. Both knee proxies clear the dashboard by 75.61 mm. Across 27 selected non-mating pairs and 34 sampled control poses the triangle tests found no overlap. Distances are sampled vertex-to-surface estimates. The footwell returns close the sightline into the tunnel, leaving a steering-shaft opening. The returns clear the tunnel by 7.5 mm and rack by 6.78 mm.

The [driver camera](../renders/interior/ingame_driver_pov_eyeline.png) has a clear horizon from (0.455, 1.555, 1.636) m in engineering coordinates. The extractor first blocks the view at 6.5° down and the header at 14.3° up. All three center rays reach their intended mirror meshes. The [mirror crops](../renders/interior/ingame_mirrors.png) use free cameras at that eye position with narrower fields of view. Matching the reflective faces and BeamNG normals removed the dark borders observed on the original flat inserts. The center view remains restricted by the cage and upright spares. Only 7 of 15 sampled rearward rays from the center mirror cleared 5 m. The wing mirrors provide the clearer rearward lanes.

## Gridmap V2 verification · 28 December 2026

BeamNG.drive 0.41.0.0.332972, Direct3D11, native MCP, real-time physics, one stationary Stratos, realistic automatic mode. The [session record](../tests/validation/interior_live.json) includes the Lua queries, configuration states, measured inputs, calculated prop commands, load log excerpts, capture sources and hashes of the deployed files. Camera images independently confirm movement. The [audit](../tests/validation/interior.json) replays the mapping against those observations. A changed deployment needs a fresh game run.

| Config | Load ms | Flexbodies | Props | Mirrors | Initial kg |
| --- | ---: | ---: | ---: | ---: | ---: |
| interior_preview | 4.75 | 164 | 14 | 3 | 2324.34 |
| [interior_cutaway](../renders/interior/ingame_interior_cutaway.png) | 5.82 | 93 | 14 | 1 | 2324.34 |
| mechanical_preview | 5.55 | 137 | 7 | 0 | 2324.34 |

All retained 449 nodes and 2,820 beams. No broken beams, damage, vehicle errors or instability appeared in the final runs. The preview adds 27 flexbodies and seven controls over the same mechanical configuration. Against the official D-Series mirror setup inspected in place, the Stratos uses the same per-mesh reference and global rotation convention, with its own geometry and angles. No official meshes or textures were imported.

- [Rest](../renders/interior/ingame_cockpit_idle.png) and [under input](../renders/interior/ingame_cockpit_actuated_props.png) show the center stripe and tach needle. With neutral selected, 0.52 steering input, 0.67 throttle and 0.91 brake, the wheel turned 187.2° and the needle swept clockwise toward 6,731 rpm. The tach uses -240° over 7,000 rpm. Separate ±0.85 steering commands yielded ∓306° electrics and +26.79° / -19.92° left-front wheel yaw, positive toward vehicle left.
- [Pedal comparison](../renders/interior/ingame_pedals.png) shows the throttle and brake at rest and pressed. Commanded travel was -12.06° and -13.65°.
- [Lever sequence](../renders/interior/ingame_levers.png) shows P, R, N, D, S1 and M1 under service brake using shift indices 1, -1, 0, 2, 3 and 6. BeamNG multiplies before clamping. Scaling `gear_A` by two, limiting to [0,1] and offsetting by -0.5 gives +14°, +8.4°, +2.8°, -2.8°, -8.4° and -14°. Higher manual gears stay in the manual detent. The last row compares the parking lever and transfer selector in 4WD and 2WD. The session ended in neutral, parking brake set, 4WD and centered steering.

Phase 10 must bind trim and mirrors to deformable closures and test them under damage. Restraints remain visual. This gate establishes stationary cockpit function. It does not certify damage behavior or handling.
