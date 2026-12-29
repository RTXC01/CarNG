# Stratos headlamps | Blender design revision, 29 December 2026

[Editable vehicle scene](../blender/master/STRATOS_HEADLIGHTS_SOURCE.blend) · [Production meshes](../blender/production/STRATOS_HEADLIGHTS.blend) · [Measurements](../tests/validation/headlights.json)

The [original design sheet](../references/original/Gemini_Generated_Image_kwwzazkwwzazkwwz.jpeg) shows a concave light opening. The fender extends between the upper brow and lower blade. Three inclined optical cells follow the hood. A 15-element lower signal array sits behind a separate recessed reflector. Both lamp assemblies have a clear cover, perimeter seal, rear keys, cooling ribs and a five-contact plug.

## Inspect the assembly

Open the editable scene in Blender 5.3.1. Select the empty `REMOVE_L` or `REMOVE_R` in the Outliner and press `G Y -0.22 Enter` to pull the entire lamp forward. Press `Alt G` to seat it. The installed offset lives in Delta Location. The fender, return, key seats and receiver stay on the vehicle. The cover uses wire display in Solid mode so the optics remain visible. Use Cycles for the clearcoat and illumination.

[Detail](../renders/headlights/detail.png) · [Front](../renders/headlights/front.png) · [Fender](../renders/headlights/corner.png) · [Removal](../renders/headlights/service.png) · [Module](../renders/headlights/module.png) · [Rear of module](../renders/headlights/rear.png) · [Low light](../renders/headlights/night.png) · [Orthographic](../renders/headlights/orthographic.png) · [Reference outline](../renders/headlights/reference_overlay.png)

The turquoise overlay uses seven hand-picked corners of the reference front view scaled to the nominal vehicle width. The design has rounded tips and a slightly lower leading edge to clear the existing hood. Treat the drawing as a visual guide.

## Geometry checks

- Reopened both files and moved each assembly through 19 positions from 0 to 220 mm. No sampled intersections with stationary geometry. The master has 93 moving objects per side. The production version groups these into six meshes per side plus two stationary meshes.
- Each removable lamp has 9,900 triangles. Both lamps, both receivers and both replacement front fenders total 30,960 triangles. Independent UV layouts per module and per fixed assembly passed bounds and collapsed-triangle checks. Source and baked meshes have closed edges. The contact tests cover the lens, lower array and external fit. Internal assembly joints can overlap.
- The seal-to-fender vertex samples span 2.30–5.80 mm including corners. The closest sampled point to the fixed return is 0.70 mm. The existing linkage and tire envelope gave 468 poses with zero hits and sampled minima of 91.30 mm to a lamp, 78.51 mm to a receiver and 23.11 mm to a fender. This is a geometric sweep.
- Wheel-arch trim intersects the stationary fender skin (379 BVH face pairs per side). The prior left panel also overlapped the trim (348 pairs). Counts depend on topology. Review trim seating when integrating the new panels. The forward panel replaces the old separate fascia, preserves the existing shoulder stations aft of the blend and shortens the hidden inner return at the last two stations to avoid folded faces. Recheck hood and door travel during body integration.

## Rebuild and integration

Use isolated background Blender with factory startup. The [builder](../scripts/blender/headlights.py) takes the absolute repository root after `--` followed by `draft save` for staging under builds, `save` for fresh deliverables, or `all` for a separate Cycles render run. It refuses to overwrite the master or production blends unless `replace-generated` is supplied. Preserve hand edits separately. Run [check_headlights.py](../scripts/blender/check_headlights.py) in a separate background session after saving and rendering to verify the assets and create the overlay.

The production library contains replacement front fenders, receivers, lamp shells, covers and independent DRL, low, high and signal meshes. Keep the existing exterior and electronics libraries unchanged until integration. Exclude their old front fenders, fascia panels and front lamp meshes when assembling this revision. Blender materials and preview emission are local to this study. Game material mapping, mesh budget/LODs, export, JBeam fit, damage, lighting and in-game validation remain open. No mod or deployed files changed.
