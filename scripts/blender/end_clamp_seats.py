"""Sample 25 um flat bearing footprints of all 6 X- output-end collared fasteners.
Mask rows run outward along -X (matching radial twist lever); columns run along +Z.
"""
import bpy, sys, json, base64, zlib
from pathlib import Path
root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).parent), str(root / 'scripts/automation')]
from flange_service import triangles
from saddle import sha
from end_clamp_layout import F, C_CFG, DEP, Y, X_BOLT, STATIONS_Z, COUNT, WORK, np

assert __debug__ and bpy.app.background
stage = '--stage' in sys.argv
lib = WORK / 'STRATOS_END_CLAMP.blend' if stage else root / 'blender/production/STRATOS_END_CLAMP.blend'


def end_footprint(fastener, rail, x0, z0, d, step=.000025):
    """Common 2D flat area at Y + d*DEP. u = (z - z0) along rail, v = -(x - x0) outward."""
    lim = .008
    coord = (np.arange(round(2 * lim / step)) + .5) * step - lim
    u, v = np.meshgrid(coord, coord)
    def mask(tris):
        land = tris[np.all(abs(tris[:, :, 1] - Y - d * DEP) < 1e-6, axis=1)]
        covered = np.zeros_like(u, dtype=bool)
        for tri in land:
            # Map (z - z0) -> u (column), -(x - x0) -> v (row, positive outward -X).
            p = np.column_stack([tri[:, 2] - z0, -(tri[:, 0] - x0)])
            if max(p[:, 0]) < -lim or min(p[:, 0]) > lim:
                continue
            if max(p[:, 1]) < -lim or min(p[:, 1]) > lim:
                continue
            e = np.roll(p, -1, axis=0) - p
            c = np.array([du * (v - b) - dv * (u - a) for (a, b), (du, dv) in zip(p, e)])
            covered |= (c.min(0) >= -1e-14) | (c.max(0) <= 1e-14)
        return covered
    return mask(fastener) & mask(rail)


bpy.ops.wm.open_mainfile(filepath=str(lib), load_ui=False)
g = bpy.context.evaluated_depsgraph_get()
parts = {o.name: triangles(o, g) for o in bpy.context.scene.objects}
seats = []
for i, z in enumerate(STATIONS_Z):
    pair = []
    for d, tag, kind in [(-1, 'fore', 'clamp'), (1, 'aft', 'lock')]:
        m = end_footprint(parts[f'stratos_end_{kind}_{i}'], parts[f'stratos_end_rail_{tag}'],
                          X_BOLT, z, d)
        pair.append(m)
    common = pair[0] & pair[1]
    assert common.shape == (640, 640) and common.sum() > 200000
    seats.append(dict(site=f'end_{i}', both=int(common.sum()),
                      faces=[int(m.sum()) for m in pair],
                      pixels=base64.b64encode(zlib.compress(np.packbits(common).tobytes())).decode()))

result = dict(end_clamp=dict(product=sha(lib), seats=seats))
(WORK / 'seats.json').write_text(json.dumps(result, indent=2) + '\n')
