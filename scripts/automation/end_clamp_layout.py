"""World datums and input provenance for the X- output-end collared rail."""
import json
from hashlib import sha256
from flange_layout import F, DEP, PITCH, HEIGHT, HALF, X, Y, Z, WIDTH as IDLER_SPAN, STATIONS as IDLER_STATIONS, SIDES, ROOT, np
from transfer import H, AXES

E_CFG = json.loads((ROOT / 'engineering/powertrain/end_clamp.json').read_bytes())
C_CFG = json.loads((ROOT / 'engineering/powertrain/collar.json').read_bytes())

COUNT = int(E_CFG['count'])
SPAN = PITCH * COUNT
ZC = Z + E_CFG['z_offset_from_center']
Z_LO = ZC - SPAN / 2
Z_HI = ZC + SPAN / 2
X_END = X - H['transfer']['size'][0] / 2
X_BOLT = X_END - F['rise']
X_OUT = X_END - HEIGHT
STATIONS_Z = ZC + (np.arange(COUNT) - (COUNT - 1) / 2) * PITCH
END_CHAMFER = E_CFG['end_chamfer']
FIT_AMP = E_CFG['fit_amplitude']
OUTPUT_VOID_Z = E_CFG['output_void_z']
WORK = ROOT / 'builds/end_clamp'

# Dimensional chain invariants against transfer case corner tangents and collar hardware.
assert COUNT == 6 and abs(X_END + 0.331) < 1e-10
assert abs(X_BOLT - (X_END - F['rise'])) < 1e-10
assert abs(OUTPUT_VOID_Z - AXES[2, 1]) < 1e-10
assert Z - HALF + 0.044 < Z_LO < Z_HI < Z + HALF - 0.044
assert max(F['head'], F['nut_radius']) < C_CFG['radius'] < F['tool_radius']
assert 2 * C_CFG['bevel'] < C_CFG['thickness'] < 0.002
assert 0 < END_CHAMFER < PITCH / 2 - C_CFG['radius']


def inputs():
    """Digest the actual builder, dimensional chain and service probes."""
    paths = ['engineering/hardpoints.json', 'engineering/vehicle_spec.json']
    paths += ['engineering/powertrain/' + name + '.json' for name in
              ('transfer', 'saddle', 'joints', 'flange', 'collar', 'return', 'end_clamp')]
    paths += ['scripts/blender/' + name + '.py' for name in
              ('saddle', 'saddle_views', 'flange', 'flange_service', 'lower_return',
               'end_clamp', 'end_clamp_seats', 'transfer_check')]
    paths += ['scripts/automation/' + name + '.py' for name in
              ('end_clamp_layout', 'return_layout', 'saddle_layout', 'flange_layout',
               'collar_motion', 'withdrawal', 'joints', 'transfer')]
    return {f: sha256((ROOT / f).read_bytes().replace(b'\r\n', b'\n')).hexdigest()
            for f in paths}
