"""World coordinates of the shoe pocket and lower cast extensions, metres."""
from saddle_layout import X, Y, Z, P, CENTER, ROOT, np
from joints import REINFORCEMENT as R
import json

D=json.loads((ROOT/'engineering/powertrain/return.json').read_bytes())
A=X+D['start_from_shoe']
B=X+D['end_from_shoe']
DROP=D['drop']
TOP=Z+P['shoe_size'][2]/2
FLOOR=TOP-DROP
STEP=X+D['step_from_shoe']
LEFT=A+D['run_in']
RIGHT=B-D['run_out']
Y0=CENTER[1]
H=R['film']/2
BREAK=R['bevel']
assert STEP+D['edge_break']<A<LEFT<X-.032<X+.032<RIGHT<B<CENTER[0]-.07
assert .008<D['depth']<D['depth']+D['root_radius']<.017
assert 0<D['root_radius']<DROP-BREAK
assert P['shoe_size'][2]-DROP-P['tap_depth']>.01


def depth(x):
    return np.interp(x,[A,LEFT,RIGHT,B],[0,DROP,DROP,0])


def inputs():
    """Digest the actual builder, dimensional chain and service probes."""
    from hashlib import sha256
    paths=['engineering/hardpoints.json','engineering/vehicle_spec.json']
    paths+=['engineering/powertrain/'+name+'.json' for name in
            ('transfer','saddle','joints','return','collar','flange')]
    paths+=['scripts/blender/'+name+'.py' for name in
            ('saddle','saddle_views','lower_return','flange','flange_service','transfer_check')]
    paths+=['scripts/automation/'+name+'.py' for name in
            ('return_layout','saddle_layout','flange_layout','collar_motion','withdrawal','joints','transfer')]
    return {f:sha256((ROOT/f).read_bytes().replace(b'\r\n',b'\n')).hexdigest() for f in paths}
