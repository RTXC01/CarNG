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
RELIEF=D['bracket_relief']
PAD_RELIEF=D['pad_relief']
POCKET=FLOOR-PAD_RELIEF
PAD_HALF=D['pad_length']/2
PAD_Y0,PAD_Y1=D['pad_y']
STEP=X+D['step_from_shoe']
LEFT=A+D['run_in']
RIGHT=B-D['run_out']
Y0=CENTER[1]
H=R['film']/2
BREAK=R['bevel']
assert STEP+D['edge_break']<A<LEFT<X-PAD_HALF-D['edge_break']<X+PAD_HALF+D['edge_break']<X+P['shoe_size'][0]/2-D['edge_break']<RIGHT<B<CENTER[0]-.07
assert .008<D['depth']<D['depth']+D['root_radius']<.017
assert 0<D['root_radius']<DROP-BREAK
assert 0<RELIEF<DROP and 2*D['edge_break']<PAD_RELIEF<.005
assert H+BREAK<PAD_Y0-D['edge_break']<PAD_Y1+D['edge_break']<D['depth']-D['edge_break']
assert abs((PAD_Y0+PAD_Y1)/2-.005)<1e-12
assert P['shoe_size'][2]-DROP-PAD_RELIEF-P['tap_depth']>.01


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
