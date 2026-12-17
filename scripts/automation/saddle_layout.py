"""Shared world stations of the fork casting, the shaft and the threaded block."""
import json
from transfer import ROOT
from joints import CENTER, DEPTH, H, np

P=json.loads((ROOT/'engineering/powertrain/saddle.json').read_bytes())
X,Y,Z=np.multiply(H['cassette_mount'],[-1,1,1])
OUT=H['rear_output'][0]
ARMS=OUT+np.array([-1,1])*P['arm_offset']
SCREWS=X+np.array([-1,1])*P['screw_offset']
BASE=Z-P['shoe_size'][2]/2
LOW=BASE-P['arm_depth']
TOP=P['toe_top']
PAD=TOP-P['toe_height']/2
CONTACT=DEPTH+P['cold_gap']
WIDTH=P['arm_width']
assert abs(Z+P['shoe_size'][2]/2-(CENTER[2]-H['transfer']['size'][2]/2))<1e-10
assert P['bolt_radius']<P['tap_radius']<P['clear_radius']
assert 0<P['bolt_grip']-.002-P['arm_depth']<P['tap_depth']


def profile():
    """Counterpart arms share the same millable YZ profile."""
    inner=CONTACT+.003
    outer=CONTACT+P['toe_depth']
    half=[(.040,LOW-.003),(.076,LOW+.008),(.093,BASE+.013),(.093,.447),
          (outer,TOP-.004),(outer-.004,TOP),(CONTACT,TOP),
          (CONTACT,TOP-P['toe_height']),(inner,TOP-P['toe_height']-.003),
          (inner,.431),(.049,BASE-.003)]
    return [(CENTER[1]+s*y,z) for s in (1,-1) for y,z in (half if s==1 else reversed(half))]
