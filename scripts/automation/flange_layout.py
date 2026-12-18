"""World datums shared by the flange meshes and the joint screen."""
import json
from transfer import ROOT, AXES, H, np
from joints import CENTER

F=json.loads((ROOT/'engineering/powertrain/flange.json').read_bytes())
X,Y,Z=CENTER
DEP=F['depth']
PITCH=F['pitch']
WIDTH=PITCH*F['count']
HEIGHT=F['height']
HALF=H['transfer']['size'][2]/2
STATIONS=X+(np.arange(F['count'])-(F['count']-1)/2)*PITCH
assert np.linalg.norm(AXES[1]-[X,Z])<1e-8
assert F['shank']<F['thread']<F['bore']*np.cos(np.pi/16)<min(F['head'],F['nut_radius']*.86)
assert max(F['head'],F['nut_radius'])<F['tool_radius']<min(F['rise'],HEIGHT-F['rise'],PITCH/2)
assert F['grip']>2*DEP+F['nut_depth']
WORK=ROOT/'builds/flange'
SIDES={'upper':1,'lower':-1}
