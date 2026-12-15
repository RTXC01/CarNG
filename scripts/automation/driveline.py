"""First-order pinion motion. Fixed X/Y, no pinion pitch, end joints not included."""
from pathlib import Path
import math,json
root=Path(__file__).resolve().parents[2]
v=json.loads((root/'engineering/vehicle_spec.json').read_text())
h=json.loads((root/'engineering'/v['layout']).read_text())
start=h['rear_output']
p=h['pinion']
horizontal=math.dist(start[:2],p[:2])
rear=v['suspension']['rear']
cases={}
for label,dz in [('droop',-rear['droop']),('ride',0),('bump',rear['bump'])]:
    dz+=p[2]-start[2]
    cases[label]=dict(length_mm=round(1000*math.hypot(horizontal,dz),1),
        elevation_deg=round(math.degrees(math.atan2(dz,horizontal)),2),
        angle_to_vehicle_axis_deg=round(math.degrees(math.acos((p[1]-start[1])/math.hypot(horizontal,dz))),2))
cases['sampled_length_range_mm']=round(max(row['length_mm'] for row in cases.values())-min(row['length_mm'] for row in cases.values()),1)
out=json.dumps(cases,indent=2)
print(out)
(root/'tests/validation/rear_shaft.json').write_text(out+'\n')
