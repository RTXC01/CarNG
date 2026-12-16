"""First-order pinion motion. Fixed X/Y, no pinion pitch, end joints not included."""
from pathlib import Path
import math,json
root=Path(__file__).resolve().parents[2]
v=json.loads((root/'engineering/vehicle_spec.json').read_text())
h=json.loads((root/'engineering'/v['layout']).read_text())
j=h['joint_study']
start=h['rear_output'].copy()
p=h['pinion'].copy()
start[1]+=j['face_to_center']
p[1]-=j['face_to_center']
horizontal=math.dist(start[:2],p[:2])
from linkage import rear, heights, norm, front
sus=v["suspension"]["rear"]
z0=max(-sus["droop"],min(sus["bump"],start[2]-p[2]))
def vertical(z):
    return math.hypot(horizontal,z+p[2]-start[2])
positions=[-sus["droop"],0,sus["bump"]]
cases={"fixed_xy":{"three_point_span_mm":round((max(map(vertical,positions))-min(map(vertical,positions)))*1000,2),
 "continuous_span_mm":round((max(map(vertical,positions))-vertical(z0))*1000,2),
 "rise_at_shortest_mm":round(z0*1000,2)}}
rows=[]
for l in heights('rear',.025):
    for r in heights('rear',.025):
        a=rear(l,r)
        rows.append(dict(left_mm=round(l*1000),right_mm=round(r*1000),length_mm=round(a['length']*1000,3),
            pinion_deg=round(a['pinion_deg'],3),transfer_deg=round(a['transfer_deg'],3),
            pitch_deg=round(a['pitch'],3),residual_mm=float(a['residual']*1000)))
cases.update(cases=len(rows),shortest=min(rows,key=lambda x:x['length_mm']),longest=max(rows,key=lambda x:x['length_mm']),
             ride=next(x for x in rows if x['left_mm']==x['right_mm']==0),
             max_transfer=max(rows,key=lambda x:x['transfer_deg']),max_pinion=max(rows,key=lambda x:x['pinion_deg']))
cases['sampled_span_mm']=round(cases['longest']['length_mm']-cases['shortest']['length_mm'],3)
cases['constraint_residual_mm']=max(row['residual_mm'] for row in rows)
cases['front']=[]
for z in [-v['suspension']['front']['droop'],0,v['suspension']['front']['bump']]:
    a=front(z)
    cases['front'].append(dict(z_mm=round(z*1000),camber_deg=round(math.degrees(math.atan2(a['M'][0,2],a['M'][0,0])),3),
       track_mm=round(2000*a['c'][0],2),spring_length_mm=round(1000*norm(a['foot']-h['front']['shockTop']),2)))
assert cases['constraint_residual_mm']<1e-5
cases['allowances']={'angle_margin_deg':round(j['working_deg']-j['angle_allowance_deg']-max(cases['max_transfer']['transfer_deg'],cases['max_pinion']['pinion_deg']),3),
 'compression_mm':round(cases['shortest']['length_mm']-1000*(j['slip_min']+j['travel_allowance']),3),
 'extension_mm':round(1000*(j['slip_max']-j['travel_allowance'])-cases['longest']['length_mm'],3)}
assert min(cases['allowances'].values())>0
out=json.dumps(cases,indent=2)
print(out)
(root/'tests/validation/rear_shaft.json').write_text(out+'\n')
