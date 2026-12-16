"""Conservative downward service sweep of the combined transmission pack."""
import numpy as np
from mathutils.bvhtree import BVHTree

def extract(geometry,h):
    remove=('Front prop','Propeller shaft','CV ','Slip ','Cassette bracket','Service shoe','Service bolt','Belly pan')
    pack=['converter','primary','transfer','gearbox']
    result=dict(removed=[],collisions=[],swept_bounds_m={},fixed_count=0)
    obstacles=[]
    for n,(a,t) in geometry.items():
        if n in pack or t is None: continue
        if n.startswith(remove) or (n.startswith('Bulkhead') and abs(a[:,1].mean()-h['crossmembers'][-1][1])<.001):
            result['removed'].append(n)
        else:
            obstacles.append((n,a,t))
    result['fixed_count']=len(obstacles)
    for key in pack+['dog']:
        if key=='dog':
            d=h['drive_section']['dog']
            p=np.array(d['center'])
            w=np.array(d['size'])/2
            lo,hi=p-w,p+w
            lo[1]=p[1]-.054
            hi[1]=h['front_output'][1]
        else:
            a=geometry[key][0]
            lo,hi=a.min(0),a.max(0)
        lo[2]=-1.0
        result['swept_bounds_m'][key]=[lo.tolist(),hi.tolist()]
        # Exclude selected mating faces at zero separation, numerical epsilon 0.02 mm.
        lo+=.00002
        hi-=.00002
        box=BVHTree.FromPolygons([[x,y,z] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]] for z in [lo[2],hi[2]]],
            [(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)])
        for n,a,t in obstacles:
            if (a.max(0)<lo).any() or (a.min(0)>hi).any(): continue
            if ((lo<a)&(a<hi)).all(axis=1).any() or box.overlap(t):
                result['collisions'].append(key+' / '+n)
    # Vertical 32 mm socket corridors up to the four downward-facing heads.
    tools={}
    for name,(a,t) in geometry.items():
        if not name.startswith('Service bolt'):continue
        x,y,z=a.mean(0)
        low=np.array([x-.016,y-.016,-1])
        high=np.array([x+.016,y+.016,a[:,2].min()-.00002])
        # AABB broad phase alone can flag the sloping bracket far from the socket.
        tool=BVHTree.FromPolygons([[i,j,k] for i in [low[0],high[0]] for j in [low[1],high[1]] for k in [low[2],high[2]]],
            [(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)])
        tools[name]=[q for q,(b,u) in geometry.items() if u and q!='Belly pan' and
            np.all(b.min(0)<high) and np.all(b.max(0)>low) and (tool.overlap(u) or ((low<b)&(b<high)).all(axis=1).any())]
    result['socket_box_obstructions']=tools
    assert len(tools)==4 and not any(tools.values()),tools
    return result
