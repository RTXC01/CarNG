"""Continuous collision screens for movement along negative Y, in metres."""
import numpy as np


def stroke(moving,obstacles,length):
    """First touching travel for two triangle soups by swept separating axes.
    Each axis imposes an interval on translation. Include in-plane axes for
    coplanar triangles. Assumes an initially non-penetrating assembly.
    """
    assert length>0
    lo=moving.min(axis=1)-[0,length,0]
    hi=moving.max(axis=1)
    first=np.inf
    for target in obstacles:
        ids=np.flatnonzero(((lo<=target.max(axis=0)+1e-9)&(hi>=target.min(axis=0)-1e-9)).all(axis=1))
        if not len(ids): continue
        a=moving[ids]
        b=np.broadcast_to(target,a.shape)
        ea,eb=[np.roll(p,1,axis=1)-p for p in (a,b)]
        na,nb=[np.cross(e[:,0],e[:,1])[:,None] for e in (ea,eb)]
        axes=np.concatenate((na,nb,np.cross(na,ea),np.cross(nb,eb),
                             np.cross(ea[:,:,None],eb[:,None]).reshape(-1,9,3)),axis=1)
        size=np.linalg.norm(axes,axis=2,keepdims=True)
        axes/=np.where(size>0,size,1.)
        pa,pb=[axes@p.transpose(0,2,1) for p in (a,b)]
        low=pa.min(axis=2)-pb.max(axis=2)-1e-9
        high=pa.max(axis=2)-pb.min(axis=2)+1e-9
        velocity=axes[:,:,1]
        stationary=abs(velocity)<1e-12
        bad=(stationary & ((low>0)|(high<0))).any(axis=1)
        v=np.where(stationary,1,velocity)
        enter=np.where(stationary,-np.inf,np.minimum(low/v,high/v)).max(axis=1)
        leave=np.where(stationary,np.inf,np.maximum(low/v,high/v)).min(axis=1)
        valid=~bad & (np.maximum(enter,0)<=np.minimum(leave,length))
        first=min(first,np.maximum(enter[valid],0).min(initial=np.inf))
    return None if np.isinf(first) else round(float(first*1000),4)


def cylinder(targets,x,z,low,high,r):
    """Clip to the full swept axial slab, then test projected faces against
    the circular envelope. Includes the projected interior and edge minima.
    """
    lo=targets.min(axis=1)
    hi=targets.max(axis=1)
    for tri in targets[((lo<=[x+r,high,z+r])&(hi>=[x-r,low,z-r])).all(axis=1)]:
        poly=list(tri)
        for limit,sign in ((low,1),(high,-1)):
            clipped=[]
            for a,b in zip(poly,poly[1:]+poly[:1]):
                if sign*(a[1]-limit)>=0: clipped.append(a)
                if (a[1]-limit)*(b[1]-limit)<0:
                    clipped.append(a+(b-a)*((limit-a[1])/(b[1]-a[1])))
            poly=clipped
        if not poly: continue
        p=np.array(poly)[:,[0,2]]-[x,z]
        edge=np.roll(p,-1,axis=0)-p
        cross=edge[:,0]*p[:,1]-edge[:,1]*p[:,0]
        if abs(cross.sum())>1e-16 and (cross.min()>=0 or cross.max()<=0): return True
        t=np.clip(-(edge*p).sum(axis=1)/np.maximum((edge*edge).sum(axis=1),1e-24),0,1)
        if np.linalg.norm(p+t[:,None]*edge,axis=1).min()<=r: return True
    return False
