"""Rigid-body geometry in metres. Shared by the external report and Blender sweep."""
import json
from pathlib import Path
from math import sin,cos,atan2,acos,radians,degrees,sqrt
import numpy as np
from numpy.linalg import norm
ROOT=Path(__file__).resolve().parents[2]
V=json.loads((ROOT/'engineering/vehicle_spec.json').read_text())
H=json.loads((ROOT/'engineering'/V['layout']).read_text())
R=V['wheel']['diameter']/2
B=V['wheel']['section']/2
W=V['width']/2-B
L=V['wheelbase']
origin=np.array([0,L,R])
unit=np.eye(3)
def rotate(axis,t):
    x,y,z=axis/norm(axis)
    skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return unit+sin(t)*skew+(1-cos(t))*(skew@skew)
def solve(fn,x):
    x=np.asarray(x,float)
    for i in range(20):
        e=fn(x)
        if max(abs(e))<1e-10: return x
        J=np.array([(fn(x+d*1e-6)-e)*1e6 for d in np.eye(len(x))]).T
        x-=np.linalg.solve(J,e)
    raise ArithmeticError((x,e))
def angle(a,b):
    return degrees(acos(np.clip(a@b/(norm(a)*norm(b)),-1,1)))
def rear(left,right):
    # Four fixed link lengths + two wheel heights determine six axle DOFs.
    s=H['rear']
    def points(end):
        return np.array([np.array(s[j+end])*[sign,1,1] for j in ('lower','upper') for sign in (1,-1)])
    anchors=points('Frame')
    axle=points('Axle')
    lengths=norm(anchors-axle,axis=1)
    def pose(p):
        return origin+p[:3],rotate(unit[2],p[5])@rotate(unit[0],p[3])@rotate(unit[1],p[4])
    def error(p):
        c,M=pose(p)
        return np.r_[norm((axle-origin)@M.T+c-anchors,axis=1)-lengths,
                     p[2]+W*M[2,0]-left,p[2]-W*M[2,0]-right]
    x=solve(error,[0,0,(left+right)/2,0,(right-left)/(2*W),0])
    c,M=pose(x)
    pinion=c+M@(np.array(H['pinion'])-origin)
    inset=H['joint_study']['face_to_center']
    pinion=pinion-inset*M[:,1]
    output=np.array(H['rear_output'])+inset*unit[1]
    prop=pinion-output
    return dict(c=c,M=M,frame=anchors,output=output,mounts=(axle-origin)@M.T+c,pinion=pinion,
                length=norm(prop),transfer_deg=angle(prop,unit[1]),pinion_deg=angle(prop,M[:,1]),
                residual=max(abs(error(x))),pitch=degrees(x[3]))
def front(dz,steer=0):
    # Both inboard pivots are longitudinal. Solve two arm angles for the
    # rigid upright length and zero-steer wheel height, then steer about KPI.
    h={k:np.array(p) for k,p in H['front'].items()}
    assert all(np.allclose((h[k+'A']-h[k+'B'])[[0,2]],0) for k in ('upper','lower'))
    wheel=np.array([W,0,R])
    axis=h['upperBall']-h['lowerBall']
    def pose(p):
        arms=[rotate(unit[1],t) for t in p]
        lo,hi=[h[k+'A']+M@(h[k+'Ball']-h[k+'A']) for k,M in zip(('lower','upper'),arms)]
        a=hi-lo
        camber=atan2(a[0],a[2])-atan2(axis[0],axis[2])
        M=rotate(a,radians(steer))@rotate(unit[1],camber)
        c=lo+M@(wheel-h['lowerBall'])
        foot=h['lowerA']+arms[0]@(h['shockFoot']-h['lowerA'])
        return lo,hi,foot,M,c,arms
    def error(p):
        lo,hi,_,M,c,_=pose(p)
        a=hi-lo
        zerodir=rotate(a,-radians(steer))@(c-lo)
        return np.array([norm(a)-norm(axis),lo[2]+zerodir[2]-R-dz])
    x=solve(error,[-dz/.6,-dz/.45])
    lo,hi,foot,M,c,arms=pose(x)
    return dict(c=c,M=M,lo=lo,hi=hi,foot=foot,arms=arms,residual=max(abs(error(x))))
def heights(end,step):
    s=V['suspension'][end]
    return np.unique(np.r_[np.linspace(-s['droop'],0,round(s['droop']/step)+1),
                           np.linspace(0,s['bump'],round(s['bump']/step)+1)])
if __name__=='__main__':
    for z in [-.26,0,.24]:
        p=front(z,32)
        print(z,p['c'],p['hi'],p['M'][:,0])
    for l,r in [(-.35,-.35),(0,0),(.3,.3),(.3,-.35),(.3,0)]:
        a=rear(l,r)
        print(l,r,a['c'],a['length'],a['transfer_deg'],a['pinion_deg'],a['pitch'])
