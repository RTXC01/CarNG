"""Motion checks on the evaluated Blender candidate, executed by check.py."""
import sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'scripts/automation'))
from linkage import front,rear,heights,origin,norm,H,V,R,L,B,W
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import numpy as np
from math import sin,cos,tau
samples=np.linspace(0,1,81)[:,None]

def line(a,b):
    return (1-samples)*a+samples*b

def cyl_dist(points,center,axis,width=B,radius=R):
    p=points-center
    d=p@axis
    dr=norm(p-d[:,None]*axis,axis=1)-radius
    dx=abs(d)-width
    return np.hypot(np.maximum(dr,0),np.maximum(dx,0))+np.minimum(np.maximum(dx,dr),0)

def box_dist(p,center,half):
    e=abs(p-center)-half
    return norm(np.maximum(e,0),axis=1)+np.minimum(np.max(e,axis=1),0)

def ringmesh(p,q,r):
    a=q-p
    u=np.cross(a,[0,0,1])
    u/=norm(u)
    b=np.cross(a,u)/norm(a)
    ang=np.arange(80)[:,None]*tau/80
    ring=r*(u*np.cos(ang)+b*np.sin(ang))
    pts=np.vstack([p+ring,q+ring])
    return BVHTree.FromPolygons(pts.tolist(),[list(range(80)),list(range(80,160))]+[(i,(i+1)%80,80+(i+1)%80,80+i) for i in range(80)])

def swept(geometry):
    minima={}
    overlaps={}
    counts={'front':0,'rear':0}
    err=0
    def record(name,ds):
        mm=float(np.min(ds))*1000
        if name not in minima or mm<minima[name]['mm']:
            minima[name]={'mm':round(mm,3),'case':case}
    def obstacle(label,shape,groups):
        for name,tree in groups:
            if tree.overlap(shape): overlaps.setdefault(label+' / '+name,case)
    # Symmetric chassis, but left and right panels evaluated independently.
    fixed=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(
        ('Basalt','Lip pinline','Wheel tub','Front clamshell','Box flare','Door skin',
         'Keel blade','Rocker kick','Bumper','Rock slider','Main longeron','Rear stay','Rear hoop',
         'Cradle','Nose cheek','Rear corner','Front truss','Shock bridge','Front bumper','Rear corner armor','Sill','Bed return','Lower bumper','Rear nerf'))]
    fixed_pts=np.vstack([geometry[n][0] for n,t in fixed])
    static={}
    for end,y in [('front',0),('rear',L)]:
        for sign in [-1,1]:
            static[end,sign]=fixed_pts[(abs(fixed_pts[:,1]-y)<.83)&(fixed_pts[:,0]*sign>.48)]
    rails=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(
        ('Main longeron','Rear hoop','Rear stay','Front truss','Bulkhead','Engine bearer','Link tower','Shock bridge','Shock tower tie','Pickup bridge','Hood crown','Wheel tub'))]
    extras=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(('Tail post','Cell ','Diff ','Roof V','Rear torque','Service ','Cooling run','Fuel feed','Line ferrule'))]
    rails+=extras
    fixed+=extras
    def wheel(c,axis,side,end,shock_base,shock_top):
        counts[end]+=1
        obstacle(end,ringmesh(c-B*axis,c+B*axis,R),fixed)
        record(end+'_tire_to_body_vertices',cyl_dist(static[end,side],c,axis))
        for i,dy in enumerate(H['shock_offsets']):
            a=shock_base+[0,dy,0]
            d=shock_top+[0,dy,0]
            pts=line(a,d)
            if end=='rear' or case.endswith('+0 deg'):
                for j,k,rad in [(0,.45,.024),(.45,.918,.081 if i==0 else .077),(.918,1,.048)]:
                    # Only the last part of the upper eye connects to the tower.
                    gaps=[(n,t) for n,t in rails if k<1 or not n.startswith(('Shock bridge','Shock tower tie'))]
                    obstacle(end+' shock '+str(j),ringmesh(a+j*(d-a),a+k*(d-a),rad),gaps)
            radius=np.where(samples[:,0]<.45,.024,.081 if i==0 else .064)
            radius[(samples[:,0]>=.45)&(samples[:,0]<=.49)]=.077
            radius[(samples[:,0]>=.88)&(samples[:,0]<=.92)]=.077
            if end=='rear' or case.endswith('+0 deg'):
                railgap=np.array([min(t.find_nearest(v)[3] for n,t in rails if n.startswith('Main longeron')) for v in pts])
                record(end+'_damper_to_rail',railgap-radius)
            record(end+'_tire_to_damper',cyl_dist(pts,c,axis)-radius)
    frontgroups=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(
        ('Main longeron','Front truss','Shock bridge','radiator','front_diff','Cooling fan','Skid plate','Bumper mount','Bulkhead'))]
    pickups=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(('Pickup bridge','Pivot sleeve','Tower foot','Tower rear foot','Main longeron','Belly pan','Skid plate'))]
    pickups+=extras
    frontgroups+=extras
    f=H['front']
    cvAngles=[]
    cvLengths=[]
    for dz in heights('front',.02):
        for steer in np.linspace(-V['suspension']['front']['lock_deg'],V['suspension']['front']['lock_deg'],9):
            a=front(dz,steer)
            err=max(err,a['residual'])
            for sign in [-1,1]:
                case=f'front {sign:+} {dz*1000:.0f} mm {steer:+.0f} deg'
                mirror=np.array([sign,1,1])
                wheel(a['c']*mirror,a['M'][:,0]*mirror,sign,'front',a['foot']*mirror,np.array(f['shockTop'])*mirror)
                # Upright, CV centers and lower web move with the solved arms.
                def upright(p):
                    return (a['c']+a['M']@(np.array(p)-[W,0,R]))*mirror
                center_w=a['c']*mirror
                axis=a['M'][:,0]*mirror
                mid=upright(f['knuckle_mid'])
                outer=upright(f['cv_outer'])
                inner=np.array(f['cv_inner'])*mirror
                drive=outer-inner
                cvAngles.append(np.degrees(np.arccos(min(1.,abs(drive@axis)/norm(drive)))))
                cvLengths.append(norm(drive))
                obstacle('halfshaft',ringmesh(inner,outer,.029),pickups)
                for label,start,stop in [('inner CV',inner-.035*mirror*np.eye(3)[0],inner+.035*mirror*np.eye(3)[0]),('outer CV',outer-.035*axis,outer+.035*axis)]:
                    obstacle(label,ringmesh(start,stop,.049),pickups)
                cv_offset=outer-center_w
                record('outer_cv_to_barrel',.194-norm(cv_offset-axis*(cv_offset@axis))-.049)
                for joint in [a['lo'],a['hi']]:
                    obstacle('knuckle',ringmesh(joint*mirror,mid,.041),pickups)
                    ds=line(joint*mirror,mid)-center_w
                    record('knuckle_to_barrel',.194-norm(ds-(ds@axis)[:,None]*axis,axis=1)-.041)
                base=np.array(f['lowerA'])
                web=np.array(f['web'])
                verts=np.vstack([web,web-[0,0,.045]])
                verts=((verts-base)@a['arms'][0].T+base)*mirror
                faces=[[0,1,2,3,4],[5,6,7,8,9]]+[[i,(i+1)%5,(i+1)%5+5,i+5] for i in range(5)]
                mesh=BVHTree.FromPolygons(verts.tolist(),faces)
                # The web deliberately meets its own lower pivot sleeves.
                obstacle('arm web',mesh,[(n,t) for n,t in pickups if not n.startswith(('Pivot sleeve','Pickup bridge','Tower foot','Tower rear foot'))])
                delta=np.vstack([line(verts[i],verts[(i+1)%5+(i//5)*5]) for i in range(10)])-center_w
                radial=norm(delta-(delta@axis)[:,None]*axis,axis=1)
                record('web_to_barrel',np.maximum(abs(delta@axis-.0035)-.1245,.194-radial))
                record('web_to_casing',np.maximum(abs(delta@axis)-B,V['wheel']['bead']/2-radial))
                for k,ball,r in [('lower',a['lo'],.038),('upper',a['hi'],.026)]:
                    for side in 'AB':
                        path=[f[k+side]]
                        if k=='upper':
                            for x,y,z in f['upperBends']:
                                point=np.array([x,-y if side=='A' else y,z])
                                path.append(f[k+side]+a['arms'][1]@(point-f[k+side]))
                        path.append(ball)
                        pts=np.concatenate([line(q,u) for q,u in zip(path,path[1:])])*mirror
                        if steer==0:
                            for q,u in zip(path,path[1:]):
                                obstacle(k+' arm',ringmesh(q*mirror,u*mirror,r),frontgroups)
                            if k=='upper':
                                for dy in H['shock_offsets']:
                                    shaft=line(a['foot'],f['shockTop'])*mirror+[0,dy,0]
                                    radii=np.where(samples[:,0]<.45,.024,.081)
                                    record('upper_arm_to_shocks',norm(pts[:,None,:]-shaft,axis=2)-radii-r)
                        # The upright and outer pivots sit in the rim, so compare
                        # arms to the annular casing outside the 17-inch bead.
                        delta=pts-a['c']*mirror
                        axis=a['M'][:,0]*mirror
                        radial=norm(delta-(delta@axis)[:,None]*axis,axis=1)
                        dist=cyl_dist(pts,a['c']*mirror,axis)
                        record('arm_to_barrel',np.maximum(abs(delta@axis-.0035)-.1245,.194-radial)-r)
                        record('front_arms_to_casing',np.maximum(dist,V['wheel']['bead']/2-radial)-r)
    r=H['rear']
    sp=H['spare']
    joint=H['joint_study']
    sump=np.array([0,sum(H['engine']['sump_y'])/2,(H['engine']['crankcase_z']+.016+H['engine']['center'][2]-H['engine']['size'][2]/2)/2])
    half=np.array([H['engine']['sump_half_width'],np.ptp(H['engine']['sump_y'])/2,H['engine']['crankcase_z']+.016-sump[2]])
    pathgroups=[(n,t) for n,(a,t) in geometry.items() if t and n.startswith(
        ('gearbox','engine','Rear sump','Engine bearer','Main longeron','Rear bulkhead','Belly pan','primary','Cradle','Tail skid','Skid stay','Bulkhead','Saddle','Spare saddle','Rear hoop'))]
    pathgroups+=extras
    dzs=heights('rear',.05)
    for left in dzs:
        for right in dzs:
            case=f'rear L {left*1000:.0f} R {right*1000:.0f} mm'
            a=rear(left,right)
            err=max(err,a['residual'])
            c,M=a['c'],a['M']
            center=a['output']
            prop=line(center,a['pinion'])
            shaft_axis=(a['pinion']-center)/a['length']
            for face,axis in [(center,np.eye(3)[1]),(a['pinion'],-M[:,1])]:
                obstacle('rear CV',ringmesh(face-joint['face_to_center']*axis,face+(joint['width']/2+joint['bolt_height'])*axis,joint['outer_radius']),pathgroups)
            for face,axis in [(center,shaft_axis),(a['pinion'],-shaft_axis)]:
                boot=face+joint['boot_offset']*axis
                obstacle('rear boot',ringmesh(boot,boot+axis*.052,joint['boot_radius']),pathgroups)
            start=center+joint["slip_start"]*shaft_axis
            obstacle('slip sleeve',ringmesh(start,start+joint['slip_length']*shaft_axis,joint['collar_radius']),pathgroups)
            obstacle('shaft',ringmesh(center,a['pinion'],H['shaft_radius']),pathgroups)
            radii=np.where((samples[:,0]*a['length']>=joint["slip_start"])&(samples[:,0]*a['length']<=joint["slip_start"]+joint['slip_length']),joint['collar_radius'],H['shaft_radius'])
            record('shaft_to_sump',box_dist(prop,sump,half)-radii)
            for i,sign in enumerate([1,-1]):
                mirror=np.array([sign,1,1])
                j=a['mounts'][i]
                fixed_end=a['frame'][i]
                # Apply the shortest rotation carrying the rest link to the moving link.
                u=np.array(r['lowerAxle'])*mirror-fixed_end
                v=j-fixed_end
                offset=np.array(r['shockFoot'])*mirror-fixed_end
                k=np.cross(u,v)/(norm(u)*norm(v))
                foot=fixed_end+offset+np.cross(k,offset)+np.cross(k,np.cross(k,offset))/(1+u@v/(norm(u)*norm(v)))
                wheel(c+M[:,0]*W*sign,M[:,0],sign,'rear',foot,np.array(r['shockTop'])*mirror)
                for k,rad in [(i,.064),(i+2,.032)]:
                    p=line(a['frame'][k],a['mounts'][k])
                    record('links_to_sump',box_dist(p,sump,half)-rad)
                    record('shaft_to_links',norm(prop[:,None,:]-p[None,:,:],axis=2)-rad-radii[:,None])
                    obstacle('rear link',ringmesh(p[0],p[-1],rad),[(n,t) for n,t in pathgroups if (n,t) in extras or n.startswith(('gearbox','engine','Rear sump','Engine bearer','primary','Main longeron','Bulkhead','Rear hoop'))])
            for name,start,end,radius in [('tube',[-.967,0,0],[.967,0,0],.087),
                    ('diff',[0,-.185,0],[0,.086,0],.168),('lid',[0,.057,0],[0,.111,0],.133)]:
                p=c+M@start
                q=c+M@end
                obstacle(name,ringmesh(p,q,radius),pathgroups)
                # Sample the closed cylinder surface against spare volumes.
                direction=(q-p)/norm(q-p)
                side=M[:,1] if name=='tube' else M[:,0]
                angles=np.arange(96)[:,None]*tau/96
                ring=radius*(np.cos(angles)*side+np.sin(angles)*M[:,2])
                pts=(line(p,q)[::4,None,:]+ring).reshape(-1,3)
                for sign in [-1,1]:
                    record('axle_to_spares',cyl_dist(pts,np.array([sign*sp['x'],L+sp['dy'],sp['z']]),np.eye(3)[0]))
                record('axle_to_sump',box_dist(pts,sump,half))
    return dict(max_outer_cv_deg=round(float(max(cvAngles)),3),front_shaft_range_mm=[round(float(fn(cvLengths))*1000,3) for fn in (min,max)],counts=counts,max_constraint_error_mm=float(err*1000),sampled_clearances=minima,surface_overlaps=overlaps)
