"""Bounds for simultaneous counterhold, socket ratcheting and nut withdrawal."""
from flange_layout import DEP,F,STATIONS,SIDES,Y,Z,HALF,np,ROOT
import json
from hashlib import sha256
C=json.loads((ROOT/'engineering/powertrain/collar.json').read_bytes())


def provenance():
    """Keep actual runtime settings as well as normalized file digests."""
    inputs=('engineering/powertrain/collar.json','engineering/powertrain/flange.json',
            'engineering/hardpoints.json','engineering/vehicle_spec.json',
            'scripts/automation/collar_motion.py','scripts/automation/flange_layout.py',
            'scripts/blender/flange_service.py','scripts/blender/flange.py',
            'scripts/blender/saddle.py')
    return dict(collar=dict(C),flange=dict(F),stations_m=STATIONS.tolist(),
                center_yz_m=[float(Y),float(Z)],half_m=float(HALF),
                sources={p:sha256((ROOT/p).read_bytes().replace(b'\r\n',b'\n')).hexdigest()
                         for p in inputs})


def mating_gap(a,b):
    """Lower bound on min surface distance from separating projections, metres."""
    best=.001
    amin,amax=a.min(1),a.max(1)
    for t in b:
        keep=((amin<t.max(0)+best)&(amax>t.min(0)-best)).all(1)
        if not keep.any(): continue
        p=a[keep]
        q=np.broadcast_to(t,p.shape)
        ea,eb=[np.roll(u,1,axis=1)-u for u in (p,q)]
        na,nb=[np.cross(e[:,0],e[:,1])[:,None] for e in (ea,eb)]
        axes=np.concatenate((np.broadcast_to(np.eye(3),p.shape),na,nb,np.cross(na,ea),np.cross(nb,eb),
                             np.cross(ea[:,:,None],eb[:,None]).reshape(-1,9,3)),axis=1)
        axes/=np.maximum(np.linalg.norm(axes,axis=2,keepdims=True),1e-20)
        xa,xb=[axes@u.transpose(0,2,1) for u in (p,q)]
        best=min(best,np.maximum(xa.min(2)-xb.max(2),xb.min(2)-xa.max(2)).max(1).min())
    return best


def box_gap(parts,lo,hi):
    """Swept bounding box vs. triangle surfaces. Minimum SAT separation capped at 5 mm."""
    center=(lo+hi)/2
    half=(hi-lo)/2
    best,source=.005,'cap'
    for name,t in parts.items():
        if np.any(t.min((0,1))>hi+best) or np.any(t.max((0,1))<lo-best): continue
        p=t[((t.min(1)<hi+best)&(t.max(1)>lo-best)).all(1)]-center
        if not len(p): continue
        e=np.roll(p,1,axis=1)-p
        axes=np.concatenate([np.broadcast_to(np.eye(3),p.shape),np.cross(e[:,0],e[:,1])[:,None],
                             np.cross(e[:,:,None],np.eye(3)).reshape(-1,9,3)],axis=1)
        axes/=np.maximum(np.linalg.norm(axes,axis=2,keepdims=True),1e-18)
        proj=axes@p.transpose(0,2,1)
        gap=(np.maximum(proj.min(2),-proj.max(2))-abs(axes)@half).max(1).min()
        if gap<best: best,source=gap,name
    assert best>0,(source,best,lo,hi)
    return [int(np.floor(best*1e6)),source]


def schedule(pitch=.001,teeth=60):
    # Right-hand thread, one tooth per forward stroke, output held on return.
    turns=(F['grip']-2*DEP)/pitch
    clicks=round(turns*teeth)
    assert abs(clicks-turns*teeth)<1e-8 and 360/teeth<=C['stroke_deg']
    tooth=2*np.pi/teeth
    start=np.arange(clicks)*tooth
    travel=np.column_stack([start,start+tooth,start+tooth])*pitch/(2*np.pi)
    assert np.allclose(travel[:-1,2],travel[1:,0],atol=1e-14)
    assert abs(travel[-1,-1]-(F['grip']-2*DEP))<1e-12
    return dict(pitch_mm=pitch*1000,teeth=teeth,clicks=clicks,drive_deg=360/teeth,
                release_mm=round(travel[-1,-1]*1000,6),pull_mm=42,handle_deg=C['stroke_deg'])


def measure(after,tools):
    report=dict(sequence=schedule(),sites={},inputs=provenance())
    for row,s in SIDES.items():
        z=Z+s*(HALF+F['rise'])
        for i,x in enumerate(STATIONS):
            key=f'{row}_{i}'
            bolt,nut='stratos_clamp_'+key,'stratos_lock_'+key
            screw,lock=after[bolt],after[nut]
            driver,socket=tools[row,i,-1],tools[row,i,1]
            # The keyed socket co-rotates with its nut. The driver is static.
            # Distinct tools and handles always lie on opposite sides of the rails.
            gaps=dict(driver=mating_gap(driver,screw),socket=mating_gap(socket,lock),
                      opposed=socket[:,:,1].min()-driver[:,:,1].max())
            def radial(t):
                return np.linalg.norm(t[:,:,[0,2]]-[x,z],axis=2)
            # Exact inscribed smooth-bore bound from vertices of the regular
            # 16-sided nut bore. Shaft spans the distal 8 mm including chamfers.
            tail=radial(screw)[screw[:,:,1]>=Y+DEP-1e-6].max()
            assert abs(tail-F['shank'])<1e-6
            assert abs(radial(lock).min()-F['thread'])<1e-6
            gaps['bore']=radial(lock).min()*np.cos(np.pi/16)-tail
            gaps['socket_shank']=radial(socket).min()*np.cos(np.pi/6)-tail
            assert gaps['socket_shank']>0 and max(radial(lock).max(),radial(socket).max())<.008
            assert min(gaps.values())>0,(key,gaps)
            site={k+'_um':int(np.floor(v*1e6)) for k,v in gaps.items()}
            fixed={k:v for k,v in after.items() if k not in (bolt,nut)}
            # Include every angle and every axial start/stop, including return
            # strokes and the final straight pull. Nut bearing begins in contact.
            for d,tag,body in ((-1,'fore',driver),(1,'aft',socket)):
                radius=F['tool_radius']
                start=(d*(body[:,:,1]-Y)).min()
                assert radial(body).max()<radius
                a,b=sorted(Y+d*np.array([start,DEP+.044+.042]))
                site[tag+'_shaft']=box_gap(fixed,np.array([x-radius,a,z-radius]),np.array([x+radius,b,z+radius]))
                a,b=sorted(Y+d*np.array([DEP+.044,DEP+.044+.012+.042]))
                reach=C['bar_half_span']
                r=C['bar_radius']
                height=max(radius,r+reach*np.sin(np.radians(C['stroke_deg']/2)))
                site[tag+'_bar']=box_gap(after,np.array([x-reach-r,a,z-height]),np.array([x+radius,b,z+height]))
            # Its own rail separates monotonically from an intentional contact.
            rail='stratos_rail_'+row+'_aft'
            assert abs(lock[:,:,1].min()-fixed[rail][:,:,1].max())<.25e-6
            site['rotating_nut']=box_gap({k:v for k,v in fixed.items() if k!=rail},
                np.array([x-radius,Y+DEP-1e-6,z-radius]),np.array([x+radius,Y+DEP+.048001,z+radius]))
            report['sites'][key]=site
    return report

