"""Paired saddle plates with discrete rail clamps and optional missing film.
Internal SI. The fork, vertical seats and bare edges can only push.
"""
import json,sys
from saddle import (section,discretize,support_flex,annulus,reactions,joint,TIES,
                    P,R,S,T,E,J,load,sha)
from flange_layout import ROOT,WORK,F,DEP,PITCH,STATIONS,X,np

WIDTH=T-2*R['bevel']
LEVER=T/2+F['rise']
BOLTS=2*len(STATIONS)
# Temperature delta K, assembly preload fraction, additional fit error m, share.
TRIALS={'control':None,'rail':(0,1,0,.55),'cold':(-50,1,0,.55),
        'hot':(100,1,0,.55),'settled':(-50,.35,0,.55),
        'recess':(0,1,20e-6,.55),'proud':(0,1,-20e-6,.55),
        'balanced':(0,1,0,.50),'aft':(0,1,0,.45),
        'relaxed':(-50,.24,0,.55)}
PATHS=['engineering/powertrain/'+n+'.json' for n in ('flange','saddle','joints','transfer')]+[
    'scripts/automation/'+n+'.py' for n in ('flange_layout','flange_load','saddle','housing','bond')]


# Load channels per screw. The two pressure strips straddle the bore.
CHANNELS=3*BOLTS
ARM=LEVER+np.array([0,-.00475,.00475])
SENSE=np.array([1.,-1.,-1.])
LEGS=np.vstack((np.zeros(3),SENSE,ARM*SENSE))


def limits():
    # Trial references only. Use inscribed lands inside both edge chamfers.
    areas=dict(axial=F['stress_area'],thread=.5*np.pi*.00477*(F['nut_depth']-.001),
               head=np.pi*(.0054**2-.00385**2),
               nut=2*np.sqrt(3)*.00475**2-np.pi*.00385**2)
    reference=dict(axial=830.,thread=300.,head=200.,nut=200.)
    loads={k:round(v*reference[k]*1e6,3) for k,v in areas.items()}
    return dict(area_mm2={k:round(v*1e6,6) for k,v in areas.items()},
                reference_MPa=reference,limit_N=loads)


def clamps(temp,fraction,patch=PITCH):
    """Signed flexibility for paired Timoshenko arms, bolt and two face springs."""
    area=np.pi*(F['head']**2-F['bore']**2)
    kb=J['steel_Pa']*F['stress_area']/(2*DEP)
    km=E*area/(2*DEP)
    preload=fraction*F['preload_N']+2*DEP*(F['cte_alloy']-F['cte_steel'])*temp/(1/kb+1/km)
    assert preload>0
    width=patch-2*F['bore']
    assert width>0
    a=np.minimum.outer(ARM,ARM)
    b=np.maximum.outer(ARM,ARM)
    bend=2*a*a*(3*b-a)/(E*width*DEP**3)
    shear=2*(1+J['nu'])*a/(E*width*DEP*5/6)
    flex=2*(bend+shear)*np.outer(SENSE,SENSE)+np.diag([1/kb,2/km,2/km])
    return kb,km,preload,flex


# Conservative hot installation ceiling before applied load, with 15% scatter.
BOUND=(min(limits()['limit_N'].values())-(clamps(100,1)[2]-F['preload_N']))/(1.15*F['preload_N'])
assert 0<BOUND<1
TRIALS.update(bound_hot=(100,1.15*BOUND,0,.55),bound_cold=(-50,.85*BOUND,0,.55),
              scatter_hot=(100,1.15,0,.55))
LOWER=2800/F['preload_N']
assert LOWER<BOUND
TRIALS.update(lower_hot=(100,1.15*LOWER,0,.55),lower_cold=(-50,.85*LOWER,0,.55),
              lower_proud=(100,1.15*LOWER,-20e-6,.55),lower_recess=(-50,.85*LOWER,20e-6,.55))


def solve_contact(H,free):
    """Complementary nonnegative forces and clearances in signed coordinates."""
    active=np.ones(len(free),bool)
    for step in range(60):
        p=np.zeros_like(free)
        p[active]=np.linalg.solve(H[np.ix_(active,active)],free[active])
        motion=free-H@p
        new=np.where(active,p>=-1e-7,motion>1e-12)
        if np.array_equal(new,active):
            assert min(p)>=-1e-7 and max(motion)<1e-10
            assert np.max(abs(motion*p))<1e-7
            return p,motion,step+1
        active=new
    raise ArithmeticError('Unresolved rail or bare face contact')


def partition(intervals,void,patch=PITCH):
    """Split each tributary exactly at pitch boundaries and both defect ends."""
    cut=R['defect_length']/2
    bounds=np.r_[STATIONS-X-PITCH/2,STATIONS[-1]-X+PITCH/2]
    for i,(axis,sign,a,b) in enumerate(intervals):
        cuts=np.r_[bounds,STATIONS-X-patch/2,STATIONS-X+patch/2,-cut,cut] if axis==1 else np.array([])
        edges=np.unique(np.r_[a,cuts[(cuts>a+1e-12)&(cuts<b-1e-12)],b])
        for lo,hi in zip(edges,edges[1:]):
            middle=(lo+hi)/2
            j=-1
            if axis==1 and bounds[0]<middle<bounds[-1]:
                j=int(np.searchsorted(bounds,middle)-1)+(len(STATIONS) if sign>0 else 0)
            missing=bool(void and axis==1 and sign<0 and abs(middle)<cut)
            if j>=0 and abs(middle-(STATIONS[j%len(STATIONS)]-X))>patch/2:
                j=-1
            if hi-lo>1e-12: yield i,hi-lo,j,missing,middle


def seat_response(rows,tension,angle):
    """Unilateral elastic foundation over the measured overlap, MPa and mm.
    Input is one side's tilt relative to a square bolt. No moment feedback.
    """
    area=np.asarray(rows)*.025**2
    z=(np.arange(len(area))+.5-len(area)/2)*.025
    if tension<=0: return 0.,0.,0.
    k=E/1e6/(DEP*1000)
    ramp=z*angle
    active=area>0
    while True:
        shift=(tension/k-area[active]@ramp[active])/sum(area[active])
        pressure=k*np.maximum(shift+ramp,0.)
        updated=active&(pressure>0)
        if np.array_equal(active,updated): break
        active=updated
    assert abs(area@pressure-tension)<1e-6
    return max(pressure[active]),sum(area[active])/sum(area),area@(pressure*z)/tension


def bearing_peaks(lands,channels,tilt):
    peaks={}
    for tag in ('fore','aft'):
        values=[]
        for i,(force,angle) in enumerate(zip(channels[:,0],tilt)):
            row='lower' if i<len(STATIONS) else 'upper'
            key=f'{row}_{i%len(STATIONS)}_{tag}'
            values.append((*seat_response(lands[key]['rows'],force,angle/2),key))
        peak,coverage,center,key=max(values)
        peaks[tag]=dict(site=key,peak_MPa=round(float(peak),4),area_fraction=round(float(coverage),6),
                        offset_mm=round(float(center),5))
    return peaks


def compare_replay(saved,fresh):
    """Only summation noise in the final work residual is tolerated."""
    for data in (saved,fresh):
        assert all(0<=r['work_error_J']<1e-6 for r in data['cases'].values())
    assert saved.keys()==fresh.keys() and saved['cases'].keys()==fresh['cases'].keys()
    assert all(v==fresh[k] for k,v in saved.items() if k!='cases')
    for key,a in saved['cases'].items():
        b=fresh['cases'][key]
        assert abs(a['work_error_J']-b['work_error_J'])<=1e-12,key
        assert a==dict(b,work_error_J=a['work_error_J']),key


def study_grid(mm,corner,centroid,void,patch=PITCH,lands=None):
    from scipy.sparse import bmat,diags,kron,vstack,csr_matrix
    from scipy.sparse.linalg import splu
    if lands is None: lands=load('tests/validation/flange_service.json')['lands']
    intervals=[]
    K,pads,D,length,weight=discretize(mm,corner,intervals=intervals)
    n=K.shape[0]
    B,wall,film=section(corner,components=True)
    constants,stress,U,G,restore=section(corner,seats=True)
    inv=np.linalg.inv(wall+film)
    intact=length.copy()
    strips=list(partition(intervals,void,patch))
    # Keep split segments of each missing station separate for both
    # unilateral pressure coordinates.
    bare=[(i,w,j) for i,w,j,lost,_ in strips if lost]
    count=2*len(bare)
    # Each strip has a 3-vector of generalized resultants per metre.
    # Columns distribute one clamp pull or one bare edge compression.
    rows=6+count+CHANNELS
    movement=np.zeros((len(length),3,rows))
    local=np.zeros((rows,rows))
    local[:4,:4]=support_flex(1)
    local[4:6,4:6]=G*sum(weight**2/length)+np.ones((2,2))/1e8
    offset=np.r_[np.full(4,P['cold_gap']),0.,0.,np.full(count,R['film']),np.zeros(CHANNELS)]
    col=6
    patches=np.zeros(BOLTS)
    for i,w,j,lost,_ in strips:
        if j<0 and not lost: continue
        assert weight[i]==0
        Q=np.zeros((3,rows))
        if j>=0:
            patches[j]+=w
            start=rows-CHANNELS+3*j
            Q[:,start:start+3]=LEGS/patch
        if lost:
            intact[i]-=w
            Q[:,col:col+2]=np.array([[0,0],[-1,-1],[WIDTH/2,-WIDTH/2]])/w
            col+=2
        # A bonded land responds through its two curved arms AND film.
        # With a hole in the bond the unloaded lip follows rigid extrapolation.
        M=np.eye(3) if lost else np.eye(3)-wall@inv
        movement[i]+=w*M.T@Q
        local+=w*Q.T@(M@wall)@Q
    assert np.allclose(patches,patch,rtol=0,atol=1e-12) and col==rows-CHANNELS
    assert abs(sum(length-intact)-(R['defect_length'] if void else 0))<1e-11
    intact[abs(intact)<1e-12]=0
    assert min(intact)>=0
    projection=csr_matrix((movement.transpose(2,0,1)@B).reshape(rows,-1))@D
    seats=csr_matrix(np.kron(weight,U))@D
    L=vstack((pads,seats,projection[6:]),format='csr')
    k=np.zeros(n)
    k[TIES]=joint(np.zeros(8),J['preload_N'])[1]
    C=diags(k)
    single=K+C+diags(np.r_[annulus(1),np.zeros(n-3)])
    A=bmat([[single,C],[C,single]],format='csc')+D.T@kron(diags(intact),constants,format='csr')@D
    factor=splu(A.tocsc(),permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0,options={'SymmetricMode':True})
    # Condense onto contact variables in small batches to bound peak RAM.
    H=local.copy()
    for a in range(0,rows,4):
        H[:,a:a+4]+=L@factor.solve(L[a:a+4].T.toarray())
    # A clamp above a void is a linear combination of its bare edge
    # coordinates until the flex of the two projecting arms is included.
    assert abs(H-H.T).max()<1e-12 and np.linalg.eigvalsh(H).min()>-1e-16
    for sign in (1,-1):
        for name,run in TRIALS.items():
            if patch!=PITCH:
                if not run: continue
                name='narrow_'+name
            fraction=run[-1] if run else .55
            rhs=np.zeros((2,n))
            for vec,scale in zip(rhs,[2*fraction,2-2*fraction]):
                vec[:9].reshape(3,3)[:,1:]=scale*reactions(sign,centroid)[1]/S['reaction_bias']
            rhs=rhs.ravel()
            initial=offset.copy()
            size=rows if run else rows-CHANNELS
            flex=H[:size,:size].copy()
            hardware=None
            if run:
                hardware=clamps(*run[:2],patch)
                kb,km,preload,arm=hardware
                flex[-CHANNELS:,-CHANNELS:]+=np.kron(np.eye(BOLTS),arm)
                # Thread draw and differential expansion at the screw.
                # Positive clearance at both face strips delays contact.
                initial[-CHANNELS:]=np.tile([-preload*(1/kb+1/km),run[2],run[2]],BOLTS)
            assert np.linalg.eigvalsh(flex).min()>0
            free=L@factor.solve(rhs)-initial
            reaction,motion,steps=solve_contact(flex,free[:size])
            p=np.zeros(rows)
            p[:size]=reaction
            u=factor.solve(rhs-L.T@p)
            q=u.reshape(2,n)
            residual=max(abs(A@u+L.T@p-rhs))
            assert residual<1e-4
            mismatch=max(abs((L@u-local@p-initial)[:size]-motion-
                         (flex-H[:size,:size])@reaction))
            assert mismatch<1e-10
            pull,_,ties,post=joint(q[:,TIES].sum(0),.7*J['preload_N'])
            assert min(post)>0 and min(ties)>0
            # Reconstruct the film load separately from the external row
            # force. A partially cut station has two independent sub-strips.
            film_load=(D@u).reshape(-1,4)@stress.T+np.outer(weight/length,restore@p[4:6])
            # Recover individual bonded sub-strips. A pitch boundary can
            # straddle a node so averaging at nodes would hide edge peaks.
            kept=[(i,w,j,x) for i,w,j,lost,x in strips if not lost]
            ix,weight_f,site,station=np.array(kept).T
            ix,site=ix.astype(int),site.astype(int)
            channels=p[-CHANNELS:].reshape(-1,3)
            lines=channels@LEGS.T/patch
            ext=np.where((site<0)[:,None],0,lines[site])
            film_load=film_load[ix]-ext@wall.T@inv.T
            # Integrate the relative root rotation over each pitch or
            # head-width patch, including any traction-free sub-strips.
            on=site>=0
            tilt=np.bincount(site[on],weights=weight_f[on]*(film_load[on]@film[2]),
                             minlength=BOLTS)/patch
            # Independently reconstruct the physical slit at both bare
            # edges from the two plate states and all local point forces.
            bare_error=0.
            if bare:
                lip=(D@u).reshape(-1,4)@B.T
                edges=np.array([[0,1,-WIDTH/2],[0,1,WIDTH/2]])
                for a,(i,w,j) in enumerate(bare):
                    pair=slice(6+2*a,8+2*a)
                    line=lines[j] if j>=0 else np.zeros(3)
                    net=line-edges.T@p[pair]/w
                    jump=lip[i]-wall@net
                    if j>=0: tilt[j]+=jump[2]*w/patch
                    gap=R['film']+edges@jump
                    bare_error=max(bare_error,max(abs(gap+motion[pair])))
                assert bare_error<1e-10
            normal=film_load[:,1]/WIDTH
            peel=normal+6*abs(film_load[:,2])/WIDTH**2
            seam=weight_f@film_load[:,1]+sum(channels@SENSE)-sum(p[6:6+count])
            balance=q[:,0]*annulus(1)[0]+p[:4].reshape(2,2).sum(1)+sum(pull)+seam
            assert max(abs(balance))<1e-3
            # Incremental work including gaps, local deformation and fastener
            # motion on the converged branch, not thermal strain energy.
            error=abs(rhs@u-u@(A@u)-p@(local@p+initial)-
                      reaction@((flex-H[:size,:size])@reaction))
            assert error<1e-6
            axis,direction=np.array(intervals)[ix,:2].T
            band=(axis==1)&(abs(station)<.060)
            worst=peel.argmax()
            def rnd(x): return round(float(x),6)
            data=dict(fraction=fraction,steps=steps,residual=float(residual),balance=float(max(abs(balance))),
                work_error_J=float(error),recovery_m=float(mismatch),edge_error_m=float(bare_error),
                pad_N=p[:4].round(4).tolist(),shoe_N=p[4:6].round(4).tolist(),
                peak_mm=(abs(q[:,::3]).max(1)*1000).round(5).tolist(),
                tilt_mrad=(np.linalg.norm(q[:,:9].reshape(2,3,3)[:,:,1:],axis=2)*1000).round(5).tolist(),
                local_peel_MPa=rnd(max(peel[band])/1e6),
                peak_peel_MPa=rnd(peel[worst]/1e6),
                peak_edge=('X' if axis[worst]==0 else 'Z')+('+' if direction[worst]>0 else '-'),
                peak_station_mm=rnd(1000*station[worst]),
                peak_shear_MPa=rnd(max(abs(film_load[:,0]))/WIDTH/1e6),
                tie_min_N=rnd(min(post)),bare_N=rnd(sum(p[6:6+count])),
                bare_gap_um=None if not count else sorted([rnd(-f(motion[6:6+count])*1e6) for f in (min,max)]))
            if hardware:
                tension=channels[:,0]
                # Integrated curvature of both rail halves up to the
                # screw line under the three independently signed loads.
                reach=np.minimum(ARM,LEVER)
                EI=E*(patch-2*F['bore'])*DEP**3/12
                tilt-=2*channels@(SENSE*reach*(ARM-reach/2))/EI
                data['seat_tilt_mrad']=(1000*tilt).round(6).tolist()
                data['seats']=bearing_peaks(lands,channels,tilt)
                data.update(preload_N=rnd(preload),tension_N=tension.round(3).tolist(),
                    compression_N=channels[:,1:].sum(1).round(3).tolist(),
                    face_N=channels[:,1:].round(3).tolist(),pull_N=(channels@SENSE).round(3).tolist(),
                    prying_Nm=((channels[:,1]-channels[:,2])*.00475).round(5).tolist(),
                    demand_MPa={k:rnd(max(tension)/v) for k,v in limits()['area_mm2'].items()},
                    margin_N=rnd(min(limits()['limit_N'].values())-max(tension)))
            yield f'{mm}_{"void" if void else "full"}_{name}_{sign:+}',data


def study(stage=False):
    directory=ROOT/('builds/transfer' if stage else 'tests/validation')
    corner=load(directory/('checked.json' if stage else 'transfer.json'))['case']['tangent_inset_mm']/1000
    centroid=load(directory/'support.json')['cases']['fine']['summary']['centroid_mm']/1000
    service=WORK/'service.json' if stage else ROOT/'tests/validation/flange_service.json'
    lands=load(service)['lands']
    cases={}
    for mm in (5,3,2):
        for void in (False,True):
            for patch in (PITCH,2*F['head']):
                for key,data in study_grid(mm,corner,centroid,void,patch,lands):
                    cases[key]=data
                    print(key,data['local_peel_MPa'],data['peak_peel_MPa'],data['bare_N'],
                          min(data.get('compression_N',[0])),flush=True)
    return dict(cases=cases,service_sha256=sha(service),hardware=limits(),bound_N=round(BOUND*F['preload_N'],3),inputs={path:sha(path) for path in PATHS},corner=corner,centroid=centroid)


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    data=study('--stage' in sys.argv)
    if '--stage' in sys.argv:
        (WORK/'flange_load.json').write_text(json.dumps(data,indent=2)+'\n')
    else:
        compare_replay(load('tests/validation/flange_load.json'),data)
