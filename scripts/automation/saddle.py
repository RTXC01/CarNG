"""Paired plate screen with compliant curved returns and unilateral fork toes."""
import sys,json
from bond import (ROOT,E,T,J,S,R,CENTER,DEPTH,TIES,annulus,plate,reactions,joint,np,load,sha)
from saddle_layout import P,ARMS,X,Z,BASE,LOW,PAD,WIDTH,CONTACT

WORK=ROOT/'builds/saddle'
REPORT=ROOT/'tests/validation/saddle_load.json'
# Fore fraction, cold gap multiplier, mount stiffness multiplier, film shear, membrane length.
TRIALS={'free':(.55,1,0,True,.1),'fork':(.55,1,1,True,.1),
        'balanced':(.5,1,1,True,.1),'balanced_free':(.5,1,0,True,.1),'aft':(.45,1,1,True,.1),
        'lifted':(.55,1,1,True,.1),'lifted_free':(.55,1,0,True,.1),
        'soft':(.55,1,.1,True,.1),'tight':(.55,.25,1,True,.1),
        'loose':(.55,3,1,True,.1),'slip':(.55,1,1,False,.1),
        'restrained':(.55,1,1,True,.01),'flexible':(.55,1,1,True,1.)}
for prefix in ('below','above'):
    TRIALS[prefix]=TRIALS['fork']
    TRIALS[prefix+'_free']=TRIALS['free']
for label,fraction in [('share_low',.5015),('share_high',.5025)]:
    TRIALS[label]=(fraction,1,1,True,.1)
    TRIALS[label+'_free']=(fraction,1,0,True,.1)
TRIALS['soft_seat']=TRIALS['stiff_seat']=TRIALS['fork']


def section(corner,shear=True,span=.1,steps=128,*,seats=False,components=False):
    """Unit-width end flexibility. Frame axes radial, aft and CCW rotation.
    Transfer end resultants to the film mid-plane before adding flexibilities.
    """
    r=corner-T/2
    d=DEPTH-T/2
    h=R['film']
    b=T-2*R['bevel']
    assert 0<r<d-h/2
    interval=np.pi/(2*steps)
    a=(np.arange(steps)+.5)*interval
    radial=r*np.sin(a)
    y=d-r*(1-np.cos(a))
    straight=d-r-h/2
    # Two-point integration in the straight terminal leg is exact.
    radial=np.r_[radial,r,r]
    y=np.r_[y,h/2+straight*(1+np.array([-1,1])/np.sqrt(3))/2]
    dl=np.r_[np.full(steps,r*interval),straight/2,straight/2]
    a=np.r_[a,np.pi/2,np.pi/2]
    one=np.ones_like(a)
    film=np.diag([h*2*(1+.35)/b,h/b,12*h/b**3])/R['modulus_Pa']
    halves=[]
    for sign in (-1,1):
        flex=np.zeros((3,3))
        axial=np.array([np.cos(a),-sign*np.sin(a),0*one])
        transverse=np.array([sign*np.sin(a),np.cos(a),0*one])
        bend=np.array([sign*y,r-radial,one])
        for basis,compliance in ((axial,1/(E*T)),(transverse,2*(1+J['nu'])/(E*T*5/6)),
                                 (bend,12/(E*T**3))):
            flex+=compliance*(basis*dl)@basis.T
        flex[0,0]+=span/(E*T)
        halves.append(flex)
    flex=film+sum(halves)
    # Aft minus fore, w and radial gradient are positive outwards on each plate.
    B=np.array([[0,-d,0,d],[1,r,1,r],[0,1,0,1]])
    if components:
        assert shear and not seats
        return B,sum(halves),film
    inv=np.linalg.inv(flex)
    if not shear:
        inv[:]=0
        inv[1:,1:]=np.linalg.inv(flex[1:,1:])
    result=B.T@inv@B,inv@B
    if not seats: return result
    # Virtual unit radial loads at the measured fore and aft seat centers
    # transferred to the split. Rigid 5 mm offsets approximate the short lips.
    C0,C1=halves
    m0,m1=np.array([[1.,0,.005],[1.,0,-.005]])
    L=np.column_stack([C0@m0,-C1@m1])
    G=np.diag([m0@C0@m0,m1@C1@m1])-L.T@inv@L
    U=np.array([[0,d-.005,0,0],[0,0,0,d-.005]])+L.T@inv@B
    return *result,U,G,inv@L


def support_flex(factor):
    # Uniform L-shaped cantilever idealization per arm. Virtual work from a
    # unit axial pad force, with axial, bending and Timoshenko shear terms.
    h=PAD-(LOW+BASE)/2
    b=P['toe_depth']
    t=P['arm_depth']
    length=CONTACT+b/2-P['bridge_span_y']/2
    arm=(4*h**3/(WIDTH*b**3)+h*2*(1+J['nu'])/(WIDTH*b*5/6)
         +length/(WIDTH*t)+12*length*h*h/(WIDTH*t**3))/E
    mount=(1/P['mount_stiffness']+(PAD-Z)**2/P['pitch_stiffness'])/factor
    signs=np.repeat([-1,1],2)
    return np.eye(4)*arm+mount*np.outer(signs,signs)


def contact(flex,over):
    """Complementary pressure and remaining gap at the selected patches."""
    for bits in range(1<<len(over)):
        active=(bits & (1<<np.arange(len(over))))!=0
        p=np.zeros(len(over))
        p[active]=np.linalg.solve(flex[np.ix_(active,active)],over[active])
        gap=flex@p-over
        if min(p)>=0 and min(gap)>-1e-11 and max(abs(gap*p))<1e-8:
            return p,np.maximum(gap,0)
    raise ArithmeticError('No feasible contact set')


def discretize(mm,corner,*,intervals=None):
    from scipy.sparse import block_diag,coo_matrix
    pads=[]
    def capture(pts,grid,tr):
        xs,zs=pts[grid[0],0],pts[grid[:,0],1]
        for x in ARMS:
            # Average bilinear interpolation over the gauged 12 by 6 mm land.
            terms=np.zeros(tr.shape[0])
            for dx in np.linspace(-.006,.006,7):
                for dz in np.linspace(-.003,.003,5):
                    a,b=[np.interp(v,axis,np.arange(len(axis))) for v,axis in
                         zip(np.array([x+dx,PAD+dz])-CENTER[::2],(xs,zs))]
                    for i in [int(a),int(a)+1]:
                        for j in [int(b),int(b)+1]:
                            terms[3*grid[j,i]]+=(1-abs(a-i))*(1-abs(b-j))/35
            pads.append(terms@tr)
    K,edge,_,xy=plate(mm*.001,corner,R['outer_flare']['foot_radius'],capture=capture)
    n=K.shape[0]
    # At a corner assign half a segment to each touching edge independently.
    strips=[]
    weights=[]
    for axis in (0,1):
        for end in (min(xy[:,axis]),max(xy[:,axis])):
            ids=np.flatnonzero(xy[:,axis]==end)
            step=np.diff(xy[ids,1-axis])
            assert min(step)>0
            wt=(np.r_[step,0]+np.r_[0,step])/2
            strips.extend((edge[i],axis,np.sign(end),w) for i,w in zip(ids,wt))
            if intervals is not None:
                v=xy[ids,1-axis]
                limits=np.r_[v[0],(v[1:]+v[:-1])/2,v[-1]]
                intervals.extend((axis,np.sign(end),a,b) for a,b in zip(limits,limits[1:]))
            if axis==1 and end<0:
                # Tributary lengths within the 64 mm gauged land.
                xx=xy[ids,0]+CENTER[0]-X
                weights.extend(np.diff(np.clip(np.r_[xx[0],(xx[1:]+xx[:-1])/2,xx[-1]],-.032,.032))/.064)
            else: weights.extend(np.zeros(len(ids)))
    assert abs(sum(weights)-1)<1e-10
    idx,axis,sign,length=np.array(strips).T
    dof=np.stack([idx,idx+axis+1,idx+n,idx+n+axis+1],axis=1).astype(int)
    D=coo_matrix((np.tile(np.stack([sign*0+1,sign],axis=1),(1,2)).ravel(),
                  (np.arange(dof.size),dof.ravel())),shape=(dof.size,2*n)).tocsr()
    pair=coo_matrix(pads)
    return K,block_diag((pair,pair),format='csr'),D,length,np.array(weights)


def solve(system,corner,centroid,shear,span,trials):
    from scipy.sparse import bmat,diags,kron,vstack,csr_matrix
    from scipy.sparse.linalg import splu
    K,pads,D,length,weight=system
    n=K.shape[0]
    constants,stress,U,G,restore=section(corner,shear,span,seats=True)
    seats=csr_matrix(np.kron(weight,U))@D
    pads=vstack((pads,seats),format='csr')
    local=G*sum(weight**2/length)
    k=np.zeros(n)
    k[TIES]=joint(np.zeros(8),J['preload_N'])[1]
    C=diags(k)
    single=K+C+diags(np.r_[annulus(1),np.zeros(n-3)])
    A=bmat([[single,C],[C,single]],format='csc')+D.T@kron(diags(length),constants,format='csr')@D
    factor=splu(A.tocsc(),permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0,options={'SymmetricMode':True})
    influence=factor.solve(pads.T.toarray())
    patch=pads@influence
    assert np.linalg.eigvalsh(patch).min()>0 and abs(patch-patch.T).max()<1e-12
    for name in trials:
        fraction,gap,factor_k,_,_=TRIALS[name]
        lifted=name.startswith('lifted')
        active=np.r_[np.full(4,bool(factor_k)),np.full(2,not lifted)]
        compliance=np.zeros((6,6))
        stiffness={'soft_seat':1e7,'stiff_seat':1e9}.get(name,1e8)
        vertical=local+np.ones((2,2))/stiffness
        compliance[4:,4:]=vertical
        if factor_k: compliance[:4,:4]=support_flex(factor_k)
        initial=np.r_[np.full(4,P['cold_gap']*gap),0.,0.]
        for sign in (1,-1):
            B=np.zeros((2,n))
            moment=reactions(sign,centroid)[1]/S['reaction_bias']
            for row,scale in zip(B,(2*fraction,2-2*fraction)):
                row[:9].reshape(3,3)[:,1:]=scale*moment
            B=B.ravel()
            u=factor.solve(B)
            scale=1.
            if name.startswith(('below','above')):
                # With only zero-gap vertical seats active, every free pad
                # displacement scales linearly until first contact.
                base,_=contact(patch[4:,4:]+vertical,pads[4:]@u)
                onset=P['cold_gap']/max(pads[:4]@(u-influence[:,4:]@base))
                assert 0<onset<1
                scale=onset*(.99 if name.startswith('below') else 1.01)
                u*=scale
                B*=scale
            reaction=np.zeros(6)
            if any(active):
                reaction[active],_=contact((patch+compliance)[np.ix_(active,active)],
                                            (pads@u-initial)[active])
            u-=influence@reaction
            gaps=initial+compliance@reaction-pads@u
            assert np.all(gaps[active]>-1e-10) and np.max(abs(reaction*gaps))<1e-8
            force=reaction[:4]
            remain=np.maximum(gaps[:4],0) if factor_k else None
            residual=max(abs(A@u+pads.T@reaction-B))
            assert residual<1e-4
            q=u.reshape(2,n)
            travel=q[:,TIES].sum(axis=0)
            pull,_,bolt,post=joint(travel,.7*J['preload_N'])
            assert min(bolt)>0 and min(post)>0 and max(abs(pull-k[TIES]*travel))<1e-6
            resultants=(D@u).reshape(-1,4)@stress.T
            resultants+=np.outer(weight/length,restore@reaction[4:])
            # Axial equilibrium of each plate, positive outwards. The same
            # seam normal and post tension act inward on each half.
            root=q[:,0]*annulus(1)[0]
            balance=root+force.reshape(2,2).sum(axis=1)+sum(pull)+length@resultants[:,1]
            assert max(abs(balance))<.001
            work=float(B@u)
            stored=float(u@(A@u))
            stored+=reaction@compliance@reaction+initial@reaction
            assert abs(work-stored)<1e-6
            b=T-2*R['bevel']
            normal=resultants[:,1]/b
            bending=abs(resultants[:,2])*6/b**2
            slope=q[:,:9].reshape(2,3,3)[:,:,1:]
            arm_stress=max(force)*6*(PAD-(BASE+LOW)/2)/(WIDTH*P['toe_depth']**2)
            yield name,sign,dict(pad_N=force.round(4).tolist(),
                scale=round(float(scale),9),fore_fraction=fraction,
                seat_MN_m=None if lifted else stiffness/1e6,
                shoe_N=reaction[4:].round(4).tolist(),
                shoe_gap_um=None if lifted else (np.maximum(gaps[4:],0)*1e6).round(5).tolist(),
                approach_um=(pads[:4]@u*1e6).round(5).tolist(),
                imbalance_N=round(float(max(abs(balance))),9),
                work_error_J=round(float(abs(work-stored)),10),
                gap_um=None if remain is None else (remain*1e6).round(5).tolist(),
                arm_reference_MPa=round(float(arm_stress/1e6),4),
                peak_mm=(abs(q[:,::3]).max(axis=1)*1e3).round(5).tolist(),
                center_um=(q[:,:9:3]*1e6).round(4).tolist(),
                tilt_mrad=(np.linalg.norm(slope,axis=2)*1000).round(5).tolist(),
                peak_shear_MPa=round(float(max(abs(resultants[:,0]))/b/1e6),6),
                peak_peel_MPa=round(float(max(normal+bending)/1e6),6),
                clamp_min_N=round(float(min(post)),3),residual=round(float(residual),9))


def study(stage=False):
    directory=ROOT/('builds/transfer' if stage else 'tests/validation')
    insert=load(directory/('checked.json' if stage else 'transfer.json'))
    corner=insert['case']['tangent_inset_mm']/1000
    centroid=load(directory/'support.json')['cases']['fine']['summary']['centroid_mm']/1000
    cases={}
    for mm in (5,3,2):
        system=discretize(mm,corner)
        for shear,span in dict.fromkeys(v[3:] for v in TRIALS.values()):
            names=[k for k,v in TRIALS.items() if v[3:]==(shear,span)]
            for name,sign,data in solve(system,corner,centroid,shear,span,names):
                key=f'{mm}_{name}_{sign:+}'
                cases[key]=data
                print(key,data['pad_N'],data['peak_mm'],data['peak_peel_MPa'],flush=True)
        del system
    return dict(cases=cases,corner_mm=corner*1e3,centroid_mm=centroid*1e3,
                model=insert['geometry_sha256'],inputs={k:sha(k) for k in (
                'scripts/automation/saddle.py','scripts/automation/saddle_layout.py',
                'scripts/automation/housing.py','engineering/powertrain/saddle.json')})


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    WORK.mkdir(exist_ok=True)
    data=study('--stage' in sys.argv)
    if '--stage' in sys.argv: (WORK/REPORT.name).write_text(json.dumps(data,indent=2)+'\n')
    else: assert data==load(REPORT)
