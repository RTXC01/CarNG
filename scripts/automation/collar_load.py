"""Two continuous rail pairs on the saddle plates. Internal SI, unilateral contact."""
import sys,json
from flange_load import (section,discretize,support_flex,annulus,reactions,joint,TIES,
                         P,R,S,E,J,load,sha,WIDTH,LEVER,partition,solve_contact)
from flange_layout import ROOT,F,DEP,PITCH,STATIONS,X,np,HEIGHT,WIDTH as SPAN

WORK=ROOT/'builds/collar'
C=load('engineering/powertrain/collar.json')
G=E/(2*(1+J['nu']))
GRIP=2*DEP
KB=J['steel_Pa']*F['stress_area']/GRIP
ARM=np.array([[0.,0.],[1,0],[LEVER,1]])
EDGES=np.array([[0,1,-WIDTH/2],[0,1,WIDTH/2]])
OFF=.00475
# Delta K, installation multiplier, initial split gap (m), fore share.
TRIALS=dict(nominal=(0,1,0,.55),hot=(100,1.15,0,.55),cold=(-50,.85,0,.55),
            proud=(100,1.15,-20e-6,.55),recess=(-50,.85,20e-6,.55),
            balanced=(0,1,0,.50),aft=(0,1,0,.45),relaxed=(-50,.50,0,.55))


def rail(n,scale):
    """Free Timoshenko beam along X, with twist about X. Relative DOFs."""
    dx=SPAN/(n-1)
    inertia=HEIGHT*DEP**3/12
    torsion=HEIGHT*DEP**3*(1/3-.21*DEP/HEIGHT*(1-(DEP/HEIGHT)**4/12))
    phi=12*E*inertia/(G*5/6*HEIGHT*DEP*dx**2)
    a,b,c,d=12,6*dx,(4+phi)*dx**2,(2-phi)*dx**2
    elem=E*inertia/(dx**3*(1+phi))*np.array([[a,b,-a,b],[b,c,-b,d],[-a,-b,a,-b],[b,d,-b,c]])
    k=np.zeros((3*n,3*n))
    for j in range(n-1):
        ids=j*3+np.array([0,2,3,5])
        k[np.ix_(ids,ids)]+=elem
        ids=j*3+np.array([1,4])
        k[np.ix_(ids,ids)]+=G*torsion/dx*np.array([[1,-1],[-1,1]])
    return k*scale/2


def arm_flex():
    """Two projecting arms per metre of X. Smeared section loss from drilling."""
    l=LEVER
    pair=2*np.array([[l**3/3,l*l/2],[l*l/2,l]])/(E*DEP**3/12)
    pair[0,0]+=2*l/(G*DEP*5/6)
    return pair/(1-2*F['bore']/PITCH)


def pixels(land):
    import base64,zlib
    raw=zlib.decompress(base64.b64decode(land['pixels']))
    mask=np.unpackbits(np.frombuffer(raw,dtype=np.uint8)).reshape(640,640)
    assert mask.sum()==land['both']
    return mask


def lands_at(land,bands,grid,center,*,patches=None):
    """Partition occupied X columns, then occupied radial rows on each half.
    Average the two beam shape functions and the radial lever at every pixel.
    """
    mask=pixels(land)
    count=int(np.sqrt(bands))
    assert count**2==bands and count%2==0
    z,x=np.nonzero(mask)
    col=np.array_split(np.flatnonzero(mask.any(0)),count)
    dx=grid[1]-grid[0]
    areas=[]
    offsets=[]
    shape=[]
    for group in col:
        use=(x>=group[0])&(x<=group[-1])
        u,v=x[use],z[use]
        for half in (v<320,v>=320):
            for rows in np.array_split(np.unique(v[half]),count//2):
                active=(v>=rows[0])&(v<=rows[-1])
                a,b=(np.stack([u[active],v[active]])-319.5)*25e-6
                if patches is not None: patches.append((a,b))
                left=np.searchsorted(grid,a+center)-1
                t=(a+center-grid[left])/dx
                pair=np.zeros((len(grid),2))
                for j,w in ((left,1-t),(left+1,t)):
                    pair[:,0]+=np.bincount(j,w,minlength=len(grid))/len(a)
                    pair[:,1]+=np.bincount(j,w*b,minlength=len(grid))/len(a)
                assert abs(pair[:,0]@grid-center-a.mean())<1e-12
                assert abs(pair[:,1].sum()-b.mean())<1e-12
                areas.append(len(a)*25e-6**2)
                offsets.append([a.mean(),b.mean()])
                shape.append(pair.ravel())
    assert abs(sum(areas)-land['both']*25e-6**2)<1e-14
    return np.array(areas),np.array(offsets),np.array(shape)


def bearing(area,radius,diameter):
    """Each bolt carries the sum and first moment of its seat strip forces."""
    bending=J['steel_Pa']*np.pi*diameter**4/64
    return 1/KB+GRIP/bending*(radius@radius.T)+np.diag(DEP/(E*area))


def assemble(mm,corner,void,sub,scale,*,return_sections=None):
    from scipy.sparse import (block_diag,bmat,diags,kron,vstack,csr_matrix,hstack,eye)
    from scipy.sparse.linalg import splu
    intervals=[]
    K,pads,D,length,weight=discretize(mm,corner,intervals=intervals)
    n=K.shape[0]
    B,W,film=section(corner,components=True)
    constants,stress,U,shoe,restore=section(corner,seats=True)
    inv=np.linalg.inv(W+film)
    intact=length.copy()
    nodes=5*sub+1
    assert sub%2==0
    size=6*nodes
    strips=list(partition(intervals,void))
    # A strip can straddle a rail element. Split at every beam node.
    grid=np.linspace(-SPAN/2,SPAN/2,nodes)
    bridge=[]
    for i,w,j,lost,x in strips:
        if j<0: continue
        assert weight[i]==0
        a,b=x-w/2,x+w/2
        ends=np.r_[a,grid[(grid>a+1e-12)&(grid<b-1e-12)],b]
        if lost: intact[i]-=w
        for lo,hi in zip(ends,ends[1:]):
            # Two Gauss points integrate the square of linear relative motion.
            for s in (-1,1):
                mid=(lo+hi)/2+s*(hi-lo)/(2*np.sqrt(3))
                bridge.append((i,(hi-lo)/2,j,lost,mid))
    ids,width,sites,lost,mid=np.array(bridge).T
    ids,sites,lost=ids.astype(int),sites.astype(int),lost.astype(bool)
    assert abs(width.sum()-2*SPAN)<1e-12
    assert abs(width[lost].sum()-void*R['defect_length'])<1e-12
    intact[abs(intact)<1e-12]=0
    assert min(intact)>=0
    k=np.zeros(n)
    k[TIES]=joint(np.zeros(8),J['preload_N'])[1]
    ties=diags(k)
    single=K+ties+diags(np.r_[annulus(1),np.zeros(n-3)])
    plate=bmat([[single,ties],[ties,single]],format='csr')+D.T@kron(diags(intact),constants,format='csr')@D
    # Optional variable-width sections outside the two idler rails.
    varying=None
    if return_sections:
        varying=return_sections(corner,intervals)
        changed,stiffness,_,_,_,_,_=varying
        assert not np.intersect1d(changed,ids).size
        rows=D[(4*changed[:,None]+np.arange(4)).ravel()]
        correction=block_diag(list((stiffness-constants)*length[changed,None,None]),format='csr')
        plate=plate+rows.T@correction@rows
    beam=rail(nodes,scale)
    base=block_diag((plate,beam,beam),format='csr')
    def pad(m): return hstack((m,csr_matrix((m.shape[0],size))),format='csr')
    ends=pad(D[(ids[:,None]*4+np.arange(4)).ravel()])
    left=np.searchsorted(grid,mid)-1
    fraction=(mid-grid[left])/(grid[1]-grid[0])
    shape=np.stack([1-fraction,fraction],axis=1)
    cols=2*n+3*(left+(sites//5)*nodes)
    pos=(cols[:,None,None]+np.array([[0,3],[1,4]])).ravel()
    interp=csr_matrix((np.repeat(shape,2,axis=0).ravel(),(np.arange(len(pos))//2,pos)),
                      shape=(2*len(mid),base.shape[0]))
    # q is the signed transmitted force and moment per metre at the beam axis.
    # Condense the wall, film and transverse arms into a two-port spring.
    M=np.where(lost[:,None,None],np.eye(3),np.eye(3)-W@inv)
    flex=M@W
    root=np.linalg.inv(arm_flex()+ARM.T@flex@ARM)
    def blocks(a): return block_diag([csr_matrix(a[0]),*a[1:]],format='csr')
    delta=blocks(ARM.T@M@B)@ends-interp
    A=(base+delta.T@blocks(width[:,None,None]*root)@delta).tocsc()
    bare=-(blocks(EDGES@M[lost]@B)@ends[np.repeat(lost,4)]-
           blocks(EDGES@flex[lost]@ARM@root[lost])@delta[np.repeat(lost,2)]) if void else csr_matrix((0,A.shape[0]))
    bare_flex=EDGES@(flex-flex@ARM@root@ARM.T@flex)@EDGES.T
    seats=pad(csr_matrix(np.kron(weight,U))@D)
    vert=shoe*sum(weight**2/length)+np.ones((2,2))/1e8
    if varying:
        _,_,_,seat_map,flexibility,_,_=varying
        maps=seat_map-U
        coeff=weight[changed]**2/length[changed]
        seats+=pad(csr_matrix(np.hstack(list(maps*weight[changed,None,None])))@rows)
        vert+=np.einsum('i,ijk->jk',coeff,flexibility-shoe)
    # Condense only unique coordinates. Contact bands share beam DOFs.
    Rb=eye(size,format='csr')[np.arange(size)%3!=2]
    L=vstack((pad(pads),seats,bare,hstack((csr_matrix((4*nodes,2*n)),Rb))),format='csr')
    local=block_diag([support_flex(1),vert,*list(bare_flex[lost]/width[lost,None,None]),
                      csr_matrix((4*nodes,4*nodes))]).toarray()
    lu=splu(A,permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0,options={'SymmetricMode':True})
    H=local.copy()
    for a in range(0,len(H),4):
        H[:,a:a+4]+=L@lu.solve(L[a:a+4].T.toarray())
    assert abs(H-H.T).max()<1e-10
    return dict(A=A,L=L,H=H,local=local,lu=lu,n=n,nodes=nodes,sub=sub,ids=ids,sites=sites,
                lost=lost,width=width,mid=mid,delta=delta,root=root,W=W,inv=inv,B=B,
                D=D,stress=stress,restore=restore,length=length,weight=weight,intact=intact,
                intervals=intervals,void=void,scale=scale,varying=varying)



def contacts(a,lands,bands,diameter):
    """Face springs along the rails and coupled bearing patches under each bolt."""
    from scipy.linalg import block_diag
    nodes=a['nodes']
    start=len(a['H'])-4*nodes
    assert start==6+2*sum(a['lost'])
    face=np.kron(np.eye(2*nodes),[[-1.,OFF],[-1.,-OFF]])
    grid=np.linspace(-SPAN/2,SPAN/2,nodes)
    # Half of the grip compresses at the split, half under the two seats.
    # Gross rectangular rail with the bore loss homogenized by pitch.
    area=PITCH*HEIGHT-np.pi*F['bore']**2
    dx=SPAN/(nodes-1)
    tributary=np.full(nodes,dx)
    tributary[[0,-1]]/=2
    face_area=np.tile(np.repeat(tributary,2)*area/(2*PITCH),2)
    assert abs(face_area.sum()-10*area)<1e-12
    seat=np.zeros((10*bands,4*nodes))
    areas,radii,parts=[],[],[]
    for i in range(10):
        ar,r,shape=lands_at(lands[i],bands,grid,STATIONS[i%5]-X)
        areas.append(ar)
        radii.append(r)
        parts.append(bearing(ar,r,diameter))
        block=slice((i//5)*2*nodes,(i//5+1)*2*nodes)
        seat[i*bands:(i+1)*bands,block]=shape
    T=block_diag(np.eye(start),np.vstack([face,seat]))
    Cadd=block_diag(np.zeros((start,start)),np.diag(DEP/(E*face_area)),*parts)
    H=T@a['H']@T.T+Cadd
    np.linalg.cholesky(H)
    return T,Cadd,H,np.array(areas),np.array(radii),area,face_area,start


def run(a,contact,centroid,sign,trial,*,inputs=None):
    T,Cadd,H,areas,radii,area,face_area,start=contact
    temp,scatter,fit,fraction=TRIALS[trial] if inputs is None else inputs
    n=a['n']
    rhs=np.zeros(a['A'].shape[0])
    for i,share in enumerate((fraction,1-fraction)):
        rhs[i*n:i*n+9].reshape(3,3)[:,1:]=2*share*reactions(sign,centroid)[1]/S['reaction_bias']
    growth=GRIP*(F['cte_alloy']-F['cte_steel'])*temp
    draw=C['trial_draw_N']*scatter*(1/KB+DEP/E*(1/areas.sum(1)+1/area))+growth
    offset=np.r_[np.full(4,P['cold_gap']),0.,0.,np.full(start-6,R['film']),
                 np.full(len(face_area),fit),-np.repeat(draw,areas.shape[1])]
    free=T@(a['L']@a['lu'].solve(rhs))-offset
    p,motion,steps=solve_contact(H,free)
    reduced=T.T@p
    u=a['lu'].solve(rhs-a['L'].T@reduced)
    residual=max(abs(a['A']@u+a['L'].T@reduced-rhs))
    recovery=max(abs(T@(a['L']@u-a['local']@reduced)-offset-Cadd@p-motion))
    work=abs(rhs@u-u@(a['A']@u)-p@(offset+Cadd@p)-reduced@(a['local']@reduced))
    assert residual<1e-4 and recovery<1e-10 and work<1e-6
    q=u[:2*n].reshape(2,n)
    pull,_,ties,post=joint(q[:,TIES].sum(0),.7*J['preload_N'])
    assert min(ties)>0 and min(post)>0
    # Independent strip recovery, including both unilateral edges of the dry gap.
    ids,lost,w=a['ids'],a['lost'],a['width']
    bare=p[6:start].reshape(-1,2)
    diff=(a['delta']@u).reshape(-1,2)
    load_bare=bare@EDGES/w[lost,None]
    diff[lost]+=load_bare@a['W'].T@ARM
    root=np.einsum('ijk,ik->ij',a['root'],diff)
    line=root@ARM.T
    line[lost]-=load_bare
    state=(a['D']@q.ravel()).reshape(-1,4)
    gap=(state[ids[lost]]@a['B'].T-line[lost]@a['W'].T)@EDGES.T+R['film']
    assert np.max(abs(gap.ravel()+motion[6:start]),initial=0.)<1e-10
    film=state@a['stress'].T+np.outer(a['weight']/a['length'],a['restore']@p[4:6])
    widths=np.full(len(film),WIDTH)
    if a['varying']:
        changed,_,response,_,_,seat_force,land=a['varying']
        film[changed]=np.einsum('ijk,ik->ij',response,state[changed])
        film[changed]+=(seat_force@p[4:6])*(a['weight'][changed]/a['length'][changed])[:,None]
        widths[changed]=land
    untouched=a['length']-np.bincount(ids,weights=w,minlength=len(film))
    assert min(untouched)>-1e-11
    keep=untouched>1e-12
    stress=np.vstack([film[keep],film[ids[~lost]]-line[~lost]@a['W'].T@a['inv'].T])
    weights=np.r_[untouched[keep],w[~lost]]
    assert abs(sum(weights)-sum(a['intact']))<1e-10
    axis,side,lo,hi=np.array(a['intervals']).T
    # Assign the outside residual of a cut cell to its outboard portion.
    centers=(lo+hi)/2
    clipped=keep&(untouched<a['length']-1e-12)
    centers[clipped]=np.sign(centers[clipped])*(SPAN/2+untouched[clipped]/2)
    station=np.r_[centers[keep],a['mid'][~lost]]
    axial=np.r_[axis[keep],axis[ids[~lost]]]
    direction=np.r_[side[keep],side[ids[~lost]]]
    width=np.r_[widths[keep],widths[ids[~lost]]]
    peel=(stress[:,1]/width+6*abs(stress[:,2])/width**2)/1e6
    peak=peel.argmax()
    local=(axial==1)&(abs(station)<.060)
    pressure=p[start:start+len(face_area)]
    seats=p[start+len(face_area):].reshape(areas.shape)
    tension=seats.sum(1)
    moment=(seats[:,:,None]*radii).sum(1)
    # Free rail ends require zero net axial force and twist in each row.
    balance=[]
    for i in (0,1):
        mask=(a['sites']//5==i)
        face=pressure.reshape(2,-1,2)[i]
        which=slice(i*5,i*5+5)
        balance.append([w[mask]@root[mask,0]-sum(tension[which])+face.sum(),
                        w[mask]@root[mask,1]-sum(moment[which,1])+face.sum(0)@[-OFF,OFF]])
    assert np.max(abs(np.array(balance)))<1e-4,balance
    seam=weights@stress[:,1]+sum(tension)-sum(pressure)-bare.sum()
    error=max(abs(q[:,0]*annulus(1)[0]+p[:4].reshape(2,2).sum(1)+sum(pull)+seam))
    assert error<1e-3,error
    # Bending demand at the trial thread core, with axial stress on tensile area.
    diameter=C['core_diameter']
    demand=(tension/F['stress_area']+32*np.linalg.norm(moment,axis=1)/(np.pi*diameter**3))/1e6
    def vec(x): return np.round(x,5).tolist()
    def rnd(x): return round(float(x),6)
    extra={}
    if a['varying']:
        lower=(axial==1)&(direction<0)&(station<-.08)
        k=np.flatnonzero(lower)[peel[lower].argmax()]
        extra=dict(output_MPa=rnd(peel[k]),output_x_mm=rnd(1000*(station[k]+X)),
                   seat_lift_mm=vec(-1000*motion[4:6]))
    return dict(**extra,steps=steps,residual_N=round(float(residual),7),balance_N=round(float(error),7),
        work_nJ=round(float(work)*1e9,2),recovery_pm=round(float(recovery)*1e12,3),
        tilt_mrad=vec(np.linalg.norm(q[:,:9].reshape(2,3,3)[:,:,1:],axis=2)*1000),
        peak_peel_MPa=rnd(peel[peak]),local_MPa=rnd(max(peel[local])),
        edge=('X' if axial[peak]==0 else 'Z')+('+' if direction[peak]>0 else '-'),
        station_mm=rnd(1000*station[peak]),shoe_N=vec(p[4:6]),pad_N=vec(p[:4]),
        max_gap_um=rnd(gap.max()*1e6) if gap.size else None,bare_N=rnd(bare.sum()),
        force_N=vec(tension),moment_Nm=vec(moment),combined_MPa=vec(demand),
        pressure_MPa=vec((seats/areas).max(1)/1e6),loaded_fraction=vec((areas*(seats>1e-6)).sum(1)/areas.sum(1)),
        face_peak_MPa=rnd(max(pressure/face_area)/1e6),
        compression_N=vec(pressure.reshape(2,-1,2).sum(1)),
        open_faces=int(sum(pressure<=1e-6)),face_N=vec(pressure.reshape(2,-1,2)))


GRIDS={5:(4,16),3:(8,36),2:(12,64)}
SCALES={'net':.65,'weak':.25,'gross':1.}
INPUTS=['engineering/powertrain/collar.json','engineering/powertrain/flange.json',
        'scripts/automation/collar_load.py','tests/validation/flange_load.json',
        'tests/validation/flange_service.json']


def study(stage=False):
    base=load('tests/validation/flange_load.json')
    service=WORK/'service.json' if stage else ROOT/'tests/validation/collar_service.json'
    seats=WORK/'seats.json' if stage else ROOT/'tests/validation/collar_seats.json'
    maps=load(seats)
    new,old=maps['collar']['seats'],maps['small']['seats']
    cases={}
    for mm,(sub,bands) in GRIDS.items():
        for void in (False,True):
            for name,scale in SCALES.items():
                if name!='net' and mm!=2: continue
                a=assemble(mm,base['corner'],void,sub,scale)
                for variant,lands,diameter in [('collar',new,C['core_diameter']),
                                               ('small',old,C['core_diameter']),
                                               ('shank',new,2*F['shank']),('refine',new,C['core_diameter'])]:
                    if variant in ('shank','refine') and (name!='net' or mm!=2): continue
                    contact=contacts(a,lands,100 if variant=='refine' else bands,diameter)
                    for trial in TRIALS:
                        if variant=='refine' and trial not in ('nominal','proud','recess'): continue
                        for sign in (-1,1):
                            key=f'{mm}_{"void" if void else "full"}_{name}_{variant}_{trial}_{sign:+}'
                            cases[key]=run(a,contact,base['centroid'],sign,trial)
                print(mm,void,name,len(cases),flush=True)
                del a
    return dict(cases=cases,inputs={k:sha(k) for k in INPUTS},service=sha(service),seats=sha(seats))


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    if '--stage' in sys.argv:
        (WORK/'load.json').write_text(json.dumps(study(True),indent=2,allow_nan=False)+'\n')
    else:
        assert study()==load('tests/validation/collar_load.json')

