"""Transverse transfer cover study. Rectangular MITC4 plate with rigid islands.
All quantities in SI until the result is serialized. No in-plane distortion.
"""
import json, sys
from math import pi, sqrt
from joints import J, DEPTH, LAND, CENTER, locations, fit
from transfer import ROOT, AXES, D, S, H, layout, calculate, np
from evidence import sha

STAGE=ROOT/'builds/transfer/housing.json'
REPORT=ROOT/'tests/validation/housing.json'
ROWS=list(layout(S))
E=J['aluminum_Pa']
NU=J['nu']
T=D['wall']


def reactions(direction,centroid):
    # Positive drive and coast here are algebraic senses, not a gear selector.
    a=AXES[0]-AXES[1]
    a=a/np.linalg.norm(a)
    normal=np.array([-a[1],a[0]])
    load=calculate()
    t=direction*normal*load['tangential_N']*S['reaction_bias']/2
    r=a*load['radial_N']*S['reaction_bias']/2
    forces=np.array([r+t,-2*t,t-r])
    assert np.linalg.norm(forces.sum(axis=0))<1e-8
    offsets=AXES-CENTER[::2]
    assert abs((offsets[:,0]@forces[:,1]-offsets[:,1]@forces[:,0]))<1e-8
    stations=np.array([(row['shoulder']+S['outer_station'])/2 for row in ROWS])
    stations[1]=centroid
    assert ROWS[1]['shoulder']<centroid<S['outer_station']
    return forces,forces*(DEPTH-T/2-stations[:,None])


def element(dx,dz):
    """DOFs w, gx, gz. Zero shear for g=grad w. Edge-interpolated shear."""
    x=np.array([-1,1,1,-1])
    z=np.array([-1,-1,1,1])
    bend=E*T**3/(12*(1-NU**2))*np.array([[1,NU,0],[NU,1,0],[0,0,(1-NU)/2]])
    shear=5/6*E*T/(2*(1+NU))
    k=np.zeros((12,12))
    for xi in (-1/sqrt(3),1/sqrt(3)):
        for eta in (-1/sqrt(3),1/sqrt(3)):
            dxn=x*(1+z*eta)/(2*dx)
            dzn=z*(1+x*xi)/(2*dz)
            b=np.zeros((3,12))
            b[0,1::3]=b[2,2::3]=dxn
            b[1,2::3]=b[2,1::3]=dzn
            g=np.zeros((2,12))
            g[0,::3],g[1,::3]=dxn,dzn
            g[0,1::3]=-(1+z*eta)/4
            g[1,2::3]=-(1+x*xi)/4
            k+=(b.T@bend@b+shear*g.T@g)*dx*dz/4
    return k


def springs(j=J):
    """Effective thread reaction at mid engagement. The undriven aft tail
    is in series with the preloaded screw and clamped aluminum in parallel.
    """
    fit(j)
    b=j['boss_radius']
    def compliance(length,r):
        return length/(pi*(b*b-r*r)*E)
    grip=(j['length']+j['recess']-DEPTH)/2
    tapped=j['tapped_depth']
    kb=j['steel_Pa']*j['stress_area']/(DEPTH+grip)
    kp=1/(compliance(LAND,j['clear_radius'])+compliance(grip,j['thread_radius']))
    kt=1/(compliance(tapped-grip,j['thread_radius'])+compliance(LAND-tapped,j['relief_radius']))
    return kb,kp,kt


def joint(delta,preload):
    """Return post-pair net pull, tangent stiffness and internal forces."""
    kb,kp,kt=springs()
    # Active states chosen in terms of extension of the complete stack.
    slack=delta < -preload/kb*(1+(kb+kp)/kt)
    open_=delta > preload/kp*(1+(kb+kp)/kt)
    k=np.where(slack,kp,np.where(open_,kb,kp+kb))
    initial=np.where(slack,-preload,np.where(open_,preload,0.))
    local=(kt*delta-initial)/(kt+k)
    tension=np.maximum(preload+kb*local,0)
    compression=np.maximum(preload-kp*local,0)
    return tension-compression,k*kt/(k+kt),tension,compression


def plate(spacing,corner,outer_radius=None,*,capture=None):
    from scipy.sparse import coo_matrix
    # Boundary at tangent to the master corner. Rounded return is represented
    # separately by its restraint, not included in the flat bending span.
    span=np.array(H['transfer']['size'])[::2]-2*corner
    nx,nz=2*np.ceil(span/(2*spacing)).astype(int)
    dx,dz=span/[nx,nz]
    pts=np.array(np.meshgrid(np.linspace(-span[0]/2,span[0]/2,nx+1),
                             np.linspace(-span[1]/2,span[1]/2,nz+1))).reshape(2,-1).T
    grid=np.arange(len(pts)).reshape(nz+1,nx+1)
    first=grid[:-1,:-1].ravel()
    quads=first[:,None]+[0,1,nx+2,nx+1]
    centers=np.vstack([AXES,locations()])-CENTER[::2]
    radii=[ROWS[0]['boss']-.002,S['idler_flare']['foot_radius'],ROWS[2]['boss']-.002]+[J['boss_radius']]*8
    if outer_radius is not None:
        radii[0]=radii[2]=outer_radius
    index=np.full(len(pts),-1)
    for i,(p,r) in enumerate(zip(centers,radii)):
        selected=np.linalg.norm(pts-p,axis=1)<=r
        assert np.all(index[selected]<0) and selected.sum()>=4
        index[selected]=i
    outside=index<0
    index[outside]=len(centers)+np.arange(outside.sum())
    # Transform every rigid node to the center plane w + dx*gx + dz*gz.
    size=3*(len(centers)+outside.sum())
    rows=np.arange(3*len(pts))
    cols=(3*index[:,None]+np.arange(3)).ravel()
    node=np.flatnonzero(~outside)
    offset=pts[node]-centers[index[node]]
    tr=coo_matrix((np.r_[np.ones(len(rows)),offset.ravel()],
        (np.r_[rows,np.repeat(3*node,2)],np.r_[cols,(3*index[node,None]+[1,2]).ravel()])),
        shape=(len(rows),size)).tocsr()
    # Interior elements of each rigid disk have identically zero strain.
    quads=quads[np.ptp(index[quads],axis=1)>0]
    dof=(quads[:,:,None]*3+np.arange(3)).reshape(-1,12)
    values=np.tile(element(dx,dz).ravel(),len(dof))
    K=coo_matrix((values,(np.repeat(dof,12,axis=1).ravel(),np.tile(dof,(1,12)).ravel())),
                  shape=(len(rows),)*2).tocsr()
    K=(tr.T@K@tr).tocsc()
    edge=np.zeros(len(pts))
    for line,length in [(grid[0],dx),(grid[-1],dx),(grid[:,0],dz),(grid[:,-1],dz)]:
        edge[line]+=length
        edge[line[[0,-1]]]-=length/2
    assert outside[edge>0].all()
    if capture is not None:
        capture(pts,grid,tr)
    return K,3*index[edge>0],E*T*edge[edge>0]/DEPTH,pts[edge>0]


def solve(system,loads,rim,preload,gap=0.):
    # Positive gap is total free separation relative to seated post halves.
    # Negative gap is initial interference, resolved in the same equilibrium.
    assert not gap or rim=='contact'
    from scipy.sparse import diags
    from scipy.sparse.linalg import splu
    K,edge,kr,perimeter=system
    rhs=np.zeros(K.shape[0])
    rhs[:9].reshape(3,3)[:,1:]=loads
    ties=3*np.arange(3,11)
    u=rhs*0
    fixed=np.zeros(len(rhs),bool)
    if rim=='clamp':
        fixed[(edge[:,None]+np.arange(3)).ravel()]=True
    assert rim in ('clamp','contact','free','joined')
    free=~fixed
    for step in range(24):
        pull,k,tension,compression=joint(2*u[ties],preload)
        d=rhs*0
        d[ties]=2*k
        travel=u[edge]+gap/2
        if rim=='joined':
            d[edge]=kr
        if rim=='contact':
            d[edge]=kr*(travel<=0)
        residual=K@u-rhs
        residual[ties]+=pull
        residual[edge]+=d[edge]*travel
        error=float(np.max(abs(residual[free])))
        if error<1e-4: break
        tangent=K+diags(d,format='csc')
        factor=splu(tangent[free][:,free],permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0,
                    options={'SymmetricMode':True})
        u[free]-=factor.solve(residual[free])
        del factor
    else:
        raise ArithmeticError((rim,step,error))
    # External force and first moments from edge reactions and center springs.
    reaction=-d[edge]*travel
    moment=np.zeros(2)
    if rim=='clamp':
        reaction=residual[edge]
        moment=residual[edge[:,None]+[1,2]].sum(axis=0)
    assert abs(reaction.sum()-pull.sum())<.01
    moment+=loads.sum(axis=0)+reaction@perimeter-pull@(locations()-CENTER[::2])
    assert np.linalg.norm(moment)<.001,moment
    slope=u[:9].reshape(3,3)[:,1:]
    return dict(iterations=step,residual_bound_N_or_Nm=1e-4,preload_N=preload,
                initial_gap_um=gap*1e6,compression_nodes=int(sum(reaction>0)),rim_nodes=len(edge),
                net_rim_N=round(float(reaction.sum()),4),
                max_rim_tension_MPa=round(float(max(-reaction/kr)*E/DEPTH/1e6),4) if rim=='joined' else None,
                tilt_mrad=(1e3*np.linalg.norm(slope,axis=1)).round(5).tolist(),
                gradients_mrad=(1e3*slope).round(5).tolist(),center_um=(u[:9:3]*1e6).round(4).tolist(),
                tie_travel_um=(2e6*u[ties]).round(4).tolist(),bolt_N=tension.round(2).tolist(),
                clamp_N=compression.round(2).tolist(),rim_range_um=(2e6*np.array(
                    [min(travel),max(travel)])).round(3).tolist(),
                peak_nominal_MPa=round(float(max(tension)/J['stress_area']/1e6),3))


def trials(fine_contact):
    yield '',1.,0.
    if fine_contact:
        yield '_relaxed',.7,0.
        for label,gap in [('_tight',-50e-6),('_loose',50e-6)]:
            yield label,1.,gap
            yield label+'_relaxed',.7,gap


def study(insert,support):
    corner=insert['case']['tangent_inset_mm']/1000
    centroid=support['cases']['fine']['summary']['centroid_mm']/1000
    cases={}
    for h in (.005,.003,.002):
        system=plate(h,corner)
        for rim in ('free','contact','joined','clamp'):
            for sign in (1,-1):
                force,moment=reactions(sign,centroid)
                name=f'{h*1000:g}mm_{rim}_{sign:+}'
                for suffix,factor,gap in trials(rim=='contact' and h==.002):
                    cases[name+suffix]=solve(system,moment,rim,factor*J['preload_N'],gap)
                print(name,cases[name]['tilt_mrad'],min(cases[name]['clamp_N']),flush=True)
        if h==.002:
            for suffix,factor,gap in trials(True):
                cases['installed'+suffix]=solve(system,np.zeros((3,2)),'contact',factor*J['preload_N'],gap)
        del system
    return dict(loads={str(sign):[a.round(6).tolist() for a in reactions(sign,centroid)] for sign in (1,-1)},
                inputs={path:sha(path) for path in ('engineering/powertrain/joints.json',
                'scripts/automation/housing.py','scripts/automation/joints.py')},
                geometry=insert['geometry_sha256'],centroid_mm=centroid*1000,
                spring_MN_m=np.round(np.array(springs())/1e6,5).tolist(),cases=cases)


def validate(report,insert,support):
    assert report['geometry']==insert['geometry_sha256']
    assert abs(report['centroid_mm']-support['cases']['fine']['summary']['centroid_mm'])<1e-8
    for path,digest in report['inputs'].items(): assert sha(path)==digest
    assert np.allclose(report['spring_MN_m'],np.array(springs())/1e6,atol=1e-5)
    cases=report['cases']
    assert len(cases)==40
    for suffix,factor,gap in trials(True):
        row=cases['installed'+suffix]
        assert row['initial_gap_um']==gap*1e6 and row['preload_N']==factor*J['preload_N']
        if gap<0:
            assert row['net_rim_N']>0 and min(row['rim_range_um'])<0
        else:
            assert row['net_rim_N']==0 and row['rim_range_um']==[gap*1e6]*2
            assert np.allclose(row['bolt_N'],row['preload_N'])
    for sign in (-1,1):
        for saved,expected in zip(report['loads'][str(sign)],reactions(sign,report['centroid_mm']/1000),strict=True):
            assert np.allclose(saved,expected,rtol=0,atol=1e-6)
        for rim in ('free','contact','joined','clamp'):
            for mesh in ('5','3','2'):
                for suffix,factor,gap in trials(rim=='contact' and mesh=='2'):
                    row=cases[f'{mesh}mm_{rim}_{sign:+}'+suffix]
                    expected=J['preload_N']*factor
                    assert row['initial_gap_um']==gap*1e6
                    assert row['preload_N']==expected and 0<row['iterations']<24
                    gradients=np.array(row['gradients_mrad'])
                    assert gradients.shape==(3,2)
                    assert np.allclose(np.linalg.norm(gradients,axis=1),row['tilt_mrad'],atol=2e-5,rtol=0)
                    assert len(row['tie_travel_um'])==8
                    pull,_,bolt,post=joint(np.array(row['tie_travel_um'])*1e-6,expected)
                    assert np.allclose(bolt,row['bolt_N'],atol=.02,rtol=0)
                    assert np.allclose(post,row['clamp_N'],atol=.02,rtol=0)
                    assert abs(pull.sum()-row['net_rim_N'])<.12
                    assert abs(bolt.max()/J['stress_area']/1e6-row['peak_nominal_MPa'])<.001
                    if rim=='clamp': assert row['rim_range_um']==[0,0]
                    if rim=='contact':
                        assert row['net_rim_N']>0 and 0<row['compression_nodes']<row['rim_nodes']
                        assert min(row['rim_range_um'])<0<max(row['rim_range_um'])
                    if rim=='joined':
                        assert abs(row['max_rim_tension_MPa']-row['rim_range_um'][1]*E/DEPTH/2e12)<.001


def audit(insert,support,stage):
    report=json.loads((STAGE if stage else REPORT).read_text())
    validate(report,insert,support)
    if stage:
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: assert report==study(insert,support),'Restage the housing solution'
        finally: sys.path.pop(0)
    return {'tests/validation/housing.json':sha(STAGE if stage else REPORT),
            'tests/test_housing.py':sha('tests/test_housing.py')}


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    sys.path.insert(0,str(ROOT/'builds/solver'))
    stage='--stage' in sys.argv
    path=STAGE.parent if stage else REPORT.parent
    insert=json.loads((path/('checked.json' if stage else 'transfer.json')).read_text())
    support=json.loads((path/'support.json').read_text())
    data=study(insert,support)
    validate(data,insert,support)
    if stage: STAGE.write_text(json.dumps(data,indent=2)+'\n')
    else: assert data==json.loads(REPORT.read_text())
