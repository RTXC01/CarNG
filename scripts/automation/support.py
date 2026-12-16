"""Coupled journal, compression-only bearing foundation and local end cover. SI."""
import json, sys
from itertools import product
from math import ceil, pi
from idler import (S, D, ROOT, N, C, E, np, grid, loads, calculate, layout,
                   strain, dependencies, sha)
from transfer import AXES, R, MODULE

A = list(layout(S))[1]
REPORT = ROOT/'tests/validation/support.json'
STAGE = ROOT/'builds/transfer/support.json'
AL = C * (70e9/E)  # same Poisson ratio assumed
FT = calculate()['tangential_N'] * S['reaction_bias']
FR = calculate()['radial_N'] * S['reaction_bias']


def land_radii():
    d = S['idler_thrust']
    return np.r_[np.linspace(d['inner']+d['chamfer'],d['groove_radius']-d['groove_half_width'],7),
                 np.linspace(d['groove_radius']+d['groove_half_width'],d['outer']-d['chamfer'],7)]


def profile_check(start, foot_radius):
    # Bound cone by an annulus outside the face, bounding adjacent gears by disks.
    stack = calculate()['stack_mm'] / 1000
    foot = foot_radius
    assert A['boss'] < foot and start < A['wall']
    face = start-S['face']/2-S['idler_thrust']['travel_proxy']
    neighbor = min(np.linalg.norm(AXES[i]-AXES[1]) for i in (0, 2))-R-MODULE-foot
    assert min(face, neighbor)>stack
    return dict(face_after_stack_mm=round(1000*(face-stack),4),
                neighbor_after_stack_mm=round(float(1000*(neighbor-stack)),4))


def cover(h, clamp, flare, ring):
    """Meridional quad mesh. Stretch the sleeve out to its conical foot."""
    a = A
    t, u, v, w = a['shoulder'], a['od'], a['boss'], a['wall']
    start, foot = (S['idler_flare'][k] for k in ('start','foot_radius'))
    if not flare:
        foot = v
    assert clamp>foot and t<start<S['outer_station']<w
    def line(x,y):
        return np.linspace(x,y,ceil((y-x)/h)+1)
    # Free 2 mm centre cutout avoids singular polar coordinates on the axis.
    assert 0<=ring<=u-a['seal']+1e-12
    r = np.r_[line(.002,a['seal'])[:-1], line(a['seal'],u-ring)[:-1],line(u-ring,u)[:-1],
              line(u,foot)[:-1], line(foot,clamp)]
    z = np.r_[line(t,start)[:-1],line(start,S['outer_station'])[:-1],
              line(S['outer_station'],w)[:-1],line(w,w+D['wall'])]
    rz = np.array(np.meshgrid(r,z)).reshape(2,-1).T
    i = np.arange(len(rz)).reshape(len(z),-1)[:-1,:-1].ravel()
    q = i[:,None]+[0,1,len(r)+1,len(r)]
    x,y = rz[q].mean(axis=1).T
    keep = (y>w) | ((x<foot) & ((x>u-ring) | ((x>a['seal']) & (y>S['outer_station']))))
    ids,q = np.unique(q[keep],return_inverse=True)
    rz = rz[ids]
    x,y = rz.T
    sleeve = (x>u) & (y<w)
    width = v-u+(foot-v)*np.clip((y-start)/(w-start),0,1)
    x[sleeve] = u+(x[sleeve]-u)*width[sleeve]/(foot-u)
    return rz,q.reshape(-1,4)


def mapped_strain(p,n,xi,eta):
    # Isoparametric meridional gradients for the flared housing.
    x,y = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]).T
    shape = (1+x*xi)*(1+y*eta)/4
    grad = np.array([x*(1+y*eta),y*(1+x*xi)])/4
    jac = grad@p
    det = np.linalg.det(jac)
    assert min(det)>0
    dr,dz = (np.linalg.inv(jac)@grad).transpose(1,0,2)
    r = p[:,:,0]@shape
    L = shape/r[:,None]
    B = np.zeros((len(p),6,12))
    u,v,t = slice(0,None,3),slice(1,None,3),slice(2,None,3)
    B[:,0,u],B[:,1,u],B[:,1,v],B[:,2,t] = dr,L,n*L,dz
    B[:,3,u],B[:,3,v] = -n*L,dr-L
    B[:,4,u],B[:,4,t] = dz,dr
    B[:,5,v],B[:,5,t] = dz,-n*L
    return B,r*det


def strips(z, count):
    """Integral of linear shape functions over each uniform-pressure strip."""
    edges = np.linspace(z[0],z[-1],count+1)
    a = np.maximum(z[:-1,None],edges[:-1])
    b = np.minimum(z[1:,None],edges[1:])
    w = np.maximum(0,b-a)/np.diff(edges)
    s = ((a+b)/2-z[:-1,None])/np.diff(z)[:,None]
    W = np.zeros((len(z),count))
    W[:-1] += w*(1-s)
    W[1:] += w*s
    assert np.allclose(W.sum(axis=0),1) and W.min()>-1e-12
    return W


def compliance(h,modes,count,clamp=None,flare=False,ring=.003):
    """Condense each harmonic to work-conjugate radial strip averages."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import splu
    rotor = clamp is None
    rz,q = grid(A,h) if rotor else cover(h,clamp,flare,ring)
    r,z = rz.T
    dofs = (q[:,:,None]*3+np.arange(3)).reshape(len(q),12)
    rows = np.repeat(dofs,12,axis=1).ravel()
    cols = np.tile(dofs,(1,12)).ravel()
    race = np.where(np.isclose(r,A['seat'] if rotor else A['od']-ring) &
                    (z>=A['shoulder']) & (z<=S['outer_station']))[0]
    assert np.isclose(np.ptp(z[race]),A['bearing']['C'])
    W = strips(z[race],count)
    p = rz[q]
    moduli = C
    if not rotor:
        x,y = p.mean(axis=1).T
        steel = (x<A['od']) & (y<S['outer_station'])
        moduli = np.where(steel[:,None,None],C,AL)
    data = []
    for n in range(modes+1):
        K = np.zeros((len(q),12,12))
        for xi in (-1/3**.5,1/3**.5):
            for eta in (-1/3**.5,1/3**.5):
                B,j = (strain if rotor else mapped_strain)(p,n,xi,eta)
                K += (B.transpose(0,2,1)@moduli@B)*(j*(pi if n else 2*pi))[:,None,None]
        M = coo_matrix((K.ravel(),(rows,cols)),shape=(3*len(r),)*2).tocsc()
        rhs = np.zeros((len(r),3,count+1))
        rhs[race,0,1:] = W
        free = np.ones(rhs.shape[:2],bool)
        if n==0:
            free[:,1] = False
        if rotor:
            free[z==0,2] = False
            if n==1:
                free[race[0],0] = False  # translation returned by contact equilibrium
            teeth = np.where(np.isclose(r,r.max()) & (z<=S['face']/2-S['tip_relief_axial']))[0]
            rhs[teeth,:2,0] = strips(z[teeth],1)*loads(n,.65*pi/N,FT,FR)[:2]
        else:
            free[np.isclose(r,clamp)] = False
        mask = free.ravel()
        reduced = M[mask][:,mask]
        U = np.zeros_like(rhs)
        U[free] = splu(reduced).solve(rhs[free])
        assert np.max(abs(reduced@U[free]-rhs[free]),axis=0).max()<1e-6
        if rotor and n==1:
            # The removed radial equation carries exactly the unbalanced
            # resultant for each column. It cancels in the combined solution.
            reaction = (M@U.reshape(3*len(r),-1)-rhs.reshape(3*len(r),-1))[race[0]*3]
            np.testing.assert_allclose(reaction,[-FT]+[-1.]*count,rtol=1e-8)
        line = U[race,0]
        avg = W.T@line
        assert np.allclose(avg[:,1:],avg[:,1:].T,rtol=1e-6,atol=1e-17)
        # Mean Cartesian shift of the journal / inner face of the outer ring.
        center = (line-U[race,1])/2
        # Interpolate both thrust lands at matching radii.
        lands = land_radii()
        surface = np.where(np.isclose(z,A['end' if rotor else 'wall']) & (r<A['seat']))[0]
        assert np.all(np.diff(r[surface])>0) and r[surface[0]]<min(lands)<max(lands)<r[surface[-1]]
        axial = np.array([np.interp(lands,r[surface],column) for column in U[surface,2].T]).T
        data.append(np.vstack([avg,line[-1]-line[0],center[-1]-center[0],axial]))
    return np.array(data)


def balance(K,drive,projection,force):
    """Complementary energy minimum with one load equality and nonnegative forces."""
    from scipy.linalg import solve
    active = projection>0
    for _ in range(80):
        a = projection[active]
        y,b = solve(K[active][:,active],np.column_stack([drive[active],a]),assume_a='pos').T
        travel = (force-a@y)/(a@b)
        q = np.zeros_like(drive)
        q[active] = y+b*travel
        gap = K@q-drive-projection*travel
        new = q-gap/K.diagonal()>0
        if np.array_equal(new,active):
            assert min(q)>=0 and min(gap)>-1e-12 and max(abs(gap[active]))<1e-12
            assert abs(q@projection-force)<1e-7
            return q,travel
        active = new
    raise ArithmeticError('No contact equilibrium')


def contact(rotor,housing,angles,stiffness=1e12,clearance=10e-6,crown=0.):
    # Each bin represents both +/-theta. Use the integral average over the arc.
    modes,_,sz = rotor.shape
    count = sz-1
    n = np.arange(modes)
    theta = pi*(np.arange(angles)+.5)/angles
    T = np.cos(np.outer(theta,n))*np.sinc(n/(2*angles))
    c = np.repeat(T[:,1],count)
    width = A['bearing']['C']
    area = 2*pi*A['seat']*width/(count*angles)
    K = np.einsum('an,nij,bn->aibj',T,(rotor+housing)[:,:count,1:],T,
                  optimize=True).reshape(len(c),len(c))
    K += np.eye(len(c))/(area*stiffness)
    z = (np.arange(count)+.5)/count
    drive = (T@rotor[:,:count,0]-clearance-crown*(2*z-1)**2).ravel()
    q,travel = balance(K,drive,c,FT)
    reaction = T.T@q.reshape(angles,count)
    def field(response,sign):
        return response[:,:,0]+sign*np.einsum('nji,ni->nj',response[:,:,1:],reaction)
    shaft,seat = field(rotor,-1),field(housing,1)
    # Save the independent Fourier histories and compressive bin forces
    # so the evidence reader can recover the extrema and force centroid.
    return dict(bin_N=np.round(q.reshape(angles,count),6).tolist(),
                shaft_um=np.round(shaft*1e6,9).tolist(),seat_um=np.round(seat*1e6,9).tolist(),
                gauge_um=round(float(travel*1e6),9))


def summary(row,args):
    mesh,_,_,_,stiffness,slack,crown=args
    _,m,count,angles = MESHES[mesh]
    shaft,seat = (np.array(row[k]) for k in ('shaft_um','seat_um'))
    assert shaft.shape==seat.shape==(m+1,count+2+len(land_radii()))
    q = np.array(row['bin_N'])
    assert q.shape==(angles,count) and np.min(q)>=0 and 0<row['gauge_um']<1000
    assert np.isfinite(shaft).all() and np.isfinite(seat).all()
    width = A['bearing']['C']
    edges = np.linspace(0,pi,angles+1)
    axial = (np.diff(np.sin(edges))/np.diff(edges))@q
    assert abs(axial.sum()-FT)<.001
    z = (np.arange(count)+.5)/count
    area = 2*pi*A['seat']*width/(count*angles)
    # Independent angular integration from bin edges. Reconstruct the
    # compression law including the free rigid translation, in micrometres.
    n = np.arange(1,m+1)
    arcs = np.diff(np.sin(np.outer(edges,n)),axis=0)/np.diff(edges)[:,None]/n
    shape = np.column_stack((np.ones(angles),arcs))
    approach = shape@(shaft-seat)[:,:count]+arcs[:,0:1]*row['gauge_um']
    approach -= (slack+crown*(2*z-1)**2)*1e6
    assert np.max(abs(np.maximum(approach,0)-q*1e6/(area*stiffness)))<1e-6
    shaft,seat = shaft[:,count:],seat[:,count:]
    basis = np.cos(np.outer(np.linspace(0,pi,721),np.arange(m+1)))
    pressure = q/area/1e6
    def peak(a):
        return round(float(max(abs(basis[:361]@a[:,0]))*.001/width),5)
    closure = basis@(shaft-seat)[:,2:]
    d = S['idler_thrust']
    growth = D['rating']['thermal_K']*(A['end']*D['rating']['thermal_cte']+
                (A['wall']-A['end']-d['float_each'])*d['bronze_cte'])
    hot = (d['float_each']-d['fit_each']-growth)*1e6-closure.max()
    opened = ((d['float_each']+d['fit_each']+A['wall']*D['rating']['thermal_K']*d['case_cte'])*1e6
              +abs(closure).max())
    old = .00015
    prior = hot-(d['float_each']-old)*(1+D['rating']['thermal_K']*d['bronze_cte'])*1e6
    # To first order, translating a fitted circle changes its radius by
    # dx*cos(theta) + dy*sin(theta). Symmetry eliminates dy. Tangential
    # displacement affects the material average, but not the normal fit.
    circle = abs(shaft[1,0]-seat[1,0])*.001/width
    material = abs(shaft[1,1]-seat[1,1])*.001/width
    return dict(rotor_mrad=peak(shaft),cover_mrad=peak(seat),relative_mrad=peak(shaft-seat),
                circle_fit_mrad=round(float(circle),5),material_mean_mrad=round(float(material),5),
                closure_um=round(float(closure.max()),4),hot_land_um=round(float(hot),4),
                previous_hot_um=round(float(prior),4),open_um=round(float(opened),4),
                projected_N=np.round(axial,4).tolist(),peak_MPa=round(float(pressure.max()),4),
                active=int(np.count_nonzero(q)),
                centroid_mm=round(float((A['shoulder']+width*z@axial/FT)*1e3),5))


# step (m), harmonics, axial strips, mirrored angular bins
MESHES = {'coarse':(.002,16,10,24),'main':(.0015,24,16,36),'fine':(.001,32,24,48)}
# mesh, cover clamp radius, flared, ring thickness, foundation N/m^3, radial slack, end relief
BASE = ('main',.095,True,.003,1e12,10e-6,0.)
CASES = dict(flare=BASE,straight=('main',.095,False,*BASE[3:]),
             rigid=('main',None,False,0.,*BASE[4:]),
             coarse=('coarse',*BASE[1:]),fine=('fine',*BASE[1:]),
             straight_fine=('fine',.095,False,*BASE[3:]),
             close=('main',.085,*BASE[2:]),far=('main',.115,*BASE[2:]),
             thin=(*BASE[:3],.0015,*BASE[4:]),no_ring=(*BASE[:3],0.,*BASE[4:]),
             soft=(*BASE[:4],.5e12,*BASE[5:]),stiff=(*BASE[:4],2e12,*BASE[5:]),
             tight=(*BASE[:5],0.,0.),loose=(*BASE[:5],25e-6,0.),
             crowned=(*BASE[:6],20e-6),
             combined=(*BASE[:3],0.,BASE[4],0.,20e-6),
             combined_fine=('fine',*BASE[1:3],0.,BASE[4],0.,20e-6))


def combinations():
    for clamp,ring,k,slack,crown in product((.085,.095,.115),(0.,.0015,.003),
                                            (.5e12,1e12,2e12),(0.,10e-6,25e-6),(0.,20e-6)):
        yield ('main',clamp,True,ring,k,slack,crown)


def study():
    from functools import lru_cache
    cached = lru_cache(None)(compliance)
    results = {}
    def run(args):
        mesh,clamp,flare,ring,*contact_args = args
        h,m,k,angles = MESHES[mesh]
        shaft = cached(h,m,k)
        cover_response = cached(h,m,k,clamp,flare,ring) if clamp else shaft*0
        result = contact(shaft,cover_response,angles,*contact_args)
        return result,summary(result,args)
    for key,args in CASES.items():
        result,values=run(args)
        results[key] = dict(parameters=list(args),summary=values,**result)
        print(key,values,flush=True)
    envelope=[]
    for args in combinations():
        _,values=run(args)
        envelope.append([*args,values['hot_land_um'],values['open_um'],values['circle_fit_mrad']])
    return dict(envelope=envelope,
                inputs={**dependencies(),'scripts/automation/support.py':sha('scripts/automation/support.py')},
                clearance=profile_check(**S['idler_flare']),
                meshes={k:list(v) for k,v in MESHES.items()},cases=results)


def validate(report):
    assert report['inputs']=={**dependencies(),'scripts/automation/support.py':sha('scripts/automation/support.py')}
    assert report['meshes']=={k:list(v) for k,v in MESHES.items()}
    assert report['clearance']==profile_check(**S['idler_flare'])
    results=report['cases']
    assert set(results)==set(CASES)
    rows={}
    for key,args in CASES.items():
        row=results[key]
        assert row['parameters']==list(args)
        values=summary(row,args)
        assert values==row['summary']
        rows[key]=values
        assert 0<values['peak_MPa']<1000
        if args[2]:
            assert 0<values['open_um']<S['idler_thrust']['travel_proxy']*1e6
            assert values['hot_land_um']>0
    assert rows['rigid']['cover_mrad']==0
    metrics=('relative_mrad','circle_fit_mrad','material_mean_mrad','centroid_mm','peak_MPa','closure_um')
    table=report['envelope']
    assert [row[:-3] for row in table]==[list(args) for args in combinations()]
    for row in table:
        hot,opened,circle=row[-3:]
        assert 0<hot<opened<S['idler_thrust']['travel_proxy']*1e6 and 0<circle<10
    for key,args in CASES.items():
        if args[0]=='main' and args[2]:
            assert [*args,*(rows[key][k] for k in ('hot_land_um','open_um','circle_fit_mrad'))] in table
    assert min(row[-3] for row in table)==rows['combined']['hot_land_um']
    assert max(row[-2] for row in table)==rows['combined']['open_um']
    for base,fine in [('flare','fine'),('straight','straight_fine'),('combined','combined_fine')]:
        for field in metrics:
            assert abs(rows[base][field]/rows[fine][field]-1)<.06,(base,field)
    for new,old in [('flare','straight'),('fine','straight_fine')]:
        assert rows[new]['previous_hot_um']<0
        for field in metrics:
            assert rows[new][field]<rows[old][field]


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    sys.path.insert(0,str(ROOT/'builds/solver'))
    report=study()
    validate(report)
    if '--stage' in sys.argv:
        STAGE.parent.mkdir(exist_ok=True,parents=True)
        STAGE.write_text(json.dumps(report,indent=2)+'\n')
    else:
        assert report==json.loads(REPORT.read_text())
        print('Matched the saved support study.')
