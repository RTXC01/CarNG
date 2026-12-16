"""Half-length elastic solid of revolution. SI. Independent of Blender and its Python."""
import sys, json
from math import pi, ceil, cos
from transfer import ROOT, S, D, R, N, MODULE, layout, calculate, np
from evidence import sha

REPORT = ROOT/'tests/validation/idler.json'
STAGED = ROOT/'builds/transfer/idler.json'
E, NU = 210e9, .30
C = np.eye(6)*E/(2*(1+NU))
C[:3,:3] *= 2
C[:3,:3] += E*NU/((1+NU)*(1-2*NU))


def grid(a, h):
    """Conforming rectangular sections. Include the journal load edges exactly."""
    def axis(*p):
        assert all(y>x for x,y in zip(p,p[1:]))
        return np.concatenate([[p[0]]]+[np.linspace(x,y,ceil((y-x)/h)+1)[1:]
                                        for x,y in zip(p,p[1:])])
    r = axis(a['bore'],a['seat'],(a['seat']+a['pocket'])/2,a['pocket'],R-1.25*MODULE)
    z = axis(0,a['web'],a['shoulder'],S['face']/2-S['tip_relief_axial'],
             S['face']/2,S['outer_station'],a['end'])
    rz = np.array(np.meshgrid(r,z)).reshape(2,-1).T
    q = np.arange(len(rz)).reshape(len(z),-1)[:-1,:-1].ravel()
    cells = q[:,None]+[0,1,len(r)+1,len(r)]
    x,y = rz[cells].mean(axis=1).T
    mask = (x<a['seat']) | (y<a['web']) | ((x>a['pocket']) & (y<S['face']/2))
    ids, cells = np.unique(cells[mask],return_inverse=True)
    return rz[ids], cells.reshape(-1,4)


def strain(points, n, xi, eta):
    # u_r and u_z vary as cos(n theta), u_theta as sin(n theta).
    dr,dz = (points[:,2]-points[:,0]).T
    x,y = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]).T
    w = (1+x*xi)*(1+y*eta)/4
    r = points[:,:,0]@w
    B = np.zeros((len(r),6,12))
    L = w/r[:,None]
    A = x*(1+y*eta)/(2*dr[:,None])
    Z = y*(1+x*xi)/(2*dz[:,None])
    u,v,t = slice(0,None,3),slice(1,None,3),slice(2,None,3)
    B[:,0,u] = A
    B[:,1,u],B[:,1,v] = L,n*L
    B[:,2,t] = Z
    B[:,3,u],B[:,3,v] = -n*L,A-L
    B[:,4,u],B[:,4,t] = Z,A
    B[:,5,v],B[:,5,t] = Z,-n*L
    return B, r*dr*dz/4


def loads(n, width, force, radial):
    """Generalized half-model loads, N. theta=0 points along the net mesh force."""
    # Two equal and opposite torques, inward pressure, and one journal reaction.
    # Raised cosine tooth patches are normalized for their Cartesian resultant.
    delta = np.linspace(-width,width,513)
    patch = 1+np.cos(delta*pi/width)
    coeff = (patch@np.cos(n*delta))/(patch@np.cos(delta))
    angle = np.linspace(-pi/2,pi/2,2049)
    bearing = np.cos(angle)
    return np.array([-radial*np.cos(n*pi/2)*coeff,
                     -force*np.sin(n*pi/2)*coeff,
                     -force*(bearing@np.cos(n*angle))/(bearing@bearing)])


def pressure_weights(x,bias,profile):
    """Consistent nodal loads for an axial pressure distribution, inboard to outboard."""
    assert 0<=abs(bias)<1 and x[0]==0 and x[-1]==1 and np.all(np.diff(x)>0)
    weights=np.zeros(len(x))
    for t in (0.5-0.5/3**.5,0.5+0.5/3**.5):
        s=x[:-1]+t*np.diff(x)
        shape={'symmetric':np.cos(2*pi*s),'ramp':2*s-1,'smooth':-np.cos(pi*s)}[profile]
        load=np.diff(x)*(1+bias*shape)/2
        weights[:-1]+=(1-t)*load
        weights[1:]+=t*load
    return weights/weights.sum()


def solve(bore,h=.002,modes=24,patch=1.,scale=1.,bias=0.,profile='symmetric'):
    assert 0<patch<3 and 0<h<=.005 and scale>0 and abs(bias)<1 and modes>=2
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve
    a = list(layout(dict(S,idler_bore=bore)))[1]
    rz,q = grid(a,h)
    r,z = rz.T
    dofs = (q[:,:,None]*3+np.arange(3)).reshape(len(q),12)
    points = rz[q]
    def band(radius,lo,hi,bias=0.,profile='symmetric'):
        nodes = np.where(np.isclose(r,radius)&(z>=lo)&(z<=hi))[0]
        weights = np.zeros(len(r))
        x = (z[nodes]-lo)/(hi-lo)
        weights[nodes]=pressure_weights(x,bias,profile)
        assert np.isclose(weights.sum(),1)
        return nodes,weights
    _,tooth = band(max(r),0,S['face']/2-S['tip_relief_axial'])
    journal,race = band(a['seat'],a['shoulder'],S['outer_station'],bias,profile)
    web,_ = band((a['seat']+a['pocket'])/2,0,a['web'])
    tip = np.where(np.isclose(r,max(r)))[0]
    end = np.where(np.isclose(z,max(z)))[0]
    data = calculate()
    ft,fr = [scale*data[k] for k in ('tangential_N','radial_N')]
    rows = np.repeat(dofs,12,axis=1).ravel()
    cols = np.tile(dofs,(1,12)).ravel()
    disp = []
    error = 0.
    energy = 0.
    for n in range(modes+1):
        angle = pi if n else 2*pi
        K = np.zeros((len(q),12,12))
        for xi in (-1/3**.5,1/3**.5):
            for eta in (-1/3**.5,1/3**.5):
                B,jac = strain(points,n,xi,eta)
                K += (B.transpose(0,2,1)@C@B)*(jac*angle)[:,None,None]
        size = len(r)*3
        matrix = coo_matrix((K.ravel(),(rows,cols)),shape=(size,size)).tocsr()
        f = np.zeros((len(r),3))
        normal,tangent,reaction = loads(n,patch*pi/N,ft,fr)
        f[:,0] = normal*tooth+reaction*race
        f[:,1] = tangent*tooth
        free = np.ones(f.shape,bool)
        free[z==0,2] = False
        if n==0: free[:,1] = False
        if n==1: free[journal[0],0] = False  # temporary translation gauge
        field = np.zeros_like(f)
        mask = free.ravel()
        field[free] = spsolve(matrix[mask][:,mask],f[free])
        if n==1:
            offset = race@(field[:,0]-field[:,1])/2
            field[:,0] -= offset
            field[:,1] += offset
        residual = (matrix@field.ravel()).reshape(f.shape)-f
        # Include the gauge DOF. It must not be carrying a reaction.
        if n==1: free[journal[0],0] = True
        error = max(error,np.linalg.norm(residual[free])/ft)
        energy += (field*f).sum()  # two halves cancel the 1/2
        disp.append(field)
    assert error<1e-8 and energy>0
    disp = np.array(disp)
    center = (disp[1,journal,0]-disp[1,journal,1])/2
    theta = np.linspace(0,pi,361)
    phases = np.outer(np.arange(modes+1),theta)
    def envelope(nodes):
        x,y,w = disp[:,nodes].transpose(2,1,0)
        return np.sqrt((x@np.cos(phases))**2+(y@np.sin(phases))**2+(w@np.cos(phases))**2).max()
    # Full rotational sweep on the outer root cylinder and journal contact side.
    contact = disp[:,journal,0].T@np.cos(phases[:,:181])
    def slope(values):
        return np.max(abs(values[-1]-values[0]))/a['bearing']['C']*1e3
    return dict(bore_mm=round(1000*bore,4),elements=len(q),modes=modes,patch_pitches=patch,
                step_mm=h*1000,peak_factor=scale,edge_bias=bias,profile=profile,
                reaction_station_mm=round(float(race@z*1e3),4),
                web_um=round(float(envelope(web)*1e6),4),
                root_um=round(float(envelope(tip)*1e6),4),
                end_axial_um=round(float(abs(disp[:,end,2].T@np.cos(phases)).max()*1e6),4),
                center_mrad=round(float(slope(center)),5),surface_mrad=round(float(slope(contact)),5),
                strain_J=round(float(energy),5),residual_below_1e_8=bool(error<1e-8))


def cases():
    # Bore, maximum cell edge, highest harmonic, patch pitches, load multiplier, edge bias.
    b,k = S['idler_bore'],S['reaction_bias']
    suite=dict(previous=(.048,.001,36,1.,1.,0.),lighter=(.056,.001,36,1.,1.,0.),
                selected=(b,.001,36,1.,1.,0.),previous_edge=(.048,.001,48,.65,k,.5),
                coarse=(b,.002,48,.65,k,.5),edge=(b,.001,48,.65,k,.5),
                refined=(b,.00075,64,.65,k,.5),centered=(b,.001,48,.65,k,-.5),
                wide=(b,.001,36,1.5,k,0.),review_edge=(.040,.001,48,.65,k,.5))
    for prefix,bore in [('review_',.040),('',b)]:
        for profile in ('smooth','ramp'):
            for side,direction in [('in',-1),('out',1)]:
                suite[prefix+profile+'_'+side]=(bore,.00075,64,.65,k,.5*direction,profile)
    suite['smooth_check']=(b,.001,48,.65,k,.5,'smooth')
    suite['severe_out']=(b,.00075,64,.65,k,.75,'smooth')
    return suite


def margins(results,settings=S):
    a = list(layout(settings))[1]
    d = settings['idler_thrust']
    cfg = D['rating']
    fit,gap = d['fit_each'],d['float_each']
    thickness = a['wall']-a['end']-gap
    c,g = d['chamfer'],d['groove_half_width']
    assert 0<fit<gap and 0<d['groove_depth']<c<thickness and g>0
    assert (a['bore']<d['inner']*cos(pi/(2*N)) and
            d['inner']+c<d['groove_radius']-g<d['groove_radius']+g<d['outer']-c
            and d['outer']<(a['seat']-.001)*cos(pi/(3*N)))
    selected = [row for row in results.values() if row['bore_mm']==a['bore']*2000]
    surface = max(row['surface_mrad'] for row in selected)
    limit = settings['catalog']['inclination']*1e3
    slope_budget = limit-surface
    # Independent extreme temperature cases, rotor centered. Recheck each side
    # after selective assembly. These are prerequisites for this fit target.
    axial = max(row['end_axial_um'] for row in selected)*1e-6
    growth = cfg['thermal_K']*(a['end']*cfg['thermal_cte']+thickness*d['bronze_cte'])
    hot = gap-fit-growth-axial
    opened = gap+fit+cfg['thermal_K']*a['wall']*d['case_cte']+axial
    # Replace the baseline movement allowance only where the new travel exceeds it.
    pocket = settings['pocket_gap']-calculate()['stack_mm']/1000-max(0,opened-cfg['manufacturing_mm'][-1]/1000)
    assert hot>0 and pocket>0
    return dict(thickness_mm=round(thickness*1e3,4),hot_min_um=round(hot*1e6,2),
                open_max_um=round(opened*1e6,2),pocket_after_stack_mm=round(pocket*1000,4),
                peak_surface_mrad=surface,signed_margin_mrad=round(slope_budget,5),
                exceeds_reference=sorted(k for k,v in results.items()
                                         if v in selected and v['surface_mrad']>limit))


def dependencies():
    return {path:sha(path) for path in ('scripts/automation/idler.py','scripts/automation/transfer.py',
            'scripts/automation/section.py','scripts/automation/linkage.py','engineering/hardpoints.json',
            'engineering/vehicle_spec.json','engineering/powertrain/transfer.json')}


def validate(report):
    assert report['inputs']==dependencies()
    results=report['cases']
    assert set(results)==set(cases())
    for name,args in cases().items():
        row=results[name]
        assert np.allclose([row['bore_mm']/1000,row['step_mm']/1000,row['modes'],
                            row['patch_pitches'],row['peak_factor'],row['edge_bias']],args[:6])
        assert row['profile']==(args[6] if len(args)==7 else 'symmetric')
        a=list(layout(S))[1]
        factor={'symmetric':0,'ramp':1/6,'smooth':2/pi**2}[row['profile']]
        station=a['shoulder']+a['bearing']['C']*(.5+row['edge_bias']*factor)
        assert abs(row['reaction_station_mm']-station*1e3)<.001
        assert row['residual_below_1e_8'] and row['elements']>0
        assert all(0<row[k]<1e3 for k in ('web_um','root_um','end_axial_um','strain_J',
                                            'center_mrad','surface_mrad'))
    for key in ('web_um','root_um','end_axial_um','center_mrad','surface_mrad','strain_J'):
        assert abs(results['edge'][key]/results['refined'][key]-1)<.02,key
        assert abs(results['smooth_check'][key]/results['smooth_out'][key]-1)<.02,key
    limit=S['catalog']['inclination']*1e3
    assert results['smooth_out']['surface_mrad']<limit<results['review_smooth_out']['surface_mrad']
    # On this fixed mesh each signed end-to-end slope is affine in pressure
    # bias. Its maximum absolute value over angles must therefore be convex.
    # The translation gauge cancels in the end difference. Allow for each
    # magnitude being rounded to 0.00001 mrad independently.
    inward,outward,severe=(results[k] for k in ('smooth_in','smooth_out','severe_out'))
    for key in ('surface_mrad','center_mrad'):
        fraction=(severe['edge_bias']-outward['edge_bias'])/(outward['edge_bias']-inward['edge_bias'])
        lower=outward[key]+fraction*(outward[key]-inward[key])
        upper=outward[key]+fraction*(outward[key]+inward[key])
        tolerance=(2+2*fraction)*.000005+1e-10
        assert lower-tolerance<=severe[key]<=upper+tolerance,('pressure superposition',key)
    assert severe['surface_mrad']>limit, 'Revisit the severe-load failure before changing the baseline'
    assert results['lighter']['surface_mrad']>S['catalog']['inclination']*1e3
    assert results['edge']['surface_mrad']<results['previous_edge']['surface_mrad']
    assert report['margins']==margins(results)


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    sys.path.insert(0,str(ROOT/'builds/solver'))
    results = {}
    for name,args in cases().items():
        results[name]=solve(*args)
        print(name,results[name],flush=True)
    report=dict(inputs=dependencies(),cases=results,margins=margins(results))
    print(report['margins'])
    validate(report)
    if '--stage' in sys.argv:
        STAGED.parent.mkdir(exist_ok=True,parents=True)
        STAGED.write_text(json.dumps(report,indent=2)+'\n')
    else:
        assert report==json.loads(REPORT.read_text())
        print('Matched the saved idler study.')
