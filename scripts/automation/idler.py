"""Half-length elastic solid of revolution. SI. Independent of Blender and its Python."""
import sys
from math import pi, ceil
from transfer import ROOT, S, D, R, N, MODULE, layout, calculate, np

sys.path.insert(0,str(ROOT/'builds/solver'))
E, NU = 210e9, .30
C = np.eye(6)*E/(2*(1+NU))
C[:3,:3] *= 2
C[:3,:3] += E*NU/((1+NU)*(1-2*NU))


def grid(a, h):
    """Conforming rectangular sections. Include the journal load edges exactly."""
    def axis(*p):
        return np.concatenate([[p[0]]]+[np.linspace(x,y,ceil((y-x)/h),endpoint=False)[1:].tolist()+[y]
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


def solve(bore,h=.002,modes=24,patch=1.,scale=1.,bias=0.):
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve
    a = list(layout(dict(S,idler_bore=bore)))[1]
    rz,q = grid(a,h)
    r,z = rz.T
    dofs = (q[:,:,None]*3+np.arange(3)).reshape(len(q),12)
    points = rz[q]
    def band(radius,lo,hi,bias=0.):
        nodes = np.where(np.isclose(r,radius)&(z>=lo)&(z<=hi))[0]
        weights = np.zeros(len(r))
        x = (z[nodes]-lo)/(hi-lo)
        dz = np.diff(x)/2
        dz *= 1+bias*np.cos(2*pi*(x[1:]+x[:-1])/2)
        dz /= 2*dz.sum()
        weights[nodes[:-1]] += dz
        weights[nodes[1:]] += dz
        assert np.isclose(weights.sum(),1)
        return nodes,weights
    _,tooth = band(max(r),0,S['face']/2-S['tip_relief_axial'])
    journal,race = band(a['seat'],a['shoulder'],S['outer_station'],bias)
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
    contact = disp[:,journal,0].sum(axis=0)
    def slope(values):
        return abs(values[-1]-values[0])/a['bearing']['C']*1e3
    return dict(bore_mm=round(1000*bore,4),elements=len(q),modes=modes,patch_pitches=patch,
                step_mm=h*1000,peak_factor=scale,edge_bias=bias,
                web_um=round(float(envelope(web)*1e6),4),
                root_um=round(float(envelope(tip)*1e6),4),
                end_axial_um=round(float(abs(disp[:,end,2].T@np.cos(phases)).max()*1e6),4),
                center_mrad=round(float(slope(center)),5),surface_mrad=round(float(slope(contact)),5),
                strain_J=round(float(energy),5),residual_below_1e_8=bool(error<1e-8))
