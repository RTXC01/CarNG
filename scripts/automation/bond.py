"""Transverse two-cover model for the trial bonded split. SI internally."""
import sys, json
from evidence import sha, load
from housing import E, T, J, S, ROOT, DEPTH, CENTER, AXES, locations, plate, reactions, joint, np
from joints import REINFORCEMENT as R

REPORT=ROOT/'tests/validation/bond.json'
STAGE=ROOT/'builds/transfer/bond.json'
TIES=3*np.arange(3,11)
# Hypothetical annular support centered on the return at the two flush faces.
RADIUS=R['restraint_radius']
BASE=1.e9
# fore and aft foundation multiplier, reaction split, film modulus key, taper, defect
VARIANTS={
    'balanced':(1,1,1,'modulus_Pa',0,False),
    'biased':(1,1,1.10,'modulus_Pa',0,False),
    'soft_primary':(.1,1,1.10,'modulus_Pa',0,False),
    'soft_gearbox':(1,.1,1.10,'modulus_Pa',0,False),
    'flexible':(.1,.1,1.10,'modulus_Pa',0,False),
    'stiff':(10,10,1.10,'modulus_Pa',0,False),
    'taper':(1,1,1.10,'modulus_Pa',1,False),
    'reverse_taper':(1,1,1.10,'modulus_Pa',-1,False),
    'weak':(1,1,1.10,'weak_modulus_Pa',0,False),
    'void':(1,1,1.10,'modulus_Pa',0,True),
}


def annulus(factor):
    # Uniform axial springs around a circle, integrated on the rigid island.
    return factor*BASE*np.array([1,RADIUS**2/2,RADIUS**2/2])


def strips(system,modulus,taper,void):
    _,_,kr,xy=system
    length=kr*DEPTH/(E*T)
    width=T-2*R['bevel']
    # Uncured adhesive fills a wedge stress-free. A missing patch at the
    # lower output foot has no traction until the machined faces touch.
    film=R['film']+R['thickness_variation']*taper*xy[:,0]/max(xy[:,0])
    assert min(film)>0 and width>0
    active=length.copy()
    if void:
        center=AXES[2,0]-CENTER[0]
        half=R['defect_length']/2
        x=xy[:,0]
        loss=np.maximum(0,np.minimum(x+length/2,center+half)-np.maximum(x-length/2,center-half))
        active[xy[:,1]==min(xy[:,1])]-=loss[xy[:,1]==min(xy[:,1])]
        assert abs(sum(length-active)-2*half)<1e-10
        active[active<1e-12]=0
    # Aluminum returns and adhesive act in series. Thickness changes displace
    # an equal length of aluminum at constant total depth.
    compliance=(2*DEPTH-film)/(E*T)+film/(modulus*width)
    return active/compliance,active*width,film


def bare_contact(factor,U,n,edge,missing,film):
    """Condense only missing-film nodes, then restore both full solutions."""
    ids=np.flatnonzero(missing>1e-12)
    dof=edge[ids]
    load=np.zeros((2*n,len(ids)))
    load[dof,np.arange(len(ids))]=1
    load[dof+n,np.arange(len(ids))]=1
    influence=factor.solve(load)
    # Bare aluminum axial strips in series across the missing film.
    compliance=influence[dof]+influence[dof+n]+np.diag((2*DEPTH-film[ids])/(E*T*missing[ids]))
    forces=np.zeros((len(edge),2))
    for j in range(2):
        initial=film[ids]+U[dof,j]+U[dof+n,j]
        active=initial<0
        for _ in range(32):
            reaction=np.zeros(len(ids))
            reaction[active]=np.linalg.solve(compliance[np.ix_(active,active)],-initial[active])
            gap=initial+compliance@reaction
            new=(active & (reaction>0)) | (~active & (gap<-1e-12))
            if np.array_equal(new,active): break
            active=new
        else: raise ArithmeticError('Unresolved contact')
        assert min(reaction)>=0 and min(gap)>-1e-11 and max(abs(reaction*gap))<1e-8
        U[:,j]+=influence@reaction
        forces[ids,j]=reaction
    return forces


def solve_pair(system,centroid,variant):
    from scipy.sparse import bmat,diags
    from scipy.sparse.linalg import splu
    K,edge,_,xy=system
    n=K.shape[0]
    fore,aft,bias,key,taper,void=VARIANTS[variant]
    k,area,film=strips(system,R[key],taper,void)
    attach=np.array([annulus(fore),annulus(aft)])
    coupling=np.zeros(n)
    coupling[edge]=k
    coupling[TIES]=joint(np.zeros(8),J['preload_N'])[1]
    C=diags(coupling,format='csc')
    def cover(s):
        return K+C+diags(np.r_[s,np.zeros(n-3)])
    # Outward coordinates on both faces. Opening is the sum, so the two
    # off-diagonal blocks are positive. Solve both torque signs together.
    A=bmat([[cover(attach[0]),C],[C,cover(attach[1])]],format='csc')
    B=np.zeros((2,n,2))
    for j,sign in enumerate((1,-1)):
        moments=reactions(sign,centroid)[1]/S['reaction_bias']
        for side,scale in enumerate((bias,2-bias)):
            B[side,:9,j].reshape(3,3)[:,1:]=scale*moments
    factor=splu(A,permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0,options={'SymmetricMode':True})
    U=factor.solve(B.reshape(2*n,2))
    contact=np.zeros((len(edge),2))
    if void:
        missing=system[2]*DEPTH/(E*T)-area/(T-2*R['bevel'])
        contact=bare_contact(factor,U,n,edge,missing,film)
    del factor
    residual=(A@U).reshape(2,n,2)-B
    residual[:,edge,:]-=contact
    assert np.max(abs(residual))<1e-4
    for j,sign in enumerate((1,-1)):
        u=U[:,j].reshape(2,n)
        opening=u.sum(axis=0)
        traction=np.divide(k*opening[edge],area,out=np.zeros(len(edge)),where=area>0)
        rim=k*opening[edge]-contact[:,j]
        pull,_,bolt,post=joint(opening[TIES],.7*J['preload_N'])
        # Refuse the linear solution if either force limiter activates.
        assert min(bolt)>0 and min(post)>0
        assert np.allclose(pull,coupling[TIES]*opening[TIES],rtol=0,atol=1e-6)
        root=attach*u[:,:3]
        force=pull.sum()+rim.sum()
        moment=pull@(locations()-CENTER[::2])+rim@xy
        for side in range(2):
            assert abs(force+root[side,0])<.01
            total=moment+root[side,1:]+root[side,0]*(AXES[0]-CENTER[::2])
            assert np.linalg.norm(total-B[side,:9,j].reshape(3,3)[:,1:].sum(axis=0))<.001
        # The edge displacement includes compression of the returns.
        # Recover deformation only on the active adhesive, and separately
        # reconstruct the actual gap at every missing strip after contact.
        bonded=area>0
        change=traction[bonded]*film[bonded]/R[key]
        bare=[]
        if void:
            ids=np.flatnonzero(missing>1e-12)
            bare_gap=film[ids]+opening[edge[ids]]+contact[ids,j]*(2*DEPTH-film[ids])/(E*T*missing[ids])
            assert min(bare_gap)>-1e-11 and max(abs(contact[ids,j]*bare_gap))<1e-8
            for i,gap in zip(ids,bare_gap):
                bare.append([round(float(xy[i,0])*1000,6),round(float(missing[i])*1000,7),
                             round(float(opening[edge[i]])*1e6,6),round(float(contact[i,j]),6),
                             round(max(0,float(gap))*1e6,6)])
        slopes=u[:,:9].reshape(2,3,3)[:,:,1:]
        yield sign,dict(tilt_mrad=(np.linalg.norm(slopes,axis=2)*1000).round(5).tolist(),
            gradients_mrad=(slopes*1000).round(5).tolist(),center_um=(u[:,:9:3]*1e6).round(4).tolist(),
            peak_nodal_mm=(abs(u[:,::3]).max(axis=1)*1e3).round(5).tolist(),
            contact_N=round(float(contact[:,j].sum()),4),contact_nodes=int(sum(contact[:,j]>0)),
            root_N_Nm=root.round(5).tolist(),tie_travel_um=(opening[TIES]*1e6).round(5).tolist(),
            reduced_bolt_N=bolt.round(2).tolist(),reduced_clamp_N=post.round(2).tolist(),
            tension_MPa=round(float(max(traction))/1e6,5),compression_MPa=round(float(-min(traction))/1e6,5),
            peak_xz_mm=(1000*xy[traction.argmax()]).round(3).tolist(),
            peak_strain=round(float(max(abs(traction)))/R[key],8),
            film_change_um=(1e6*np.array([min(change),max(change)])).round(5).tolist(),
            bare_strips=bare,bare_gap_um=[min(a[-1] for a in bare),max(a[-1] for a in bare)] if bare else None,
            plate_edge_sum_um=(1e6*np.array([min(opening[edge]),max(opening[edge])])).round(4).tolist(),
            active_mm2=round(float(sum(area))*1e6,4))


def study(insert,support):
    corner=insert['case']['tangent_inset_mm']/1000
    centroid=support['cases']['fine']['summary']['centroid_mm']/1000
    cases={}
    for mm in (5,3,2):
        for kind,radius in [('old',None),('flare',R['outer_flare']['foot_radius'])]:
            system=plate(mm*.001,corner,radius)
            for name in VARIANTS:
                if name!='biased' and (kind=='old' or mm==5): continue
                for sign,data in solve_pair(system,centroid,name):
                    key=f'{mm}_{kind}_{name}_{sign:+}'
                    cases[key]=data
                    print(key,data['tilt_mrad'],data['tension_MPa'],flush=True)
            del system
    return dict(geometry=insert['geometry_sha256'],restraint_radius_mm=1000*RADIUS,centroid_mm=centroid*1000,
        inputs={p:sha(p) for p in ('scripts/automation/bond.py','scripts/automation/housing.py',
            'scripts/automation/joints.py','engineering/powertrain/joints.json')},cases=cases)


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    sys.path.insert(0,str(ROOT/'builds/solver'))
    stage='--stage' in sys.argv
    path=STAGE.parent if stage else REPORT.parent
    insert=load(path/('checked.json' if stage else 'transfer.json'))
    support=load(path/'support.json')
    data=study(insert,support)
    if stage: STAGE.write_text(json.dumps(data,indent=2)+'\n')
    else: assert data==load(REPORT)
