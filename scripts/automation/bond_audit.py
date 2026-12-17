"""Cross-check scalars from the two-cover solver and replay before promotion."""
import sys
import bond
from bond import (ROOT, R, T, E, J, S, AXES, CENTER, VARIANTS, np, annulus,
                  reactions, joint, load, sha)
from transfer import H


def validate(data,insert,support):
    assert data['geometry']==insert['geometry_sha256']
    assert abs(data['centroid_mm']-support['cases']['fine']['summary']['centroid_mm'])<1e-8
    assert data['inputs']=={p:sha(p) for p in ('scripts/automation/bond.py','scripts/automation/housing.py',
            'scripts/automation/joints.py','engineering/powertrain/joints.json')}
    measured=insert['mesh']
    spec=R['outer_flare']
    for name in ('return','output'):
        for tag in ('fore','aft'):
            start,_,_,radius=measured['flare_profiles_mm'][name+'_carrier_'+tag]
            assert start==1000*spec['start'] and radius==1000*spec['foot_radius']
    assert measured['bond']['film_um']==1e6*R['film']
    assert abs(measured['bond']['width_mm']-1000*(T-2*R['bevel']))<1e-6
    half=np.array(H['transfer']['size'])[::2]/2-insert['case']['tangent_inset_mm']/1000
    cases=data['cases']
    assert len(cases)==48
    for mm in (5,3,2):
        for kind in ('old','flare'):
            for name,(fore,aft,bias,key,taper,void) in VARIANTS.items():
                if name!='biased' and (kind=='old' or mm==5): continue
                for sign in (-1,1):
                    row=cases[f'{mm}_{kind}_{name}_{sign:+}']
                    g=np.array(row['gradients_mrad'])
                    assert g.shape==(2,3,2)
                    assert np.allclose(np.linalg.norm(g,axis=2),row['tilt_mrad'],rtol=0,atol=2e-5)
                    travel=np.array(row['tie_travel_um'])*1e-6
                    _,_,bolt,post=joint(travel,.7*J['preload_N'])
                    assert travel.shape==(8,) and min(bolt)>0 and min(post)>0
                    for a,b in [(bolt,row['reduced_bolt_N']),(post,row['reduced_clamp_N'])]:
                        assert np.allclose(a,b,rtol=0,atol=.01)
                    root=np.array(row['root_N_Nm'])
                    centers=np.array(row['center_um'])
                    assert centers.shape==(2,3) and root.shape==(2,3)
                    for i,factor in enumerate((fore,aft)):
                        expected=annulus(factor)*np.r_[centers[i,0]*1e-6,g[i,0]*1e-3]
                        assert np.allclose(expected,root[i],atol=.51,rtol=0)
                        assert max(abs(centers[i]))<=row['peak_nodal_mm'][i]*1000+.01
                    # Subtraction cancels the shared rim and tie forces.
                    moment=reactions(sign,data['centroid_mm']/1000)[1].sum(axis=0)
                    assert abs(root[0,0]-root[1,0])<.001
                    assert np.allclose(root[0,1:]-root[1,1:],moment*(2*bias-2)/S['reaction_bias'],
                                       atol=.001,rtol=0)
                    active=4*sum(half)-(R['defect_length'] if void else 0)
                    assert abs(row['active_mm2']-active*measured['bond']['width_mm']*1000)<.001
                    stress=max(row['tension_MPa'],row['compression_MPa'])
                    assert min(row['tension_MPa'],row['compression_MPa'])>0
                    assert abs(row['peak_strain']-stress*1e6/R[key])<1e-7
                    site=abs(np.array(row['peak_xz_mm']))/1000
                    assert np.all(site<=half+1e-6) and min(abs(half-site))<1e-6
                    assert (row['contact_N']>0)==(row['contact_nodes']>0)==(void and sign==1)
                    assert row['contact_N']>=0 and row['contact_nodes']>=0
                    low,high=row['edge_opening_um']
                    assert low<0<high
                    if name=='balanced':
                        assert row['gradients_mrad'][0]==row['gradients_mrad'][1]
                        assert row['center_um'][0]==row['center_um'][1]
                    if name in ('biased','balanced'):
                        # The common mode changes, but identical foundations
                        # leave the opening and tie response invariant.
                        if kind=='flare' and mm!=5:
                            other=cases[f'{mm}_flare_balanced_{sign:+}']
                            for field in ('edge_opening_um','tie_travel_um','tension_MPa'):
                                assert np.allclose(row[field],other[field],rtol=0,atol=.0001)


def audit(insert,support,stage):
    path=bond.STAGE if stage else bond.REPORT
    report=load(path)
    validate(report,insert,support)
    if stage:
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: assert report==bond.study(insert,support),'Restage the two-cover solution'
        finally: sys.path.pop(0)
    return {'tests/validation/bond.json':sha(path),'tests/test_bond.py':sha('tests/test_bond.py')}
