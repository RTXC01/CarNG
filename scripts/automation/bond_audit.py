"""Cross-check scalars from the two-cover solver and replay before promotion."""
import sys
import bond
from bond import (ROOT, R, T, E, J, S, AXES, CENTER, VARIANTS, np, annulus,
                  reactions, joint, load, sha)
from transfer import H


def validate_annulus(record,insert):
    for key in ('master','source','product'):
        assert record[key]==insert[key]
    assert record['radius_mm']==bond.RADIUS*1000
    assert set(record['faces'])=={'primary','gearbox','stratos_shell_fore','stratos_shell_aft'}
    bounds=record['radial_lower_mm']
    assert set(bounds)=={'film','return_flare_fore','return_flare_aft','output_flare_fore','output_flare_aft'}
    for k,v in bounds.items():
        assert 0<v<=min(case['min_sampled_mm'][k] for case in insert['sweep']['travel'].values())
    for face in record['faces'].values():
        assert face['hits']==360 and 0<=face['max_error_um']<1
        lo,hi=face['measured_radius_mm']
        assert lo<=hi and max(abs(lo-record['radius_mm']),abs(hi-record['radius_mm']))<.001


def check_split(row,key,taper,void):
    low,high=row['plate_edge_sum_um']
    assert low<0<high
    changes=np.array(row['film_change_um'])
    stress=np.array([-row['compression_MPa'],row['tension_MPa']])*1e6
    # Thickness at the stress extremum bounds each deformation extremum.
    deviation=abs(taper)*R['thickness_variation']
    assert changes.shape==(2,)
    assert np.all(abs(changes-1e6*R['film']*stress/R[key])<=1e6*deviation*abs(stress)/R[key]+.0001)
    assert low<changes[0]<0<changes[1]<high
    # Uniform thickness makes the stress and displacement extrema coincide
    # on bonded strips. A partially covered node can also carry bare contact.
    if taper==0:
        wall=(2*bond.DEPTH-R['film'])*(T-2*R['bevel'])/(E*T)
        extrema=changes+1e6*wall*stress
        expected=[*extrema,*(a[2] for a in row['bare_strips'])]
        assert np.allclose([low,high],[min(expected),max(expected)],atol=.0001,rtol=0)
    bare=row['bare_strips']
    if not void:
        assert bare==[] and row['bare_gap_um'] is None
        return
    x,width,edge,force,gap=np.array(bare).T
    assert min(width)>0 and abs(sum(width)-R['defect_length']*1000)<1e-5
    assert all(np.diff(x)>0) and min(force)>=0 and min(gap)>=0
    assert abs(sum(force)-row['contact_N'])<.0001
    assert np.count_nonzero(force)==row['contact_nodes']
    assert max(force*gap)<.001 and row['bare_gap_um']==[min(gap),max(gap)]
    assert low-.0001<=min(edge)<=max(edge)<=high+.0001
    # Compression of both returns restores part of the closing movement.
    assert taper==0
    expected=1e6*R['film']+edge+force*(2*bond.DEPTH-R['film'])*1e9/(E*T*width)
    assert np.allclose(gap,expected,rtol=0,atol=.0001)


def validate(data,insert,support):
    assert data['restraint_radius_mm']==1000*R['restraint_radius']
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
                    check_split(row,key,taper,void)
                    if name=='balanced':
                        assert row['gradients_mrad'][0]==row['gradients_mrad'][1]
                        assert row['center_um'][0]==row['center_um'][1]
                    if name in ('biased','balanced'):
                        # The common mode changes, but identical foundations
                        # leave the opening and tie response invariant.
                        if kind=='flare' and mm!=5:
                            other=cases[f'{mm}_flare_balanced_{sign:+}']
                            for field in ('plate_edge_sum_um','film_change_um','tie_travel_um','tension_MPa'):
                                assert np.allclose(row[field],other[field],rtol=0,atol=.0001)


def audit(insert,support,stage):
    path=bond.STAGE if stage else bond.REPORT
    record=path.parent/'annulus.json'
    validate_annulus(load(record),insert)
    report=load(path)
    validate(report,insert,support)
    if stage:
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: assert report==bond.study(insert,support),'Restage the two-cover solution'
        finally: sys.path.pop(0)
    return {'tests/validation/annulus.json':sha(record),'tests/inspect_annulus.py':sha('tests/inspect_annulus.py'),
            'tests/validation/bond.json':sha(path),'tests/test_bond.py':sha('tests/test_bond.py')}
