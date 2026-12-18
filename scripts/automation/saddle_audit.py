"""Validate committed saddle evidence and compare a fresh background build."""
import sys
from pathlib import Path
from PIL import Image,ImageChops
from saddle import (ROOT,WORK,REPORT,P,TRIALS,load,sha,np,study)
from saddle_layout import H,TOP,WIDTH
from joints import REINFORCEMENT

VIEWS='fork raking underside side released anchor installed overlay nose'.split()
ASSETS={'source':'blender/master/STRATOS_SADDLE_SOURCE.blend',
        'product':'blender/production/STRATOS_SADDLE.blend'}


def validate(mesh,loads,insert,support):
    assert mesh['master']==insert['master'] and mesh['transfer']==insert['product']
    assert loads['model']==insert['geometry_sha256']
    assert loads['corner_mm']==insert['case']['tangent_inset_mm']
    assert loads['centroid_mm']==support['cases']['fine']['summary']['centroid_mm']
    for name,digest in loads['inputs'].items(): assert sha(name)==digest,name
    assert mesh['penetration_detected'] and mesh['swept_boxes']==13 and mesh['screened']>1000
    assert mesh['tube_sweep_reserve_mm']>=.35
    assert {'CV housing','Cassette bracket','stratos_shell_aft','stratos_shell_fore'}<=set(mesh['nearby'])
    faces=mesh['shoe_faces']
    assert set(faces)=={'shell_fore','shell_aft','bond'}
    for key,face in faces.items():
        film=key=='bond'
        expected=1e6*REINFORCEMENT['bevel'] if film else 0
        assert face['role']==('clear' if film else 'vertical seat')
        assert face['pairs']==(17 if film else 68)
        lo,hi=face['signed_um']
        assert expected-1<face['plane_um']<=lo+.5 and expected-1<lo<=hi<expected+1
    part=mesh['parts']
    assert set(part)=={'stratos_'+n for n in ('shoe','fork','anchor_0','anchor_1','ring_0','ring_1')}
    assert mesh['sweep_triangles']==part['stratos_fork']['triangles']
    assert sum(o['triangles'] for o in part.values())==5002
    assert abs(sum(o['kg'] for o in part.values())-1.833974)<.00001
    assert mesh['uv']['overlaps']==0 and mesh['uv']['minimum']>0 and .3<mesh['uv']['area']<1
    assert mesh['rays']==280 and np.shape(mesh['pad_gap_um'])==(4,2)
    assert np.max(abs(np.array(mesh['pad_gap_um'])-1e6*P['cold_gap']))<.5
    assert len(mesh['anchors'])==2
    for a in mesh['anchors']:
        assert min(a['bore_margins_mm'])>.09 and len(a['bore_margins_mm'])==3
        assert abs(a['engagement_mm']-1000*(P['bolt_grip']-.002-P['arm_depth']))<.001
        assert abs(a['bottom_mm']+a['engagement_mm']-1000*P['tap_depth'])<.001
    margin=np.hypot(P['arm_offset']-WIDTH/2,H['rear_output'][2]-TOP)-H['joint_study']['outer_radius']
    assert margin>.003 and abs(mesh['cv_margin_mm']-1000*margin)<.0001
    cases=loads['cases']
    assert len(cases)==6*len(TRIALS)
    for mm in (5,3,2):
        for sign in (-1,1):
            def row(name): return cases[f'{mm}_{name}_{sign:+}']
            for name in TRIALS:
                r=row(name)
                p=np.array(r['pad_N'])
                g=r['gap_um']
                assert p.shape==(4,) and min(p)>=0
                assert r['fore_fraction']==TRIALS[name][0]
                if not TRIALS[name][2]:
                    assert g is None and not any(p)
                else:
                    assert len(g)==4 and min(g)>=0 and max(p*g)==0
                assert 0<=r['residual']<1e-4 and 0<=r['imbalance_N']<.001
                assert 0<=r['work_error_J']<1e-6 and r['clamp_min_N']>0
                assert (r['peak_shear_MPa']==0)==(name=='slip' or r['fore_fraction']==.5)
                assert r['peak_peel_MPa']>100*r['scale'] and min(r['peak_mm'])>0
                seat=np.array(r['shoe_N'])
                assert seat.shape==(2,) and min(seat)>=0
                if name.startswith('lifted'):
                    assert not any(seat) and r['shoe_gap_um'] is None and r['seat_MN_m'] is None
                else:
                    gap=r['shoe_gap_um']
                    assert len(gap)==2 and min(gap)>=0 and max(gap*seat)==0
                    assert r['seat_MN_m']=={'soft_seat':10,'stiff_seat':1000}.get(name,100)
                if not name.startswith(('above','below')): assert r['scale']==1
            for name in ('balanced','share_low','share_high','below','above','lifted'):
                on,off=row(name),row(name+'_free')
                assert on['scale']==off['scale'] and on['fore_fraction']==off['fore_fraction']
                if name in ('above','below'):
                    ratio=1.01 if name=='above' else .99
                    assert abs(max(off['approach_um'])-P['cold_gap']*1e6*ratio)<.001
                    assert abs(on['scale']*max(row('free')['approach_um'])-max(off['approach_um']))<.001
                inactive=name=='below' or (name in ('balanced','share_low') and sign==1)
                assert (sum(on['pad_N'])==0)==inactive
                if inactive:
                    assert all(on[f]==off[f] for f in ('peak_mm','center_um','shoe_N','approach_um'))
            nominal=row('fork')
            assert (min(nominal['shoe_N'])>0 if sign==1 else not any(nominal['shoe_N']))
            assert max(nominal['peak_mm'])<.6*max(row('free')['peak_mm'])
            assert np.allclose(nominal['pad_N'],np.roll(row('aft')['pad_N'],2),atol=.001)
            assert nominal['peak_mm']==row('aft')['peak_mm'][::-1]
            assert sum(v>0 for v in nominal['pad_N'])==(1 if sign==1 else 4)
            assert row('balanced')['pad_N'][:2]==row('balanced')['pad_N'][2:]


def audit(insert,support,stage):
    paths=[*ASSETS.values(),'tests/validation/saddle.json','tests/validation/saddle_load.json']
    files={p:WORK/Path(p).name if stage else ROOT/p for p in paths}
    mesh,loads=[load(files[p]) for p in paths[-2:]]
    validate(mesh,loads,insert,support)
    for k,path in ASSETS.items(): assert sha(files[path])==mesh[k]
    if stage:
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-10:]==VIEWS+['OK']
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: assert loads==study(True)
        finally: sys.path.pop(0)
    for name in VIEWS:
        p='renders/saddle/'+name+'.png'
        files[p]=WORK/Path(p).name if stage else ROOT/p
        with Image.open(files[p]) as im:
            assert im.size==(1200,900)
            im.verify()
    files['tests/test_saddle.py']=ROOT/'tests/test_saddle.py'
    from saddle_overlay import project
    directory=WORK if stage else ROOT/'renders/saddle'
    diagram=directory/'clearance.png'
    with Image.open(diagram) as im:
        expected=project(directory)
        assert im.size==expected.size and ImageChops.difference(im.convert('RGB'),expected).getbbox() is None
    files['renders/saddle/clearance.png']=diagram
    return {p:sha(file) for p,file in files.items()}


def compare_images(directory,reference):
    for view in [*VIEWS,'clearance']:
        with Image.open(directory/(view+'.png')) as a, Image.open(reference/(view+'.png')) as b:
            assert a.size==b.size and ImageChops.difference(
                a.convert('RGB'),b.convert('RGB')).getbbox() is None,view


if __name__=='__main__':
    assert __debug__
    insert=load('tests/validation/transfer.json')
    audit(insert,load('tests/validation/support.json'),False)
    before=load('tests/validation/saddle.json')
    after=load(WORK/'saddle.json')
    for key,path in ASSETS.items():
        assert after.pop(key)==sha(WORK/Path(path).name)
        before.pop(key)
    assert before==after
    if '--render' in sys.argv:
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-10:]==VIEWS+['OK']
        compare_images(WORK,ROOT/'renders/saddle')
    print('Saddle geometry, normals, UVs, mass and fit matched.')
