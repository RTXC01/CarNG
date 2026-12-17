"""Validate committed saddle evidence and compare a fresh background build."""
import sys
from pathlib import Path
from PIL import Image,ImageChops
from saddle import (ROOT,WORK,REPORT,P,TRIALS,load,sha,np,study)
from saddle_layout import H,TOP,WIDTH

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
                if name=='free':
                    assert g is None and not any(p)
                else:
                    assert len(g)==4 and min(g)>=0 and max(p*g)==0
                assert 0<=r['residual']<1e-4 and 0<=r['imbalance_N']<.001
                assert 0<=r['work_error_J']<1e-6 and r['clamp_min_N']>0
                assert (r['peak_shear_MPa']==0)==(name in ('slip','balanced'))
                assert r['peak_peel_MPa']>100 and min(r['peak_mm'])>0
            nominal=row('fork')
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
        for view in VIEWS:
            a,b=[Image.open(path/(view+'.png')).convert('RGB') for path in (WORK,ROOT/'renders/saddle')]
            assert ImageChops.difference(a,b).getbbox() is None,view
    print('Saddle geometry, normals, UVs, mass and fit matched.')
