"""Validate the reopened rails, calibrated overlay and paired patch sensitivities."""
from pathlib import Path
import sys
from PIL import Image,ImageChops
from evidence import sha,load
from flange_layout import ROOT,WORK,F,STATIONS,SIDES,np
from flange_load import TRIALS,PATHS,BOLTS,clamps,study
from flange_overlay import diagram

VIEWS='detail raking nuts end exploded lower assembly elevation'.split()
ASSETS={'source':'blender/master/STRATOS_FLANGE_SOURCE.blend',
        'product':'blender/production/STRATOS_FLANGE.blend'}


def geometry(m):
    assert m['screened']>=1022 and m['intrusion_detected']
    assert m['uv']['overlaps']==0 and m['uv']['minimum']>0 and .3<m['uv']['area']<1
    assert len(m['joints'])==BOLTS and len(m['access'])==2*BOLTS
    parts=set()
    for j,label in enumerate(SIDES):
        assert abs(m[label+'_relief_um']-850)<1
        for tag in ('fore','aft'):
            name=f'stratos_rail_{label}_{tag}'
            parts.add(name)
            n,lo,hi=m['roots'][name]
            assert n==175 and -1<lo<=hi<1
        for i,x in enumerate(STATIONS):
            parts.update(f'stratos_{kind}_{label}_{i}' for kind in ('clamp','lock'))
            row=m['joints'][j*len(STATIONS)+i]
            assert row['row']==label and abs(x*1000-row['x_mm'])<.001
            assert row['face_pairs']==72 and 0<=row['max_error_um']<1
            assert abs(row['protrusion_mm']-1000*(F['grip']-2*F['depth']-F['nut_depth']))<.001
            for key,margin in zip(('bore','bore','thread'),row['bore_mm'],strict=True):
                expected=1000*(F[key]-F['shank'])*np.cos(np.pi/16)
                assert abs(margin-expected)<.001
            assert m['access'][f'{label}_{i}_fore']==(['primary'] if label=='upper' else [])
            assert m['access'][f'{label}_{i}_aft']==[]
    assert set(m['parts'])==parts
    assert sum(o['triangles'] for o in m['parts'].values())==8216
    assert abs(sum(o['kg'] for o in m['parts'].values())-.504192)<1e-5


def mechanics(data,baseline):
    assert data['inputs']=={p:sha(p) for p in PATHS}
    assert abs(data['corner']*1000-baseline['corner_mm'])<1e-9
    assert abs(data['centroid']*1000-baseline['centroid_mm'])<1e-9
    cases=data['cases']
    assert len(cases)==12*(len(TRIALS)+1)
    for mm in (5,3,2):
        for sign in (-1,1):
            base=baseline['cases'][f'{mm}_fork_{sign:+}']
            for state in ('full','void'):
                def row(name): return cases[f'{mm}_{state}_{name}_{sign:+}']
                control,wide,narrow=map(row,('control','rail','narrow'))
                for name,args in dict(TRIALS,narrow=TRIALS['rail']).items():
                    r=row(name)
                    assert 0<r['steps']<60 and 0<=r['residual']<1e-4 and 0<=r['balance']<1e-3
                    assert 0<=r['work_error_J']<1e-6 and 0<=r['recovery_m']<1e-10
                    assert 0<=r['edge_error_m']<1e-10
                    assert r['tie_min_N']>0 and r['peak_peel_MPa']>=r['local_peel_MPa']>0
                    assert r['fraction']==(args[-1] if args else .55)
                    if state=='full':
                        assert r['bare_gap_um'] is None and r['bare_N']==0
                    else:
                        lo,hi=r['bare_gap_um']
                        assert 0<=lo<=hi and hi>0
                        assert (lo==0 and r['bare_N']>0) if sign<0 else (lo>0 and r['bare_N']==0)
                    if args:
                        kb,km,preload,_=clamps(*args[:2])
                        assert abs(preload-r['preload_N'])<1e-5
                        tension,pressure,pull=[np.array(r[k+'_N']) for k in ('tension','compression','pull')]
                        assert tension.shape==pressure.shape==pull.shape==(BOLTS,)
                        assert min(tension)>=0 and min(pressure)>=0
                        assert max(abs(pull-tension+pressure))<.002
                        motion=np.where(tension>0,(tension-preload)/kb,(preload-pressure)/km)
                        assert max(abs(np.maximum(preload-km*motion,0)-pressure))<.002
                        assert max(abs(np.maximum(preload+kb*motion,0)-tension))<.002
                if state=='full':
                    for field in ('peak_peel_MPa','peak_mm','tilt_mrad','pad_N','shoe_N','peak_shear_MPa'):
                        assert base[field]==control[field],field
                    assert wide['local_peel_MPa']<.45*control['local_peel_MPa']
                    assert narrow['local_peel_MPa']>.95*control['local_peel_MPa']
                    assert wide['tilt_mrad'][0][1]>10
                elif sign>0:
                    assert narrow['local_peel_MPa']>control['local_peel_MPa']>wide['local_peel_MPa']
                    assert wide['local_peel_MPa']>.95*control['local_peel_MPa']
                else:
                    assert wide['bare_N']>1.8*control['bare_N']
                assert wide['peak_mm']==row('aft')['peak_mm'][::-1]
                assert row('hot')['preload_N']>wide['preload_N']>row('cold')['preload_N']
                assert min(row('relaxed')['compression_N'])==0 and min(row('relaxed')['tension_N'])==0
                for other in ('cold','hot','settled'):
                    assert row(other)['peak_mm']==wide['peak_mm']
                    assert min(row(other)['compression_N'])>0


def audit(stage):
    paths=[*ASSETS.values(),'tests/validation/flange.json','tests/validation/flange_load.json']
    files={p:WORK/Path(p).name if stage else ROOT/p for p in paths}
    m,data=[load(files[p]) for p in paths[-2:]]
    geometry(m)
    for key,path in ASSETS.items(): assert m[key]==sha(files[path])
    directory=ROOT/('builds/saddle' if stage else 'tests/validation')
    saddle=load(directory/'saddle.json')
    assert m['master']==saddle['master'] and m['transfer']==saddle['transfer'] and m['saddle']==saddle['product']
    mechanics(data,load(directory/'saddle_load.json'))
    directory=WORK if stage else ROOT/'renders/flange'
    for name in VIEWS+['access']:
        p='renders/flange/'+name+'.png'
        files[p]=directory/Path(p).name
        with Image.open(files[p]) as im:
            if name=='access':
                assert im.size==(1740,900)
                assert ImageChops.difference(im.convert('RGB'),diagram(directory,m)).getbbox() is None
            else:
                assert im.size==(1200,900)
                im.verify()
    files['tests/test_flange.py']=ROOT/'tests/test_flange.py'
    if stage:
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-9:]==VIEWS+['OK']
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: assert data==study(True)
        finally: sys.path.pop(0)
    return {p:sha(f) for p,f in files.items()}


if __name__=='__main__':
    assert __debug__
    audit(False)
    a,b=load('tests/validation/flange.json'),load(WORK/'flange.json')
    for key,path in ASSETS.items():
        assert b.pop(key)==sha(WORK/Path(path).name)
        a.pop(key)
    assert a==b
    if '--render' in sys.argv:
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-9:]==VIEWS+['OK']
        for view in VIEWS+['access']:
            with Image.open(WORK/(view+'.png')) as im, Image.open(ROOT/'renders/flange'/(view+'.png')) as ref:
                assert im.size==ref.size and ImageChops.difference(im.convert('RGB'),ref.convert('RGB')).getbbox() is None
    print('Flange geometry and fit matched.')
