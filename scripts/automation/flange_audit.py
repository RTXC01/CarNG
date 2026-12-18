"""Validate the reopened rails, calibrated overlay and paired patch sensitivities."""
from pathlib import Path
import sys
from PIL import Image,ImageChops
from evidence import sha,load
from flange_layout import ROOT,WORK,F,STATIONS,SIDES,np
from flange_load import TRIALS,PATHS,BOLTS,clamps,study,limits,BOUND,compare_replay
from flange_overlay import diagram

VIEWS='detail raking nuts end exploded lower assembly elevation'.split()
ASSETS={'source':'blender/master/STRATOS_FLANGE_SOURCE.blend',
        'product':'blender/production/STRATOS_FLANGE.blend'}


def geometry(m,*,collar=False):
    assert m['screened']>=1022 and m['intrusion_detected']
    assert m['uv']['overlaps']==0 and m['uv']['minimum']>0 and (.27 if collar else .3)<m['uv']['area']<1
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
    assert sum(o['triangles'] for o in m['parts'].values())==(10776 if collar else 8216)
    assert abs(sum(o['kg'] for o in m['parts'].values())-(.524822 if collar else .504192))<1e-5


def mechanics(data,baseline):
    assert data['inputs']=={p:sha(p) for p in PATHS}
    assert abs(data['corner']*1000-baseline['corner_mm'])<1e-9
    assert abs(data['centroid']*1000-baseline['centroid_mm'])<1e-9
    cases=data['cases']
    assert data['hardware']==limits() and data['bound_N']==round(BOUND*F['preload_N'],3)
    runs=dict(TRIALS,**{'narrow_'+k:v for k,v in TRIALS.items() if v})
    assert len(cases)==12*len(runs)
    for mm in (5,3,2):
        for sign in (-1,1):
            base=baseline['cases'][f'{mm}_fork_{sign:+}']
            for state in ('full','void'):
                def row(name): return cases[f'{mm}_{state}_{name}_{sign:+}']
                control,wide,narrow=map(row,('control','rail','narrow_rail'))
                for name,args in runs.items():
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
                        face=np.array(r['face_N'])
                        assert face.shape==(BOLTS,2) and face.min()>=0
                        assert max(abs(pressure-face.sum(1)))<.002
                        assert max(abs(np.array(r['prying_Nm'])-.00475*(face[:,0]-face[:,1])))<.000011
                        for kind,area in data['hardware']['area_mm2'].items():
                            assert abs(r['demand_MPa'][kind]*area-max(tension))<.001
                        assert abs(min(limits()['limit_N'].values())-max(tension)-r['margin_N'])<.001
                        assert len(r['seat_tilt_mrad'])==BOLTS
                        for side,area in [('fore',58),('aft',41)]:
                            seat=r['seats'][side]
                            assert seat['site'].endswith('_'+side)
                            assert 0<seat['area_fraction']<=1 and abs(seat['offset_mm'])<6
                            assert seat['peak_MPa']>=max(tension)/area
                if state=='full':
                    for field in ('peak_peel_MPa','peak_mm','tilt_mrad','pad_N','shoe_N','peak_shear_MPa'):
                        assert base[field]==control[field],field
                    assert wide['local_peel_MPa']<.7*control['local_peel_MPa']
                    assert narrow['local_peel_MPa']>.95*control['local_peel_MPa']
                    assert wide['tilt_mrad'][0][1]>10
                elif sign>0:
                    assert control['local_peel_MPa']>narrow['local_peel_MPa']>wide['local_peel_MPa']
                else:
                    assert wide['bare_N']<narrow['bare_N']<control['bare_N']
                assert wide['peak_mm']==row('aft')['peak_mm'][::-1]
                for prefix in ('','narrow_'):
                    assert row(prefix+'hot')['preload_N']>wide['preload_N']>row(prefix+'cold')['preload_N']
                    assert min(map(min,row(prefix+'relaxed')['face_N']))==0
                    for trial in ('lower_hot','lower_cold'):
                        assert row(prefix+trial)['margin_N']>0
                    assert min(row(prefix+'lower_recess')['compression_N'])==0
                assert row('scatter_hot')['margin_N']<row('hot')['margin_N']<0
                assert row('lower_proud')['margin_N']<0


def service(record,mesh,*,collar=False):
    assert record['files']=={'STRATOS_'+key+'.blend':mesh[field] for key,field in
        [('MASTER','master'),('SADDLE','saddle'),('TRANSFER','transfer'),('COLLAR' if collar else 'FLANGE','product')]}
    assert record['sharp_bit']=={'head':0.} and record['tool_mm']==42 and record['cover_mm']==90
    assert len(record['access'])==BOLTS
    expected={'gearbox','primary','Cooling run','CV boot','CV housing','CV register','CV stub',
              'Sliding dog flange','Sliding dog sleeve','Fixed dog flange','Front dog input'}
    for group,n in [('Fixed lug',12),('Dog lug',12),('CV socket',6)]:
        expected.update(group+(f'.{i:03}' if i else '') for i in range(n))
    assert sorted(expected)==record['detached'] and expected<=set(record['external'])
    assert len(record['lands'])==len(record['handles'])==2*BOLTS
    for row in SIDES:
        for i in range(len(STATIONS)):
            for side,target in [('fore',57.92),('aft',40.72)]:
                key=f'{row}_{i}_{side}'
                land=record['lands'][key]
                coarse,fine=land['area_mm2']
                if collar:
                    assert abs(coarse-fine)<.25 and abs(fine-129.45)<.03
                else:
                    assert abs(coarse-fine)<.1 and abs(fine-target)<.05
                assert len(land['rows'])==(640 if collar else 480) and min(land['rows'])>=0
                assert abs(sum(land['rows'])*.025**2-fine)<1e-8
                handle=record['handles'][key]
                assert 'stratos_shell_'+side in handle['full']
                assert handle['outward']==(['Belly pan','Bulkhead.009'] if row=='lower' and side=='fore' else [])
    for row in SIDES:
        for i in range(len(STATIONS)):
            r=record['access'][f'{row}_{i}']
            assert r['triangles']==([108,120,328,452] if collar else [108,120,200,324])
            for k in ('driver','socket','nut_out','screw_out'): assert r[k]=={}
            if row=='upper': assert 1.99<r['primary']['primary']<3.61
            else: assert not r['primary']
    for k,n in [('fore',13744),('aft',13672)]:
        pack=record['packs'][k]
        assert pack['parts']==21 and pack['triangles']==n
        assert pack['opposite']==pack['rotors']==pack['disconnected']=={}
        assert 'primary' not in pack['vehicle']
    front=record['packs']['fore']['vehicle']
    rear=record['packs']['aft']['vehicle']
    assert abs(front['Fixed dog flange']-34)<.001 and abs(front['Cooling run']-76.311)<.001
    assert rear['gearbox']==rear['CV register']==.002


def audit(stage):
    paths=[*ASSETS.values(),'tests/validation/flange.json','tests/validation/flange_load.json']
    files={p:WORK/Path(p).name if stage else ROOT/p for p in paths}
    m,data=[load(files[p]) for p in paths[-2:]]
    geometry(m)
    service_path='tests/validation/flange_service.json'
    files[service_path]=WORK/'service.json' if stage else ROOT/service_path
    service(load(files[service_path]),m)
    assert data['service_sha256']==sha(files[service_path])
    for key,path in ASSETS.items(): assert m[key]==sha(files[path])
    directory=ROOT/('builds/saddle' if stage else 'tests/validation')
    saddle=load(directory/'saddle.json')
    assert m['master']==saddle['master'] and m['transfer']==saddle['transfer'] and m['saddle']==saddle['product']
    mechanics(data,load(directory/'saddle_load.json'))
    directory=WORK if stage else ROOT/'renders/flange'
    for name in VIEWS+['access','blocked','bench']:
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
        assert (WORK/'service.log').read_text(encoding='utf8').splitlines()[-3:]==['blocked','bench','OK']
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-9:]==VIEWS+['OK']
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try: compare_replay(data,study(True))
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
    actual=load(WORK/'service.json')
    expected=load('tests/validation/flange_service.json')
    assert actual['files'].pop('STRATOS_FLANGE.blend')==sha(WORK/'STRATOS_FLANGE.blend')
    expected['files'].pop('STRATOS_FLANGE.blend')
    assert actual==expected
    if '--render' in sys.argv:
        assert (WORK/'service.log').read_text(encoding='utf8').splitlines()[-3:]==['blocked','bench','OK']
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-9:]==VIEWS+['OK']
        for view in VIEWS+['access','blocked','bench']:
            with Image.open(WORK/(view+'.png')) as im, Image.open(ROOT/'renders/flange'/(view+'.png')) as ref:
                assert im.size==ref.size and ImageChops.difference(im.convert('RGB'),ref.convert('RGB')).getbbox() is None
    print('Flange geometry and fit matched.')
