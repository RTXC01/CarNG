"""Supplementary cross-check of the paired-center comparison at translated gaps."""
from pathlib import Path
import sys,json
from itertools import product
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'scripts/automation'),str(root/'builds/solver')]
from evidence import sha,load
from return_load import assemble,flexible,run,sections,patterns,profiles,np,C,WORK
from flange_layout import WIDTH,PITCH
from collar_spatial import compression,TEMP

OUTPUT='tests/validation/return_grid.json'
FILES=['tests/inspect_return_grid.py','tests/validation/return.json','tests/validation/return_paired.json',
       'tests/validation/collar_seats.json','tests/validation/flange_load.json',
       'engineering/powertrain/return.json','engineering/powertrain/saddle.json',
       'engineering/powertrain/joints.json','engineering/powertrain/collar.json',
       'engineering/powertrain/flange.json','engineering/powertrain/transfer.json',
       'engineering/hardpoints.json','engineering/vehicle_spec.json']
FILES+=['scripts/automation/'+k+'.py' for k in ('return_layout','return_load','collar_load',
        'collar_spatial','collar_window','flange_layout','flange_load','saddle','saddle_layout',
        'joints','bond','housing','support','transfer','section','linkage')]


STAGED={'tests/validation/return.json':WORK/'return.json',
        'tests/validation/return_paired.json':WORK/'paired.json'}


def inputs(stage=False):
    return {f:sha(STAGED[f] if stage and f in STAGED else f) for f in FILES}


def gaps(nodes):
    base=profiles(nodes)
    x=np.linspace(-WIDTH/2,WIDTH/2,nodes)
    for i in range(1,8):
        wave=np.cos(x*np.pi/PITCH+i*np.pi/4)
        base[f'phase{i}']=np.repeat(np.tile(wave,2),2)*5e-6
    return base


def evaluate(stage=False):
    files=inputs(stage)
    cases={}
    ref=load('tests/validation/flange_load.json')
    lands=load('tests/validation/collar_seats.json')['collar']['seats']
    paired=load(WORK/'paired.json' if stage else 'tests/validation/return_paired.json')['cases']
    center=np.full(10,4500.)
    center[[2,7]]=5000.
    for void in (False,True):
        for sub in (12,36):
            a=assemble(2,ref['corner'],void,sub,.65,return_sections=sections)
            pads=flexible(a,lands,64,96,64)
            fields=gaps(a['nodes'])
            if sub==12:
                trials=product(TEMP,(-1,1),fields,patterns())
            else:
                # Replay the least-compressed condition per pitch and the
                # hottest demand per torque sense, separately for both films.
                prev={k:v for k,v in cases.items() if k.startswith(f'{int(void)}/12/')}
                keys={min(prev,key=lambda k:prev[k]['pitch_N'][i]) for i in range(10)}
                for sign in (-1,1):
                    by_sign={k:v for k,v in prev.items() if int(k.split('/')[3])==sign}
                    for m in ['combined_MPa','bolt_N','dry_fraction','seat_MPa']:
                        keys.add(max(by_sign,key=lambda k:by_sign[k][m]))
                trials=[]
                for key in sorted(keys):
                    _,_,temp,sign,name,scatter=key.split('/')
                    trials.append((int(temp),int(sign),name,scatter))
            for temp,sign,name,scatter in trials:
                draw=center*(1+.15*patterns()[scatter])/C['trial_draw_N']
                v=run(a,pads,ref['centroid'],sign,None,inputs=(temp,draw,fields[name],.55))
                face=np.array(v['face_N'])
                totals=compression(face)
                # Independent half weights on interior pitch boundaries.
                check=[]
                for row in face:
                    for i in range(5):
                        part=row[i*sub:(i+1)*sub+1].copy()
                        if i: part[0]/=2
                        if i!=4: part[-1]/=2
                        check.append(part.sum())
                assert max(abs(totals-check))<1e-6
                key=f'{int(void)}/{sub}/{temp}/{sign}/{name}/{scatter}'
                dry=face.sum(2)<=1e-6
                cases[key]=dict(pitch_N=totals.round(5).tolist(),bolt_N=max(v['force_N']),
                                combined_MPa=max(v['combined_MPa']),seat_MPa=max(v['pressure_MPa']),
                                dry_fraction=round(float(dry.mean()),6))
                control=f'{sub}/64/{scatter}/{sign}/{name}'
                if not void and control in paired and temp==(100 if scatter=='high' else -50):
                    assert paired[control]['pitch_N']==cases[key]['pitch_N']
                    assert paired[control]['dry_stations']==dry.sum(1).tolist()
                if len(cases)%100==0: print('Cases',len(cases),flush=True)
            print('Film loss',void,'subdivisions',sub,len(cases),flush=True)
            del a
    assert inputs(stage)==files
    return dict(inputs=files,cases=cases)


def validate(data,stage=False):
    assert data['inputs']==inputs(stage)
    coarse={f'{v}/12/{t}/{s}/{m}/{p}' for v,t,s,m,p in product((0,1),TEMP,(-1,1),gaps(61),patterns())}
    cases=data['cases']
    assert len(coarse)==1428 and coarse=={k for k in cases if k.split('/')[1]=='12'}
    expected_ref=set()
    for v in (0,1):
        prev={k:r for k,r in cases.items() if k.startswith(f'{v}/12/')}
        keys={min(prev,key=lambda k:prev[k]['pitch_N'][i]) for i in range(10)}
        for sign in (-1,1):
            by_sign={k:r for k,r in prev.items() if int(k.split('/')[3])==sign}
            for m in ['combined_MPa','bolt_N','dry_fraction','seat_MPa']:
                keys.add(max(by_sign,key=lambda k:by_sign[k][m]))
        expected_ref|={k.replace('/12/','/36/') for k in keys}
    assert set(cases)==coarse|expected_ref
    for v in (0,1):
        for sub in (12,36):
            batch={k:r for k,r in cases.items() if k.startswith(f'{v}/{sub}/')}
            print(v,sub,len(batch),min((min(r['pitch_N']),k) for k,r in batch.items()))
            for field in ('bolt_N','combined_MPa','seat_MPa','dry_fraction'):
                print(field,max((r[field],k) for k,r in batch.items()))
            for key,r in batch.items():
                assert len(r['pitch_N'])==10 and min(r['pitch_N'])>=0
                assert r['bolt_N']>0 and 0<=r['dry_fraction']<=1


if __name__=='__main__':
    assert __debug__
    stage='--stage' in sys.argv
    data=load(WORK/'grid.json' if stage else OUTPUT) if '--check' in sys.argv else evaluate(stage)
    validate(data,stage)
    if stage and '--check' not in sys.argv:
        (WORK/'grid.json').write_text(json.dumps(data,allow_nan=False)+'\n')
    elif not stage: assert data==load(OUTPUT)
