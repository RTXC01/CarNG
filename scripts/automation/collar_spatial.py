"""Spatial fit and individual screw draw variations on the 4.5 kN reference."""
from itertools import product
import sys,json
from collar_window import (assemble,flexible,run,WORK,ROOT,C,np,SPAN,STATIONS,X,
                           load,sha,metrics)
from flange_layout import PITCH

PATH='tests/validation/collar_spatial.json'
TEMP=(-50,0,100)
INPUTS=('scripts/automation/collar_spatial.py','scripts/automation/collar_load.py',
        'scripts/automation/collar_window.py','tests/validation/flange_load.json',
        'engineering/powertrain/collar.json','engineering/powertrain/flange.json')


def profiles(nodes):
    # Axes lower/upper, X, inner/outer. +5 um is recessed, -5 um proud.
    x=np.linspace(-SPAN/2,SPAN/2,nodes)
    base=np.ones((2,nodes,2))
    fit={'proud':-base,'flat':np.zeros_like(base),'recess':base}
    for side,row in enumerate(('lower','upper')):
        for half in (.5,1.):
            r=-base.copy()
            r[side]=np.cos(np.pi*np.clip(x/(PITCH*half),-1,1))[:,None]
            fit[row+('_short' if half==.5 else '_wide')]=r
    fit['crossfall']=base*np.array([-1.,1.])
    fit['twist']=fit['crossfall']*np.array([1.,-1.])[:,None,None]*(2*x[None,:,None]/SPAN)
    fit['wave']=base*np.cos(np.pi*x/PITCH)[None,:,None]
    return {name:5e-6*v.ravel() for name,v in fit.items()}


def patterns():
    equal=np.ones(10)
    alt=np.tile([1,-1],5)
    lower=equal.copy()
    lower[2]=-1
    upper=equal.copy()
    upper[7]=-1
    return dict(low=-equal,nominal=0*equal,high=equal,alternating=alt,
                opposite=-alt,lower_weak=lower,upper_weak=upper)


def compression(face):
    # Share boundary forces equally. End stations already have half tributaries.
    u=np.array(face).sum(2)
    sub=(u.shape[1]-1)//5
    totals=u[:,:-1].reshape(2,5,sub).sum(2)
    totals[:,-1]+=u[:,-1]
    boundary=u[:,sub:-1:sub]/2
    totals[:,1:]-=boundary
    totals[:,:-1]+=boundary
    assert abs(totals.sum()-u.sum())<1e-5
    return totals.ravel()


def sweep(stage):
    ref=load('tests/validation/flange_load.json')
    path=WORK/'seats.json' if stage else ROOT/'tests/validation/collar_seats.json'
    lands=load(path)['collar']['seats']
    cases={}
    for void in (False,True):
        a=assemble(2,ref['corner'],void,12,.65)
        contact=flexible(a,lands,64,96,64)
        for temp,sign in product(TEMP,(-1,1)):
            for mode,gap in profiles(a['nodes']).items():
                for name,pattern in patterns().items():
                    draw=4500*(1+.15*pattern)
                    inputs=(temp,draw/C['trial_draw_N'],gap,.55)
                    v=run(a,contact,ref['centroid'],sign,None,inputs=inputs)
                    key=f'{int(void)}/{temp}/{sign}/{mode}/{name}'
                    pitches=compression(v['face_N'])
                    m=metrics(v)
                    assert abs(pitches.min()-m[2])<.00006
                    cases[key]=dict(pitch_N=pitches.round(5).tolist(),bolt_N=v['force_N'],
                                    seat_MPa=m[3],combined_MPa=m[4],thread_MPa=m[5],
                                    open_points=m[6],local_MPa=m[7],global_MPa=m[8])
            print('Spatial fit',void,temp,sign,len(cases),flush=True)
        del a
    return dict(seats=sha(path),inputs={p:sha(p) for p in INPUTS},cases=cases)


def validate(data,seats,window):
    assert data['inputs']=={p:sha(p) for p in INPUTS} and data['seats']==sha(seats)
    cases=data['cases']
    assert len(cases)==840
    ref={tuple(r[:7]):r[7:] for r in window['rows']}
    control={'low':85,'high':115}
    gaps={'proud':-5,'flat':0,'recess':5}
    for void,temp,sign,mode,name in product((0,1),TEMP,(-1,1),profiles(61),patterns()):
        v=cases[f'{void}/{temp}/{sign}/{mode}/{name}']
        bolts,pitches=v['bolt_N'],v['pitch_N']
        assert len(bolts)==len(pitches)==10 and min(bolts)>0 and min(pitches)>=0
        assert 0<=v['open_points']<=244 and v['global_MPa']>=v['local_MPa']>0
        assert v['seat_MPa']>0 and v['combined_MPa']>0 and v['thread_MPa']>0
        if mode in gaps and name in control and temp!=0:
            expected=ref[void,1,4500,gaps[mode],temp,control[name],sign]
            actual=[min(bolts),max(bolts),min(pitches),v['seat_MPa'],v['combined_MPa'],
                    v['thread_MPa'],v['open_points'],v['local_MPa'],v['global_MPa']]
            assert np.max(abs(np.subtract(expected,actual)))<.00011


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    stage='--stage' in sys.argv
    data=sweep(stage)
    validate(data,WORK/'seats.json' if stage else ROOT/'tests/validation/collar_seats.json',
             load(WORK/'window.json' if stage else 'tests/validation/collar_window.json'))
    if stage: (WORK/'spatial.json').write_text(json.dumps(data,allow_nan=False)+'\n')
    else: assert data==load(PATH)
