"""Per-strip change of film centroid, wall section and seat response."""
import sys,json
from functools import lru_cache,partial
from return_layout import D,CENTER,ROOT,np,depth,H,BREAK
from saddle import E,J,T,DEPTH,R
from collar_spatial import (load,assemble,flexible,run,compression,profiles,patterns,C)

WORK=ROOT/'builds/return'


@lru_cache(None)
def strip(corner,extra,stiff=True):
    """Integrate by virtual work at the new film centroid. Rigid root offset.
    With stiff=False only widen the film and offset the resultants.
    """
    r,d=corner-T/2,DEPTH-T/2
    b=T+extra-2*BREAK
    arm=r+extra/2
    assert H<D['depth']<d-r
    interval=np.pi/256
    a=(np.arange(128)+.5)*interval
    radial=r*np.sin(a)
    y=d-r*(1-np.cos(a))
    dl=np.full(len(a),r*interval)
    thick=np.full(len(a),T)
    for start,end,added in [(D['depth'],d-r,0),(H,D['depth'],extra if stiff else 0)]:
        a=np.r_[a,np.pi/2,np.pi/2]
        dl=np.r_[dl,[(end-start)/2]*2]
        y=np.r_[y,(start+end)/2+np.array([-1,1])*(end-start)/(2*np.sqrt(3))]
        radial=np.r_[radial,[r+added/2]*2]
        thick=np.r_[thick,[T+added]*2]
    halves=[]
    for sign in (-1,1):
        axial=np.array([np.cos(a),-sign*np.sin(a),np.zeros_like(a)])
        shear=np.array([sign*np.sin(a),np.cos(a),np.zeros_like(a)])
        bend=np.array([sign*y,arm-radial,np.ones_like(a)])
        flex=((axial*(dl/thick))@axial.T+
              (shear*(dl/thick))@shear.T*2*(1+J['nu'])*6/5+
              (bend*(12*dl/thick**3))@bend.T)/E
        flex[0,0]+=.1/(E*T)
        halves.append(flex)
    film=2*H*np.diag([2.7/b,1/b,12/b**3])/R['modulus_Pa']
    fore,aft=halves
    inv=np.linalg.inv(fore+aft+film)
    jump=np.array([[0,-d,0,d],[1,arm,1,arm],[0,1,0,1]])
    m,n=np.array([[1.,0,.005],[1.,0,-.005]])
    L=np.column_stack([fore@m,-aft@n])
    G=np.diag([m@fore@m,n@aft@n])-L.T@inv@L
    U=np.array([[0,d-.005,0,0],[0,0,0,d-.005]])+L.T@inv@jump
    return jump.T@inv@jump,inv@jump,U,G,inv@L,b


def sections(corner,intervals,*,stiff=True):
    axis,side,lo,hi=np.array(intervals).T
    drop=depth(CENTER[0]+(lo+hi)/2)
    ids=np.flatnonzero((axis==1)&(side<0)&(drop>0))
    values=[strip(corner,float(drop[i]),stiff) for i in ids]
    return (ids,*(np.array(t) for t in zip(*values)))


def record(v):
    keep='tilt_mrad peak_peel_MPa local_MPa edge station_mm shoe_N pad_N force_N open_faces output_MPa output_x_mm seat_lift_mm residual_N balance_N work_nJ recovery_pm'.split()
    row={k:v[k] for k in keep if k in v}
    row.update(pitch_N=compression(v['face_N']).round(5).tolist(),
               combined_MPa=max(v['combined_MPa']),seat_MPa=max(v['pressure_MPa']))
    return row


def study():
    ref=load('tests/validation/flange_load.json')
    lands=load('tests/validation/collar_seats.json')['collar']['seats']
    cases={}
    for mm,sub in [(5,4),(3,8),(2,12),(2,18),(2,24)]:
        for void in (False,True):
            for design,model in [('stock',None),('step',sections),('soft',partial(sections,stiff=False))]:
                if design=='soft' and sub!=12: continue
                if sub>12 and void: continue
                a=assemble(mm,ref['corner'],void,sub,.65,return_sections=model)
                for bands in ([64,100] if sub>=12 else [16 if sub==4 else 36]):
                    pads=flexible(a,lands,bands,96,64)
                    def solve(name,sign,temp,scatter,gap,share=.55):
                        inputs=(temp,scatter,gap,share)
                        v=run(a,pads,ref['centroid'],sign,None,inputs=inputs)
                        key=f'{design}/{sub}/{bands}/{int(void)}/{sign}/{name}'
                        cases[key]=record(v)
                    for sign in (-1,1):
                        solve('nominal',sign,0,1,0)
                        if sub==12:
                            solve('hot',sign,100,1.15,-20e-6)
                            solve('balanced',sign,0,1,0,.50)
                    wave=profiles(a['nodes'])['wave']
                    for amp in (5,2):
                        solve(f'wave{amp}',-1,-50,4500*.85/C['trial_draw_N'],wave*(1 if amp==5 else D['fit_amplitude']/5e-6))
                print(design,sub,void,len(cases),flush=True)
                del a
    return cases


def sensitivity():
    """Clock a 56 mm wave, vary individual loads, and refine the plate separately."""
    from flange_layout import PITCH,WIDTH
    ref=load('tests/validation/flange_load.json')
    lands=load('tests/validation/collar_seats.json')['collar']['seats']
    cases={}
    for mm,sub,void in [(2,24,False),(2,12,True),(1.5,12,True)]:
        a=assemble(mm,ref['corner'],void,sub,.65,return_sections=sections)
        pads=flexible(a,lands,64,96,64)
        if void:
            for sign in (-1,1):
                cases[f'{mm}/{sign}']=record(run(a,pads,ref['centroid'],sign,'nominal'))
        else:
            x=np.linspace(-WIDTH/2,WIDTH/2,a['nodes'])
            for phase in range(8):
                field=np.cos(np.pi*x/PITCH+phase*np.pi/4)
                wave=(np.ones((2,len(x),2))*field[None,:,None]).ravel()
                for amp in (5,2):
                    for boost in (0,500):
                        draw=np.full(10,4500.)
                        draw[2]+=boost
                        for name in ('low','lower_weak','high'):
                            scatter=draw*(1+.15*patterns()[name])/C['trial_draw_N']
                            temp=100 if name=='high' else -50
                            for sign in (-1,1):
                                inputs=(temp,scatter,wave*(5e-6 if amp==5 else D['fit_amplitude']),.55)
                                v=run(a,pads,ref['centroid'],sign,None,inputs=inputs)
                                cases[f'{phase}/{amp}/{boost}/{name}/{sign}']=record(v)
                print('wave',phase,len(cases),flush=True)
        del a
    return cases


def paired():
    """Both center screws at 5 kN reference, all others at 4.5 kN."""
    ref=load('tests/validation/flange_load.json')
    lands=load('tests/validation/collar_seats.json')['collar']['seats']
    cases={}
    draw=np.full(10,4500.)
    draw[[2,7]]=5000.
    for sub in (12,24,36):
        a=assemble(2,ref['corner'],False,sub,.65,return_sections=sections)
        for bands in (64,100):
            pads=flexible(a,lands,bands,96,64)
            for name in ('low','high','lower_weak','upper_weak'):
                scatter=draw*(1+.15*patterns()[name])/C['trial_draw_N']
                for sign in (-1,1):
                    for mode in ('wave','lower_wide','upper_wide'):
                        gap=profiles(a['nodes'])[mode]
                        inputs=(100 if name=='high' else -50,scatter,gap,.55)
                        v=run(a,pads,ref['centroid'],sign,None,inputs=inputs)
                        r=record(v)
                        # Number of stations open along both transverse lines.
                        face=np.array(v['face_N'])
                        r['dry_stations']=(face.sum(2)<=1e-6).sum(1).tolist()
                        cases[f'{sub}/{bands}/{name}/{sign}/{mode}']=r
            print('paired',sub,bands,len(cases),flush=True)
        del a
    return cases


STUDIES={'paired':paired,'sensitivity':sensitivity,'cases':study}
LOAD_FILES=['engineering/powertrain/return.json','engineering/powertrain/saddle.json',
            'engineering/powertrain/joints.json','engineering/powertrain/collar.json',
            'engineering/powertrain/flange.json','engineering/powertrain/transfer.json',
            'engineering/hardpoints.json','engineering/vehicle_spec.json',
            'tests/validation/collar_seats.json','tests/validation/flange_load.json']
LOAD_FILES+=['scripts/automation/'+k+'.py' for k in ('return_layout','return_load',
             'collar_load','collar_spatial','collar_window','flange_layout','flange_load',
             'saddle','saddle_layout','joints','bond','housing','support','transfer',
             'section','linkage')]


def load_inputs():
    from evidence import sha
    return {f:sha(f) for f in LOAD_FILES}


def package(name):
    before=load_inputs()
    cases=STUDIES[name]()
    assert load_inputs()==before
    return dict(inputs=before,cases=cases)


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    WORK.mkdir(exist_ok=True)
    for name in STUDIES:
        if len(sys.argv)>1 and name not in sys.argv[1:]: continue
        (WORK/(name+'.json')).write_text(json.dumps(package(name),indent=2,allow_nan=False)+'\n')
