"""Recheck the spatial contact decision at three longitudinal resolutions."""
from pathlib import Path
import sys
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'scripts/automation'),str(root/'builds/solver')]
from collar_spatial import (load, assemble, flexible, profiles, run, compression, C)


def check():
    base=load('tests/validation/flange_load.json')
    lands=load('tests/validation/collar_seats.json')['collar']['seats']
    cases=load('tests/validation/collar_spatial.json')['cases']
    for sub in (12,18,24):
        pair=assemble(2,base['corner'],False,sub,.65)
        for count in (64,100):
            pads=flexible(pair,lands,count,96,64)
            for key in ('recess','lower_wide','wave'):
                gap=profiles(pair['nodes'])[key]
                inputs=(-50,4500*.85/C['trial_draw_N'],gap,.55)
                v=run(pair,pads,base['centroid'],-1,None,inputs=inputs)
                pitch=compression(v['face_N'])
                assert pitch.argmin()==2
                if sub==12 and count==64:
                    ref=cases['0/-50/-1/'+key+'/low']
                    assert pitch.round(5).tolist()==ref['pitch_N']
                    assert v['force_N']==ref['bolt_N']
                if key=='recess': assert 336<pitch[2]<339
                if key=='lower_wide': assert 12<pitch[2]<22
                if key=='wave':
                    lo,hi={12:(1.3,1.4),18:(.02,.04),24:(0.,.00001)}[sub]
                    assert lo<=pitch[2]<hi and 1625<v['force_N'][2]<1628
                    if sub==24:
                        # Both lines, including both half-weight boundary stations.
                        assert all(f==0 for p in v['face_N'][0][2*sub:3*sub+1] for f in p)
                print(sub,count,key,round(pitch[2],4),v['force_N'][2],flush=True)
        del pair


if __name__=='__main__':
    assert __debug__
    check()
