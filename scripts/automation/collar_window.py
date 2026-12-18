"""Independent temperature, draw, scatter and fit trials with compliant collars."""
from itertools import product
import sys,json
from collar_load import (assemble,contacts,lands_at,run,WORK,ROOT,C,J,F,np,SPAN,
                         STATIONS,X,load,sha,TRIALS)

DRAWS=(4000,4500,5000)
FITS=(-20,-5,0,5,20)
TEMPS=(-50,0,100)
SCATTER=(85,100,115)
THREAD=.5*np.pi*C['core_diameter']*(F['nut_depth']-.001)
PATH='tests/validation/collar_window.json'


def spokes(patches,root,angles=48,bins=32):
    """Free radial strips, constant root width, with bending and transverse shear.
    Project uniform patch loads to strip bins, then pull deflections back by work.
    """
    t=C['thickness']
    e=J['steel_Pa']
    h=(C['radius']-root)/bins
    influence=np.zeros((angles*bins,len(patches)))
    for i,(x,z) in enumerate(patches):
        u=np.hypot(x,z)-root
        use=u>0
        sector=np.floor((np.arctan2(z[use],x[use])/(2*np.pi)%1)*angles).astype(int)%angles
        radial=np.floor(u[use]/h).astype(int)
        assert np.all(radial<bins)
        influence[:,i]=np.bincount(sector*bins+radial,minlength=bins*angles)/len(x)
    reach=(np.arange(bins)+.5)*h
    a,b=np.minimum.outer(reach,reach),np.maximum.outer(reach,reach)
    width=2*np.pi*root/angles
    kernel=(2*a*a*(3*b-a)/t**3+2*(1+.30)*a/(t*5/6))/(e*width)
    A=influence.reshape(angles,bins,-1)
    return influence.T@(kernel@A).reshape(influence.shape)


def flexible(a,lands,bands,angles=48,bins=32):
    contact=contacts(a,lands,bands,C['core_diameter'])
    _,local,H,areas,*_=contact
    grid=np.linspace(-SPAN/2,SPAN/2,a['nodes'])
    for i,land in enumerate(lands):
        patches=[]
        ar,_,_=lands_at(land,bands,grid,STATIONS[i%5]-X,patches=patches)
        assert np.array_equal(ar,areas[i])
        start=len(H)-(10-i)*bands
        block=slice(start,start+bands)
        for radius in (F['head'],F['nut_radius']*np.cos(np.pi/6)):
            flex=spokes(patches,radius,angles,bins)
            assert np.linalg.eigvalsh(flex).min()>-1e-18
            for matrix in (H,local): matrix[block,block]+=flex
    return contact


def cases(fine):
    if not fine: return product(DRAWS,FITS,TEMPS,SCATTER)
    return product(DRAWS,FITS,(-50,100),(85,115))


def metrics(v):
    """Summarize over the pitch cells, sharing each boundary equally."""
    faces=np.array(v['face_N'])
    sub=(faces.shape[1]-1)//5
    trib=np.arange(5)[:,None]*sub+np.arange(sub+1)
    blocks=faces[:,trib]
    blocks[:,:-1,-1]*=.5
    blocks[:,1:,0]*=.5
    force=blocks.sum((2,3))
    assert abs(force.sum()-faces.sum())<1e-5
    return [round(float(x),4) for x in (min(v['force_N']),max(v['force_N']),
        force.min(),max(v['pressure_MPa']),max(v['combined_MPa']),
        max(v['force_N'])/(THREAD*1e6),v['open_faces'],v['local_MPa'],v['peak_peel_MPa'])]


def study(stage):
    base=load('tests/validation/flange_load.json')
    seats=WORK/'seats.json' if stage else ROOT/'tests/validation/collar_seats.json'
    lands=load(seats)['collar']['seats']
    out=[]
    for void in (False,True):
        a=assemble(2,base['corner'],void,12,.65)
        for fine in (False,True):
            contact=flexible(a,lands,64 if fine else 36,96 if fine else 48,64 if fine else 32)
            for draw,fit,temp,scatter in cases(fine):
                inputs=temp,draw/C['trial_draw_N']*scatter/100,fit*1e-6,.55
                for sign in (-1,1):
                    v=run(a,contact,base['centroid'],sign,None,inputs=inputs)
                    out.append([int(void),int(fine),draw,fit,temp,scatter,sign,*metrics(v)])
            print('Collar flex',void,fine,len(out),flush=True)
        del a
    return dict(columns='void fine draw_N gap_um delta_K scatter_pct sign min_bolt_N max_bolt_N min_pitch_N seat_MPa combined_MPa thread_MPa open_points local_MPa global_MPa'.split(),
                rows=out,seats=sha(seats),solver=sha('scripts/automation/collar_load.py'),
                source=sha('scripts/automation/collar_window.py'))


def validate(record,seats):
    assert record['seats']==sha(seats) and record['source']==sha('scripts/automation/collar_window.py')
    assert record['solver']==sha('scripts/automation/collar_load.py')
    grid={(v,b,*args,s) for v,b,s in product((0,1),(0,1),(-1,1)) for args in cases(b)}
    for row in record['rows']:
        key=tuple(row[:7])
        assert key in grid
        grid.remove(key)
        lo,hi,pitch,seat,combined,shear,opened,local,peak=row[7:]
        assert 0<=lo<=hi and pitch>=0 and 0<=opened<=244 and peak>=local>0
        assert seat>0 and combined>=hi/F['stress_area']/1e6-.001
        assert abs(shear-hi/(THREAD*1e6))<.0002
    assert not grid


if __name__=='__main__':
    assert __debug__
    sys.path.insert(0,str(ROOT/'builds/solver'))
    stage='--stage' in sys.argv
    data=study(stage)
    validate(data,WORK/'seats.json' if stage else ROOT/'tests/validation/collar_seats.json')
    if stage: (WORK/'window.json').write_text(json.dumps(data,allow_nan=False)+'\n')
    else: assert data==load(PATH)

