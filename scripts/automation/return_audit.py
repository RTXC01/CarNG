"""Audit one registered assembly and replay the matched solutions before promotion."""
import sys
from pathlib import Path
from PIL import Image,ImageChops
from evidence import sha,load
from return_layout import ROOT,inputs,np
from return_load import WORK,STUDIES,load_inputs,package
from return_overlay import diagram

VIEWS='installed profile split raking seat underside exploded section'.split()
ASSETS={'source':'blender/master/STRATOS_RETURN_SOURCE.blend',
        'product':'blender/production/STRATOS_RETURN.blend'}
PARENTS={'master':'blender/master/STRATOS_MASTER.blend',
         **{k:f'blender/production/STRATOS_{k.upper()}.blend' for k in ('transfer','saddle','collar')}}
REPORT='tests/validation/return.json'


def files():
    paths={p:WORK/Path(p).name for p in ASSETS.values()}
    paths[REPORT]=WORK/'return.json'
    for k in STUDIES: paths[f'tests/validation/return_{k}.json']=WORK/(k+'.json')
    paths['tests/validation/return_grid.json']=WORK/'grid.json'
    for v in VIEWS+['fit']: paths[f'renders/return/{v}.png']=WORK/(v+'.png')
    return paths


def expected_keys():
    cases=set()
    for _,sub in [(5,4),(3,8),(2,12),(2,18),(2,24)]:
        for void in (False,True):
            for design in ('stock','step','soft'):
                if design=='soft' and sub!=12: continue
                if sub>12 and void: continue
                for bands in ([64,100] if sub>=12 else [16 if sub==4 else 36]):
                    for sign in (-1,1):
                        cases.add(f'{design}/{sub}/{bands}/{int(void)}/{sign}/nominal')
                        if sub==12:
                            cases.add(f'{design}/{sub}/{bands}/{int(void)}/{sign}/hot')
                            cases.add(f'{design}/{sub}/{bands}/{int(void)}/{sign}/balanced')
                    for amp in (5,2):
                        cases.add(f'{design}/{sub}/{bands}/{int(void)}/-1/wave{amp}')
    sens={f'{mm}/{sign}' for mm in (2,1.5) for sign in (-1,1)}
    sens|={f'{phase}/{amp}/{boost}/{name}/{sign}'
           for phase in range(8) for amp in (5,2) for boost in (0,500)
           for name in ('low','lower_weak','high') for sign in (-1,1)}
    paired={f'{sub}/{bands}/{name}/{sign}/{mode}'
            for sub in (12,24,36) for bands in (64,100)
            for name in ('low','high','lower_weak','upper_weak')
            for sign in (-1,1) for mode in ('wave','lower_wide','upper_wide')}
    return cases,sens,paired


def fit(mesh):
    assert mesh['inputs']==inputs()
    for k,p in PARENTS.items(): assert mesh[k]==sha(p),k
    assert mesh['screened']>=1077 and mesh['intrusion_detected']
    assert mesh['drop']=={'stratos_'+n:{} for n in ('anchor_0','anchor_1','ring_0','ring_1','fork')}
    assert len(mesh['tap_roof_mm'])==2 and min(mesh['tap_roof_mm'])>10.6 and min(mesh['anchor_fit'])>.09
    assert 4.52<mesh['tube_x_mm']<4.53 and abs(mesh['recess_mm']-.85)<.001
    assert mesh['film_channel_mm']>2.34 and mesh['bracket_end_verts']>=16
    def gauge(v,n):
        assert v['pairs']==n and len(v['error_um'])==2 and max(map(abs,v['error_um']))<1
    gauge(mesh['film_height'],33)
    for tag in ('fore','aft'):
        group=mesh['gauges']['stratos_return_'+tag]
        for k,n in [('root',510),('seat',68),('film',231),('ramp_film',56)]: gauge(group[k],n)
        relief=mesh['relief_mm']['stratos_return_'+tag]
        assert relief['aft_mm']>=1.499 and relief['outboard_mm']>=1.499
        assert relief['inboard_mm']>=1.4 and relief['step_wall_mm']>=2.79 and relief['shell_mm']>=.799
        pack=mesh['packs'][tag]
        assert pack['count']==22 and not pack['hits'] and len(pack['removed'])==41
    tools=load('tests/validation/collar_motion.json')
    assert mesh['tools']=={k:tools[k] for k in ('sites','sequence','inputs')}
    parts=mesh['parts']
    assert set(parts)=={'stratos_'+n for n in ('return_fore','return_aft','return_film','stepped_shoe')}
    assert sum(o['triangles'] for o in parts.values())==1128
    mass=sum(o['kg'] for o in parts.values())
    original=load('tests/validation/saddle.json')['parts']['stratos_shoe']['kg']
    assert .04580<original-mass<.04583
    assert mesh['uv']['overlaps']==0 and mesh['uv']['minimum']>0 and .66<mesh['uv']['area']<.68


def mechanics(cases,sensitivity,paired):
    ref_inputs=load_inputs()
    for bundle in (cases,sensitivity,paired):
        assert bundle['inputs']==ref_inputs
    cases,sensitivity,paired=cases['cases'],sensitivity['cases'],paired['cases']
    exp_c,exp_s,exp_p=expected_keys()
    assert set(cases)==exp_c and set(sensitivity)==exp_s and set(paired)==exp_p
    for table in (cases,sensitivity,paired):
        for v in table.values():
            assert v['balance_N']<.001 and v['residual_N']<.0001
            assert v['work_nJ']<1 and v['recovery_pm']<1
            assert len(v['pitch_N'])==len(v['force_N'])==10
            assert min(v['pitch_N'])>=0 and min(v['force_N'])>0
            assert v['peak_peel_MPa']>=v['local_MPa']>0
            assert np.shape(v['tilt_mrad'])==(2,3) and np.isfinite(v['tilt_mrad']).all()
    for sign in (-1,1):
        a,b=[cases[f'{k}/12/64/1/{sign}/nominal'] for k in ('stock','step')]
        assert sensitivity[f'2/{sign}']==b
        fine=sensitivity[f'1.5/{sign}']
        assert abs(b['peak_peel_MPa']-fine['peak_peel_MPa'])<1
        if sign==-1:
            assert 173<a['peak_peel_MPa']<174 and 105<b['peak_peel_MPa']<106
            assert b['shoe_N']==[0,0] and min(b['seat_lift_mm'])>.45
            assert b['tilt_mrad'][0][1]>10 and b['output_MPa']==b['peak_peel_MPa']
        else:
            assert 125<a['peak_peel_MPa']<126 and 128<b['peak_peel_MPa']<129
            assert b['edge']=='X-' and min(b['shoe_N'])>0
    assert cases['step/24/64/0/-1/wave5']['pitch_N'][2]==0
    assert sensitivity['0/5/0/low/-1']==cases['step/24/64/0/-1/wave5']
    assert 1<sensitivity['0/5/500/low/1']['pitch_N'][7]<2
    assert min(min(v['pitch_N']) for v in paired.values())>222
    assert max(max(v['force_N']) for v in paired.values())>9455
    assert paired['36/100/low/-1/wave']['dry_stations']==[31,0]
    assert paired['36/100/low/1/wave']['dry_stations']==[0,30]


def _grid_module():
    tests_dir=str(ROOT/'tests')
    if tests_dir not in sys.path: sys.path.append(tests_dir)
    import inspect_return_grid as rg
    return rg


def grid_check(data,stage=False):
    import io,contextlib
    rg=_grid_module()
    with contextlib.redirect_stdout(io.StringIO()): rg.validate(data,stage)
    assert 9<min(data['cases']['0/36/-50/1/phase4/low']['pitch_N'])<9.5
    assert 9<min(data['cases']['1/36/-50/1/phase4/low']['pitch_N'])<9.5
    assert max(r['bolt_N'] for r in data['cases'].values())>9475
    assert max(r['combined_MPa'] for r in data['cases'].values())>479
    assert max(r['dry_fraction'] for r in data['cases'].values())>.25


def audit(stage,*,parent=None,replay=False):
    paths={k:p if stage else ROOT/k for k,p in files().items()}
    mesh=load(paths[REPORT])
    for key,p in ASSETS.items(): assert mesh[key]==sha(paths[p])
    if parent:
        assert mesh['master']==parent['master_sha256']
        for k,p in PARENTS.items():
            if k!='master': assert mesh[k]==parent['files'][p]
        for name in ('flange_load','collar_motion','collar_seats','saddle'):
            p=f'tests/validation/{name}.json'
            assert parent['files'][p]==sha(p)
    fit(mesh)
    tables={k:load(paths[f'tests/validation/return_{k}.json']) for k in STUDIES}
    mechanics(**tables)
    grid=load(paths['tests/validation/return_grid.json'])
    grid_check(grid,stage)
    directory=WORK if stage else ROOT/'renders/return'
    for v in VIEWS:
        with Image.open(directory/(v+'.png')) as im:
            assert im.size==(1200,900)
            im.verify()
    overlay=diagram(directory,mesh,tables['cases'],tables['paired'],grid)
    with Image.open(directory/'fit.png') as im:
        assert im.size==overlay.size and not ImageChops.difference(im.convert('RGB'),overlay).getbbox()
    if stage:
        assert (WORK/'run.log').read_text().splitlines()[-9:]==VIEWS+['OK']
    if replay:
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try:
            for k in STUDIES: assert package(k)==tables[k],k
            assert _grid_module().evaluate(stage)==grid,'grid'
        finally: sys.path.pop(0)
    paths['tests/test_return.py']=ROOT/'tests/test_return.py'
    paths['tests/inspect_return_grid.py']=ROOT/'tests/inspect_return_grid.py'
    return {p:sha(f) for p,f in paths.items()}


def compare():
    a,b=load(WORK/'return.json'),load(REPORT)
    for key in ASSETS: a.pop(key); b.pop(key)
    assert a==b
    for v in VIEWS+['fit']:
        with Image.open(WORK/(v+'.png')) as x,Image.open(ROOT/f'renders/return/{v}.png') as y:
            assert x.size==y.size and not ImageChops.difference(x.convert('RGB'),y.convert('RGB')).getbbox()


if __name__=='__main__':
    assert __debug__
    audit('--stage' in sys.argv,replay='--replay' in sys.argv)
    if '--compare' in sys.argv: compare()
    print('Return audit passed')
