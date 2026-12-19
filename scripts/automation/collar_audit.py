"""Audit the collar candidate separately from the retained flange control."""
import sys
from pathlib import Path
from PIL import Image,ImageChops
from evidence import load,sha
from flange_audit import geometry,service,VIEWS
from collar_overlay import diagram
import collar_window,collar_motion,collar_spatial
from collar_load import (WORK,ROOT,study,pixels,INPUTS,C,F,GRIDS,SCALES,TRIALS,np,
                         PITCH,HEIGHT,SPAN)

ASSETS={'source':'blender/master/STRATOS_COLLAR_SOURCE.blend',
        'product':'blender/production/STRATOS_COLLAR.blend'}
VIEWS=VIEWS+['blocked','bench','pressure']


def fit(mesh,record,seats,base):
    geometry(mesh,collar=True)
    service(record,mesh,collar=True)
    assert record['deep_socket']=={'nut':0.}
    assert record['packs']==base['packs'] and record['external']==base['external']
    for k,item in record['handles'].items():
        assert item['compact']==item['toward_negative_x']==[]
        assert item['primary_off']==(['gearbox'] if k=='upper_4_aft' else [])
    for name,r in [('small',base),('collar',record)]:
        m=seats[name]
        assert m['product']==r['files']['STRATOS_'+('FLANGE' if name=='small' else 'COLLAR')+'.blend']
        assert len(m['seats'])==10
        for i,land in enumerate(m['seats']):
            key=('lower_' if i<5 else 'upper_')+str(i%5)
            assert key==land['site']
            mask=pixels(land)
            assert 0<land['both']<=min(land['faces'])<=land['both']+100
            for j,side in enumerate(('fore','aft')):
                rows=r['lands'][key+'_'+side]['rows']
                assert sum(rows)==land['faces'][j]
                assert np.all(mask.sum(1)<=np.pad(rows,(640-len(rows))//2))
            assert abs(land['both']*.025**2-(40.7 if name=='small' else 129.44))<.06


def mechanics(data,seats):
    assert data['inputs']=={p:sha(p) for p in INPUTS}
    cases=data['cases']
    assert len(cases)==364
    for mm,(sub,bands) in GRIDS.items():
        for state in ('full','void'):
            for beam in SCALES if mm==2 else ['net']:
                variants=['small','collar']+(['refine','shank'] if mm==2 and beam=='net' else [])
                for variant in variants:
                    for trial in TRIALS:
                        if variant=='refine' and trial not in ('nominal','recess','proud'): continue
                        for sense in (-1,1):
                            k=f'{mm}_{state}_{beam}_{variant}_{trial}_{sense:+}'
                            v=cases[k]
                            assert 0<v['steps']<60 and 0<=v['residual_N']<1e-4 and 0<=v['balance_N']<1e-3
                            assert 0<=v['work_nJ']<1000 and 0<=v['recovery_pm']<100
                            assert v['peak_peel_MPa']>=v['local_MPa']>0
                            if state=='void': assert v['max_gap_um']>0 and v['bare_N']>=0
                            else: assert v['max_gap_um'] is None and v['bare_N']==0
                            force=np.array(v['force_N'])
                            moment=np.array(v['moment_Nm'])
                            face=np.array(v['face_N'])
                            assert force.shape==(10,) and moment.shape==(10,2) and min(force)>=0
                            assert face.shape==(2,5*sub+1,2) and face.min()>=0
                            assert abs(face.sum(1)-v['compression_N']).max()<.0004
                            assert np.count_nonzero(face==0)==v['open_faces']
                            area=(HEIGHT-np.pi*F['bore']**2/PITCH)*SPAN/(5*sub)/2
                            demand=face/area/1e6
                            demand[:,[0,-1]]*=2
                            assert abs(demand.max()-v['face_peak_MPa'])<.00001
                            combined=(force/F['stress_area']+32*np.linalg.norm(moment,axis=1)/
                                      (np.pi*C['core_diameter']**3))/1e6
                            assert abs(combined-v['combined_MPa']).max()<.001
                            mask=seats['small' if variant=='small' else 'collar']['seats']
                            area=np.array([m['both']*.025**2 for m in mask])
                            loaded=np.array(v['loaded_fraction'])
                            assert loaded.shape==(10,) and min(loaded)>=0 and max(loaded)<=1
                            assert np.all(loaded*area*v['pressure_MPa']>=force-.2)
                            if variant=='collar':
                                small=cases[k.replace('collar','small')]
                                assert max(v['pressure_MPa'])<max(small['pressure_MPa'])
                                assert max(v['pressure_MPa'])<100 and max(v['combined_MPa'])<540
                                if trial=='nominal':
                                    assert v['tilt_mrad'][0][1]>10
                                    assert v['tilt_mrad']==cases[k.replace('nominal','aft')]['tilt_mrad'][::-1]
                                    if sense<0:
                                        assert v['edge']=='Z-' and v['peak_peel_MPa']>170
                                if trial=='proud': assert min(force)>10000
                            if variant=='refine':
                                assert abs(max(v['pressure_MPa'])-max(cases[k.replace('refine','collar')]['pressure_MPa']))<1.1
    assert min(cases['2_full_weak_collar_recess_-1']['force_N'])<28
    assert cases['2_void_net_collar_recess_+1']['compression_N'][1]==[0,0]
    assert max(cases['2_void_net_small_proud_+1']['pressure_MPa'])>215
    assert max(cases['2_void_net_collar_proud_+1']['pressure_MPa'])<89


def files():
    paths={p:WORK/Path(p).name for p in ASSETS.values()}
    for stem,name in [('','flange'),('_load','load'),('_service','service'),('_seats','seats'),
                      ('_motion','motion'),('_window','window'),('_spatial','spatial')]:
        paths['tests/validation/collar'+stem+'.json']=WORK/(name+'.json')
    for view in VIEWS: paths['renders/collar/'+view+'.png']=WORK/(view+'.png')
    return paths


def baseline(master,files,mesh,maps):
    """Tie both alternatives to the same parent evidence before publishing."""
    assert master==mesh['master']
    for name,target in [('TRANSFER',mesh['transfer']),('SADDLE',mesh['saddle']),
                        ('FLANGE',maps['small']['product'])]:
        assert files[f'blender/production/STRATOS_{name}.blend']==target,name
    for suffix in ('','_load','_service'):
        path=f'tests/validation/flange{suffix}.json'
        assert files[path]==sha(path),path


def motion_check(report,record):
    assert report['inputs']==collar_motion.provenance(), 'Tooling or probe changed. Rebuild --motion.'
    assert report['inputs']['collar']==C and report['inputs']['flange']==F
    assert report['files']==record['files'] and report['sequence']==collar_motion.schedule()
    assert report['sites'].keys()==record['access'].keys()
    for site in report['sites'].values():
        for field,lower in [('bore',40),('driver',50),('socket',100),('opposed',32799),('socket_shank',1590)]:
            assert site[field+'_um']>=lower
        for field in ('fore_shaft','aft_shaft','rotating_nut','aft_bar','fore_bar'):
            assert site[field][0]>=470
    assert report['sites']['lower_0']['fore_bar']==[470,'Bulkhead.009']


def audit(stage,*,parent_evidence=None):
    paths={p:f if stage else ROOT/p for p,f in files().items()}
    m,record,maps,data=[load(paths['tests/validation/collar'+s+'.json']) for s in ('','_service','_seats','_load')]
    for key,p in ASSETS.items(): assert m[key]==sha(paths[p])
    parent=load('tests/validation/flange.json')
    if parent_evidence is not None:
        baseline(parent_evidence['master_sha256'],parent_evidence['files'],m,maps)
    for field in ('master','saddle','transfer','roots','access'): assert m[field]==parent[field]
    for a,b in zip(m['joints'],parent['joints'],strict=True):
        assert a['max_error_um']<.25
        assert max(abs(np.array(a['bore_mm'])-b['bore_mm']))<.00002
        assert a==dict(b,max_error_um=a['max_error_um'],bore_mm=a['bore_mm'])
    fit(m,record,maps,load('tests/validation/flange_service.json'))
    motion_check(load(paths['tests/validation/collar_motion.json']),record)
    window=load(paths[collar_window.PATH])
    collar_window.validate(window,paths['tests/validation/collar_seats.json'])
    spatial=load(paths[collar_spatial.PATH])
    collar_spatial.validate(spatial,paths['tests/validation/collar_seats.json'],window)
    for key in ('service','seats'):
        assert data[key]==sha(paths['tests/validation/collar_'+key+'.json'])
    mechanics(data,maps)
    for view in VIEWS:
        path=paths['renders/collar/'+view+'.png']
        with Image.open(path) as im:
            if view=='pressure':
                assert im.size==(1740,1010)
                assert not ImageChops.difference(im.convert('RGB'),diagram(path.parent,maps,data)).getbbox()
            else:
                assert im.size==(1200,900)
                im.verify()
    if stage:
        assert (WORK/'motion.log').read_text(encoding='utf8').strip()=='OK'
        assert (WORK/'service.log').read_text(encoding='utf8').splitlines()[-3:]==['blocked','bench','OK']
        assert (WORK/'run.log').read_text(encoding='utf8').splitlines()[-9:]==VIEWS[:8]+['OK']
        sys.path.insert(0,str(ROOT/'builds/solver'))
        try:
            assert study(True)==data
            assert collar_window.study(True)==window
            assert collar_spatial.sweep(True)==spatial
        finally: sys.path.pop(0)
    paths['tests/test_collar.py']=ROOT/'tests/test_collar.py'
    return {p:sha(f) for p,f in paths.items()}


if __name__=='__main__':
    assert __debug__
    audit('--stage' in sys.argv)
    if '--compare' in sys.argv:
        for view in VIEWS:
            with Image.open(WORK/(view+'.png')) as a, Image.open(ROOT/'renders/collar'/(view+'.png')) as b:
                assert a.size==b.size and not ImageChops.difference(a.convert('RGB'),b.convert('RGB')).getbbox()
        a,b=load(WORK/'flange.json'),load('tests/validation/collar.json')
        for field in ASSETS:
            assert a.pop(field)==sha(WORK/Path(ASSETS[field]).name)
            b.pop(field)
        assert a==b
        for name in ('service','seats','motion'):
            a,b=load(WORK/(name+'.json')),load('tests/validation/collar_'+name+'.json')
            if name in ('service','motion'):
                for r in (a,b): r['files'].pop('STRATOS_COLLAR.blend')
            else:
                for r in (a,b): r['collar'].pop('product')
            assert a==b
    print('Collar audit passed')

