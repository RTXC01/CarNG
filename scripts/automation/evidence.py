"""Audit one staged or committed master and recompute image order regressions."""
from pathlib import Path
import json,hashlib,sys
from tempfile import NamedTemporaryFile
from PIL import Image,ImageChops
root=Path(__file__).resolve().parents[2]
def sha(p):
    data=(root/p).read_bytes()
    if Path(p).suffix in {'.py','.lua'}: data=data.replace(b'\r\n',b'\n')
    return hashlib.sha256(data).hexdigest()
def load(p): return json.loads((root/p).read_text(encoding="utf-8"))


def support_digest(path,stage):
    """Validate and hash the same bytes. Only freshly solved fields may enter a new manifest."""
    import support
    raw=Path(path).read_bytes()
    report=json.loads(raw)
    support.validate(report)
    if stage:
        sys.path.insert(0,str(root/'builds/solver'))
        try:
            replay=support.study()
        finally:
            sys.path.pop(0)
        if report!=replay:
            changed=[k for k in support.CASES if report['cases'][k]!=replay['cases'][k]]
            if report['envelope']!=replay['envelope']: changed.append('envelope')
            raise ValueError(f'Coupled support replay differs in {changed}. Regenerate support.py --stage.')
    return hashlib.sha256(raw).hexdigest()


def pixels(p):
    with Image.open(root/p) as im: return im.convert('RGB')
def screen(report,master):
    assert report['master_sha256']==master
    assert not report['motion']['surface_overlaps']
    assert len(report['travel']['front'])==40 and len(report['travel']['rear'])==8
    assert all(not hits for states in report['travel'].values() for hits in states.values())
    assert not any(report['interference'].values()) and not any(report['axle_sweep'].values())
    assert report['motion']['counts']==dict(front=468,rear=392)
    assert min(x['mm'] for x in report['motion']['sampled_clearances'].values())>0
    assert set(report['wheel_bounds'])=={'FL','FR','RL','RR','ReserveL','ReserveR'}
    assert len(report['guides'])==20 and len(report['packed'])==4
    assert not report['service']['collisions'] and report['service']['fixed_count']>0
    assert set(report['occupants'])=={'L','R'}
    for s,m in report['occupants'].items():
        assert len(m['Leg'])==2 and len(m['Arm'])==(2 if s=='L' else 0)
        assert not m['horizontal_blocker'] and min(l['knee_gap_mm'] for l in m['Leg'])>0
        assert min(m[k][0] for k in ('helmet_to_tube_mm','helmet_to_roof_mm','helmet_to_headrest_mm'))>0
    assert len(report['interference'])==9
    arch=report['architecture']
    from contracts import verify_architecture
    verify_architecture(arch)
    assert arch['frame_stock']['segments']>100
    tools=report['service']['socket_box_obstructions']
    assert set(tools)=={'Service bolt','Service bolt.001','Service bolt.002','Service bolt.003'}
    assert not any(tools.values())
    assert min(report['crown_gap_at_bump'].values())>.02
    assert report['motion']['max_constraint_error_mm']<1e-5

def publish(changes):
    """Replace only after validation. Restore earlier files on a write failure."""
    def replace(path,data):
        path.parent.mkdir(exist_ok=True,parents=True)
        with NamedTemporaryFile(dir=path.parent,delete=False) as out:
            temp=Path(out.name)
            try:
                out.write(data)
            except BaseException:
                out.close()
                temp.unlink(missing_ok=True)
                raise
        try:
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
    previous={}
    try:
        for path,data in changes.items():
            old=path.read_bytes() if path.exists() else None
            if old!=data:
                replace(path,data)
                previous[path]=old
    except BaseException:
        for path,old in reversed(previous.items()):
            if old is None: path.unlink()
            else: replace(path,old)
        raise


def main(stage):
    pending={}
    tests='tests/validation/'
    master=sha(('builds/' if stage else 'blender/master/')+'STRATOS_MASTER.blend')
    source='builds/check.json' if stage else tests+'blockout.json'
    screen(load(source),master)
    modes=['layout','packaging','raking','fit','gears','cell','systems','frame']
    views=['side','front','rear','top']
    names={'progress':views+['hero','chase']+modes,
           'order':['hero-baseline']+modes+['hero-'+m for m in modes],
           'masks':[v+suffix for v in views for suffix in ('','-body','-guards')]}
    result={'master_sha256':master,'order_test':{},'files':{tests+'blockout.json':sha(source)}}
    for group,expected in names.items():
        dest=('renders/' if group=='progress' else tests)+group
        prefix='builds/'+group if stage and group!='progress' else dest
        record=load(prefix+'/render_manifest.json')
        assert record['master_sha256']==master
        assert (record['percent'],record['samples'])=={'progress':(100,22),'order':(40,2),'masks':(100,4)}[group]
        assert set(record['renders'])=={n+'.png' for n in expected}
        for name,val in record['renders'].items():
            assert sha(prefix+'/'+name)==val,name
        if dest!=prefix:
            for name in [*record['renders'],'render_manifest.json']:
                pending[root/dest/name]=(root/prefix/name).read_bytes()
        result['files'][dest+'/render_manifest.json']=sha(prefix+'/render_manifest.json')
    order='builds/order/' if stage else tests+'order/'
    baseline=pixels(order+'hero-baseline.png')
    for mode in modes:
        im=pixels(order+'hero-'+mode+'.png')
        delta=ImageChops.difference(baseline,im)
        result['order_test'][mode]=max(b for a,b in delta.getextrema())
        assert delta.getbbox() is None,mode
    for folder in ['renders/comparison','references','scripts','engineering']:
        for file in sorted((root/folder).rglob('*')):
            if file.suffix in ('.png','.jpeg','.json','.lua','.py'):
                result['files'][file.relative_to(root).as_posix()]=sha(file)
    from package import report
    assert load(tests+'packaging.json')==report(load(source))
    product='blender/production/STRATOS_CELL.blend'
    bake=load('builds/production.json' if stage else tests+'production.json')
    assert bake['master_sha256']==master and bake['part_sha256']==sha('builds/STRATOS_CELL.blend' if stage else product)
    assert 0<bake['triangles']<4000 and 0<bake['uv_area']<1 and bake['smallest_uv_triangle']>0
    assert len(bake['materials'])==5 and bake['uv_overlaps']==0
    result['files'][product]=bake['part_sha256']
    result['files'][tests+'production.json']=sha('builds/production.json' if stage else tests+'production.json')
    for file in ['drive_section','rear_shaft','plan','packaging']:
        p=tests+file+'.json'
        result['files'][p]=sha(p)
    result['files']['tests/test_packaging.py']=sha('tests/test_packaging.py')
    from transfer_replay import audit as audit_transfer
    result['files'].update(audit_transfer(master,stage))
    import idler
    calculation=idler.STAGED if stage else idler.REPORT
    study=load(calculation)
    idler.validate(study)
    insert=load('builds/transfer/checked.json' if stage else tests+'transfer.json')
    assert insert['sweep']['travel']['thermal_proxy']['stroke_um']>=study['margins']['open_max_um']
    result['files'][tests+'idler.json']=sha(calculation)
    result['files']['tests/test_idler.py']=sha('tests/test_idler.py')
    import support
    response=support.STAGE if stage else support.REPORT
    result['files'][tests+'support.json']=support_digest(response,stage)
    result['files']['tests/test_support.py']=sha('tests/test_support.py')
    import housing
    result['files'].update(housing.audit(insert,load(response),stage))
    import bond_audit
    result['files'].update(bond_audit.audit(insert,load(response),stage))
    import saddle_audit
    result['files'].update(saddle_audit.audit(insert,load(response),stage))
    import flange_audit
    result['files'].update(flange_audit.audit(stage))
    import collar_audit
    result['files'].update(collar_audit.audit(stage,parent_evidence=result))
    import return_audit
    result['files'].update(return_audit.audit(stage,parent=result,replay=stage))
    import end_clamp_audit
    result['files'].update(end_clamp_audit.audit(stage,parent=result,replay=stage))
    import cover_ribs_audit
    result['files'].update(cover_ribs_audit.audit(stage,parent=result,replay=stage))
    import packaging_freeze_audit
    result['files'].update(packaging_freeze_audit.audit(stage,parent=result))
    import kinematics_audit
    result['files'].update(kinematics_audit.audit(stage,parent=result))
    import rolling_chassis_audit
    result['files'].update(rolling_chassis_audit.audit(stage,parent=result))
    import driveable_prototype_audit
    result['files'].update(driveable_prototype_audit.audit(stage,parent=result))
    import exterior_audit
    result['files'].update(exterior_audit.audit(stage,parent=result))
    import mechanical_audit
    result['files'].update(mechanical_audit.audit(stage,parent=result))
    import interior_audit
    result['files'].update(interior_audit.audit(stage,parent=result))
    import body_audit
    result['files'].update(body_audit.audit(stage,parent=result))
    import materials_audit
    result['files'].update(materials_audit.audit(stage,parent=result))
    import electronics_audit
    result['files'].update(electronics_audit.audit(stage,parent=result))
    path=tests+'evidence.json'
    if stage:
        # A long replay must never publish an early digest of a changed input.
        for file,digest in result['files'].items():
            if file.startswith(('scripts/','engineering/','tests/test_','tests/inspect_')):
                assert sha(file)==digest, 'Changed during replay: '+file
        assert (root/'builds/check.log').read_text().strip()=='OK'
        assert (root/'builds/build.log').read_text().strip()=='OK '+str(load(source)['objects'])
        pending[root/path]=(json.dumps(result,indent=2)+'\n').replace('\n','\r\n').encode()
        publish(pending)
    audit=load(path)
    for file,digest in audit['files'].items(): assert result['files'].get(file)==digest,file
    assert result==audit
    print('Verified',master,'•',len(names['progress']),'renders • pixel deltas',audit['order_test'])
if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    main('--stage' in sys.argv)
