"""Audit review artifacts against one staged or committed master."""
from pathlib import Path
import json,hashlib,sys
from PIL import Image,ImageChops
root=Path(__file__).resolve().parents[2]
def sha(p): return hashlib.sha256((root/p).read_bytes()).hexdigest()
def load(p): return json.loads((root/p).read_text())
def pixels(p):
    with Image.open(root/p) as im: return im.convert('RGB')
stage='--stage' in sys.argv
base='builds/' if stage else 'blender/master/'
master=sha(base+'STRATOS_MASTER.blend')
report=load('builds/check.json' if stage else 'tests/validation/blockout.json')
assert report['master_sha256']==master
assert not report['motion']['surface_overlaps']
assert len(report['travel']['front'])==40 and len(report['travel']['rear'])==8
assert report['motion']['counts']==dict(front=468,rear=392)
manifest=load('renders/progress/render_manifest.json')
assert len(manifest['renders'])==9
for prefix in ['renders/progress']+(['builds/order','builds/masks'] if stage else []):
    record=load(prefix+'/render_manifest.json')
    assert record['master_sha256']==master
    for name,val in record['renders'].items():
        assert sha(prefix+'/'+name)==val,name
if stage:
    assert (root/'builds/check.log').read_text().strip()=='OK'
    baseline=pixels('builds/order/hero-baseline.png')
    result={'master_sha256':master,'order_test':{},'files':{}}
    for mode in ('layout','packaging','raking'):
        im=pixels('builds/order/hero-'+mode+'.png')
        delta=ImageChops.difference(baseline,im)
        result['order_test'][mode]=max(b for a,b in delta.getextrema())
        assert delta.getbbox() is None
    for folder in ['renders/comparison','references/calibrated','references/orthographic','references/original']:
        for file in sorted((root/folder).glob('*')):
            if file.suffix in ('.png','.jpeg'):
                result['files'][file.relative_to(root).as_posix()]=sha(file)
    for file in ['engineering/vehicle_spec.json','engineering/hardpoints.json','tests/validation/drive_section.json','tests/validation/rear_shaft.json']:
        result['files'][file]=sha(file)
    (root/'tests/validation/evidence.json').write_text(json.dumps(result,indent=2)+'\n')
audit=load('tests/validation/evidence.json')
assert audit['master_sha256']==master and not any(audit['order_test'].values())
for file,digest in audit['files'].items(): assert sha(file)==digest,file
print('Verified',master,'•',len(manifest['renders']),'renders • pixel deltas',audit['order_test'])
