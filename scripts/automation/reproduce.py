"""Run in a disposable checkout. Rebuild inputs and measure against committed evidence."""
from pathlib import Path
import subprocess as sp
import sys,json,copy
from PIL import Image,ImageChops
from evidence import screen,load,root,main
def call(*args):
    sp.run(args,cwd=root,check=True)
def auto(name): call(sys.executable,'scripts/automation/'+name+'.py')
def blender(src,*args,build=False):
    first='--factory-startup' if build else str(root/'builds/STRATOS_MASTER.blend')
    call('blender-launcher.exe','-b',first,'-t','11','--python-exit-code','1','-P',str(root/'scripts/blender'/src),*args)
def same_pixels(name,a,b):
    assert a.size==b.size,name
    delta=ImageChops.difference(a,b)
    assert delta.getbbox() is None,(name,delta.getextrema())
    print(name,delta.getextrema())

if __name__=='__main__':
    if not __debug__:raise RuntimeError('Assertions required')
    main(False)
    call(sys.executable,'tests/test_packaging.py')
    expected=load('tests/validation/blockout.json')
    for section in ['guides','wheel_bounds','interference','occupants','packed','master_sha256']:
        test=copy.deepcopy(expected)
        if section=='master_sha256': test[section]='tampered'
        elif section=='packed': test[section].pop()
        else: test[section].popitem()
        try: screen(test,expected['master_sha256'])
        except AssertionError: pass
        else: raise RuntimeError('Undetected fault in '+section)
    print('Rejected six deliberately damaged report variants')
    auto('calibrate')
    auto('driveline')
    auto('section')
    auto('package')
    auto('compare')
    main(False)
    blender('build.py',build=True)
    blender('check.py')
    assert (root/'builds/check.log').read_text().strip()=='OK'
    actual=load('builds/check.json')
    for record in [actual,expected]: del record['master_sha256']
    assert expected==actual,[k for k in actual if actual[k]!=expected.get(k)]
    print('Rebuilt geometry matches the complete report except file identity')
    blender('production.py')
    part=load('builds/production.json')
    saved=load('tests/validation/production.json')
    for k in ('vertices','triangles','materials','source_objects','origin_m'): assert part[k]==saved[k],k
    views=['hero','front','rear','side','top','chase','fit','gears','layout','packaging','raking','systems','frame','cell']
    blender('compare_part.py',build=True)
    log=(root/'builds/compare_part.log').read_text()
    assert log.splitlines()[-1]=='OK',log
    print(log)
    preview=root/'renders/comparison/cell_production.png'
    with Image.open(preview) as im: reference=im.convert('RGB')
    blender('part_preview.py','--','--stage')
    with Image.open(preview) as im: rebuilt=im.convert('RGB')
    assert reference.size==(1200,800)
    same_pixels('cell_production',reference,rebuilt)
    blender('render.py','--','builds/rebuilt','100','22',*views)
    for name in views:
        a,b=[Image.open(root/folder/(name+'.png')).convert('RGB') for folder in ('renders/progress','builds/rebuilt')]
        same_pixels(name,a,b)
