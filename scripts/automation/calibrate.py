"""Source pixel landmarks in the unscaled owner JPEG. No perspective rectification."""
from pathlib import Path
import json
from PIL import Image
root=Path(__file__).resolve().parents[2]
v=json.loads((root/'engineering/vehicle_spec.json').read_text())
ref=root/'references'
im=Image.open(next((ref/'original').glob('*.jpeg')))
assert im.size==(2000,1125)
# Box, horizontal/vertical source datums, source px/m. Plan vertical datum is centreline.
p=v['view']['ppm']
l=v['length']/2-v['front_overhang']
side=508/v['wheelbase']
tire=159/v['wheel']['diameter']
views=dict(side=((589,166,1427,504),738,498,side,tire),
 front=((105,168,524,504),314,498,398/v['width'],tire),
 rear=((105,657,524,1007),314,1001,399/v['width'],(1001-666)/v['height']),
 top=((590,629,1425,1014),597+820/v['length']*v['front_overhang'],819,820/v['length'],370/v['width']))
im.crop((1438,407,1951,746)).save(ref/'orthographic/perspective.png')
for name,(box,x,y,sx,sy) in views.items():
    img=im.crop(box)
    img.save(ref/f'orthographic/{name}.png')
    w,h=v['view'][name]
    cx=x-box[0]+(l*sx if name in ('top','side') else 0)
    cy=y-box[1]-(v['view']['center_z']*sy if name!='top' else 0)
    # top camera points -Z with +Y screen right and +X down. Reference plan is symmetric.
    img.transform((w,h),Image.Transform.AFFINE,(sx/p,0,cx-w*sx/(2*p),0,sy/p,cy-h*sy/(2*p)),Image.Resampling.BICUBIC,fillcolor=(245,244,238)).save(ref/f'calibrated/{name}.png')
    print(name,round(sx,3),round(sy,3))
