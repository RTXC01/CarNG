"""Plot a calibrated contour without stretching either render or concept."""
from pathlib import Path
from PIL import Image,ImageDraw,ImageFilter,ImageChops,ImageFont,ImageEnhance
import json
root=Path(__file__).resolve().parents[2]
v=json.loads((root/'engineering/vehicle_spec.json').read_text())
out=root/'renders/comparison'
def font(size,bold=False): return ImageFont.truetype('arialbd.ttf' if bold else 'arial.ttf',size)
for name in ['front','rear','side','top']:
    ref=Image.open(root/f'references/calibrated/{name}.png').convert('RGB')
    rendered=Image.open(root/f'renders/progress/{name}.png').convert('RGB')
    mask=Image.open(root/f'builds/masks/{name}.png').getchannel('A').point(lambda i:255 if i>100 else 0)
    assert ref.size==rendered.size==mask.size
    rim=ImageChops.subtract(mask.filter(ImageFilter.MaxFilter(3)),mask.filter(ImageFilter.MinFilter(3)))
    plate=ImageEnhance.Color(ref).enhance(.58)
    plate=Image.blend(plate,Image.composite(rendered,plate,mask),.205)
    plate.paste((0,135,164),mask=rim)
    d=ImageDraw.Draw(plate)
    d.text((18,12),name.upper()+'    /    02',font=font(17,True),fill='#2d343b')
    d.text((18,plate.height-35),'Concept with model outline',font=font(14),fill='#007989')
    w,h=plate.size
    p=v['view']['ppm']
    for i in [0,1]:
        y=h-20+i
        d.line((w-20-p,y,w-20,y),fill='black')
    d.text((w-20,h-42),'1 m',font=font(15),fill='black',anchor='ra')
    plate.save(out/f'{name}.png')
def sheet(dest,rows,cell):
    tile=Image.new('RGB',(cell[0]*2,cell[1]*len(rows)),(242,242,242))
    for j,row in enumerate(rows):
        for i,k in enumerate(row):
            a=Image.open(root/f'renders/{dest}/{k}.png')
            a.thumbnail(cell,Image.Resampling.LANCZOS)
            tile.paste(a,(i*cell[0]+(cell[0]-a.width)//2,j*cell[1]+(cell[1]-a.height)//2))
    tile.save(root/f'builds/{dest}.png')
sheet('progress',[['hero','chase'],['side','top'],['front','rear'],['packaging','raking']],(648,423))
sheet('comparison',[['side','top'],['front','rear']],(720,394))
# Label the actual side render. Preserve the raw image for review.
im=Image.open(root/'renders/progress/layout.png').convert('RGB')
d=ImageDraw.Draw(im)
d.text((24,20),'STRATOS    /    REAR-MID PACKAGING',font=font(19,True),fill='#172631')
d.text((24,47),'Left elevation     •     static volumes     /     02',font=font(15),fill='#223847')
for label,x,y,tx,ty in [('Front radiator',183,204,117,127),('V8 + blower',635,172,644,90),
                         ('Twin spares',800,126,823,63),('Front differential',202,334,126,412),
                         ('Transfer case',543,330,466,412),('6-speed automatic',602,331,633,389),
                         ('Rear axle',722,352,807,412)]:
    d.line([(x,y),(x,ty+(-12 if ty>y else 12)),(tx,ty+(-12 if ty>y else 12))],fill='#eef2f4',width=2)
    d.ellipse((x-3,y-3,x+3,y+3),fill='#ffb15c')
    d.text((tx,ty),label,font=font(16,True),fill='#142833',anchor='mm')
im.save(out/'powertrain.png')
