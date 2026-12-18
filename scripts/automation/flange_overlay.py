"""Calibrated face projection of drill axes, service obstructions and test region."""
from PIL import Image,ImageDraw,ImageFont
from flange_layout import WORK,STATIONS,X,HALF,F,WIDTH
from joints import REINFORCEMENT as R
from evidence import load


def diagram(directory,mesh):
    im=Image.new('RGB',(1740,900),'#101925')
    with Image.open(directory/'elevation.png') as base:
        assert base.size==(1200,900)
        im.paste(base.convert('RGB'))
    draw=ImageDraw.Draw(im)
    cyan='#86eaf2'
    amber='#ffad69'
    white='#eef4f7'
    scale=1200/.72
    def text(x,y,s,size=24,color=white,bold=False):
        font=ImageFont.truetype('arialbd.ttf' if bold else 'arial.ttf',size)
        draw.text((x,y),s,font=font,fill=color)
    def span(width,y,dy,color,title):
        a,b=600-scale*width/2,600+scale*width/2
        draw.line((a,y,b,y),color,2)
        for x in (a,b): draw.line((x,y-8,x,y+8),color,2)
        draw.text((600,y+dy),title,font=ImageFont.truetype('arialbd.ttf',21),fill=color,anchor='mm')
    for s,row in [(1,'upper'),(-1,'lower')]:
        y=450-s*(HALF+F['rise'])*scale
        for i,x in enumerate(STATIONS):
            u=600+(x-X)*scale
            r=scale*F['tool_radius']
            color=amber if mesh['access'][f'{row}_{i}_fore'] else cyan
            draw.rectangle((u-r,y-r,u+r,y+r),outline=color,width=2)
    span(WIDTH,154,-24,white,f'{1000*WIDTH:.0f} mm')
    span(R['defect_length'],746,25,amber,f'{1000*R["defect_length"]:.0f} mm')
    text(1240,56,'STRATOS    /    03',22,amber,True)
    text(1240,116,'Idler flanges',46,white,True)
    text(1240,185,'Front elevation   /   Cold fit')
    draw.line((1240,249,1695,249),'#526573',2)
    text(1240,288,'Upper row',27,amber,True)
    text(1240,331,'Primary drive blocks all five')
    text(1240,364,'80 mm front access paths.')
    text(1240,435,'Lower row',27,cyan,True)
    text(1240,478,'Five clear front paths.')
    text(1240,511,'All ten rear paths clear.')
    text(1240,582,'Missing film trial',27,amber,True)
    text(1240,625,'Lower seam, centered on idler.')
    text(1240,658,'Model only. Film shown intact.')
    draw.line((1240,803,1240+scale*.1,803),white,3)
    for x in (1240,1240+scale*.1): draw.line((x,793,x,813),white,3)
    text(1430,787,'100 mm')
    return im


if __name__=='__main__':
    diagram(WORK,load(WORK/'flange.json')).save(WORK/'access.png')
