"""Calibrated rear projection of the saddle and circular CV envelope."""
from PIL import Image,ImageDraw,ImageFont
from saddle_layout import ROOT,H,TOP,P,WIDTH,np


def project(directory):
    base=Image.open(directory/'overlay.png').convert('RGB')
    assert base.size==(1200,900)
    im=Image.new('RGB',(1740,900),'#101925')
    im.paste(base)
    dr=ImageDraw.Draw(im)
    cyan='#79ebf8'
    white='#eff6fa'
    amber='#ffa15f'
    def label(x,y,s,size=25,fill=white,bold=False):
        font=ImageFont.truetype('arialbd.ttf' if bold else 'arial.ttf',size)
        dr.text((x,y),s,font=font,fill=fill)
    scale=1200/.30
    cx=600
    cy=450-(H['rear_output'][2]-.489)*scale
    r=H['joint_study']['outer_radius']
    radius=scale*r
    dr.ellipse((cx-radius,cy-radius,cx+radius,cy+radius),outline=cyan,width=3)
    dr.line((cx-26,cy,cx+26,cy),cyan,2)
    dr.line((cx,cy-26,cx,cy+26),cyan,2)
    dx=P['arm_offset']-WIDTH/2
    dz=H['rear_output'][2]-TOP
    distance=np.hypot(dx,dz)
    for sign in (-1,1):
        x=cx+sign*dx*scale
        y=cy+dz*scale
        dr.line((x+sign*WIDTH*scale,y,x,y,x,y+80),amber,3)
        dr.line((cx+sign*dx*scale*r/distance,cy+dz*scale*r/distance,x,y),white,4)
        dr.ellipse((x-6,y-6,x+6,y+6),fill=amber)
    label(1240,50,'STRATOS    /    03',22,amber,True)
    label(1240,112,'Output saddle',50,white,True)
    label(1240,182,'Rear projection   ·   Nominal fit',25)
    dr.line((1240,250,1690,250),'#485965',2)
    label(1240,295,'CV housing radius',24,cyan,True)
    label(1240,328,f'{1000*r:.3f} mm',35)
    label(1240,418,'Arm corner from shaft axis',24,amber,True)
    label(1240,455,f'{1000*dx:.1f} across   /   {1000*dz:.1f} down   mm',25)
    label(1240,555,'Minimum radial reserve',24,white,True)
    label(1240,592,f'{1000*(distance-r):.3f} mm',46,cyan,True)
    label(1240,676,'Before tolerances and deflection',23)
    dr.line((1240,803,1440,803),white,3)
    for x in (1240,1440): dr.line((x,793,x,813),white,3)
    label(1460,788,'50 mm',23)
    return im


if __name__=='__main__':
    directory=ROOT/'builds/saddle'
    project(directory).save(directory/'clearance.png')
