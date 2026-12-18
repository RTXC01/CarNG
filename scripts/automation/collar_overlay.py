"""Calibrated XZ elevation and bolt seat masks with the lower face load trace."""
from PIL import Image,ImageDraw,ImageFont
from flange_layout import HALF,F,X,STATIONS,WIDTH,HEIGHT,np
from collar_load import WORK,pixels,load


def diagram(directory,maps,data):
    bg='#101925'
    white='#eef4f7'
    grey='#b4c3ce'
    blue='#86eaf2'
    orange='#ffad69'
    output=Image.new('RGB',(1740,1010),bg)
    with Image.open(directory/'elevation.png') as im:
        output.paste(im.convert('RGB').resize((960,720)),(0,110))
    pen=ImageDraw.Draw(output)
    def label(x,y,s,pt=22,c=grey,bold=False,anchor='la'):
        f=ImageFont.truetype('arialbd.ttf' if bold else 'arial.ttf',pt)
        pen.text((x,y),s,font=f,fill=c,anchor=anchor)
    label(55,40,'STRATOS    /    03      +      TRANSFER CASE',22,orange,True)
    label(55,83,'Bearing collars',43,white,True)
    scale=960/.72
    for s in (-1,1):
        cy=470-s*(HALF+F['rise'])*scale
        for x in STATIONS:
            cx=480+(x-X)*scale
            pen.ellipse((cx-13,cy-13,cx+13,cy+13),outline=orange if s==1 else blue,width=2)
    label(480,195,'Remove primary for upper access',22,orange,True,'mm')
    label(480,743,'Lower row   /   28 mm pitch',22,blue,True,'mm')
    pen.line((55,869,55+scale*.1,869),white,4)
    label(210,854,'100 mm',21,white)
    label(55,930,'Front elevation    /    Nominal fit    /    Film shown intact',22)
    pen.line((968,68,968,951),'#384c5d',2)
    label(1020,64,'Lower center fastener',31,white,True)
    label(1020,117,'Common flat area at 25 micrometre sampling',22)
    for x,k,title,col in [(1170,'small','Original',orange),(1510,'collar','Collared',blue)]:
        datum=maps[k]['seats'][2]
        mask=Image.fromarray(pixels(datum)*255).resize((244,244),Image.Resampling.LANCZOS)
        output.paste(col,(x-122,172,x+122,416),mask)
        label(x,456,title+'   %.2f mm\u00b2'%(datum['both']*.025**2),22,col,True,'mm')
    label(1020,535,'Lower split pressure',30,white,True)
    label(1020,584,'60 mm film loss, positive torque, 4 kN draw',22)
    v=data['cases']['2_void_net_collar_nominal_+1']
    force=np.array(v['face_N'][0])
    dx=WIDTH/(len(force)-1)
    pressure=force*2/(dx*(HEIGHT-np.pi*F['bore']**2/F['pitch']))/1e6
    pressure[[0,-1]]*=2
    assert abs(pressure.max()-v['face_peak_MPa'])<.001
    for value in (0,10,20,30):
        y=854-6*value
        pen.line((1080,y,1640,y),'#384c5d',1)
        label(1060,y,str(value),18,grey,False,'rm')
    label(1080,635,'MPa',17)
    for x in STATIONS:
        u=1360+560*(x-X)/WIDTH
        pen.line((u,664,u,854),'#384c5d',1)
        label(u,880,str(round(x*1000)),18,grey,False,'mm')
    for series,col in zip(pressure.T,(orange,blue)):
        pen.line(list(zip(np.linspace(1080,1640,len(series)),854-6*series)),col,4)
    label(1030,933,'Inner',21,orange,True)
    label(1130,933,'Outer',21,blue,True)
    label(1280,933,'Fastener X coordinates in mm',21)
    return output


if __name__=='__main__':
    diagram(WORK,load(WORK/'seats.json'),load(WORK/'load.json')).save(WORK/'pressure.png')

