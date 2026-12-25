"""Calibrated XZ elevation and matched contact checks."""
from PIL import Image,ImageDraw,ImageFont
from return_layout import A,LEFT,RIGHT,B,TOP,FLOOR,X
from return_load import WORK,load


def diagram(directory,mesh,cases,paired,grid):
    bg='#101925'
    white='#eff6fa'
    grey='#b7c7d4'
    blue='#82e1ed'
    amber='#ffab61'
    im=Image.new('RGB',(1740,980),bg)
    with Image.open(directory/'profile.png') as photo:
        im.paste(photo.convert('RGB').resize((960,720)),(0,122))
    pen=ImageDraw.Draw(im)
    def label(x,y,s,pt=22,c=grey,strong=False,anchor='la'):
        font=ImageFont.truetype('arialbd.ttf' if strong else 'arial.ttf',pt)
        pen.text((x,y),s,font=font,fill=c,anchor=anchor)
    label(52,24,'STRATOS    /    03      +      TRANSFER CASE',22,amber,True)
    label(52,69,'Lower return and recessed shoe',40,white,True)
    def xy(x,z): return (480+(x+.199)*960/.224,482-(z-.443)*960/.224)
    pen.line([xy(x,z) for x,z in [(A,TOP+.00085),(LEFT,FLOOR+.00085),
              (RIGHT,FLOOR+.00085),(B,TOP+.00085)]],amber,3)
    for x in [X-.032,X+.032]:
        pen.line([xy(x,FLOOR-.002),xy(x,FLOOR-.014)],blue,2)
    pen.line([xy(X-.032,FLOOR-.012),xy(X+.032,FLOOR-.012)],blue,2)
    label(*xy(X,FLOOR-.018),'64 x 6 mm machined pads',21,blue,True,'mm')
    label(55,221,'6 mm added film width',23,amber,True)
    pen.line([(292,264),(312,300),xy(LEFT+.009,TOP)],amber,3)
    shell=min(r['shell_mm'] for r in mesh['relief_mm'].values())
    label(55,720,'Bracket retained   /   %.2f mm X gap   /   %.2f mm shell relief'%(mesh['tube_x_mm'],shell),22,white)
    pen.line((55,788,55+.05*960/.224,788),white,4)
    label(295,774,'50 mm',21,white)
    label(55,892,'Front view   /   Fore shell and fork hidden   /   Cold fit',22)
    pen.line((966,64,966,917),'#394859',2)
    label(1018,64,'Elastic peak peel',33,white,True)
    label(1018,112,'60 mm missing film   /   4 kN reference draw')
    c_map=cases['cases'] if 'cases' in cases else cases
    p_map=paired['cases'] if 'cases' in paired else paired
    g_map=grid['cases']
    for i,(design,sign,name) in enumerate([('stock',-1,'Original'),('step',-1,'Stepped'),
                                           ('stock',1,'Original'),('step',1,'Stepped')]):
        v=c_map[f'{design}/12/64/1/{sign}/nominal']['peak_peel_MPa']
        y=172+58*i+24*(i//2)
        col=amber if sign<0 else blue
        label(1018,y,('Reverse' if sign<0 else 'Positive')+'   /   '+name,20,white)
        pen.rectangle((1232,y+2,1232+v*1.77,y+22),col)
        label(1680,y+11,'%.2f MPa'%v,21,col,True,'rm')
    label(1018,468,'Center pitch compression',31,white,True)
    label(1018,520,'56 mm wave (phase 0)   /   Cold, 85% draw   /   Intact film')
    label(1018,572,'Elements per pitch',20)
    label(1410,572,'Lower, reverse',20,amber,True,'ma')
    label(1610,572,'Upper, positive',20,blue,True,'ma')
    for i,sub in enumerate((12,24,36)):
        y=616+i*42
        label(1018,y,str(sub),22,white)
        for j,sign in enumerate((-1,1)):
            v=p_map[f'{sub}/100/low/{sign}/wave']['pitch_N'][2+5*j]
            label(1410+200*j,y,'%.2f N'%v,22,(amber,blue)[j],True,'ma')
    p4_intact=min(g_map['0/36/-50/1/phase4/low']['pitch_N'])
    p4_void=min(g_map['1/36/-50/1/phase4/low']['pitch_N'])
    max_dry=max(r['dry_fraction'] for r in g_map.values())*100
    label(1018,766,'180° shifted wave (phase 4, 36 el./pitch):',21,white,True)
    label(1018,804,'%.2f N intact  /  %.2f N damaged  (up to %.1f%% dry)'%(p4_intact,p4_void,max_dry),21,amber,True)
    label(1018,852,'5 kN center pair   /   4.5 kN elsewhere',21)
    label(1018,892,'Local lift persists. No torque release.',22,amber,True)
    return im


if __name__=='__main__':
    diagram(WORK,*(load(WORK/(f+'.json')) for f in ['return','cases','paired','grid'])).save(WORK/'fit.png')
