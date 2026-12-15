"""Parametric pitch, support and load study. No implicit gear strength or bearing-life certification."""
from linkage import H,V,ROOT,np,norm
import math,json
D=H['drive_section']
def axis(name):
    x,y,z=H[name]['center']
    return np.array([x,z])
def stage(name):
    spec=D[name]
    a=axis('converter') if name=='primary' else axis('gearbox')
    b=axis('gearbox') if name=='primary' else np.array(H['rear_output'])[::2]
    p=np.array([a,(a+b)/2,b])
    teeth=np.array(spec['teeth'])
    module=norm(a-b)/sum(teeth[:2])
    radii=teeth*module/2
    dims=np.array(H[name]['size'])
    gap=(dims[::2]/2-D['wall']-abs(p-axis(name))-(radii+module)[:,None])
    gap_axial=(dims[1]-spec['face']-2*spec['bearing_width'])/2-D['wall']
    assert gap.min()>0 and gap_axial>0
    assert np.allclose(norm(p[1:]-p[:-1],axis=1),radii[1:]+radii[:-1])
    assert min(radii-1.25*module)>spec['bearing_OD']/2
    return p,radii,module,float(gap.min()),gap_axial
def data():
    base=V['powertrain']['peak_Nm']*D['converter_stall_ratio']
    metrics={}
    for name in ['primary','transfer']:
        p,r,m,g,ga=stage(name)
        s=D[name]
        T=base if name=='primary' else base*max(map(abs,D['gears']))
        d=s['journal_OD']
        force=T/r[0]
        metrics[name]=dict(axis_xz_mm=(p*1000).round(2).tolist(),pitch_diameters_mm=(2*r*1000).round(3).tolist(),
            transverse_module_mm=round(m*1000,4),radial_tip_to_wall_mm=round(g*1000,3),
            bearing_end_clearance_mm=round(ga*1000,3),peak_input_Nm=T,tangential_kN=round(force/1000,3),
            radial_kN=round(force*math.tan(math.radians(20))/1000,3),
            nominal_solid_shear_MPa=round(16*T/(math.pi*d**3)/1e6,2),
            lewis_screen_MPa=round(force/(s['face']*m*.35)/1e6,2))
    OD,ID=D['return_OD'],D['return_bore']
    assert D['primary']['journal_OD']<ID<OD<D['transfer']['bearing_OD']
    metrics['return_shear_MPa']=round(16*base*max(map(abs,D['gears']))*OD/(math.pi*(OD**4-ID**4))/1e6,2)
    metrics['signed_output_Nm_no_losses']=[round(base*g,1) for g in D['gears']]
    metrics['service']={}
    # Axial extraction of gearbox/transfer downward as a cassette after pan,
    # center crossmember, props and removable cradle pins have been removed.
    for name in ['primary','transfer','gearbox','converter']:
        x,y,z=H[name]['center']
        w,l,h=H[name]['size']
        fore=y-l/2-(H['firewall_y']+.055/2)
        rail=min(x-w/2+.401-.043,.401-.043-x-w/2)
        assert fore>0 and rail>0
        metrics['service'][name]=dict(firewall_mm=round(fore*1000,2),side_frame_mm=round(rail*1000,2))
    return metrics
def draw():
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.patches import Rectangle,Circle
    blue='#177588'
    orange='#ca521d'
    ink='#203040'
    fig,axes=plt.subplots(1,3,figsize=(14,6.6),gridspec_kw={'width_ratios':[1,1.52,1.25]})
    fig.subplots_adjust(left=.06,right=.98,top=.76,bottom=.22,wspace=.31)
    fig.text(.055,.923,'STRATOS     /     Rear-mid drive section',fontsize=20,weight='bold',color=ink)
    fig.text(.055,.861,'Pitch geometry in mm     •     forward-facing converter     /     coaxial automatic input and return     /     selectable front output',fontsize=11,color=ink)
    for ax,name,title,col in zip(axes,['primary','transfer'],['01   Drop train','02   Output train'],[orange,blue]):
        spec=D[name]
        p,r,m,g,ga=stage(name)
        w,h=np.array(H[name]['size'])[::2]*1000
        x,z=axis(name)*1000
        ax.set_title(title,loc='left',size=13,color=ink,weight='bold',pad=13)
        for t in (0,D['wall']*1000):
            ax.add_patch(Rectangle((x-w/2+t,z-h/2+t),w-2*t,h-2*t,fc='#f8fafb' if t else ink))
        for i,((u,v),rad) in enumerate(zip(p*1000,r*1000)):
            for rr,color,style in [(rad, col,'-'),(rad+m*1000,col,':'),(spec['bearing_OD']*500,ink,'-'),(spec['journal_OD']*500,ink,':')]:
                ax.add_patch(Circle((u,v),rr,fill=False,lw=1.5,color=color,ls=style))
            ax.text(u,v,str(i+1),ha='center',va='center',size=11,color=ink)
        ax.set_xlim(x-w/2-13,x+w/2+13)
        ax.set_ylim(z-h/2-17,z+h/2+17)
        ax.set_xlabel('X   /   mm')
        ax.set_ylabel('Z   /   mm')
        ax.set_aspect('equal')
        ax.spines[['top','right']].set_visible(False)
        ax.tick_params(labelsize=8)
    ax=axes[2]
    ax.set_title('03   Fold at gearbox axis',loc='left',size=13,color=ink,weight='bold',pad=13)
    for name,c in [('primary',orange),('transfer',blue)]:
        u=H[name]['center'][1]*1000
        d=H[name]['size'][1]*500
        w=D[name]['face']*500
        x=D[name]['bearing_width']*1000
        y=D[name]['bearing_OD']*500
        for sign in (-1,1):
            ax.add_patch(Rectangle((u-d,sign*104-3),2*d,6,color=ink))
            ax.add_patch(Rectangle((u-w,sign*75-18),2*w,36,color=c))
            for j in [-1,1]:
                ax.add_patch(Rectangle((u+j*(w+1+x/2)-x/2,sign*y-5),x,10,color=ink))
    for sign in [-1,1]:
        ax.add_patch(Rectangle((2130,sign*38-8),140,16,color=blue))
    ax.add_patch(Rectangle((2011,-27),259,54,color=orange))
    ax.set_xlabel('Y   /   mm aft')
    ax.set_ylabel('Offset from shaft axis   /   mm')
    ax.set_xlim(1980,2270)
    ax.set_ylim(-134,134)
    ax.set_aspect('equal')
    ax.tick_params(labelsize=8)
    ax.spines[['top','right']].set_visible(False)
    fig.text(.056,.11,'01    Converter → idler → input     |     02    Hollow return → idler → rear output and front dog clutch',fontsize=11,color=ink)
    fig.text(.056,.055,'Solid circles show pitch and bearing OD. Dotted circles show tip and shaft OD. Section 03 shows face widths and support bands. Concept sizing only.',fontsize=9,color=ink)
    fig.savefig(ROOT/'renders/comparison/drive_section.png',dpi=128)
if __name__=='__main__':
    report=data()
    (ROOT/'tests/validation/drive_section.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report)
    draw()
