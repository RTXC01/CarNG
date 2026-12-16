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
            bearing_end_clearance_mm=round(ga*1000,3),
            net_after_gap_and_seal_mm=round((ga-D['bearing_gap']-D['seal_width'])*1000,3),
            end_bearing_reaction_kN=round(force/2/math.cos(math.radians(20))/1000,3),
            idler_bearing_reaction_kN=round(force/1000,3),peak_input_Nm=T,tangential_kN=round(force/1000,3),
            radial_kN=round(force*math.tan(math.radians(20))/1000,3),
            nominal_solid_shear_MPa=round(16*T/(math.pi*d**3)/1e6,2),
            lewis_screen_MPa=round(force/(s['face']*m*.35)/1e6,2))
    OD,ID=D['return_OD'],D['return_bore']
    assert D['primary']['journal_OD']<ID<OD<D['transfer']['bearing_OD']
    metrics['return_shear_MPa']=round(16*base*max(map(abs,D['gears']))*OD/(math.pi*(OD**4-ID**4))/1e6,2)
    metrics['signed_output_Nm_no_losses']=[round(base*g,1) for g in D['gears']]
    assert min(metrics[k]['net_after_gap_and_seal_mm'] for k in ('primary','transfer'))>0
    dog=D['dog']
    clearance=dog['pcd']*math.sin(math.pi/(dog['dogs']*2))-dog['lug_diameter']
    assert clearance>0 and dog['stroke']>dog['engagement']
    demand=base*max(map(abs,D['gears']))
    metrics['coupling']=dict(interleaved_gap_mm=round(clearance*1000,3),
        stroke_mm=1000*dog['stroke'],sleeve_end_margin_mm=round((.054-.032-dog['stroke'])*1000,3),
        radial_input_gap_mm=round(500*(ID-D['primary']['journal_OD']),3),
        force_per_lug_kN_half_sharing=round(demand/(dog['pcd']/2)/(dog['dogs']/2)/1000,3))
    linkage=json.loads((ROOT/'tests/validation/rear_shaft.json').read_text())
    metrics['rear_joint_demand']={}
    for end in ('pinion','transfer'):
        angle=linkage['max_'+end][end+'_deg']
        # Equivalent moment for a projected lever reduced by cos(angle).
        # A sizing scenario only. Supplier articulation curves must supersede this.
        metrics['rear_joint_demand'][end]=dict(angle_deg=angle,peak_Nm=demand,
            projected_lever_equivalent_Nm=round(demand/math.cos(math.radians(angle)),2))
    metrics['service']={}
    # First-order clearance before the mesh sweep of gearbox/transfer downward as a cassette after pan,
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
            for rr,color,style in [(rad, col,'-'),(rad+m*1000,col,':'),(spec['bearing_OD']*500,ink,'-'),((D['return_OD'] if name=='transfer' and i==0 else spec['journal_OD'])*500,ink,':')]:
                ax.add_patch(Circle((u,v),rr,fill=False,lw=1.5,color=color,ls=style))
            ax.text(u,v,str(i+1),ha='center',va='center',size=11,color=ink)
        ax.set_xlim(x-w/2-13,x+w/2+13)
        ax.set_ylim(z-h/2-17,z+h/2+17)
        ax.set_xlabel('X   /   mm')
        ax.set_ylabel('Z   /   mm')
        ax.set_aspect('equal')
        ax.spines[['top','right']].set_visible(False)
        ax.tick_params(labelsize=8)
    axes[2].remove()
    def band(ax,start,end,inner,outer,color):
        for sign in (-1,1):
            ax.add_patch(Rectangle((start,sign*inner),end-start,sign*(outer-inner),fc=color,ec='white',lw=.35))
    def section(ax,key,i,col):
        d=D[key]
        u=H[key]['center'][1]*1000
        w=d['face']*500
        bore=(D['return_OD'] if (key,i)==('transfer',0) else d['journal_OD'])*500
        band(ax,u-w,u+w,bore,stage(key)[1][i]*1000,col)
        for side in (-1,1):
            a=u+side*(w+1000*D['bearing_gap'])
            b=a+side*1000*d['bearing_width']
            band(ax,a,b,bore,d['bearing_OD']*500,ink)
            band(ax,b,b+side*D['seal_width']*1000,bore,bore+6,'#cb2944')
            e=u+side*H[key]['size'][1]*500
            band(ax,e,e-side*D['wall']*1000,bore+1,108,'#8394a4')
    for j,title in enumerate(['03   Automatic axis  /  X +155, Z 622','04   Output axis  /  X −217, Z 573']):
        ax=fig.add_axes([.715,.545-j*.31,.264,.198])
        ax.set_title(title,loc='left',size=11,color=ink,weight='bold',pad=8)
        ax.set_xlim(1988,2275)
        ax.set_ylim(-111,111)
        ax.set_yticks([-90,0,90])
        ax.tick_params(labelsize=8)
        ax.spines[['top','right']].set_visible(False)
        ax.set_xlabel('Y  /  mm aft',fontsize=8)
        if j==0:
            band(ax,1998,(H['rear_output'][1]+D['input_engagement'])*1000,0,D['primary']['journal_OD']*500,orange)
            band(ax,2115,(H['rear_output'][1]+D['return_engagement'])*1000,D['return_bore']*500,D['return_OD']*500,blue)
            section(ax,'primary',2,orange)
            section(ax,'transfer',0,blue)
        else:
            section(ax,'transfer',2,blue)
            y=D['dog']['center'][1]*1000
            band(ax,y-54,y-6,0,37.5,orange)
            band(ax,y-6,H['rear_output'][1]*1000,0,37.5,blue)
            band(ax,y-32,y-9,37.5,49,orange)
            band(ax,y-19,y-9,49,66,orange)
            band(ax,y-9,y+7,50,64,'#aa8436')
            band(ax,y+7,y+23,37.5,66,blue)
    fig.text(.056,.11,'01    Converter → idler → input     |     02    Hollow return → idler → rear output and front dog clutch',fontsize=11,color=ink)
    fig.text(.056,.055,'Axial sections use independent scales. Navy supports, red seals, grey wall bands, gold dog engagement. Pitch volumes only. Dimensions in millimetres.',fontsize=9,color=ink)
    fig.savefig(ROOT/'renders/comparison/drive_section.png',dpi=128)
if __name__=='__main__':
    report=data()
    (ROOT/'tests/validation/drive_section.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report)
    draw()
