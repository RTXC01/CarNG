"""Engineering budgets. Screen loads and packaging without implying component certification."""
from linkage import ROOT,V,H,L,R,np
from section import stage,data,D
from math import sin,cos,pi,radians,sqrt,prod
import json,sys

def read(name):
    return json.loads((ROOT/name).read_text(encoding="utf-8"))

def balance(stock):
    b=read('engineering/chassis/budget.json')
    parts={}
    for name,(kg,p) in b['kg_and_point'].items():
        if isinstance(p,str): p=H[p]['center']
        if name in ('front wheels','rear wheels'): p=[0,L if name.startswith('rear') else 0,R]
        if name.startswith('spare'): p=[0,L+H['spare']['dy'],H['spare']['z']]
        parts[name]=(kg,p)
    f=H['fuel_cell']
    liters=prod(f['size'])*1000*f['usable_fraction']
    fuel=liters*f['density_kg_L']
    def case(stock_key='nominal_2p0',fill=1,y=None,scale=1):
        loads={k:(kg*scale,list(p)) for k,(kg,p) in parts.items()}
        tank=loads['safety cell with pump and feed'][1]
        if y is not None:tank[1]=y
        loads['fuel']=(fuel*fill,tank)
        frame=stock[stock_key]
        loads['tubes']=(frame['mass_kg'],frame['center'])
        m=sum(kg for kg,p in loads.values())
        cg=sum(kg*np.array(p) for kg,p in loads.values())/m
        rear=m*cg[1]/L
        assert 0<rear<m and abs(rear*L-sum(kg*p[1] for kg,p in loads.values()))<1e-8
        return dict(kg=round(m,2),over_target_kg=round(m-V['curb_target'],2),cg_m=cg.round(5).tolist(),
                    front_kg=round(m-rear,2),rear_kg=round(rear,2),rear_pct=round(100*rear/m,2))
    dev=b['mass_uncertainty_fraction']
    return dict(estimated_usable_L=round(liters,2),fuel_kg=round(fuel,2),curb=case(),empty=case(fill=0),
        rear_tank_counterfactual=case(y=b['alternate_cell_y']),thin=case('thin_1p6'),heavy=case('heavy_2p5'),
        low_assumptions=case('thin_1p6',scale=1-dev),high_assumptions=case('heavy_2p5',scale=1+dev))

def ratings(metrics):
    spec=D['rating']
    phi=radians(spec['pressure_deg'])
    K=spec['load_factor']
    out={}
    for name in ['primary','transfer']:
        gear=D[name]
        result=metrics[name]
        _,r,module,_,_=stage(name)
        force=K*result['peak_input_Nm']/r[0]
        hot=1000*spec['thermal_K']*spec['thermal_cte']*H[name]['size'][1]/2
        reserve=result['net_after_gap_and_seal_mm']-sum(spec['manufacturing_mm'])-hot
        assert reserve>1.5
        # 20 degree full-depth Lewis approximation, single loaded tooth.
        Y=pi*(.154-.912/min(gear['teeth']))
        equivalent_radius=sin(phi)/(1/r[0]+1/r[1])
        elastic=210e9/(2*(1-.30**2))
        hertz=sqrt(force/cos(phi)*elastic/(pi*gear['face']*equivalent_radius))
        bearings={}
        for pos,reaction in [('end',force/(2*cos(phi))),('idler',force)]:
            speed_ratio=1 if pos=='end' else r[0]/r[1]
            exponent=10/3
            # Hours fractions, rpm and load relative to the factored peak. ISO basic roller life inversion.
            damage=sum(hours*speed_ratio*rpm*load**exponent for hours,rpm,load in spec['duty_rpm_fraction'])
            dynamic=reaction*(spec['roller_life_hours']*60*damage/1e6)**(1/exponent)
            bearings[pos]=dict(peak_kN=round(reaction/1000,2),required_C0_kN=round(spec['static_safety']*reaction/1000,2),
                               required_C_kN=round(dynamic/1000,2))
        out[name]=dict(hot_growth_mm=round(hot,4),remaining_mm=round(reserve,4),
            factored_root_MPa=round(force/(gear['face']*module*Y)*1e-6,1),
            pitch_contact_MPa=round(hertz*1e-6,1),roller_support= bearings)
    return out

def interfaces(metrics,shaft):
    j=H['joint_study']
    torque=metrics['transfer']['peak_input_Nm']*j['torque_factor']
    from contracts import shaft_margins
    margins=shaft_margins(j,shaft)
    assert margins==shaft['allowances'],'stale shaft allowances'
    angles=[shaft['max_'+end][end+'_deg'] for end in ('pinion','transfer')]
    assert angles==[metrics['rear_joint_demand'][end]['angle_deg'] for end in ('pinion','transfer')]
    theta=radians(max(angles)+j['angle_allowance_deg'])
    boot=j['boot_offset']*cos(theta)-j['boot_radius']*sin(theta)-j['width']/2-j['bolt_height']
    # The internal slip tube is specified by the distance from the rear CV to its splined nose.
    stop=j['slip_start']
    lip=stop+j['slip_length']
    reach=j['male_reach']
    overlap=lip-(j['slip_max']-reach)
    bottom=j['slip_min']-reach-stop
    assert overlap>=1.5*j['slip_root_OD'] and min(bottom,boot)>0
    q=j['slip_root_OD']
    # Retract both flange registers at static ride along the parallel flange axes.
    p=np.array(H['pinion'])-H['rear_output']
    p[1]-=2*(j['face_to_center']+j['register_release'])
    release=np.linalg.norm(p)-j['slip_min']
    assert release>0
    bench=max(D['input_engagement'],D['return_engagement'])+.005
    return dict(cv_demand_Nm=round(torque,1),projected_Nm=round(torque/cos(theta),1),
        boot_to_fastener_axial_mm=round(boot*1000,2),
        stub_shear_MPa=round(16*torque/(pi*j['stub_root']**3)*1e-6,2),
        slip_shear_MPa=round(16*torque*q/(pi*(q**4-j['slip_bore']**4))*1e-6,2),
        full_extension_engagement_mm=round(overlap*1000,2),collapsed_bottom_mm=round(bottom*1000,2),
        flange_release_remaining_mm=round(release*1000,2),bench_draw_mm=round(bench*1000,2),
        bench_spline_gaps_mm=[round((bench-D[k])*1000,2) for k in ('input_engagement','return_engagement')])

def report(check):
    shaft=read('tests/validation/rear_shaft.json')
    metrics=data()
    assert metrics==read('tests/validation/drive_section.json')
    return dict(master_sha256=check['master_sha256'],mass=balance(check['architecture']['frame_stock']),
                drive=ratings(metrics),shaft=interfaces(metrics,shaft))
if __name__=='__main__':
    check=read('builds/check.json' if '--stage' in sys.argv else 'tests/validation/blockout.json')
    result=report(check)
    path=ROOT/'tests/validation/packaging.json'
    path.write_text(json.dumps(result,indent=2)+'\n')
    print(path.read_text())
