"""Independent transfer insert at the existing centres. Geometry in SI, forces in N."""
import json
from math import acos, atan2, cos, pi, radians, sin, sqrt, tan, tau
from section import D, stage
from linkage import ROOT, H, V, np

S = json.loads((ROOT/'engineering/powertrain/transfer.json').read_text())
AXES, RADII, MODULE, TIP_GAP, _ = stage('transfer')
Y = H['transfer']['center'][1]
R = float(RADII[0])
N = D['transfer']['teeth'][0]
BETA = atan2(*(AXES[1]-AXES[0])[::-1])
NAMES = ('return','idler','output')


def profile(s, steps=8):
    """CCW XZ contour. Remove half the pair backlash from each tooth at pitch."""
    phi = radians(s['pressure_deg'])
    base = R*cos(phi)
    root, tip = R-1.25*MODULE, R+MODULE
    assert root < base < R < tip
    half = pi/(2*N)-s['backlash']/(4*R)
    flank = []
    # Involute parameter is the unwound length divided by base radius.
    for t in np.linspace(0, sqrt((tip/base)**2-1), steps+1):
        a = half+tan(phi)-phi-(t-atan2(t,1))
        flank.append((float(a),float(base*sqrt(1+t*t))))
    assert 0 < flank[-1][0] < flank[0][0] < pi/N
    # Short root relief, not a generated cutter fillet.
    foot = flank[0][0]+.007
    tooth = [(-pi/N,root),(-foot,root)]+[(-a,r) for a,r in flank]+flank[::-1]+[(foot,root)]
    return np.array([(a+i*tau/N,r) for i in range(N) for a,r in tooth])


def layout(s):
    """Journal, counterbore and housing profiles, in the local axial/radial plane."""
    cat = s['catalog']['bearings']
    face, outer = s['face']/2, s['outer_station']
    wall = H['transfer']['size'][1]/2-D['wall']
    dog = D['dog']
    assert len(s['supports']) == 3
    for i, key in enumerate(s['supports']):
        b = cat[key]
        seat, od = b['Fw']/2,b['D']/2
        boss = od+s['boss_wall']
        pocket = boss+s['boss_clearance']
        shoulder = outer-b['C']
        web = shoulder-s['pocket_gap']
        seal = seat+s['seal_section']
        # A bearing slid on from aft must clear the gearbox mating land.
        hub = D['return_OD']/2 if i==0 else seat
        assert 0 < s['proxy_radial_gap'] <= .00005
        proxy = (seat+s['proxy_radial_gap'])/cos(pi/(3*N))
        bore = [D['return_bore']/2,s['idler_bore']/2,0][i]
        starts = [-(wall-.002),-(wall-.002),dog['center'][1]-.006-Y]
        ends = [H['rear_output'][1]+D['return_engagement']-Y,wall-.002,H['rear_output'][1]-Y]
        assert 0 <= bore < hub <= seat < proxy < seal <= b['Da_max']/2 < od < boss < pocket
        assert seat-bore >= .012 and (i != 2 or seat>D['transfer']['journal_OD']/2)
        assert 0 < web < shoulder < face < outer < outer+D['seal_width'] < wall
        assert min(-starts[i],ends[i]) >= outer+D['seal_width']
        yield dict(index=i, name=NAMES[i], key=key, bearing=b, seat=seat, od=od,
                   boss=boss, pocket=pocket, shoulder=shoulder, web=web, seal=seal,
                   hub=hub, proxy=proxy, bore=bore, start=starts[i], end=ends[i], wall=wall,
                   phase=BETA+(pi/N if i==1 else 0))


def calculate(s=S):
    cfg = D['rating']
    duty = cfg['duty_rpm_fraction']
    assert abs(sum(f for f,_,_ in duty)-1)<1e-10
    assert all(0<f<=1 and rpm>0 and 0<load<=1 for f,rpm,load in duty)
    assert list(D['transfer']['teeth']) == [N]*3 and N%2==0
    assert np.allclose(RADII,R) and 0<s['backlash']<.001
    assert min(s['boss_wall'],s['seal_section'],s['idler_bore'])>0
    assert s['reaction_bias']>=1 and cfg['static_safety']>=1
    assert D['primary']['journal_OD'] < D['return_bore']
    assert np.isclose(H['rear_output'][1]-Y,H['transfer']['size'][1]/2)
    assert np.allclose(H['front_output'],[AXES[2,0],Y-H['transfer']['size'][1]/2,AXES[2,1]])
    phi = radians(s['pressure_deg'])
    face = s['face']
    torque = V['powertrain']['peak_Nm']*D['converter_stall_ratio']*max(map(abs,D['gears']))*cfg['load_factor']
    ft = torque/R
    path = 2*(sqrt((R+MODULE)**2-(R*cos(phi))**2)-R*sin(phi))
    ratio = path/(pi*MODULE*cos(phi))
    assert ratio>1.3 and N>2/sin(phi)**2
    elastic = 210e9/(2*(1-.30**2))
    def hertz(angle,width):
        return sqrt(ft/cos(angle)*elastic/(pi*width*R*sin(angle)/2))/1e6
    base = hertz(radians(cfg['pressure_deg']),D['transfer']['face'])
    full_face = face-2*s['tip_relief_axial']
    assert 0<full_face<=face and 0<s['tip_relief_radial']<MODULE
    new = hertz(phi,full_face)
    assert new<base
    # At contact entry both gears must still be on the involute.
    roll = R*sin(phi)-path/2
    assert roll>0
    stack = sum(cfg['manufacturing_mm'])/1000+cfg['thermal_K']*cfg['thermal_cte']*H['transfer']['size'][1]/2
    outer = s['outer_station']
    supports = {}
    exponent = 10/3
    damage = sum(60*f*rpm*load**exponent for f,rpm,load in duty)/1e6
    for a in layout(s):
        b = a['bearing']
        reaction = ft if a['index']==1 else ft/(2*cos(phi))
        peak = reaction*s['reaction_bias']
        C = peak*(damage*cfg['roller_life_hours'])**(1/exponent)
        C0 = peak*cfg['static_safety']
        life = (b['Cr_N']/peak)**exponent/damage
        assert C <= b['Cr_N'] and C0 <= b['C0r_N'],a['key']
        # Simply supported journal, centre load. Does not include case compliance.
        I = pi*(a['seat']**4-a['bore']**4)/4
        span = 2*outer-b['C']
        slope = (2*peak)*span**2/(16*210e9*I)
        assert slope<s['catalog']['inclination']
        def torsion(radius):
            assert radius>a['bore']
            return 2*torque*radius/(pi*(radius**4-a['bore']**4))*1e-6
        shear = 0 if a['index']==1 else torsion(a['seat'])
        # Screen either output end at full torque, separately. No net idler
        # shaft torque under the balanced spur assumption.
        ends={}
        if a['index']==0:
            ends['gearbox_land']=torsion(D['return_OD']/2)
        if a['index']==2:
            for name in ('front_dog_neck','rear_prop_neck'):
                ends[name]=torsion(D['transfer']['journal_OD']/2)
        bins = []
        for f,rpm,load in duty:
            frac = peak*load/b['Cr_N']
            bins.append(dict(rpm=rpm,P_over_C=round(frac,4),within_table_basis=bool(
                frac<=s['catalog']['ordinary_P_over_C'] and rpm<=b['oil_rpm'])))
        reserves = dict(wall=a['wall']-outer-D['seal_width']-stack,
                        axial=s['pocket_gap']-stack,radial=s['boss_clearance']-stack,
                        rim=R-1.25*MODULE-a['pocket'],web=2*a['web'])
        assert min(reserves.values())>.0005 and reserves['web']>=.012 and reserves['rim']>2*MODULE
        supports[a['name']] = dict(bearing=a['key'],balanced_N=round(reaction,1),
            high_side_N=round(peak,1),required_C_N=round(C,1),required_C0_N=round(C0,1),
            basic_L10_h=round(life,1),static_ratio=round(b['C0r_N']/peak,3),
            journal_shear_MPa=round(shear,1),journal_slope_mrad=round(slope*1000,4),
            end_shear_MPa={name:round(value,1) for name,value in ends.items()},
            governing_nominal_shear_MPa=round(max([shear,*ends.values()]),1),
            dimensions_mm={k:round(v*1000,3) for k,v in reserves.items()},speed_screen=bins)
    polar = profile(s)
    return dict(pitch_diameter_mm=round(2000*R,4),module_mm=round(1000*MODULE,4),
        torque_Nm=round(torque,2),tangential_N=round(ft,1),radial_N=round(ft*tan(phi),1),
        pitch_contact_MPa=round(new,1),baseline_MPa=round(base,1),contact_ratio=round(ratio,4),
        involute_start_radius_mm=round(1000*sqrt((R*cos(phi))**2+roll**2),3),
        tip_land_mm=round(2*min(abs(polar[:,0]))*(R+MODULE)*1000,3),
        tip_wall_mm=round(TIP_GAP*1000,3),stack_mm=round(stack*1000,4),supports=supports,
        six_bearings_kg=round(2*sum(a['bearing']['kg'] for a in layout(s)),3),
        status='Basic radial rating screen only. Speed, thermal, tooth life and axial restraint open.')


if __name__=='__main__':
    print(json.dumps(calculate(),indent=2))
