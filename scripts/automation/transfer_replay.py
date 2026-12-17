"""Stage the insert under builds/transfer. No changes to the master or promoted artifacts."""
import json,sys,subprocess
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont,ImageChops
from transfer import ROOT,AXES,R,H,S,D,layout,calculate
from evidence import sha,load
from seal_track import expected as expected_tracks
from joints import fit as tie_fit,locations,J

WORK=ROOT/'builds/transfer'
VIEWS=['lands','hero','face','aft','top','closed','joint','unfastened','train','exploded','case','open_case','raking',
       'case_raking','closed_raking','open_raking','inside','idler','thrust','carrier']
IMAGES=VIEWS+['overlay']
FILES={'source':'blender/master/STRATOS_TRANSFER_SOURCE.blend',
       'product':'blender/production/STRATOS_TRANSFER.blend'}
REPORT='tests/validation/transfer.json'


def overlay():
    projection=load(WORK/'projection.json')
    im=Image.open(WORK/'face.png').convert('RGB')
    w,h=im.size
    scale=w/projection['width']
    canvas=Image.new('RGB',(w,h+148),'#10161d')
    canvas.paste(im,(0,65))
    draw=ImageDraw.Draw(canvas)
    def label(x,y,msg,color='#f2f6f7',size=22,anchor='mm'):
        font=ImageFont.truetype('arialbd.ttf',size)
        draw.text((x,y),msg,font=font,fill=color,anchor=anchor)
    orange='#ffa755'
    blue='#6de7e8'
    def pixel(x,z):
        return w/2+(x-projection['x'])*scale,65+h/2-(z-projection['z'])*scale
    x,y=pixel(*H['transfer']['center'][::2])
    dx,dz=[v*scale/2 for v in H['transfer']['size'][::2]]
    draw.rectangle((x-dx,y-dz,x+dx,y+dz),outline=orange,width=2)
    for (x,z),a in zip(AXES,layout(S)):
        i,j=pixel(x,z)
        draw.line((i-12,j,i+12,j),blue,2)
        draw.line((i,j-12,i,j+12),blue,2)
        for radius,color in [(R,blue),(a['seat'],orange)]:
            r=radius*scale
            draw.ellipse((i-r,j-r,i+r,j+r),outline=color,width=2)
        label(i,h+86,a['name'].upper()+'    /    '+a['key'])
        label(i,h+120,f"X {1000*x:+.1f}     Z {1000*z:.1f} mm",blue,19)
    for x,z in locations():
        i,j=pixel(x,z)
        r=J['boss_radius']*scale
        draw.ellipse((i-r,j-r,i+r,j+r),outline='#ffffff',width=2)
    label(44,40,'STRATOS    /    TRANSFER     03',size=27,anchor='lm')
    label(w-44,40,'FRONT     /     +X RIGHT',size=20,anchor='rm')
    label(44,86,'Pitch circles and shaft axes    /    White rings mark the eight ties',blue,19,'lm')
    label(w-44,86,'Journal diameters and case bounds',orange,19,'rm')
    canvas.save(WORK/'overlay.png')


def validate(info):
    assert info['calculation']==calculate()
    assert 0<info['case']['tangent_inset_mm']<50
    access=info['access']
    assert len(access)==len(locations())
    # Rays are a diagnostic with a different reach. Only the continuous
    # volumes decide screw and tool access, independently of one another.
    for row in access:
        counts=list(row['hits'].values())
        assert all(isinstance(n,int) and 0<n<=49 for n in counts)
        assert max(counts,default=0)<=row['blocked']<=min(49,sum(counts))
    service=info['withdrawal']
    assert service['stroke_mm']==90 and service['fore_parts']==19 and service['fore_triangles']>12000
    hits=service['first_contact_mm']
    assert set(hits).issubset(service['obstacles']) and len(service['tools'])==8
    for i,tools in enumerate(service['tools'],1):
        assert set(tools)=={'screw','driver'}
        for names in tools.values():
            assert names==sorted(set(names)) and set(names)<=set(service['obstacles'])
        # Preserve known conflicts while allowing additional swept contacts.
        if i in (1,2,3,4,6,7):
            assert all('primary' in names for names in tools.values())
        if i in (2,5,7,8): assert 'Rear bulkhead' in tools['driver']
        if i==5: assert 'Cockpit floor' in tools['driver']
    assert all(0<=time<=service['stroke_mm'] for time in hits.values())
    assert abs(min(hits.values())-34)<.001 and hits['Fixed dog flange']==min(hits.values())
    assert abs(hits['Cooling run']-76.3107)<.001
    assert len(hits)==28 and len([n for n in hits if 'lug' in n])==24
    m=info['mesh']
    assert m['objects']==50 and m['triangles']<51000 and m['vertices']>0
    assert m['shell_self_crossings']==0 and m['carrier_seat_rays']==288
    assert 0<m['uv']['area']<1 and m['uv']['minimum']>0 and m['uv']['overlaps']==0
    seats=m['joints'].copy()
    assert seats.pop('seat_samples')==24*J['facets'] and seats.pop('post_land_samples')==16*J['facets']
    assert 0<=seats.pop('max_seat_error_um')<1 and seats==tie_fit()
    assert .35<m['posts_kg']<.5 and .2<m['screws_kg']<.3
    assert 0<m['thrust_kg']<.2
    assert abs(sum(m[k+'_kg'] for k in ('film','rotors','bearings','shell','carriers','thrust','posts','screws'))-m['subtotal_kg'])<.0025
    budget=load('engineering/chassis/budget.json')['kg_and_point']['splitter and housing'][0]
    assert abs(budget-m['subtotal_kg']-m['remaining_kg'])<.001
    assert m['bearings_kg']==info['calculation']['six_bearings_kg']
    s=info['sweep']
    rim=J['reinforcement']
    outer=rim['outer_flare']
    profiles={}
    for row in layout(S):
        spec=S['idler_flare'] if row['index']==1 else outer
        for tag in ('fore','aft'):
            profiles[row['name']+'_carrier_'+tag]=[round(v*1000,4) for v in
                (spec['start'],row['boss'],row['wall'],spec['foot_radius'])]
    assert m['flare_profiles_mm']==profiles
    bond=m['bond']
    assert bond['boundary_edges']==48 and 7000<bond['area_mm2']<7200
    assert abs(bond['width_mm']-(D['wall']-2*rim['bevel'])*1000)<.0001
    assert bond['film_um']==rim['film']*1e6
    assert abs(bond['area_mm2']*1e-6*rim['film']*rim['density_kg_m3']-m['film_kg'])<1e-6
    assert s['flare_seat_rays']==576 and s['neighbor_flare_checks']==8*s['steps_per_pitch']
    assert s['gear_film_pairs']==3*s['steps_per_pitch']
    assert s['gear_post_pairs']==48*s['steps_per_pitch']
    assert s['pairs']==2 and s['rotor_shell_pairs']==6 and s['steps_per_pitch']>=96
    assert s['surface_clashes']==0 and s['both_flanks_engage_at_ride'] and s['half_pitch_fault_detected']
    assert info['driver_cases']==5 and s['input_rays']>=128
    assert s['support_pairs']==20 and s['legacy_clashes_detected']==12
    travel=s['travel']
    fit=S['idler_thrust']['fit_each']*1e6
    gap=S['idler_thrust']['float_each']*1e6
    limits=dict(tight=gap-fit,nominal=gap,loose=gap+fit,thermal_proxy=S['idler_thrust']['travel_proxy']*1e6)
    assert set(travel)==set(limits) and s['seal_bands']==6
    for label,stroke in limits.items():
        case=travel[label]
        assert abs(case['stroke_um']-stroke)<.01 and case['stop_brackets']==2
        assert case['poses']==2*s['steps_per_pitch']
        assert case['seal_tracks']==expected_tracks(stroke/1e6)
        clearance=case['min_sampled_mm']
        flares={shaft+'_flare_'+tag for shaft in ('return','output') for tag in ('fore','aft')}
        assert case['reinforcement_pairs']==5*case['poses']
        assert set(clearance)=={'bearing','seal','carrier','mesh_output','mesh_return','tip_cover','film'}|flares
        assert 25<clearance['film']<35 and all(15<clearance[name]<35 for name in flares)
        assert min(clearance.values())>0 and clearance['tip_cover']>info['calculation']['stack_mm']
        assert all(abs(clearance[key]-S['proxy_radial_gap']*1000)<.001 for key in ('bearing','seal'))
        assert abs(clearance['carrier']-(1000*S['pocket_gap']-stroke/1000))<.002
    assert s['thrust_rays']==192 and s['overtravel_clashes']==2 and s['shifted_poses']==2*s['steps_per_pitch']
    assert len(s['end_gaps_um'])==2 and all(abs(g-S['idler_thrust']['float_each']*1e6)<.5
                                           for g in s['end_gaps_um'])
    assert abs(s['proxy_min_um']-S['proxy_radial_gap']*1e6)<.1
    assert 0<=info['max_normal_component_delta']<.0003 and info['unit_normal_fault_detected']
    fit=info['gearbox']
    assert fit['front_mm']==round(1000*(H['gearbox']['center'][1]-H['gearbox']['size'][1]/2),3)
    assert fit['production_mm']==fit['bore_od_depth_mm']==[
        round(1000*D[key],3) for key in ('return_bore','return_OD','return_engagement')]
    stack=info['calculation']['stack_mm']
    case=info['case']
    assert abs(case['relieved_mm']-stack-case['after_stack_mm'])<.0002
    assert abs(s['measured_tip_gap_mm']-stack-s['measured_after_stack_mm'])<.0002
    assert min(case['relieved_mm'],s['measured_tip_gap_mm'])>stack+.25


def audit(master,stage=False):
    report=WORK/'checked.json' if stage else REPORT
    info=load(report)
    assert info['master']==master
    validate(info)
    files={REPORT:sha(report),'tests/test_transfer.py':sha('tests/test_transfer.py')}
    for key,file in FILES.items():
        files[file]=sha(WORK/Path(file).name if stage else file)
        assert info[key]==files[file],key
    for name in IMAGES:
        path='renders/transfer/'+name+'.png'
        files[path]=sha(WORK/(name+'.png') if stage else path)
    if stage:
        assert load(WORK/'stage.json')==files,'Stage the transfer for the current candidate'
    return files


def run(render,stage=False):
    WORK.mkdir(exist_ok=True)
    master='builds/STRATOS_MASTER.blend' if stage else 'blender/master/STRATOS_MASTER.blend'
    if stage:
        render=True
        (WORK/'stage.json').write_text('{}')
    for script,log in [('insert','build'),('check','check'),('render','render')]:
        if script=='render' and not render: break
        source=str(ROOT/master) if script=='insert' else '--factory-startup'
        logpath=WORK/(log+'.log')
        logpath.write_text('PENDING')
        subprocess.run(['blender-launcher.exe','-b',source,'-t','7','--python-exit-code','1',
            '-P',str(ROOT/f'scripts/blender/transfer_{script}.py'),'--',
            '--stage' if stage else '--replay'],cwd=ROOT,check=True)
        assert logpath.read_text().splitlines()[-1]=='OK',logpath
    actual=load(WORK/'checked.json')
    validate(actual)
    assert actual['master']==sha(master)
    if render:
        assert (WORK/'render.log').read_text().splitlines()==VIEWS+['OK']
        overlay()
    if stage:
        files={REPORT:sha(WORK/'checked.json'),'tests/test_transfer.py':sha('tests/test_transfer.py')}
        for key,file in FILES.items(): files[file]=sha(WORK/Path(file).name)
        for name in IMAGES: files['renders/transfer/'+name+'.png']=sha(WORK/(name+'.png'))
        (WORK/'stage.json').write_text(json.dumps(files,indent=2))
        audit(sha(master),True)
        print('Staged the transfer for visual inspection in',WORK)
        return
    saved=load(REPORT)
    audit(sha('blender/master/STRATOS_MASTER.blend'))
    for key in FILES:
        assert actual.pop(key)==sha(WORK/Path(FILES[key]).name)
        saved.pop(key)
    assert saved==actual,[key for key in saved if saved[key]!=actual.get(key)]
    print('Reopened geometry, materials, UVs, mass, driver and contact checks match.')
    if render:
        for name in IMAGES:
            a,b=[Image.open(path/(name+'.png')).convert('RGB') for path in (ROOT/'renders/transfer',WORK)]
            assert a.size==b.size and ImageChops.difference(a,b).getbbox() is None,name
            print(name,'RGB matched')


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    run('--render' in sys.argv,'--stage' in sys.argv)
