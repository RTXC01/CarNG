"""Reopen both files, drive the three original rotors and sweep baked triangles."""
import bpy, bmesh, json, traceback, sys, hashlib
from pathlib import Path
from math import tau,pi,sin,cos,hypot
from mathutils import Matrix,Vector
from mathutils.bvhtree import BVHTree
sys.path.insert(0,str(Path(__file__).parent))
from transfer_insert import work,root,rows,product,editable,sha,AXES,Y,N,D,S,H,np,tip,half,relief,calculate
from seal_track import track
from joints import REINFORCEMENT as RIM, J, DEPTH, LAND, fit, locations

def rotors():
    return [bpy.data.objects['stratos_'+a['name']+'_rotor'] for a in rows]


def raw(obj):
    m=obj.data
    return dict(pos=[tuple(v.co) for v in m.vertices],tri=[tuple(f.vertices) for f in m.polygons],
        normal=[tuple(c.vector) for c in m.corner_normals],
        uv=[tuple(c.uv) for c in m.uv_layers.active.data],
        mat=[f.material_index for f in m.polygons],slots=[s.name for s in m.materials],
        world=[tuple(r) for r in obj.matrix_world])


def open_file(path):
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
    bpy.context.view_layer.update()
    expected={'stratos_'+a['name']+'_'+role for a in rows for role in
        ['rotor']+[part+'_'+s for part in ('seal','bearing','carrier') for s in ('fore','aft')]}
    expected.update(f'stratos_{role}_{i:02}' for i in range(1,9) for role in ('screw','post_fore','post_aft'))
    assert set(bpy.data.objects.keys())==expected|{'stratos_bond','stratos_shell_fore','stratos_shell_aft',
                                                   'stratos_idler_thrust_fore','stratos_idler_thrust_aft'}
    return {o.name:raw(o) for o in bpy.data.objects}


def check_drive():
    sc=bpy.context.scene
    axes=rotors()
    assert len(bpy.data.texts)==4
    for theta in (0,.153,-.3,1.3,2*pi):
        sc['turn_radians']=theta
        sc.update_tag()
        bpy.context.view_layer.update()
        for i,o in enumerate(axes):
            target=-rows[i]['phase']+theta*(1 if i!=1 else -1)
            assert abs(o.rotation_euler.y-target)<1e-6,(o.name,o.rotation_euler.y,target)
    return 5


def check_uv(coords):
    """Independent triangle separating-axis check across the entire atlas."""
    uv=np.asarray(coords).reshape(-1,3,2)
    assert np.isfinite(uv).all() and uv.min()>0 and uv.max()<1
    u,v=(uv[:,1:]-uv[:,:1]).transpose(1,0,2)
    areas=abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/2
    assert min(areas)>1e-12
    lo,hi=uv.min(axis=1),uv.max(axis=1)
    order=np.argsort(lo[:,0])
    right=np.searchsorted(lo[order,0],hi[order,0])
    pairs=[]
    for k,i in enumerate(order):
        indices=order[k+1:right[k]]
        mask=(lo[indices,1]<hi[i,1]) & (hi[indices,1]>lo[i,1])
        pairs.extend((i,j) for j in indices[mask])
    for start in range(0,len(pairs),4096):
        i,j=np.array(pairs[start:start+4096]).T
        a,b=uv[i],uv[j]
        edges=np.concatenate((a-np.roll(a,1,1),b-np.roll(b,1,1)),axis=1)
        axes=edges[:,:,[1,0]]*[1,-1]
        A=a@axes.transpose(0,2,1)
        B=b@axes.transpose(0,2,1)
        span=np.minimum(A.max(axis=1),B.max(axis=1))-np.maximum(A.min(axis=1),B.min(axis=1))
        if not np.all(span.min(axis=1)<=1e-12):
            problem=int(np.argmax(span.min(axis=1)))
            raise AssertionError(('UV overlap',i[problem],j[problem],a[problem],b[problem]))
    return dict(area=round(float(areas.sum()),6),minimum=float(areas.min()),overlaps=0)


def inspect(objects):
    total_vol={}
    flares={}
    count=0
    coords=[]
    for o in bpy.data.objects:
        k=o.name
        m=o.data
        assert m.has_custom_normals and len(m.uv_layers)==1 and not o.animation_data
        assert all(len(f.vertices)==3 for f in m.polygons)
        assert all(c.vector.length>.99 for c in m.corner_normals)
        bm=bmesh.new()
        bm.from_mesh(m)
        assert all(e.is_contiguous and e.is_manifold for e in bm.edges)
        assert min(f.calc_area() for f in bm.faces)>1e-12,k
        vol=bm.calc_volume(signed=True)
        assert vol>0
        bm.free()
        role=o['role'].split('_')[0]
        total_vol[role]=total_vol.get(role,0)+vol
        data=objects[k]
        count+=len(data['tri'])
        coords+=data['uv']
        if role in ('post','screw','bond'): continue
        if role=='shell':
            assert (o.location-Vector(H['transfer']['center'])).length<1e-6
            assert 6 in data['mat']
            shell=BVHTree.FromPolygons(data['pos'],data['tri'],all_triangles=True)
            for i,j in shell.overlap(shell):
                assert set(data['tri'][i]).intersection(data['tri'][j]),(k,i,j)
            # Check the wall seating surface on each carrier footprint.
            side=1 if k.endswith('aft') else -1
            for a,(x,z) in zip(rows,AXES):
                radius=(a['boss']-.002+a['seal'])/2
                for t in np.arange(48)*tau/48:
                    origin=Vector((x+radius*cos(t),Y,z+radius*sin(t)))-o.location
                    hit=shell.ray_cast(origin,Vector((0,side,0)))[0]
                    assert hit and abs(side*hit.y-a['wall'])<1e-6,(k,hit)
            continue
        a=rows[o['station']]
        assert o['support']==a['key']
        assert (o.location-Vector((AXES[a['index'],0],Y,AXES[a['index'],1]))).length<1e-6
        p=np.array(data['pos'])
        y=p[:,1]
        r=np.linalg.norm(p[:,[0,2]],axis=1)
        if role=='rotor':
            assert abs(r.min()-a['bore'])<1e-7
            # Verify relief, web and pocket dimensions on the actual mesh.
            assert np.isclose(r.max(),tip) and np.isclose(abs(y[np.isclose(r,tip)]).max(),relief)
            assert np.isclose(r[np.isclose(abs(y),half)].max(),tip-S['tip_relief_radial'])
            assert np.isclose(abs(y[np.isclose(r,a['pocket'])]).min(),a['web'])
            assert np.allclose([y.min(),y.max()],[a['start'],a['end']])
            if a['index']==2:
                # Verify both end sections used by the torsion screen.
                for end in (a['start'],a['end']):
                    assert abs(2*r[np.isclose(y,end)].max()-D['transfer']['journal_OD'])<1e-7
            assert all(f.normal.y*side>.999 for side in (-1,1) for f in m.polygons
                       if all(abs(y[i]-side*half)<1e-6 for i in f.vertices)),k
        else:
            t=S['outer_station']
            bounds=dict(bearing=[a['proxy'],a['od'],a['shoulder'],t],
                        carrier=[a['seal'],a['boss'],a['shoulder'],a['wall']],
                        seal=[a['proxy'],a['seal'],t,t+D['seal_width']])
            if role=='carrier':
                flare=S['idler_flare'] if a['index']==1 else RIM['outer_flare']
                bounds[role][1]=flare['foot_radius']
                start=np.isclose(abs(y),flare['start'],rtol=0,atol=1e-7)
                end=np.isclose(r,flare['foot_radius'],rtol=0,atol=1e-7)
                assert start.sum()==end.sum()==3*N
                assert np.allclose(r[start],a['boss']) and np.allclose(abs(y[end]),a['wall'])
                band=[f for f in data['tri'] if all((start|end)[i] for i in f)]
                assert len(band)==6*N and all(any(start[i] for i in f) and any(end[i] for i in f)
                                               for f in band)
                flares[k.removeprefix('stratos_')]=[round(float(v)*1000,4) for v in
                    (abs(y[start]).mean(),r[start].mean(),abs(y[end]).mean(),r[end].mean())]
            if role=='thrust':
                d=S['idler_thrust']
                face=a['end']+d['float_each']
                bounds[role]=[d['inner'],d['outer'],face,a['wall']]
                groove=np.isclose(r,d['groove_radius'])
                assert groove.sum()==2*N and np.allclose(abs(y[groove]),face+d['groove_depth'],atol=1e-7)
            if role=='seal':
                band=[v for f in m.polygons if f.material_index==3 for v in f.vertices]
                assert np.allclose([r[band].min(),r[band].max()],[a['seal']-.002,a['seal']])
                assert np.allclose(abs(y[band]),t+D['seal_width'])
            assert np.allclose([r.min(),r.max(),min(abs(y)),max(abs(y))],bounds[role],atol=1e-7)
            assert np.all(y*(1 if k.endswith('aft') else -1)>0)
    print(total_vol,count,file=log,flush=True)
    steel=total_vol['rotor']*S['steel_kg_m3']
    carrier=total_vol['carrier']*S['housing_kg_m3']
    shell=total_vol['shell']*S['housing_kg_m3']
    thrust=total_vol['thrust']*S['idler_thrust']['bronze_kg_m3']
    posts=total_vol['post']*S['housing_kg_m3']
    screws=total_vol['screw']*S['steel_kg_m3']
    film=total_vol['bond']*RIM['density_kg_m3']
    subtotal=film+posts+screws+steel+carrier+shell+thrust+calculate()['six_bearings_kg']
    bearings=calculate()['six_bearings_kg']
    budget=json.loads((root/'engineering/chassis/budget.json').read_text())['kg_and_point']['splitter and housing'][0]
    return dict(bond=inspect_bond(total_vol['bond']),film_kg=round(film,6),objects=len(objects),vertices=sum(len(v['pos']) for v in objects.values()),triangles=count,
        shell_self_crossings=0,carrier_seat_rays=48*len(rows)*2,flare_profiles_mm=flares,
        uv=check_uv(coords),rotors_kg=round(steel,3),carriers_kg=round(carrier,3),bearings_kg=bearings,
        joints=check_ties(objects),posts_kg=round(posts,3),screws_kg=round(screws,3),
        shell_kg=round(shell,3),thrust_kg=round(thrust,3),subtotal_kg=round(subtotal,3),
        remaining_kg=round(budget-subtotal,3))


def inspect_bond(volume):
    h=RIM['film']/2
    film=bpy.data.objects['stratos_bond']
    assert (film.location-Vector(H['transfer']['center'])).length<1e-6
    assert all(abs(abs(v.co.y)-h)<1e-8 for v in film.data.vertices)
    def land(o,y):
        tris=[f for f in o.data.polygons if all(abs(o.data.vertices[i].co.y-y)<1e-7 for i in f.vertices)]
        edges=set()
        for f in tris:
            a,b,c=[tuple(o.data.vertices[i].co.xz) for i in f.vertices]
            for pair in ((a,b),(b,c),(c,a)): edges.symmetric_difference_update([tuple(sorted(pair))])
        return np.array(sorted(edges)),sum(f.area for f in tris)
    for tag,sign in [('fore',-1),('aft',1)]:
        shell=bpy.data.objects['stratos_shell_'+tag]
        assert all(sign*v.co.y>=h-1e-7 for v in shell.data.vertices)
        edge,area=land(shell,sign*h)
        strip,face=land(film,sign*h)
        assert len(edge)==48 and np.allclose(edge,strip,rtol=0,atol=1e-7)
        assert abs(area-face)<1e-8 and abs(volume-2*h*area)<1e-11
    # Straight sections give the working width for the strip calculation.
    long=edge[np.linalg.norm(edge[:,0]-edge[:,1],axis=1)>.15]
    assert len(long)==8
    widths=[]
    for axis in (0,1):
        spans=long[np.ptp(long[:,:,axis],axis=1)<1e-7,0,axis]
        widths.extend(np.diff(np.sort(spans))[::2])
    assert np.allclose(widths,D['wall']-2*RIM['bevel'],atol=1e-7)
    return dict(boundary_edges=len(edge),area_mm2=round(area*1e6,3),
                width_mm=round(min(widths)*1000,4),film_um=round(2*h*1e6,3))


def check_ties(objects):
    result=fit()
    # Recover the blade clearance and the head, seat and boss interfaces from
    # reopened solids. All radial rays pass through polygon edge midpoints.
    shell=[bpy.data.objects['stratos_shell_'+k] for k in ('fore','aft')]
    readings=[]
    for i,(x,z) in enumerate(locations()):
        fore,aft,screw=[bpy.data.objects[f'stratos_{part}_{i+1:02}']
                        for part in ('post_fore','post_aft','screw')]
        for ob in (fore,aft,screw):
            assert (ob.location-Vector((x,Y,z))).length<1e-6
            assert np.allclose(np.array(ob.matrix_world)[:3,:3],np.eye(3),atol=1e-7)
        def section(ob):
            v=np.asarray(objects[ob.name]['pos'])
            return v[:,1],np.linalg.norm(v[:,[0,2]],axis=1)
        for side,ob in ((-1,fore),(1,aft)):
            y,r=section(ob)
            assert np.allclose([min(side*y),max(side*y),max(r)],[0,LAND,J['boss_radius']],atol=1e-7)
            if side>0:
                assert abs(max(y[r<J['clear_radius']])-J['tapped_depth'])<1e-7
        y,r=section(screw)
        assert np.allclose([min(y),max(y)-min(y),max(r)],
            [-DEPTH+J['recess'],J['length'],J['head_radius']],atol=1e-7)
        assert abs(r[y>0].max()-J['shank_radius'])<1e-7
        n=J['facets']
        for angle in (np.arange(n)+.5)*tau/n:
            ray=Vector((cos(angle),0,sin(angle)))
            def radial(ob,depth):
                start=Vector((x,Y+depth,z))-ob.location
                hit=ob.ray_cast(start,ray)[1]
                assert hit is not None
                return (hit-start).length
            for offset in (.001,.002,.003):
                depth=-DEPTH+offset
                radius=radial(shell[0],depth)
                # The socket is hollow. Cast back towards the head from outside.
                start=Vector((0,depth,0))
                lip=screw.ray_cast(start+ray*.012,-ray)[1]
                assert lip is not None
                readings.append(abs(radius-(lip-start).length))
                assert abs(radius-(J['head_radius']+J['recess']-offset)*cos(pi/n))<1e-6
            for part,station,key in [(fore,-.026,'clear'),(shell[0],-LAND-.001,'clear'),
                                     (aft,.01,'thread'),(aft,.03,'relief')]:
                assert abs(radial(part,station)-J[key+'_radius']*cos(pi/n))<1e-6
            for side,wall,post in ((-1,shell[0],fore),(1,shell[1],aft)):
                axis=Vector((0,side,0))
                point=Vector((x,Y,z))+ray*.0075
                hit=wall.ray_cast(point-wall.location,axis)[1]
                end=post.ray_cast(point-post.location+axis*.07,-axis)[1]
                split=post.ray_cast(point-post.location-axis*.01,axis)[1]
                assert hit and end and split
                assert abs(hit.y-side*LAND)<1e-6 and abs(end.y-hit.y)<1e-6 and abs(split.y)<1e-6
        for wall in shell:
            # The post fits inside the flat of the shell for its full thickness.
            assert not wall.ray_cast(Vector((x,Y,z))-wall.location,Vector((0,-1,0)))[0]
    assert max(readings)<1e-6
    result.update(seat_samples=len(readings),max_seat_error_um=round(1e6*max(readings),4),
                  post_land_samples=2*len(locations())*J['facets'])
    return result


def travel_screen(data,tree,station,objects,shells,film,outer):
    """Rigid offsets. Check exact axial stops independently of intended contact."""
    d=S['idler_thrust']
    fore,aft=('stratos_idler_thrust_'+end for end in ('fore','aft'))
    fixed={name:bvh for name,bvh in station.items() if name not in (fore,aft)}
    x,z=AXES[1]
    samples=96
    travel={}
    p=np.asarray(data[1]['pos'])
    radius=np.linalg.norm(p[:,[0,2]],axis=1)
    teeth=[Vector(v) for v in p[radius>.08]]
    # Each straight tip generator spans both sides of the film for every
    # tested axial shift. Sample its exact midplane intercept as well as
    # the full-height and relieved edge vertices facing the four flares.
    generators=p[(abs(radius-tip)<1e-7)&(p[:,1]>0)]
    assert len(generators)>=2*N
    for px,py,pz in generators:
        assert abs(py-relief)<1e-7 and any(np.linalg.norm(p-[px,-py,pz],axis=1)<1e-7)
    assert relief>d['travel_proxy']+RIM['film']/2
    edges=[Vector(v) for v in p[radius>tip-S['tip_relief_radial']-1e-7]]
    assert len(outer)==4
    carrier_points={name:[Matrix(objects[name]['world'])@Vector(v) for v in objects[name]['pos']]
                    for name in fixed if '_carrier_' in name}
    web=[Vector(v) for v in p[(radius<=rows[1]['pocket']+.0011)]]
    for label,stroke in [('tight',d['float_each']-d['fit_each']),
                         ('nominal',d['float_each']),('loose',d['float_each']+d['fit_each']),
                         ('thermal_proxy',d['travel_proxy'])]:
        # Select the installed facing thickness at the same backing plane.
        # For the hot envelope only, use virtual stop planes with cold obstacles.
        gaps={}
        tracks={}
        pairs=0
        for side,key in ((-1,fore),(1,aft)):
            ob=objects[key]
            pts=np.array(ob['pos'])
            a=rows[1]
            factor=(a['wall']-a['end']-stroke)/(a['wall']-a['end']-d['float_each'])
            pts[:,1]=side*a['wall']+factor*(pts[:,1]-side*a['wall'])
            stop=BVHTree.FromPolygons([Matrix(ob['world'])@Vector(v) for v in pts],
                                      ob['tri'],all_triangles=True)
            assert not tree(1,0,side*(stroke-.000005)).overlap(stop)
            assert tree(1,0,side*(stroke+.000005)).overlap(stop)
            # At exact contact exclude just the intended thrust faces. Use the
            # complete production triangles for all other intersection tests.
            shift=side*stroke
            # Recover both straight-land endpoints from all production
            # generators. Rotation preserves the axial intervals exactly.
            for tag,sense in [('fore',-1),('aft',1)]:
                journal=p[(sense*p[:,1]>0)&(abs(radius-a['seat'])<1e-7)]
                stations=sense*journal[:,1]
                assert len(stations)==6*N
                assert all(sum(abs(stations-y)<1e-7)==3*N for y in (min(stations),max(stations)))
                section=objects['stratos_idler_seal_'+tag]['pos']
                ends=[sense*v[1] for v in section]
                name=('fore_' if side<0 else 'aft_')+tag
                tracks[name]=track((min(stations),max(stations)),(min(ends),max(ends)),sense*shift)
            def measure(name,values):
                gaps[name]=min(gaps.get(name,1.),min(values))
            measure('tip_cover',(shell.find_nearest(Vector((x+r*cos(t),Y+shift+s*w,z+r*sin(t))))[3]
                    for shell in shells for s in (-1,1)
                    for w,r in [(relief,tip),(half,tip-S['tip_relief_radial'])]
                    for t in np.arange(720)*tau/720))
            for j in range(samples):
                theta=j*tau/N/samples
                gear=tree(1,-theta,shift)
                neighbors=[tree(0,theta),tree(2,theta)]
                assert all(not gear.overlap(target) for target in [*fixed.values(),*shells,*neighbors,film,*outer])
                M=Matrix(data[1]['world'])@Matrix.Rotation(-theta,4,'Y')
                M.translation.y+=shift
                pairs+=1+len(outer)
                measure('film',(film.find_nearest(M@Vector((px,-shift,pz)))[3] for px,_,pz in generators))
                points=[M@v for v in edges]
                for i,foot in enumerate(outer):
                    index=(0,2)[i//2]
                    ox,oz=AXES[index]
                    measure(rows[index]['name']+'_flare_'+('fore','aft')[i%2],
                            (foot.find_nearest(q)[3] for q in points
                             if (q.x-ox)**2+(q.z-oz)**2<.12**2 and (q.y-Y)*(-1 if i%2==0 else 1)>0))
                # Sample the two tooth contact zones and each support separately.
                rim=[M@v for v in teeth]
                for other,i in zip(neighbors,(0,2)):
                    ox,oz=AXES[i]
                    pts=[q for q in rim if (q.x-ox)**2+(q.z-oz)**2<.108**2]
                    measure('mesh_'+rows[i]['name'],(other.find_nearest(q)[3] for q in pts))
                hub=[M@v for v in web]
                for name,target in fixed.items():
                    # Check the bearing midplane and both seal track edges.
                    # The outboard seal body can extend beyond the journal.
                    kind=name.split('_')[2]
                    if kind=='carrier':
                        measure(kind,(target.find_nearest(q)[3] for q in hub))
                        measure(kind,(gear.find_nearest(q)[3] for q in carrier_points[name]))
                    else:
                        section=objects[name]['pos']
                        mid=(min(v[1] for v in section)+max(v[1] for v in section))/2
                        ring=[q for q in hub if abs(q.y-Y-shift-a['web'])<1e-6 and
                              abs(hypot(q.x-x,q.z-z)-a['seat'])<1e-6]
                        assert len(ring)==3*N
                        planes=[mid]
                        if kind=='seal':
                            sense=-1 if name.endswith('_fore') else 1
                            key=('fore_' if side<0 else 'aft_')+name.split('_')[-1]
                            planes=[sense*v/1000 for v in tracks[key]['lip_mm']]
                        measure(kind,(target.find_nearest(Vector((q.x,Y+y,q.z)))[3]
                                      for y in planes for q in ring))
        assert min(gaps.values())>0
        travel[label]=dict(stroke_um=round(stroke*1e6,2),poses=2*samples,seal_tracks=tracks,
                           stop_brackets=2,reinforcement_pairs=pairs,min_sampled_mm={k:round(v*1000,5) for k,v in gaps.items()})
    return travel


def sweep(objects):
    # Reuse actual triangulation. Drive one pitch in both mesh pairs, then
    # deliberately invert the idler timing and check the collision detector.
    data=[objects[o.name] for o in rotors()]
    def tree(i,theta,shift=0):
        obj=data[i]
        M=Matrix(obj['world'])@Matrix.Rotation(theta,4,'Y')
        M.translation.y+=shift
        return BVHTree.FromPolygons([M@Vector(p) for p in obj['pos']],obj['tri'],all_triangles=True)
    shells=[BVHTree.FromPolygons([Matrix(o['world'])@Vector(p) for p in o['pos']],o['tri'],
              all_triangles=True) for name,o in objects.items() if name.startswith('stratos_shell_')]
    supports=[]
    gaps=[]
    rejected=0
    for i,a in enumerate(rows):
        trial=tree(i,pi/(3*N))
        station={}
        for side in ('fore','aft'):
            for kind in (['bearing','seal','carrier']+(['thrust'] if i==1 else [])):
                name='stratos_'+a['name']+'_'+kind+'_'+side
                ob=objects[name]
                matrix=Matrix(ob['world'])
                def support(points):
                    return BVHTree.FromPolygons([matrix@Vector(p) for p in points],
                                                ob['tri'],all_triangles=True)
                station[name]=support(ob['pos'])
                if kind in ('carrier','thrust'):continue
                # Independently recover the polygon inradius and reproduce the
                # former equal-radius clash at the half-facet orientation.
                points=np.array(ob['pos'])
                radii=np.linalg.norm(points[:,[0,2]],axis=1)
                inner=np.isclose(radii,radii.min())
                ring=points[inner & np.isclose(points[:,1],points[inner,1].min())][:,[0,2]]
                assert len(ring)==3*N
                ring=ring[np.argsort(np.arctan2(ring[:,1],ring[:,0]))]
                flats=np.linalg.norm((ring+np.roll(ring,1,axis=0))/2,axis=1)
                gaps.append(flats.min()-a['seat'])
                points[inner]*=[a['seat']/radii.min(),1,a['seat']/radii.min()]
                assert trial.overlap(support(points)),name
                rejected+=1
        supports.append(station)
    assert abs(min(gaps)-S['proxy_radial_gap'])<1e-7
    # Contact lands on either side of the groove, through to the solid wall.
    d=S['idler_thrust']
    x,z=AXES[1]
    readings=[]
    trial_idler=tree(1,0)
    for sign,tag in [(-1,'fore'),(1,'aft')]:
        washer=supports[1]['stratos_idler_thrust_'+tag]
        for angle in np.arange(48)*tau/48:
            for radius in ((d['inner']+d['groove_radius'])/2,(d['outer']+d['groove_radius'])/2):
                start=Vector((x+radius*cos(angle),Y+sign*(rows[1]['end']+.00005),z+radius*sin(angle)))
                axis=Vector((0,sign,0))
                inner=washer.ray_cast(start,axis)[0]
                journal=trial_idler.ray_cast(start,-axis)[0]
                back=washer.ray_cast(start+axis*.004,-axis)[0]
                wall=next(hit for shell in shells if (hit:=shell.ray_cast(start,axis)[0]) is not None)
                assert abs(back.y-wall.y)<1e-6
                readings.append(sign*(inner.y-journal.y))
        assert tree(1,0,sign*(d['float_each']+.00005)).overlap(washer)
    assert np.allclose(readings,d['float_each'],atol=5e-7)
    # Measure the tip envelope against both real inner surfaces, including
    # the aperture cuts. Sample the relief and full-height edges separately.
    gap=min(s.find_nearest(Vector((x+r*cos(t),Y+sign*w,z+r*sin(t))))[3]
        for x,z in AXES for sign in (-1,1) for s in shells
        for w,r in [(relief,tip),(half,tip-S['tip_relief_radial'])]
        for t in np.arange(720)*tau/720)
    assert 1000*gap-calculate()['stack_mm']>.25,gap
    # Verify a real through corridor for the primary input inside the hollow
    # return. Cast rays at a 1 mm larger radius through the front wall.
    tree_return=tree(0,0)
    for t in np.arange(128)*tau/128:
        r=D['primary']['journal_OD']/2+.001
        origin=Vector((AXES[0,0]+r*cos(t),Y-.08,AXES[0,1]+r*sin(t)))
        assert all(s.ray_cast(origin,Vector((0,1,0)),.16)[0] is None for s in shells)
        assert tree_return.ray_cast(origin,Vector((0,1,0)),.16)[0] is None
    def hits(theta,slip=0):
        gears=[tree(0,theta),tree(1,-theta+slip),tree(2,theta)]
        for gear,station in zip(gears,supports):
            for name,bvh in station.items():
                assert not gear.overlap(bvh),(name,theta)
        for i,shell in enumerate(shells):
            for j,g in enumerate(gears):
                collision=shell.overlap(g)
                if collision:
                    u=collision[0][1]
                    raise AssertionError(('rotor / housing clash',i,j,theta,len(collision),
                                          [data[j]['pos'][v] for v in data[j]['tri'][u]]))
        return [bool(gears[i].overlap(gears[1])) for i in (0,2)]
    cones=[supports[1]['stratos_idler_carrier_'+s] for s in ('fore','aft')]
    shell_by_tag={k.split('_')[-1]:v for k,v in zip(
        (name for name in objects if name.startswith('stratos_shell_')),shells)}
    assert len(cones)==2
    for sign,cone,shell in zip((-1,1),cones,[shell_by_tag['fore'],shell_by_tag['aft']]):
        x,z=AXES[1]
        for angle in np.arange(96)*tau/96:
            radius=S['idler_flare']['foot_radius']-.001
            start=Vector((x+radius*cos(angle),Y,z+radius*sin(angle)))
            axis=Vector((0,sign,0))
            wall=shell.ray_cast(start,axis)[0]
            foot=cone.ray_cast(start+axis*.07,-axis)[0]
            assert wall and foot and abs(wall.y-foot.y)<1e-6
        assert all(not cone.overlap(fixed) for i in (0,2) for fixed in supports[i].values())
    posts=[BVHTree.FromPolygons([Matrix(o['world'])@Vector(p) for p in o['pos']],o['tri'],
              all_triangles=True) for name,o in objects.items() if name.startswith('stratos_post_')]
    assert len(posts)==16
    bond=objects['stratos_bond']
    film=BVHTree.FromPolygons([Matrix(bond['world'])@Vector(p) for p in bond['pos']],
                              bond['tri'],all_triangles=True)
    outer=[]
    for i in (0,2):
        x,z=AXES[i]
        for tag,sign in [('fore',-1),('aft',1)]:
            foot=supports[i]['stratos_'+rows[i]['name']+'_carrier_'+tag]
            outer.append(foot)
            assert not any(foot.overlap(p) for p in posts)
            for angle in np.arange(96)*tau/96:
                r=RIM['outer_flare']['foot_radius']-.0002
                start=Vector((x+r*cos(angle),Y,z+r*sin(angle)))
                axis=Vector((0,sign,0))
                wall=shell_by_tag[tag].ray_cast(start,axis)[0]
                hit=foot.ray_cast(start+axis*.07,-axis)[0]
                assert hit and wall and abs(hit.y-wall.y)<1e-6
    travel=travel_screen(data,tree,supports[1],objects,shells,film,outer)
    steps=96
    for j in range(steps):
        theta=j*tau/N/steps
        for i in range(3):
            gear=tree(i,-theta if i==1 else theta)
            assert not gear.overlap(film)
            if i==1: assert not any(gear.overlap(foot) for foot in outer)
            assert not any(gear.overlap(post) for post in posts)
        assert not any(hits(theta)),('mesh clash',j)
        assert all(not tree(i,theta).overlap(cone) for i in (0,2) for cone in cones)
        for sign in (-1,1):
            moved=tree(1,-theta,sign*(d['float_each']-.00001))
            assert all(not moved.overlap(other) for other in
                       [*supports[1].values(),*shells,tree(0,theta),tree(2,theta),film,*outer])
    assert all(hits(0,pi/N))
    # Backlash must be finite in both directions. Equal pitch radian conversion.
    from transfer import R
    for offset in (-1,1):
        assert not any(hits(0,offset*S['backlash']*.3/R))
        assert all(hits(0,offset*S['backlash']*.8/R))
    return dict(pairs=2,steps_per_pitch=steps,surface_clashes=0,rotor_shell_pairs=6,half_pitch_fault_detected=True,
                measured_after_stack_mm=round(gap*1000-calculate()['stack_mm'],4),
                flare_seat_rays=576,neighbor_flare_checks=8*steps,gear_film_pairs=3*steps,
                thrust_rays=len(readings),end_gaps_um=[round(float(f(readings))*1e6,1) for f in (min,max)],
                overtravel_clashes=2,shifted_poses=steps*2,travel=travel,seal_bands=6,
                support_pairs=sum(map(len,supports)),legacy_clashes_detected=rejected,
                proxy_min_um=round(float(min(gaps))*1e6,2),
                measured_tip_gap_mm=round(gap*1000,4),input_rays=128,
                gear_post_pairs=steps*len(posts)*3,both_flanks_engage_at_ride=True)


def engagement(data,master):
    p=np.asarray(data['pos'])
    face=master['front_mm']/1000-Y
    y=p[:,1]
    r=np.linalg.norm(p[:,[0,2]],axis=1)
    bore,od,depth=np.array(master['bore_od_depth_mm'])/1000
    land=np.isclose(r,od/2,atol=1e-7)
    assert land.any() and y[land].min()<=face and abs(y[land].max()-face-depth)<1e-6
    assert abs(r.min()-bore/2)<1e-7 and abs(y.max()-face-depth)<1e-6
    assert all(np.isclose(v,bore/2) or np.isclose(v,od/2) for v in r[y>=face])
    assert len(np.unique(y[land]))==2 and np.count_nonzero(land)==6*N
    return [round(2000*float(r.min()),3),round(2000*float(r[land].max()),3),
            round(1000*float(y[land].max()-face),3)]


def verify():
    info=json.loads((work/'build.json').read_text())
    assert info['source']==sha(editable) and info['product']==sha(product)
    source=open_file(editable)
    info['driver_cases']=check_drive()
    actual=open_file(product)
    greatest=0.
    for name,obj in actual.items():
        original=np.array(source[name].pop('normal'))
        baked=np.array(obj.pop('normal'))
        greatest=max(greatest,float(np.max(np.abs(original-baked))))
        # Compare unit vectors before hashing. Blender packs custom normals.
        assert greatest<.0003,(name,greatest)
        assert source[name]==obj,name
        obj['normal_q']=np.rint(baked*10000).astype(int).tolist()
    info['max_normal_component_delta']=round(greatest,7)
    info['gearbox']['production_mm']=engagement(actual['stratos_return_rotor'],info['gearbox'])
    assert all(o['source_sha256']==sha(editable) for o in bpy.data.objects)
    info['mesh']=inspect(actual)
    info['sweep']=sweep(actual)
    info['geometry_sha256']=hashlib.sha256(json.dumps(actual,sort_keys=True).encode()).hexdigest()
    # Negative test against the reopened mesh. No writes to the production file.
    o=rotors()[0]
    normals=[c.vector.copy() for c in o.data.corner_normals]
    normals[0]=normals[0].orthogonal().normalized()
    o.data.normals_split_custom_set(normals)
    changed=raw(o)['normal']
    assert abs(Vector(changed[0]).length-1)<1e-5
    assert np.rint(np.array(changed)*10000).astype(int).tolist()!=actual[o.name]['normal_q']
    info['unit_normal_fault_detected']=True
    (work/'checked.json').write_text(json.dumps(info,indent=2)+'\n')

if __name__=='__main__':
    with (work/'check.log').open('w') as log:
        try:
            verify()
            print('OK',file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
