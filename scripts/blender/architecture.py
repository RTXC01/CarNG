"""Audit interfaces on the evaluated master. Overlap indicates contact, not weld strength."""


import numpy as np
from math import pi

def tube_inventory(scene):
    rows=[]
    for o in scene.objects:
        group=o.users_collection[0].name[:2]
        if o.type!='CURVE' or not (group in ('20','24') or o.name.startswith(
            ('Tower foot','Tower rear foot','Link tower','Pickup bridge','Engine bearer','Cassette bracket',
             'Trailing pickup','Shock tower tie','Cradle upright','Rear rising brace','Tail support','Cell bracket'))): continue
        r=o.data.bevel_depth
        points=[np.array(o.matrix_world@p.co.xyz) for p in o.data.splines[0].points]
        for a,b in zip(points,points[1:]):
            length=float(np.linalg.norm(a-b))
            rows.append([length,r,(a+b)/2])
    def mass(wall):
        weights=[pi*(2*r-wall)*wall*7850*l for l,r,c in rows]
        return dict(mass_kg=round(sum(weights),3),center=np.average([c for l,r,c in rows],axis=0,weights=weights).round(5).tolist())
    return dict(segments=len(rows),length_m=round(sum(l for l,r,c in rows),3),
                thin_1p6=mass(.0016),nominal_2p0=mass(.002),heavy_2p5=mass(.0025))

def verify(geometry,scene,h):
    def contacts(n):
        tree=geometry[n][1]
        return sorted(k for k,(a,t) in geometry.items() if t and n!=k and tree.overlap(t))
    from contracts import SUPPORTS,FLUIDS,FACES,verify_architecture
    required=set(SUPPORTS)|set(FLUIDS)
    families={n.partition('.')[0] for n in required}
    actual={n for n in geometry if n.partition('.')[0] in families}
    assert required==actual,required^actual
    paths={n:contacts(n) for n in FLUIDS}
    supports={n:contacts(n) for n in SUPPORTS}
    gaps={}
    for a,b,axis in FACES:
        distance=geometry[b][0][:,axis].min()-geometry[a][0][:,axis].max()
        gaps[a+' / '+b]=round(float(distance*1000),4)
        assert abs(distance)<.00001,gaps
    margins={}
    for n,hits in paths.items():
        if n.startswith('Line ferrule'):continue
        obj=scene.objects[n]
        r=obj.data.bevel_depth
        points=[np.array(obj.matrix_world@p.co.xyz) for p in obj.data.splines[0].points]
        # Include the opposite circuit. Omit only the two mating components and own clips.
        best=(float('inf'),None)
        for a,b in zip(points,points[1:]):
            pts=np.linspace(a,b,1+int(np.ceil(np.linalg.norm(b-a)/.004)))
            for key,(arr,tree) in geometry.items():
                if not tree or key==n or key in hits:continue
                if (arr.max(0)<np.minimum(a,b)-.10).any() or (arr.min(0)>np.maximum(a,b)+.10).any():continue
                best=min(best,(min(tree.find_nearest(p)[-1] for p in pts)-r,key))
        margins[n]=dict(mm=round(1000*best[0],3),nearest=best[1])
    result=dict(connections=supports,fluid_contacts=paths,face_offsets_mm=gaps,
                fluid_gaps=margins,frame_stock=tube_inventory(scene))
    verify_architecture(result)
    return result
