"""Phase 03. Separate removable modules and trace each fuel and cooling run."""
group('22   /   Powertrain envelopes')
joint=H['joint_study']
faces=[Vector(H[k]) for k in ('rear_output','pinion')]
ends=[]
for i,face in enumerate(faces):
    axis=Vector((0,1-2*i,0))
    c=face+joint['face_to_center']*axis
    ends.append(c)
    edge=c+axis*(joint['width']/2)
    back=c-axis*(joint['width']/2)
    rod('CV register',face,back,.071,metal,32,.0006)
    rod('CV housing',back,edge,joint['outer_radius'],black,32,.002)
    for t in arc(0,tau,6)[:-1]:
        a=edge+Vector((cos(t),0,sin(t)))*joint['pcd']/2
        rod('CV socket',a,a+axis*joint['bolt_height'],.0085,silver,6,.0006)
u=(ends[1]-ends[0]).normalized()
for i,c in enumerate(ends):
    axis=u*(1-2*i)
    rod('CV stub',c,c+axis*.144,joint['major_diameter']/2,silver)
    for k in range(4):
        a=c+axis*(joint['boot_offset']+.013*k)
        rod('CV boot',a,a+axis*.013,joint['boot_radius']-.004*k,black,20,.003)
rod('Propeller shaft',ends[0]+u*.141,ends[1]-u*.141,H['shaft_radius'],tube)
a=ends[0]+u*joint["slip_start"]
rod('Slip barrel',a,a+u*joint['slip_length'],joint['slip_OD']/2,metal,24)
for d in [.007,joint['slip_length']-.007]:
    rod('Slip collar',a+u*(d-.007),a+u*(d+.007),joint['collar_radius'],silver,24,.001)
group('24   /   Frame fittings')
for s in sides:
    pipe('Tail post',reflect(s,[H['rail'][-1],(.5,4.118,1.019)]),.026,tube)
    pipe('Roof V',[H['roof_node'],reflect(s,[H['cage'][3]])[0]],.024,tube)
    pipe('Rear torque stay',reflect(s,[H['rail'][10],(.298,2.887,1.124)]),.024,tube)
    # A triangulated hanger between the two rails carries the offset differential.
    pipe('Diff strut',reflect(s,[H['rail'][1],(.196,-.174,.724),(.196,.203,.724),H['rail'][2]]),.021,tube)
for y in [-.174,.203]:
    pipe('Diff tie',[(-.196,y,.724),(.196,y,.724)],.019,tube)
    for x in [-.222,-.052]:
        rod('Diff foot',(x,y,.724),(x,copysign(.088,y),.645),.02,metal)
for s in sides:
    x,y,z=H['cassette_mount']
    x*=s
    box('Service shoe',(x,y,z),(.089,.069,.044),tube,.006)
    for j in sides:
        a=x+j*.023
        rod('Service bolt',(a,y,z-.022),(a,y,z-.034),.011,silver,6,.0008)
group('25   /   Forward cell')
fuel=H['fuel_cell']
x,y,z=fuel['center']
w,d,h=[a/2 for a in fuel['size']]
top=z+h
box('Cell can',fuel['center'],fuel['size'],black,.026)
box('Cell seam',(x,y,top-.037),(2*w+.009,2*d+.009,.012),silver,.003)
for s in sides:
    # Folded bands and rail clips.
    u=s*.209
    slab('Cell strap',[(u-.02,r,t) for r,t in
        [(y-d-.009,z-h+.009),(y-d-.009,top-.013),(y-d+.013,top+.009),
        (y+d-.013,top+.009),(y+d+.009,top-.013),(y+d+.009,z-h+.009),
        (y+d+.002,z-h+.009),(y+d+.002,top-.016),(y+d-.016,top+.002),
        (y-d+.016,top+.002),(y-d-.002,top-.016),(y-d-.002,z-h+.009)]],(.04,0,0),copper,.0016)
    box('Cell saddle',(u,y,z-h-.009),(.055,2*d+.04,.02),metal,.004)
    pipe('Cell bracket',reflect(s,[(.416,.316,.887),(.324,.38,.799),(.209,.381,.799),(.209,.565,.799),(.389,.565,.799),(.444,.421,.677)]),.016,tube)
    for j in sides:
        rod('Cell stud',(u,y+j*(d+.009),z-h-.017),(u,y+j*(d+.009),z-h+.019),.009,silver,6,.0008)
for r,a,b,m in [(.101,-.008,.005,metal),(.078,.005,.012,silver),(.053,.012,.025,black),(.059,.025,.033,copper)]:
    rod('Cell filler',(x,y,top+a),(x,y,top+b),r,m,32,.001)
for t in arc(0,tau,10)[:-1]:
    p=Vector((.09*cos(t),y+.09*sin(t),top+.005))
    rod('Cell rivet',p,p+Vector((0,0,.005)),.005,silver,6,.0005)
box('Cell handle',(x,y,top+.039),(.082,.017,.013),metal,.003)
group('26   /   Fluid corridors')
p=H['plumbing']
for s in sides:
    pipe('Cooling run',reflect(s,p['coolant']),p['coolant_radius'],case)
    for j in [.788,1.343]:
        rod('Line ferrule',(s*.069,j-.014,.548),(s*.069,j+.014,.548),.0235,silver,12,.001)
pipe('Fuel feed',p['fuel'],p['fuel_radius'],copper)
