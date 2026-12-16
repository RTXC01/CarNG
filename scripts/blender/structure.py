group('20   /   Spaceframe')
for s in sides:
    def rail(name,pts,r=.033,m=tube): return pipe(name,reflect(s,pts),r,m)
    rail('Main longeron',H['rail'],.043)
    rail('Occupant cell',H['cage'])
    rail('Sill',[(.8,.77,.627),(.721,2.269,.61)],.043)
    rail('Rock slider',[(.765,.75,.631),(.967,.873,.631),(1.04,1.023,.642),(1.04,2.174,.642),(.97,2.319,.642),(.7,2.408,.631)],.031,tube)
    rail('Shock bridge',H['front']['tower'])
    rail('Front truss',[H['front']['tower'][4],(.671,.658,1.331),(.772,.688,1.366)])
    rail('Rear stay',[(.586,1.932,1.834),(.595,2.344,1.712),(.574,3.124,1.507),(.512,3.56,1.344),(.5,4.118,1.019)],.032)
    rail('Rear hoop',[H["rail"][10],(.574,3.124,1.507),(.595,2.344,1.712),H["rail"][9]],.029)
    rail('Cross brace',[(.59,2.355,1.706),(-.565,3.107,1.507)],.024)
    rail('Bulkhead diagonal',[(.587,1.957,1.82),(-.71,1.975,.678)],.026)
    rail('Cradle',[(.49,4.121,.889),(.49,3.906,.661),(.49,3.438,.661),(.51,3.404,1.021)])
    rail('Skid stay',[(.31,3.558,.662),(.436,3.788,.663),(.46,4.114,.831)],.029,metal)
for x,y,z in H['rail'][:2]+H['rail'][-1:]+H['cage'][2:4]+[[.595,2.344,1.712],[.574,3.124,1.507]]+H['crossmembers']:
    pipe('Bulkhead',[(-x,y,z),(x,y,z)],.031)
box('Belly pan',(0,1.207,V['belly_clearance']+.015),(1.265,1.709,.03),metal,.012)
for s in sides:
    box('Cockpit floor',(s*.529,1.343,H['cockpit']['floor']-.032),(.552,1.204,.064),black)
skin('Driveline tunnel',[sym([(w-.04,y,z),(w,y,z-.047),(.257,y,.653)]) for y,w,z in [(.731,.25,.729),(1.05,.246,.727),(1.7,.241,.719),(1.926,.246,.728)]],black,.011)
box('Rear bulkhead',(0,H['firewall_y'],1.071),(1.5,.055,.842),black,.02)
group('21   /   Suspension study')
rod('Axle housing',(-.967,L,R),(.967,L,R),.087,metal,32)
rod('Final drive',(0,L-.185,R),(0,L+.086,R),.168,metal,16,.035)
for s in sides:
    for name in ['front','rear']:
        h=H[name]
        if name=='front':
            rail('lower A arm',[h['lowerA'],h['lowerBall'],h['lowerB']],.038,silver)
            bends=h['upperBends']
            rail('upper A arm',[h['upperA']]+[(x,-y,z) for x,y,z in bends]+[h['upperBall']]+bends[::-1]+[h['upperB']],.026,silver)
            rail('Knuckle',[h['lowerBall'],h['knuckle_mid'],h['upperBall']],.041,metal)
            rail('Inner stub',[(0,0,.544),h['cv_inner']],.029,metal)
            for cv in ('cv_inner','cv_outer'):
                x,y,z=h[cv]
                rail(cv,[(x-.035,y,z),(x+.035,y,z)],.049,black)
            rail('Half shaft',[h['cv_inner'],h['cv_outer']],.029,metal)
        else:
            rail('Upper link',[h['upperFrame'],h['upperAxle']],.032)
            rail('Box trailing arm',[h['lowerFrame'],h['lowerAxle']],.064,silver)
        p,q=reflect(s,[h['shockFoot'],h['shockTop']])
        for dy in H["shock_offsets"]:
            a,c=[Vector(v)+Vector((0,dy,0)) for v in (p,q)]
            rod('Piston',a,c,.024,silver)
            rod('Damper',lerp(a,c,.48),c,.048,metal)
            for t in [.45,.88]: rod('Collar',lerp(a,c,t),lerp(a,c,t+.036),.077,silver)
            if dy<0: spring(lerp(a,c,.486),lerp(a,c,.882))
            else: rod('Bypass tube',lerp(a,c,.50)+Vector((s*.049,0,0)),c+Vector((s*.049,0,0)),.014,red)
    # Reinforcement webs and rear axle inspection cover
    slab('Wishbone web',reflect(s,H['front']['web']),(0,0,-.045),silver,.01)
    rail('Shock tower tie',H['rear']['tower'],.031,metal)
    for axle in ['front','rear']:
        u=Vector(H[axle]['shockFoot'])
        rail('Lower shock saddle',[u+Vector((0,d,0)) for d in (-.122,.12)],.036,metal)
        if axle=='rear':
            rail('Axle upper ear',[(.259,L,R),H['rear']['upperAxle']],.048,metal)
rod('Final drive cover',(0,L+.057,R),(0,L+.111,R),.133,tube,12,.023)
for t in arc(0,tau,12)[:-1]:
    x,z=.105*cos(t),R+.105*sin(t)
    rod('Cover fastener',(x,L+.104,z),(x,L+.12,z),.012,silver,6)
loft('Tail skid',[sym([(w,y,z),(w,y-.027,z-.019)]) for y,z,w in [(4.16,.838,.522),(4.111,.73,.407),(3.895,.634,.277),(3.557,.694,.309)]],tube,.008)
group('22   /   Powertrain envelopes')
case=mat('16 / Transmission casing',(.072,.234,.305),.57,.32)
for key in ('engine','gearbox','transfer','front_diff','converter','primary','radiator','supercharger'):
    spec=H[key]
    x,y,z=spec['center']
    w,d,h=[q/2 for q in spec['size']]
    if key=='engine':
        base=spec['crankcase_z']
        ob=loft(key,[sym([(w*.57,j,base),(w,j,base+.156),(w,j,z+h-.085),(w*.6,j,z+h)]) for j in [y-d,y+d]],metal,.036)
        a,end=spec['sump_y']
        box('Rear sump',(x,(a+end)/2,(base+z-h)/2+.008),(2*spec['sump_half_width'],end-a,base-z+h+.016),metal,.024)
    elif key=='gearbox':
        ob=loft(key,[[(x+r*cos(t),j,z+h/u*sin(t)) for t in arc(0,tau,16)[:-1]] for r,j,u in [(w,y-d,1),(w,y-d+.148,1),(.15,y,1.09),(spec['tail_half_width'],y+d,1.8)]],case,.015)
    elif key=='converter':
        ob=rod(key,(x,y-d,z),(x,y+d,z),w,tube,32,.018)
    else:
        ob=box(key,spec['center'],spec['size'],case if key in ['transfer','primary'] else metal,.043)
    ob['purpose']='Keep-out volume'
rod('Propeller shaft',H['rear_output'],H['pinion'],H['shaft_radius'],tube)
rod('Front prop',(H['front_output'][0],H['drive_section']['dog']['center'][1]-.054,H['front_output'][2]),H['front_diff']['center'],.035,tube)
for s in sides:
    box('Cam cover',(s*.252,2.655,1.328),(.164,.677,.127),copper,.018)
    for i in range(3): box('Head rib',(s*(.215+.039*i),2.655,1.394),(.014,.56,.01),silver,.003)
    _,ry,rz=H['radiator']['center']
    rod('Cooling fan',(s*.194,ry+.03,rz),(s*.194,ry+.112,rz),.18,black,32,.01)
    rail('Engine bearer',H['bearer'],.027,tube)
    # Link the two lower rail stations with a removable transmission support.
    rail('Cassette bracket',[(.409,2.033,.423),(.345,2.166,.429),(.264,2.166,.438)],.021,metal)
    for letter in 'AB':
        rail('Pickup bridge',[H['front']['lower'+letter],H['front']['upper'+letter],(.416,H['front']['upper'+letter][1],.893)],.022,tube)
    rail('Tower foot',[(.416,-.32,.90),(.323,-.269,.62),(.27,-.197,.44)],.028,tube)
    rail('Tower rear foot',[(.416,.316,.887),(.321,.25,.656),(.27,.255,.44)],.028,tube)
    for letter in 'AB':
        for k,radius in [('lower',.046),('upper',.037)]:
            x,y,z=H['front'][k+letter]
            rail('Pivot sleeve',[(x,y-.048,z),(x,y+.048,z)],radius,metal)
    rail('Trailing pickup',[(.412,1.763,.423),H['rear']['lowerFrame'],(.655,1.31,.423)],.032,metal)
    rail('Link tower',[(.409,2.033,.423),H['rear']['upperFrame'],(.401,2.246,.932)],.024,tube)
for i in range(7):
    box('Blower rib',((i-3)*.035,2.631,1.473),(.011,.472,.009),black,.003)
group('23   /   Cockpit volumes')
for s in sides:
    x,y,z=H['seat']['hip']
    x*=s
    w=H['seat']['width']
    for u in [-1,1]:
        box('Seat track',(x+.143*u,y-.061,.707),(.053,.44,.066),metal,.008)
    box('Bolstered cushion',(x,y-.077,z-.082),(w,.514,.144),fabric,.061)
    box('Bucket shell',(x,y+.17,z+.241),(w,.131,.708),fabric,.063,-.218)
    box('Head restraint',Vector((x,y,z))+Vector(H['seat']['headrest_offset']),H['seat']['headrest_size'],black,.056)
    for u in [-1,1]:
        box('Wing',(x+u*(w/2-.039),y+.052,z+.22),(.086,.192,.45),black,.041,-.24)
        pipe('Harness',[(x+u*.098,y+.203,z+.556),(x+u*.098,y+.126,z+.54),(x+u*.098,y-.044,z+.013)],.024,red)
cockpit=H['cockpit']
cx,cy,cz=cockpit['wheel_center']
wr=cockpit['wheel_radius']
box('Fascia volume',cockpit['dash_center'],cockpit['dash_size'],black,.056)
rod('Column',(cx,.931,cz-.083),(cx,cy,cz),.033,black)
rod('Wheel hub',(cx,cy-.023,cz),(cx,cy+.03,cz),.062,metal)
def rim(t): return (cx+wr*cos(t),cy+.046*sin(t),cz+.163*sin(t))
for t in [0,pi,1.5*pi]:
    pipe('Steering spoke',[(cx,cy,cz),rim(t)],.018,metal)
pipe('Steering rim',[rim(t) for t in arc(0,tau,40)[:-1]],.019,black,True)
for sign in sides:
    x,y,z=H['occupant']['pedal']
    box('Pedal face',(x+sign*H['occupant']['leg_spacing'],y,z),(.086,.033,.125),metal,.009,-.21)
    pipe('Pedal lever',[(x+sign*H['occupant']['leg_spacing'],y,z),(x+sign*H['occupant']['leg_spacing'],y+.076,z+.287)],.012,metal)
