group('20   /   Spaceframe')
for s in sides:
    def rail(name,pts,r=.033,m=tube): return pipe(name,reflect(s,pts),r,m)
    rail('Main longeron',H['rail'],.043)
    rail('Occupant cell',H['cage'])
    rail('Sill',[(.8,.77,.627),(.721,2.269,.61)],.043)
    rail('Rock slider',[(.765,.75,.631),(.967,.873,.631),(1.009,1.023,.631),(1.009,2.143,.631),(.93,2.319,.631),(.7,2.408,.631)],.027,metal)
    rail('Shock bridge',[(.465,-.27,.595),H['front']['shockTop'],(.772,.688,1.398)])
    rail('Front truss',[(.465,.533,.458),H['front']['shockTop'],(.473,-.688,.849)])
    rail('Rear stay',[(.586,1.932,1.834),(.595,2.344,1.712),(.574,3.124,1.507),(.512,3.56,1.344),(.5,4.118,1.019)],.032)
    rail('Rear hoop',[(.51,3.05,1.001),(.574,3.124,1.507),(.595,2.344,1.712),(.547,2.51,.804)],.029)
    rail('Cross brace',[(.59,2.355,1.706),(-.565,3.107,1.507)],.024)
    rail('Bulkhead diagonal',[(.587,1.957,1.82),(-.71,2.28,.678)],.026)
    rail('Cradle',[(.49,4.121,.889),(.49,3.906,.755),(.49,3.438,.755),(.51,3.404,1.021)])
for x,y,z in H['rail'][:2]+H['rail'][3:5]+H['rail'][-2:]+H['cage'][2:4]+[[.595,2.344,1.712],[.574,3.124,1.507],[.49,3.81,.755]]:
    pipe('Bulkhead',[(-x,y,z),(x,y,z)],.031)
box('Belly pan',(0,1.16,V['belly_clearance']+.015),(1.265,1.803,.03),metal,.012)
box('Cockpit floor',(0,1.5,H['cockpit']['floor']-.032),(1.61,1.53,.064),black)
box('Rear bulkhead',(0,2.247,1.042),(1.5,.081,.797),black,.02)
group('21   /   Suspension study')
rod('Axle housing',(-.967,L,R),(.967,L,R),.087,metal,32)
rod('Final drive',(0,L-.185,R),(0,L+.158,R),.18,metal,16,.035)
for s in sides:
    for name in ['front','rear']:
        h=H[name]
        if name=='front':
            for j in ('lower','upper'):
                rail(j+' A arm',[h[j+'A'],h[j+'Ball'],h[j+'B']],.038 if j=='lower' else .026,silver)
            rail('Knuckle',[h['lowerBall'],(.95,0,R),h['upperBall']],.041,metal)
            rail('Half shaft',[(.1,0,.544),(.945,0,R)],.029,metal)
        else:
            rail('Upper link',[h['upperFrame'],h['upperAxle']],.032)
            rail('Box trailing arm',[h['lowerFrame'],h['lowerAxle']],.064,silver)
        p,q=reflect(s,[h['shockFoot'],h['shockTop']])
        for dy in [-.081,.084]:
            a,c=[Vector(v)+Vector((0,dy,0)) for v in (p,q)]
            rod('Piston',a,c,.024,silver)
            rod('Damper',lerp(a,c,.39),c,.048,metal)
            for t in [.36,.88]: rod('Collar',lerp(a,c,t),lerp(a,c,t+.036),.077,silver)
            if dy<0: spring(lerp(a,c,.395),lerp(a,c,.882))
            else: rod('Bypass tube',lerp(a,c,.41)+Vector((s*.049,0,0)),c+Vector((s*.049,0,0)),.014,red)
group('22   /   Powertrain envelopes')
for key in ('engine','gearbox','transfer'):
    spec=H[key]
    ob=box(key,spec['center'],spec['size'],metal,.06)
    ob['purpose']='Keep-out volume'
box('Supercharger',(0,.224,1.253),(.385,.667,.125),black,.032)
rod('Propeller shaft',(0,1.815,.645),(0,L-.16,R),.052,tube)
group('23   /   Cockpit volumes')
for s in sides:
    x,y,z=H['seat']['hip']
    x*=s
    w=H['seat']['width']
    box('Bolstered cushion',(x,y-.077,z-.082),(w,.514,.144),fabric,.061)
    box('Bucket shell',(x,y+.17,z+.241),(w,.131,.708),fabric,.063,-.218)
    box('Head restraint',(x,y+.244,z+.672),(.271,.155,.237),black,.056)
    for u in [-1,1]:
        box('Wing',(x+u*(w/2-.039),y+.052,z+.22),(.086,.192,.45),black,.041,-.24)
        pipe('Harness',[(x+u*.098,y+.203,z+.556),(x+u*.098,y+.126,z+.54),(x+u*.098,y-.044,z+.013)],.024,red)
box('Fascia volume',(0,.851,1.231),(1.564,.31,.294),black,.064)
pipe('Steering rim',[(.419+.168*cos(t),1.142+.046*sin(t),1.27+.163*sin(t)) for t in arc(0,tau,40)[:-1]],.019,black,True)
group('90   /   Travel • wire guides').hide_render=True
for s in sides:
    for end,y in [('front',0),('rear',L)]:
        travel=V['suspension'][end]
        for label,dz in [('Bump',travel['bump']),('Droop',-travel['droop'])]:
            for steer in ([0,-1,1] if end=='front' else [0]):
                ob=rod(end+' '+label+' '+str(steer),(-B,0,0),(B,0,0),R,amber,32,0)
                angle=radians(steer*travel['lock_deg'])
                ob.location=(s*W-B*cos(angle),y-B*sin(angle),R+dz)
                ob.rotation_euler=(0,pi/2,angle)
                ob.display_type='WIRE'
                ob.hide_set(True)
    eye=put('Eye datum',None)
    eye.location=reflect(s,[H['seat']['eye']])[0]
    eye.empty_display_size=.055
    eye.hide_set(True)
