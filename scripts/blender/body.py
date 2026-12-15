# Continuous longitudinal sections. Crown / waist / lower return / wheel opening.
group('30   /   Shoulder surfaces')
station=[
# Y, half-beam, top edge Z, inboard X, inboard Z, lower cut
(-.755,.914,1.187,.60,1.17,.933),(-.694,1.012,1.239,.63,1.205,.902),
(-.606,1.086,1.302,.661,1.244,.881),(-.49,1.138,1.362,.692,1.298,.834),
(-.332,1.167,1.412,.722,1.359,.769),(-.116,1.176,1.445,.75,1.413,.669),
(.149,1.177,1.468,.782,1.454,.598),(.322,1.168,1.469,.8,1.462,.574),
(.449,1.145,1.45,.818,1.456,.566),(.59,1.098,1.408,.839,1.442,.567),
(.72,1.036,1.366,.859,1.414,.573),(.815,.989,1.328,.862,1.394,.579),
(.935,.965,1.304,.855,1.389,.581),(1.167,.963,1.313,.852,1.403,.581),
(1.62,.955,1.355,.842,1.443,.581),(1.977,.956,1.396,.827,1.514,.582),
(2.16,.975,1.416,.805,1.553,.585),(2.341,1.026,1.408,.771,1.505,.603),
(2.493,1.091,1.438,.745,1.465,.629),(2.689,1.148,1.466,.725,1.481,.649),
(2.928,1.17,1.482,.715,1.49,.674),(3.255,1.179,1.494,.715,1.5,.694),
(3.622,1.174,1.499,.72,1.51,.752),(3.856,1.141,1.505,.72,1.514,.817),
(4.034,1.102,1.505,.724,1.516,.892),(4.122,1.044,1.499,.735,1.508,.927),
(4.168,.957,1.463,.757,1.472,.947)]
def fair(y,table):
    # Shape-preserving Hermite tangents. Keep design peaks without the
    # reflection steps of piecewise-linear interpolation.
    i=next((k for k in range(len(table)-1) if table[k+1][0]>=y),len(table)-2)
    a,u=table[i]
    b,v=table[i+1]
    def slope(k):
        x,f=table[k]
        z,g=table[k+1]
        return (g-f)/(z-x)
    def tangent(k):
        if k==0 or k==len(table)-1: return slope(i)
        l,r=slope(k-1),slope(k)
        return 2*l*r/(l+r) if l*r>0 else 0
    t=min(1,max(0,(y-a)/(b-a)))
    return u+(v-u)*t*t*(3-2*t)+(b-a)*t*(1-t)*((1-t)*tangent(i)-t*tangent(i+1))
profiles=[[(a[0],a[j]) for a in station] for j in range(1,6)]
def section(y):
    return [fair(y,q) for q in profiles]
def opening(y):
    a=abs(y if y<1.6 else y-L)
    t=.017 if y<1.6 else .091
    return fair(a,[(0,1.266+t),(.168,1.26+t),(.269,1.247+t),(.349,1.221+t),(.411,1.18+t),(.472,1.111+t),(.523,1.018+t),(.587,.866+t),(.635,.694+t),(.666,.553+t),(.702,.461)])
def row(y):
    w,z,i,h,d=section(y)
    low=max(d,opening(y))
    cab=interp(y,[(.44,0),(.93,1),(2.04,1),(2.72,0)])
    flare=1-cab
    return [(i,y,h), (i+.32*(w-i),y,h*.54+z*.46+.009),
            (w-.046,y,z+.004),(w-.014,y,z-.024),
            (w+.009*cab,y,z-.066-cab*.047),(w-.014-cab*.026,y,low+(z-low)*.33),
            (w-.031-cab*.046,y,low),(w-.135,y,low+.014)]
ys=sorted(set([r[0] for r in station]+[round(y,5) for y in arc(-.755,4.168,260)]+[.68,2.38]))
for s in sides:
    for label,a,b in [('Front clamshell',-.755,.68),('Door skin',.68,2.38),('Box flare',2.38,4.168)]:
        skin(label,[reflect(s,row(y)) for y in ys if a<=y<=b],paint,.013,.004)
    for axle in [0,L]:
        start,end=((- .586,.657) if not axle else (L-.649,L+.588))
        rows=[]
        for y in arc(start,end,68):
            w,z,i,h,d=section(y)
            low=max(opening(y),d)
            lip=min(.092,(z-low)*.65)
            rows.append(reflect(s,[(w-.03,y,low+lip+.01),(w+.005,y,low+lip),(w+.024,y,low+lip*.62),(w+.025,y,low+.009),(w+.013,y,low-.012),(w-.118,y,low-.012)]))
        skin('Basalt wheel eyebrow',rows,black,.012,.005)
        pipe('Lip pinline',[r[2] for r in rows],.005,metal)
        skin('Wheel tub',[[r[-1],(s*.735,r[-1][1],r[-1][2]+.028)] for r in rows],dark,.012)
    # Inner bed wall and rocker.
    skin('Bed return',[reflect(s,[(i,y,h), (i-.019,y,h-.051),(i-.019,y,max(.91,opening(y))),(.701,y,max(.91,opening(y))-.015)]) for y in ys if y>=2.38 for w,z,i,h,d in [section(y)]],black,.018)
    slab('Keel blade',reflect(s,[(.963,.639,.572),(.957,.771,.739),(.955,1.06,.817),(.955,2.016,.867),(.967,2.453,.795),(.967,2.485,.575),(.953,2.185,.554),(.953,.795,.554)]),(-s*.158,0,0),black,.015)
    pipe('Lower reveal',reflect(s,[(.965,.772,.738),(.967,1.093,.816),(.967,1.953,.863),(.993,2.166,.86)]),.009,dark)
    # Side ram intake ahead of the haunch.
    slab('Intake shadow',reflect(s,[(.98,1.949,.873),(.996,2.302,1.338),(1.032,2.345,1.412),(1.079,2.469,1.357),(1.058,2.19,1.006),(1.018,2.047,.874)]),(-s*.077,0,0),dark,.009)
    pipe('Intake rim',reflect(s,[(.985,1.948,.882),(1.029,2.303,1.34),(1.032,2.345,1.412)]),.012,copper)
    for j in range(6):
        y=2.066+.052*j
        z=.951+.065*j
        pipe('Intake vane',reflect(s,[(1.026+.009*j,y-.031,z),(1.032+.009*j,y+.067,z+.014)]),.009,metal)
    def ondoor(y,z):
        profile=row(y)[:7]
        x=interp(z,[(p[2],p[0]) for p in profile[6:2:-1]])
        return (s*(x+.007),y,z)
    seam=[(1.924,1.375),(1.966,1.25),(1.912,1.098),(1.704,.842)]
    pipe('Door shut',reflect(s,[(.83,1.846,1.499),(.91,1.881,1.447),(.946,1.901,1.41)])+[ondoor(a+(c-a)*t,b+(d-b)*t) for (a,b),(c,d) in zip(seam,seam[1:]) for t in arc(0,1,7)[:-1]]+[ondoor(*seam[-1])],.0045,dark)
    box('Flush handle',(s*.973,1.811,1.267),(.024,.193,.032),copper,.011,.09)
    pipe('Fender relief',[(s*(section(y)[0]+.005),y,z) for y,z in [(.668,1.268),(.724,1.222),(.762,1.209),(.783,1.057),(.818,.753)]],.013,black)
    slab('Fender vent',reflect(s,[(1.143,.48,1.404),(1.119,.566,1.426),(1.086,.686,1.322),(1.094,.607,1.29)]),(-s*.024,0,0),black,.007)
    skin('Rocker kick',[reflect(s,[(x,y,z),(x+.014,y,z-.03),(x+.014,y,b),(x-.035,y,b-.016)]) for x,y,z,b in [
        (1.019,2.022,.864,.84),(1.04,2.176,.857,.727),(1.061,2.31,.844,.61),
        (1.078,2.389,.834,.579),(1.105,2.496,.811,.604),(1.121,2.528,.799,.647)]],black,.017)
    for j in range(3):
        pipe('Gills',reflect(s,[(1.108-.009*j,.576+j*.018,1.361),(1.067-.009*j,.657+j*.018,1.291)]),.011,metal)
group('31   /   Hood')
hoodY=[y for y in ys if y<.59]+[.59]
def bonnet(y,u):
    _,_,i,h,_=section(y)
    # u is a normalized lateral station
    return (u*i,y,h+interp(abs(u),[(0,.017),(.52,.01),(.69,0),(.79,.023),(.92,.013),(1,0)]))
skin('Hood crown',[[bonnet(y,u) for u in [-1,-.92,-.79,-.69,-.52,0,.52,.69,.79,.92,1]] for y in hoodY],paint,.019,.005)
for s in sides:
    pipe('Hood separation',[bonnet(y,s*.993) for y in hoodY],.006,dark)
def bulge(y):
    return interp(y,[(-.493,.03),(-.408,.064),(.116,.055),(.32,.021),(.533,.019)])
def hoodpad(y):
    h=bonnet(y,0)[2]
    w=interp(y,[(-.493,.29),(-.332,.357),(.42,.477),(.533,.465)])
    return sym([(w*.52,y,h+bulge(y)),(w*.849,y,h+bulge(y)-.005),(w,y,h+.011),(w+.008,y,h-.012)])
loft('Carbon extractor',[hoodpad(y) for y in arc(-.493,.533,28)],black,.006)
for j in range(4):
    y=-.483+.023*j
    z=hoodpad(y)[3][2]
    pipe('Heat vent',[(-.267,y,z+.003),(.267,y,z+.003)],.01,dark)
for s in sides:
    skin('Extractor recess',[[Vector(bonnet(y,s*u))+Vector((0,0,.006)) for u in [.626,.69,.79,.896]] for y in arc(.174,.404,8)],dark,.007)
    for y in [.199,.244,.289,.334,.379]:
        pipe('Cowl slots',[(x,y,z+.016) for x,y,z in [bonnet(y,s*u) for u in [.636,.69,.79,.883]]],.009,metal)
