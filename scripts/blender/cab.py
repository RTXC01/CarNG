group('32   /   Glazing and pillars')
def wind(t,u):
    v=abs(u)
    return ((.803-.184*t)*u, .351+.276*v**2+t*(.755-.143*v**2),1.481-.053*v*v+t*(.39+.015*v*v)+.023*sin(pi*t))
skin('Laminated windshield',[[wind(t,u) for u in arc(-1,1,24)] for t in arc(0,1,9)],glass,.012)
for t in [0,1]:
    pipe('Glass frit',[wind(t,u) for u in arc(-1,1,24)],.021,black)
def sideX(y,z):
    return .87-.413*(z-1.383)-.038*max(0,y-1.65)-.021*(y-1.36)**2
# sill and cant paired in Y,Z
win=[(.697,1.418,.734,1.47),(.794,1.392,.852,1.565),(.918,1.384,1.012,1.687),(1.143,1.392,1.181,1.799),(1.343,1.409,1.299,1.838),(1.497,1.422,1.462,1.849),(1.682,1.448,1.621,1.848),(1.851,1.482,1.768,1.838),(2.009,1.524,1.913,1.815),(2.146,1.571,2.025,1.73),(2.221,1.602,2.174,1.626)]
for s in sides:
    def sidepoint(y,z): return (s*sideX(y,z),y,z)
    rows=[[sidepoint(y,z),sidepoint(u,v)] for y,z,u,v in win]
    skin('Side glass',rows,glass,.012)
    pipe('Aperture seal',[r[0] for r in rows]+[r[1] for r in rows[::-1]],.021,black,True)
    for k in [7,8]: pipe('Division bar',rows[k],.019,black)
    skin('Belt reveal',[[r[0],(s*section(r[0][1])[2],r[0][1],section(r[0][1])[3]-.01)] for r in rows],paint,.019)
    # A-post transitions into the roof rail above the side glass
    inn=[wind(t,s) for t in arc(0,1,5)]
    inn.extend(reflect(s,[(.587,1.495,1.915),(.584,1.689,1.912),(.586,1.81,1.902),(.591,1.954,1.885),(.595,2.054,1.84),(.623,2.246,1.7)]))
    skin('Painted cant rail',[[a,lerp(a,r[1],.54)+Vector((s*.032,-.008,.032)),r[1]] for a,r in zip(inn,rows)],paint,.036,.009)
    pipe('A pillar seal',inn[:6],.015,black)
    sail=[reflect(s,pts) for pts in [
        [(.59,1.936,1.889),(.733,2.143,1.645),(.786,2.212,1.591),(.813,2.152,1.543)],
        [(.585,2.051,1.862),(.789,2.276,1.631),(.914,2.379,1.472),(.99,2.368,1.389)],
        [(.602,2.258,1.734),(.765,2.524,1.581),(.903,2.553,1.499),(1.036,2.466,1.387)],
        [(.71,2.811,1.475),(.799,2.816,1.496),(.946,2.763,1.497),(1.07,2.602,1.442)]]]
    # Interpolate longitudinally while retaining the intake-side crease.
    sail_sections=[[[fair(t,[(j,pt[k]) for j,pt in enumerate(line)]) for k in range(3)] for line in zip(*sail)] for t in arc(0,3,18)]
    skin('Sail panel',sail_sections,paint,.024,.006)
    pipe('Blade inset',reflect(s,[(.734,2.115,1.674),(.813,2.227,1.595),(.977,2.359,1.441),(1.033,2.371,1.394)]),.024,black)
    skin('Cowl corner', [reflect(s,[(.72,.479,1.453),(.821,.45,1.452)]),
                          reflect(s,[(.775,.617,1.434),(.845,.613,1.435)]),
                          reflect(s,[(.798,.673,1.427),(.853,.679,1.42)])],black,.018)
    skin('Corner infill',[[wind(0,s),rows[0][0]],[(s*.821,.614,1.408),(s*.858,.702,1.385)]],paint,.022)
skin('Cab backlight',[[(-w,y,z),(w,y,z)] for y,w,z in [(1.984,.726,1.458),(2.013,.661,1.686),(2.072,.596,1.872)]],glass,.015)
group('33   /   Roof equipment')
def roof(t,u):
    edge=abs(u)
    return (u*(.628-.03*t),1.055+.144*edge**2+t*(1.117-.179*edge**2),1.906+.028*sin(t*pi)-.034*edge**2-.013*t)
skin('Composite roof',[[roof(t,u) for u in arc(-1,1,16)] for t in arc(0,1,14)],black,.048,.009)
def duct(y,w,z,base):
    return sym([(.73*w,y,z),(w*.95,y,z-.013),(w,y,base+.01),(w*.97,y,base-.023)])
loft('Roof ram duct',[duct(y,w,z,b) for y,w,z,b in [(1.736,.233,V['height'],1.939),(1.841,.241,2.048,1.934),(2.019,.219,2.011,1.9),(2.126,.2,1.945,1.908),(2.174,.188,1.93,1.908)]],black,.009)
slab('Duct mouth',[(-.207,1.731,1.951),(-.176,1.731,2.032),(.176,1.731,2.032),(.207,1.731,1.951)],(0,.01,0),dark,.005)
pipe('Intake rim roof',[(-.21,1.727,1.948),(-.176,1.727,2.033),(.176,1.727,2.033),(.21,1.727,1.948)],.006,metal,True)
for y,z,width,d,m in [(1.069,1.884,.546,-1,white),(2.171,1.862,.527,1,ruby)]:
    pipe('Light bridge',[(x,y-d*.135*x*x,z-.056*x*x) for x in arc(-width,width,32)],.048,black)
    for x in arc(-width+.018,width-.018,36):
        box('Optic',(x,y+d*(.046-.135*x*x),z-.056*x*x),(.023,.017,.031),m,.004)
