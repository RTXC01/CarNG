# Wheel axis along X. Outboard face is positive local X.
group('10   /   Road wheels')
bead=V['wheel']['bead']/2
def polar(x,r,a): return (x,r*cos(a),r*sin(a))
def lathe(name,prof,m,n=72,smooth=True):
    return loft(name,[[polar(x,r,tau*i/n) for x,r in prof] for i in range(n)],m,0,True,smooth,True)
def blocks(name,solids,m,b):
    v,f=[],[]
    for bottom,top in solids:
        a=len(v)
        n=len(top)
        v+=bottom+top
        f+=[tuple(range(a,a+n)),tuple(range(a+n,a+2*n))]
        for j in range(n):
            k=(j+1)%n
            f.append((a+j,a+k,a+n+k,a+n+j))
    return mesh(name,v,f,m,b)
profile=[(.116,bead),(.136,.225),(.155,.262),(.169,.315),(B,.36),(.167,.392),(.155,.428),(.146,.456),(.122,.47),(.063,.473)]
lathe('39 • Carcass',profile+[(-x,r) for x,r in profile[::-1]],tire,96)
for sign in sides:
    for x,r,d in [(.157,.271,.004),(B-.0035,.359,.0035),(B-.003,.389,.003),(.16,.409,.005)]:
        lathe('Sidewall ridge',[(sign*(x+d*cos(t)),r+d*sin(t)) for t in arc(0,tau,8)[:-1]],tire)
cleats=[]
for i in range(42):
    for sign in sides:
        a=tau*(i+(.46 if sign<0 else 0))/42
        for pattern in [
        [(-.006,0,R),(.022,-.009,R),(.074,.022,R-.002),(.081,.082,R-.003),(.053,.102,R-.001),(.013,.066,R)],
        [(.067,.098,R-.003),(.085,.044,R-.003),(.139,.021,R-.009),(.157,.04,R-.018),(.16,.112,R-.021),(.121,.101,R-.006),(.095,.125,R-.005)],
        [(.139,.026,.478),(.165,.033,.431),(B,.065,.406),(.169,.106,.423),(.144,.108,.477)]]:
            cleats.append([[polar(x*sign-depth*sign*.33,r-depth,a+t) for x,t,r in pattern] for depth in [.026,0]])
blocks('42 pitch • interlocking mud lugs',cleats,lug,.003)
lathe('17 • Barrel',[(-.121,.194),(-.121,.224),(.128,.224),(.128,.196)],metal)
lathe('Beadlock • forged lip',[(.113,.191),(.136,.193),(.142,.201),(.142,.226),(.135,.234),(.119,.234)],silver)
lathe('Hub dish',[(-.052,.049),(-.052,.083),(.092,.091),(.115,.076),(.115,.049)],metal)
rod('Drive cap',(-.08,0,0),(.129,0,0),.052,tube,32,.005)
rod('Hub badge',(.128,0,0),(.133,0,0),.035,black,24)
spokes=[]
for i in range(12):
    a=tau*i/12
    spokes.append([[polar(x+d,r,a+t) for x,r,t in [(.093,.074,-.20),(.121,.196,-.085),(.122,.203,.093),(.093,.074,.2)]] for d in [-.05,0]])
blocks('Twelve forged webs',spokes,tube,.007)
for n,r,x,d,m in [(24,.214,.143,.009,black),(6,.066,.122,.012,silver)]:
    blocks('Fasteners',[[[(u,r*cos(a)+d*cos(t),r*sin(a)+d*sin(t)) for t in arc(0,tau,6)[:-1]] for u in [x-.01,x+.004]] for a in arc(0,tau,n)[:-1]],m,.0009)
parts=list(col.objects)
for o in parts: col.objects.unlink(o)
sp=H['spare']
for label,x,y,z in [('F',W,0,R),('R',W,L,R),('Reserve',sp['x'],L+sp['dy'],sp['z'])]:
    if label=='Reserve': group('11   /   Twin spares')
    for s in sides:
        key=label+('L' if s>0 else 'R')
        parent=put(key,None)
        parent.location=(s*x,y,z)
        parent.empty_display_size=.1
        parent.rotation_euler.z=pi if s<0 else 0
        for original in parts:
            o=original.copy()
            col.objects.link(o)
            o.parent=parent
            o.name=key+'  '+original.name
        if label!='Reserve':
            rod(key+'  Rotor',(s*(x-.077),y,z),(s*(x-.045),y,z),.176,silver,40)
            box(key+'  Caliper',(s*x,y+.132,z),(.078,.06,.154),red,.016)
# Discard only the unlinked temporary templates created above.
for o in parts: bpy.data.objects.remove(o)
