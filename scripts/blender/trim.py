group('34   /   Front mask')
# Bow the lamp faces into the fender corners.
def face(x,z):
    return (x,-.777+.173*max(0,(abs(x)-.54)/.54)**2+.13*(1.17-z),z)
for s in sides:
    # multi-station leading fascia
    skin('Nose cheek',[[face(s*x,z),face(s*u,v),(s*u,y,h)] for x,z,u,v,y,h in [
        (.42,.938,.424,1.177,-.692,1.208),(.542,.916,.556,1.179,-.692,1.208),
        (.734,.92,.748,1.222,-.64,1.281),(.918,.937,.94,1.278,-.578,1.316),
        (1.031,.948,1.057,1.295,-.521,1.34),(1.089,.971,1.099,1.245,-.51,1.29)]],paint,.032,.006)
    # All bezel facets and optics reference one continuous bowed surface.
    def lens(x,z,d=0):
        return (s*(x+.235*max(0,x-.49)),-.827+.157*((x-.48)/.54)**2+.018*(1.17-z)-d,z)
    def ribbon(name,stations,material,depth):
        rows=[[lens(x,low,depth),lens(x,top,depth)] for x,low,top in stations]
        skin(name,rows,material,.011,.003)
    ribbon('Headlight bezel',[(.456,1.158,1.166),(.578,1.073,1.189),(.752,1.055,1.221),
        (.917,1.048,1.249),(.978,1.065,1.26),(1.008,1.232,1.263)],black,0)
    ribbon('Lower reflector',[(.637,.957,.961),(.717,.962,1.012),(.782,.969,1.097),
        (.942,.987,1.156),(.978,1.069,1.182)],black,.001)
    def guide(name,coords,r,m,d=.017):
        pipe(name,[lens(x,z,d) for x,z in coords],r,m)
    guide('Signature blade',[(.509,1.153),(.602,1.102),(.791,1.126),(.954,1.151)],.011,white)
    guide('Signature corner',[(.972,1.227),(.954,1.151),(.916,1.013),(.886,1.004),(.686,.977)],.012,white)
    for k in range(3):
        x=.598+.116*k
        z=1.134+.015*k
        slab('Matrix beam',[lens(u,v,.018) for u,v in [(x,z),(x+.017,z+.035),(x+.09,z+.047),(x+.072,z+.01)]],(0,.018,0),white,.003)
    guide('Lower blade',[(.784,1.043),(.872,1.057)],.011,metal)
    # Carry the eye round onto the return without burying the LED in the cheek.
    rows=[[(1.054,-.685,1.126),(1.08,-.676,1.25)],[(1.086,-.637,1.14),(1.096,-.637,1.255)],
          [(1.112,-.594,1.191),(1.112,-.594,1.28)],[(1.16,-.489,1.27),(1.16,-.489,1.304)]]
    skin('Outer eye',[reflect(s,r) for r in rows],black,.018)
    pipe('Side marker',reflect(s,[(1.08,-.66,1.217),(1.121,-.603,1.247),(1.168,-.493,1.284)]),.006,red)
grille=sym([(.396,-.793,1.166),(.45,-.79,1.149),(.551,-.773,.976),(.506,-.773,.917)])
slab('Intake surround',grille,(0,.148,0),black,.015)
pipe('Grille chamfer',grille,.013,metal,True)
for i in range(-18,19):
    for j in range(7):
        x,z=i*.027,.939+.032*j+.016*(i%2)
        if abs(x)<.486-.51*(z-.953) and z<1.149:
            pipe('Hex cell',[(x+.017*cos(t),-.795,z+.017*sin(t)) for t in arc(0,tau,6)[:-1]],.0026,metal,True,1)
group('35   /   Armor and recovery')
pipe('Front bumper',sym([(.524,-.849,.901),(.835,-.688,.918),(.91,-.641,.94)]),.026,tube)
pipe('Bull hoop',sym([(.293,nose+.028,1.069),(.345,nose+.028,1.051),(.463,-.85,.9)]),.024,tube)
box('Fairlead',(0,-.856,.965),(.316,.067,.088),silver,.021)
box('Rope slot',(0,-.892,.966),(.245,.014,.026),dark,.006)
rod('Winch drum',(-.248,-.812,.978),(.248,-.812,.978),.058,metal)
for i in range(-9,10): rod('Winch cable',(i*.014,-.812,.978),(i*.014+.009,-.812,.978),.062,tube,16,.001)
pipe('Hook',[(0,-.884,.97),(.068,-.886,.957),(.091,-.883,.904),(.069,-.882,.881),(.046,-.883,.903)],.014,silver)
loft('Skid plate', [sym([(w,y,z),(w,y+.019,z-.025)]) for w,y,z in [(.404,-.796,.881),(.319,-.696,.69),(.236,-.433,.452),(.194,-.237,.414),(.19,.1,.414)]],silver,.008)
# Recessed mesh slot in the leading armor, flanked by bolt lands.
def skid_point(x,z):
    return (x,-.808+.524*(.881-z),z)
slab('Skid intake',[skid_point(x,z) for x,z in [(-.242,.826),(.242,.826),(.212,.75),(-.212,.75)]],(0,.017,0),dark,.006)
for i in range(-9,10):
    for j in range(2):
        x,z=i*.023,.77+j*.029+.012*(i%2)
        pipe('Skid vent',[(a,b-.003,c) for a,b,c in [skid_point(x+.014*cos(t),z+.014*sin(t)) for t in arc(0,tau,6)[:-1]]],.0025,metal,True,1)
for s in sides:
    pipe('Lower bumper support',reflect(s,[(.488,-.85,.898),(.512,-.844,.82),(.811,-.697,.853),(.91,-.641,.937)]),.022,tube)
    pipe('Bumper mount',reflect(s,[(.506,-.831,.888),(.414,-.513,.597),(.468,-.264,.575)]),.031,metal)
    for x,y,z in [(.476,-.847,.825),(.51,4.196,.843)]:
        pipe('Tow shackle',[(s*x+.041*cos(t),y,z+.061*sin(t)) for t in arc(0,tau,20)[:-1]],.013,red,True)
    # close the bed corner with a canted lamp carrier
    end=[(.712,1.49),(.941,1.486),(1.072,1.418),(1.087,1.077),(1.02,.939),(.735,.976)]
    def rearface(x,z): return (s*x,4.17-.083*((x-.761)/.32)**2-.091*(1.4-z),z)
    slab('Rear cap',[rearface(x,z) for x,z in end],(0,-.12,0),paint,.016)
    def lamp(x,z,d=.03):
        a,b,c=rearface(x,z)
        return a,b+d,c
    slab('Tail bezel',[lamp(x,z) for x,z in [(.761,1.396),(.986,1.375),(1.016,1.326),(.979,1.067),(.919,1.034),(.769,1.063)]],(0,-.04,0),black,.009)
    pipe('Light guide',[lamp(x,z,.058) for x,z in [(.78,1.352),(.937,1.338),(.969,1.315),(.95,1.12),(.924,1.086),(.791,1.094)]],.019,ruby)
    slab('Reverse optic',[lamp(u,v,.054) for u,v in [(.793,1.166),(.87,1.166),(.87,1.219),(.793,1.219)]],(0,-.021,0),silver,.005)
    def wrap(y,z,d=.012): return (s*(section(y)[0]+d-.038*(1.4-z)),y,z)
    rows=[(3.887,1.268,1.37),(3.926,1.236,1.382),(4.003,1.2,1.387),(4.012,1.103,1.387),(4.055,1.081,1.387),(4.123,1.064,1.382),(4.163,1.067,1.378)]
    skin('Tail cut',[[wrap(y,lo),wrap(y,hi)] for y,lo,hi in rows],black,.018,.006)
    skin('Side lens',[[wrap(y,lo+.021,.027),wrap(y,hi-.019,.027)] for y,lo,hi in rows[1:]],red,.01)
    pipe('Wrap light',[wrap(y,z,.038) for y,z in [(3.949,1.331),(4.025,1.336),(4.057,1.294),(4.065,1.135),(4.126,1.115),(4.137,1.11)]]+[lamp(.952,1.108,.058)],.011,ruby)
    skin('Rear corner armor',[[wrap(y,lo,.004),wrap(y,hi,.014)] for y,lo,hi in [(3.792,.819,.934),(3.84,.805,.931),(4.024,.866,1.0),(4.122,.912,1.027),(4.166,.958,1.034)]],black,.019)
    pipe('Bumper corner',reflect(s,[(.807,-.65,.917),(.91,-.641,.94),(.926,-.629,.956)]),.026,tube)
    pipe('Rear rising brace',reflect(s,[(.61,2.139,1.853),(.565,2.804,1.633),(.5,4.093,1.03)]),.025,metal)
    pipe('Cradle upright',reflect(s,[(.5,4.106,1.014),(.627,3.212,1.53),(.593,2.29,1.718)]),.022,silver)
    pipe('Shock reservoir',reflect(s,[(.647,2.678,1.305),(.651,2.836,1.56)]),.035,red)
    pipe('Skid rib',reflect(s,[(.325,-.743,.788),(.262,-.681,.657),(.189,-.451,.45)]),.008,metal)
    for x,z,y in [(.348,.843,-.788),(.253,.644,-.658),(.198,.474,-.476)]:
        rod('Skid bolt',(x*s,y,z),(x*s,y-.013,z),.014,metal,6)
    for t in [.1,.5,.9]:
        y=1.008+1.141*t
        pipe('Slider mount',[(s*.764,y,.601),(s*1.038,y,.64)],.025,metal)
pipe('Rear nerf',sym([(.419,tail-.032,1.037),(.731,4.127,.948),(1.007,4.043,.927)]),.032,tube)
pipe('Rear beam',sym([(.481,4.175,.829),(.761,4.12,.946)]),.031,metal)
for s in sides:
    pipe('Truss',reflect(s,[(.012,4.21,1.036),(.314,4.173,.832),(.459,4.192,1.019)]),.025,tube)
    pipe('Tail support',reflect(s,[(.51,3.406,1.019),(.513,4.109,.828),(.751,4.111,.949)]),.031,metal)
    y=L+sp['dy']
    # Tangents to the real fore crossmember and rear nerf. The belt lies on
    # the crown between tangent points and continues straight to both anchors.
    radius=R+.0044
    rear=(tail-.041,1.037)
    front=(3.124,1.507)
    def tangent(anchor,sign):
        u,v=anchor[0]-y,anchor[1]-sp['z']
        return atan2(v,u)+sign*acos(radius/hypot(u,v))
    path=[rear]+[(y+radius*cos(t),sp['z']+radius*sin(t)) for t in arc(tangent(rear,1),tangent(front,-1),48)]+[front]
    skin('Spare restraint',[[(s*sp['x']+a,u,v) for a in [-.034,.034]] for u,v in path],black,.009)
    for u,v in (rear,front):
        rod('Belt clevis',(s*sp['x']-.046,u,v),(s*sp['x']+.046,u,v),.039,metal)
    box('Tie buckle',(s*sp['x'],y,sp['z']+radius+.006),(.091,.091,.022),tube,.005)
    for a in [-.029,.029]:
        box('Buckle slot',(s*sp['x'],y+a,sp['z']+radius+.018),(.064,.009,.005),dark,.002)
    # A saddle under each tire bridges the two crossmembers.
    box('Spare saddle',(s*sp['x'],y,sp['z']-R-.028),(.26,.349,.056),black,.014)
    pipe('Saddle rail',[(s*sp['x'],y-.176,.658),(s*sp['x'],y+.176,.658)],.03,tube)
pipe('Cradle tie',[(-.49,3.529,.661),(.49,3.529,.661)],.029,tube)
