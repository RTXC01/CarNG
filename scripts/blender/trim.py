group('34   /   Front mask')
# Bow the lamp faces into the fender corners.
def face(x,z):
    return (x,-.777+.173*max(0,(abs(x)-.54)/.54)**2+.13*(1.17-z),z)
for s in sides:
    shell=[(.392,1.176),(.598,1.18),(.882,1.261),(1.041,1.29),(1.085,1.227),(1.06,.958),(.974,.91),(.536,.913)]
    def mask(name,pts,m,off,b=.005):
        return slab(name,[(x,y-off,z) for x,y,z in [face(s*u,v) for u,v in pts]],(0,.044,0),m,b)
    # multi-station leading fascia
    skin('Nose cheek',[[face(s*x,z),face(s*u,v),(s*u,y,h)] for x,z,u,v,y,h in [
        (.42,.938,.424,1.177,-.692,1.208),(.542,.916,.556,1.179,-.692,1.208),
        (.734,.92,.748,1.222,-.64,1.281),(.918,.937,.94,1.278,-.578,1.316),
        (1.031,.948,1.057,1.295,-.521,1.34),(1.089,.971,1.099,1.245,-.51,1.29)]],paint,.032,.006)
    def lightline(name,pts,r,m,d=.044):
        pipe(name,[(x,y-d,z) for x,y,z in [face(s*u,v) for u,v in pts]],r,m)
    mask('Headlight bezel',[(.455,1.165),(.677,1.201),(.872,1.246),(1.016,1.268),(.971,.979),(.891,.96),(.632,.95),(.745,1.053),(.598,1.074)],black,.028)
    mask('Projector cavity',[(.531,1.159),(.723,1.195),(.975,1.236),(.923,1.119),(.611,1.086)],dark,.04)
    lightline('Signature blade',[(.514,1.153),(.607,1.108),(.796,1.136),(.934,1.157),(.968,1.232),(.943,1.116),(.911,1.008),(.677,.978)],.012,white,.069)
    for k in range(3):
        x=.642+.102*k
        z=1.145+.018*k
        mask('Matrix beam',[(x,z),(x+.017,z+.033),(x+.083,z+.044),(x+.065,z+.011)],white,.065,.003)
    lightline('Corner marker',[(1.003,1.223),(.989,1.152)],.009,amber,.042)
    lightline('Lower blade',[(.755,1.045),(.885,1.065)],.011,metal,.056)
grille=sym([(.396,-.793,1.166),(.45,-.79,1.149),(.551,-.773,.976),(.506,-.773,.917)])
slab('Intake surround',grille,(0,.148,0),black,.015)
pipe('Grille chamfer',grille,.013,metal,True)
for i in range(-18,19):
    for j in range(7):
        x,z=i*.027,.939+.032*j+.016*(i%2)
        if abs(x)<.486-.51*(z-.953) and z<1.149:
            pipe('Hex cell',[(x+.017*cos(t),-.795,z+.017*sin(t)) for t in arc(0,tau,6)[:-1]],.0026,metal,True,1)
group('35   /   Armor and recovery')
pipe('Front bumper',sym([(.53,-.849,.901),(.898,-.684,.926),(.942,-.648,.94)]),.034,tube)
pipe('Bull hoop',sym([(.293,nose+.028,1.069),(.345,nose+.028,1.051),(.463,-.85,.9)]),.028,tube)
box('Fairlead',(0,-.856,.965),(.316,.067,.088),silver,.021)
box('Rope slot',(0,-.892,.966),(.245,.014,.026),dark,.006)
rod('Winch drum',(-.248,-.812,.978),(.248,-.812,.978),.058,metal)
for i in range(-9,10): rod('Winch cable',(i*.014,-.812,.978),(i*.014+.009,-.812,.978),.062,tube,16,.001)
pipe('Hook',[(0,-.884,.97),(.068,-.886,.957),(.091,-.883,.904),(.069,-.882,.881),(.046,-.883,.903)],.014,silver)
loft('Skid plate', [sym([(w,y,z),(w,y+.019,z-.025)]) for w,y,z in [(.458,-.796,.881),(.364,-.696,.69),(.273,-.433,.452),(.31,.1,.414)]],silver,.008)
for i in range(-2,3): pipe('Skid vent',[(i*.083-.032,-.764,.806),(i*.083+.032,-.764,.806)],.013,black)
for s in sides:
    pipe('Lower bumper support',reflect(s,[(.512,-.844,.82),(.847,-.693,.853),(.935,-.649,.937)]),.022,tube)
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
    pipe('Reverse',[lamp(.792,1.19,.062),lamp(.864,1.19,.062)],.021,silver)
    def wrap(y,z,d=.012): return (s*(section(y)[0]+d-.038*(1.4-z)),y,z)
    rows=[(3.887,1.268,1.37),(3.926,1.236,1.382),(4.003,1.2,1.387),(4.012,1.103,1.387),(4.055,1.081,1.387),(4.123,1.064,1.382),(4.163,1.067,1.378)]
    skin('Tail cut',[[wrap(y,lo),wrap(y,hi)] for y,lo,hi in rows],black,.018,.006)
    skin('Side lens',[[wrap(y,lo+.021,.027),wrap(y,hi-.019,.027)] for y,lo,hi in rows[1:]],red,.01)
    pipe('Wrap light',[wrap(y,z,.038) for y,z in [(3.949,1.331),(4.025,1.336),(4.057,1.294),(4.065,1.135),(4.126,1.115),(4.167,1.11)]],.011,ruby)
    skin('Rear corner armor',[[wrap(y,lo,.004),wrap(y,hi,.014)] for y,lo,hi in [(3.792,.819,.934),(3.84,.805,.931),(4.024,.866,1.0),(4.122,.912,1.027),(4.166,.958,1.034)]],black,.019)
    # Continuous lamp return on the sculpted forward corner
    outline=[(-.751,1.071,1.174),(-.694,1.091,1.212),(-.601,1.153,1.261),(-.503,1.221,1.311)]
    skin('Outer eye',[[wrap(y,a,.023),wrap(y,b,.023)] for y,a,b in outline],black,.017)
    pipe('Outer blade',[wrap(y,b-.026,.037) for y,a,b in outline],.009,white)
    pipe('Lower return',[wrap(y,z,.035) for y,z in [(-.752,1.037),(-.637,1.045),(-.541,1.245)]],.012,black)
    pipe('Bumper corner',reflect(s,[(.903,-.683,.934),(.933,-.763,.953),(.94,-.801,1.035)]),.024,tube)
    pipe('Rear rising brace',reflect(s,[(.61,2.139,1.853),(.565,2.804,1.633),(.5,4.093,1.03)]),.025,metal)
    pipe('Cradle upright',reflect(s,[(.5,4.106,1.014),(.627,3.212,1.53),(.593,2.29,1.718)]),.022,silver)
    pipe('Shock reservoir',reflect(s,[(.647,2.678,1.305),(.651,2.836,1.56)]),.035,red)
    pipe('Skid rib',reflect(s,[(.325,-.743,.788),(.262,-.681,.657),(.189,-.451,.45)]),.008,metal)
    for x,z,y in [(.37,.843,-.788),(.288,.644,-.658),(.226,.474,-.476)]:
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
    skin('Spare restraint', [[(s*sp['x']+a,y+.5*cos(t),sp['z']+.5*sin(t)) for a in [-.034,.034]] for t in arc(.64,2.77,32)],black,.009)
    box('Tie buckle',(s*sp['x'],y,sp['z']+.503),(.09,.086,.02),tube,.005)
