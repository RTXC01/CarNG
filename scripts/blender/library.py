# Shared construction functions, evaluated by build.py
from mathutils.geometry import tessellate_polygon
collections={}
def group(name):
    global col
    if name not in collections:
        c=bpy.data.collections.new(name)
        sc.collection.children.link(c)
        collections[name]=c
    col=collections[name]
    return col
def put(name,data,m=None):
    ob=bpy.data.objects.new(name,data)
    col.objects.link(ob)
    if m: data.materials.append(m)
    return ob
def mat(name,rgb,metal=0,rough=.39,coat=0,emit=0):
    m=bpy.data.materials.new(name)
    m.diffuse_color=(*rgb,1)
    m.use_nodes=True
    p=m.node_tree.nodes.get('Principled BSDF').inputs
    for key,val in [('Base Color',(*rgb,1)),('Roughness',rough),('Metallic',metal),('Coat Weight',coat),('Coat Roughness',.155),('Emission Color',(*rgb,1)),('Emission Strength',emit)]: p[key].default_value=val
    return m
paint=mat('01 / Ember metallic',(.81,.133,.012),.56,.274,.32)
copper=mat('02 / Copper edge',(.55,.073,.009),.48,.29,.4)
black=mat('03 / Graphite composite',(.028,.033,.042),.25,.33,.15)
dark=mat('04 / Recess',(.005,.007,.01),.05,.51)
tire=mat('05 / Vulcanized',(.018,.021,.024),0,.655)
lug=mat('06 / Tread',(.026,.029,.032),0,.69)
metal=mat('07 / Gunmetal',(.145,.168,.192),.73,.325)
silver=mat('08 / Machined alloy',(.47,.49,.5),.82,.255)
tube=mat('09 / Titanium grey',(.192,.209,.23),.68,.31)
glass=mat('10 / Solar glass',(.098,.16,.205),.16,.116,.3)
glass.node_tree.nodes.get('Principled BSDF').inputs['Transmission Weight'].default_value=.42
# Tinted laminated glass approximation for the design study.
tree=glass.node_tree
mix=tree.nodes.new('ShaderNodeMixShader')
mix.inputs[0].default_value=.71
clear=tree.nodes.new('ShaderNodeBsdfTransparent')
clear.inputs[0].default_value=(.85,.916,.95,1)
tree.links.new(tree.nodes.get('Principled BSDF').outputs[0],mix.inputs[1])
tree.links.new(clear.outputs[0],mix.inputs[2])
tree.links.new(mix.outputs[0],tree.nodes.get('Material Output').inputs[0])
white=mat('11 / Ice LED',(.72,.925,1),.2,.18,.3,4)
red=mat('12 / Ruby',(.51,.008,.004),.42,.2,.4)
ruby=mat('13 / Rear LED',(1,.014,.003),.2,.2,.2,2.1)
fabric=mat('14 / Alcantara',(.055,.058,.061),0,.8)
amber=mat('15 / Marker',(1,.24,.012),0,.26,.3,2)
def bevel(ob,b):
    if b:
        m=ob.modifiers.new('Edge radius','BEVEL')
        m.width=b
        m.segments=3
        m.harden_normals=True
        m.angle_limit=.38
        w=ob.modifiers.new('Face highlights','WEIGHTED_NORMAL')
        w.keep_sharp=True
    return ob
def fit_flare(p):
    # Apply one transverse profile to the flare, its reveals and lamp corners.
    # These three collections use absolute coordinates for outer surface points.
    x,y,z=p
    start=V['outer_panel']['start_x']
    if abs(x)>start and col.name[:2] in {'30','34','35'}:
        x=copysign(start+(abs(x)-start)*V['outer_panel']['outboard_scale'],x)
    if col.name[:2] in {'30','34','35'} and abs(x)>.51:
        blend=min(1.,(abs(x)-.51)/.469)
        taper=interp(y,V['outer_panel']['end_taper'])
        x-=copysign(taper*blend*blend*(3-2*blend),x)
    return (x,y,z)
def mesh(name,verts,faces,m,b=0,smooth=False):
    data=bpy.data.meshes.new(name)
    data.from_pydata([fit_flare(p) for p in verts],[],faces)
    data.update()
    bm=bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.to_mesh(data)
    bm.free()
    if smooth: data.polygons.foreach_set('use_smooth',[True]*len(data.polygons))
    return bevel(put(name,data,m),b)
def loft(name,rows,m,b=0,closed=True,smooth=False,loop=False):
    N=len(rows[0])
    faces=[]
    for j in range(len(rows)-1+loop):
        a=j*N
        c=(j+1)%len(rows)*N
        for i in range(N-1+closed):
            h=(i+1)%N
            faces.append((a+i,a+h,c+h,c+i))
    if closed and not loop:
        faces.extend([tuple(range(N)),tuple(range(c,c+N))])
    return mesh(name,[p for row in rows for p in row],faces,m,b,smooth)
def skin(name,rows,m,t=.008,b=.003,smooth=True):
    o=loft(name,rows,m,0,False,smooth)
    if t:
        mod=o.modifiers.new('Gauge','SOLIDIFY')
        mod.thickness=t
        mod.offset=0
    return bevel(o,b)
def slab(name,pts,offset,m,b=.004):
    return loft(name,[pts,[Vector(p)+Vector(offset) for p in pts]],m,b)
def box(name,p,size,m,b=.01,rx=0):
    x,y,z=[i/2 for i in size]
    o=slab(name,[(-x,-y,-z),(x,-y,-z),(x,y,-z),(-x,y,-z)],(0,0,2*z),m,b)
    o.location=p
    o.rotation_euler.x=rx
    return o
def pipe(name,pts,r,m=tube,loop=False,res=3):
    d=bpy.data.curves.new(name,'CURVE')
    d.dimensions='3D'
    d.bevel_depth=r
    d.bevel_resolution=res
    d.use_fill_caps=True
    s=d.splines.new('POLY')
    s.points.add(len(pts)-1)
    for k,p in enumerate(pts):
        q=p if name in ('Front bumper','Lower bumper support','Bumper corner') else fit_flare(p)
        s.points[k].co=(*q,1)
    s.use_cyclic_u=loop
    return put(name,d,m)
def rod(name,p,q,r,m=tube,n=16,b=.002):
    v=Vector(q)-Vector(p)
    o=loft(name,[[(r*cos(i*tau/n),r*sin(i*tau/n),z) for i in range(n)] for z in [0,v.length]],m,b)
    o.location=p
    o.rotation_euler=v.to_track_quat('Z','Y').to_euler()
    return o
def arc(a,b,n): return [a+(b-a)*i/n for i in range(n+1)]
def interp(y,tab):
    for (a,x),(b,z) in zip(tab,tab[1:]):
        if y<=b: return x+(z-x)*max(0,(y-a)/(b-a))
    return tab[-1][1]
def reflect(s,pts): return [(s*x,y,z) for x,y,z in pts]
def sym(pts): return reflect(-1,pts[::-1])+pts
def lerp(a,b,t): return Vector(a).lerp(Vector(b),t)
def spring(p,q):
    p,q=Vector(p),Vector(q)
    d=q-p
    u=d.cross(Vector((0,1,0))).normalized()
    v=d.normalized().cross(u)
    pipe('Progressive spring',[p+d*t+.069*(cos(t*tau*10)*u+sin(t*tau*10)*v) for t in arc(0,1,180)],.011,red,res=2)
