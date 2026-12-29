"""Run in Blender with runpy.run_path. Adds an independent review scene.
Only writes to the requested new path. No production meshes or exports.
"""
import json
import sys
from math import sin, cos, pi, tau, radians
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
SPEC = json.loads((ROOT / "engineering/vehicle_spec.json").read_text())["tire_study_40"]
# Mold coordinates in mm, converted to SI by xyz().
R, W, B = (SPEC[k]*500 for k in ("diameter", "section", "bead"))
PAIRS = 26
STEP = tau / PAIRS
DEST = Path(globals().get("output_file", ROOT / "blender/master/STRATOS_40_REVIEW.blend"))
if DEST.exists():
    raise FileExistsError(f"Protecting existing edits. Choose a new output_file: {DEST}")
scene = bpy.data.scenes.new("40  |  TIRE STUDY")
scene.unit_settings.system = "METRIC"
scene.unit_settings.length_unit = "MILLIMETERS"


def collection(name):
    c = bpy.data.collections.new(name)
    scene.collection.children.link(c)
    return c


tire = collection("01   /   40 x 12.50 R17")
wheel = collection("02   /   Removable display wheel")
studio = collection("03   /   Studio")
cameras = collection("04   /   Inspection views")


def material(name, color, roughness, metal=0, grain=False):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*color, 1)
    m.use_nodes = True
    nodes, link = m.node_tree.nodes, m.node_tree.links.new
    p = nodes.get("Principled BSDF")
    p.inputs["Base Color"].default_value = (*color, 1)
    p.inputs["Roughness"].default_value = roughness
    p.inputs["Metallic"].default_value = metal
    if grain:
        p.inputs["IOR"].default_value = 1.47
        uv = nodes.new("ShaderNodeTexCoord")
        uv.location = (-900, 0)
        noise = nodes.new("ShaderNodeTexNoise")
        noise.location = (-690, 0)
        noise.inputs["Scale"].default_value = 1450
        noise.inputs["Detail"].default_value = 2.5
        link(uv.outputs["Object"], noise.inputs["Vector"])
        bump = nodes.new("ShaderNodeBump")
        bump.location = (-300, -230)
        bump.inputs["Strength"].default_value = .29
        bump.inputs["Distance"].default_value = .000095
        link(noise.outputs["Fac"], bump.inputs["Height"])
        link(bump.outputs["Normal"], p.inputs["Normal"])
        ramp = nodes.new("ShaderNodeMapRange")
        ramp.location = (-310, 130)
        ramp.inputs["To Min"].default_value = roughness-.13
        ramp.inputs["To Max"].default_value = roughness+.13
        link(noise.outputs["Fac"], ramp.inputs["Value"])
        link(ramp.outputs[0], p.inputs["Roughness"])
    return m


rubber = material("Satin rubber", (.017,.0175,.018), .59, grain=True)
cap = material("Block faces", (.021,.0216,.022), .52, grain=True)
ink = material("Raised markings", (.004,.0045,.005), .4, grain=True)
liner = material("Inner liner", (.009,.009,.009), .78)
bronze = material("Champagne bronze", (.315,.222,.116), .34, .86)
carbon = material("Graphite anodized", (.036,.04,.046), .34, .68)
black = material("Recess", (.009,.011,.014), .4, .58)
gold = material("Zinc", (.65,.438,.15), .29, .78)
steel = material("Machined", (.28,.29,.30), .27, .88)


def xyz(x, r, a):
    return (.001*x, -.001*r*cos(a), -.001*r*sin(a))


def mesh(name, verts, faces, mat, group=tire, bevel=0, smooth=False):
    data = bpy.data.meshes.new(name)
    data.from_pydata(verts, [], faces)
    data.update()
    bm = bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    assert all(e.is_manifold for e in bm.edges), name
    bm.to_mesh(data)
    bm.free()
    data.materials.append(mat)
    obj = bpy.data.objects.new(name, data)
    group.objects.link(obj)
    if smooth or bevel:
        data.polygons.foreach_set("use_smooth", [True]*len(data.polygons))
    if bevel:
        mod = obj.modifiers.new("Mold radius", "BEVEL")
        mod.width = bevel*.001
        mod.segments = 3
        mod.limit_method = "ANGLE"
        mod.angle_limit = radians(16)
        mod.harden_normals = True
        mod.use_clamp_overlap = False
        wn = obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
        wn.keep_sharp = True
    return obj


def loft(name, solids, mat, group=tire, bevel=0, closed=False, smooth=False):
    verts, faces = [], []
    for rings in solids:
        start = len(verts)
        n = len(rings[0])
        for ring in rings:
            assert len(ring) == n
            verts.extend(ring)
        last = len(verts)-n
        for i in range(start, last + (n if closed else 0), n):
            j = start if i == last else i+n
            for k in range(n):
                h = (k+1)%n
                faces.append((i+k, i+h, j+h, j+k))
        if not closed:
            faces.extend((tuple(range(start,start+n)),tuple(range(last,last+n))))
    return mesh(name, verts, faces, mat, group, bevel, smooth)


def lathe(name, profile, mat, group=tire, bevel=0, n=256):
    rings = [[xyz(x,r,tau*i/n) for x,r in profile] for i in range(n)]
    return loft(name, [rings], mat, group, bevel, True, True)


# The rounded section turns under the shoulders. The return profile leaves
# a bead opening and a hollow cavity for the dismounted inspection view.
outer = [(0,489),(33,488.7),(68,487.5),(94,486),(111,483),(121,479),
         (129,473),(135,465),(140,455),(144,444),(148,429),(151,413),
         (153,400),(155,388),(157.4,371),(158.5,355),(W,342),(158.3,330),
         (157.4,318),(155.9,305),(153.6,292),(150,279),(146,268),
         (140.8,256),(135.5,246),(131.2,239),(129,235),(128,232),
         (127.7,226),(125.5,224),(122,223),(118,219),(115,B)]
inner = [(100,B),(96,219),(95,229),(100,242),(111,259),(122,280),
         (131,305),(136,334),(135,365),(129,402),(120,431),(108,451),
         (95,461),(71,468),(38,470),(0,471)]
profile = outer + inner
body = lathe("Casing  /  open bead", profile + [(-x,r) for x,r in profile[-2:0:-1]], rubber)
body.data.materials.append(liner)
for poly in body.data.polygons:
    if abs(poly.center.x) < .097 and poly.center.length < .48:
        poly.material_index = 1


def wall(r):
    for (x1,r1),(x2,r2) in zip(outer, outer[1:]):
        if r2 <= r <= r1:
            return x1 + (x2-x1)*(r-r1)/(r2-r1)
    raise ValueError(r)


for s in (1,-1):
    for radius, height, width in [(237,1.3,1.8),(242,.55,.72),(268,.42,.55),
                                  (270,.38,.48),(390,.48,.85),(392,.42,.58)]:
        lathe("Mold line", [(s*(wall(r)+height*cos(t)-.12),r)
                            for t in (tau*i/10 for i in range(10))
                            for r in [radius+width*sin(t)]], rubber)

# Control outlines on an unwrapped two-pitch patch. One half-turn of the
# patch interlocks the three staggered rows (opposite notches and ears).
OUTLINES = [
    [(338,223),(382,181),(401,139),(425,131),(532,186),(537,217),
     (500,254),(480,299),(456,311),(344,258)],
    [(585,219),(579,163),(600,102),(627,82),(682,82),(746,131),
     (714,202),(687,283)],
    [(511,410),(501,352),(528,291),(562,265),(676,336),(654,402),
     (641,451),(619,472)],
    [(415,591),(420,549),(466,474),(509,460),(607,521),(596,559),
     (565,585),(548,633),(520,642)]
]


def crown(points, a, direction):
    patch = [(direction*(u-400)*.236, direction*(v-315)*STEP/516) for u,v in points]
    cx = sum(x for x,t in patch)/len(patch)
    ct = sum(t for x,t in patch)/len(patch)
    return [[xyz(cx+(x-cx)*scale, R-.05-depth-.00037*x*x, a+ct+(t-ct)*scale)
             for x,t in patch] for depth,scale in [(23,1.115),(0,1)]]


for j,outline in enumerate(OUTLINES):
    obj = loft(("Keystone","Outer flats","Outer steps","Inner steps")[j],
               [crown(outline,i*STEP,s) for i in range(PAIRS) for s in (-1,1)], cap, bevel=1.05)
    obj["paired_repeats"] = PAIRS

# Small raised lines across alternating outer blocks, short of the bevels.
lines = []
for i in range(PAIRS):
    for s in (-1,1):
        rings = []
        for u in (598,723):
            x = s*(u-400)*.236
            rings.append([xyz(x,R-.05-.00037*x*x+h,i*STEP+s*(v-315)*STEP/516)
                          for v,h in [(143,.19),(146,.19),(146,-.9),(143,-.9)]])
        lines.append(rings)
loft("Outer mold ribs",lines,cap,bevel=.075)

# x, radius, leading and trailing edges in mm along the crown.
# Cross-sections fold over the shoulder and pinch into a hooked stone channel.
LONG = [(80,505.6,-4,28),(91,505,1,39),(101,504,4,42),(105,503,5,36),
        (106,503,5,43),(119,501,6,44),(130,495,6,45),(140,485,5,49),
        (146,474,5,50),(148,470,5,50),(152.3,453,-2,39),(153.8,447,-7,34),
        (155,442,-12,30),(156.8,433,-24,23),(157.8,425,-36,14),
        (158.25,416,-48,6),(158.4,410,-51,1),(158.6,399,-54,-9)]
SHORT = [(87,505,-36,-2),(96,504,-34,6),(106,503,-33,8),(117,502,-32,8),
         (129,496,-32,8),(141,485,-32,8),(147,473,-33,8),(149,467,-33,7),
         (152,452,-36,3),(154,445,-39,0),(156,433,-42,-11),(157,424,-43,-27),(157.6,419,-44,-38)]


def wrap(stations, a, sign, offset):
    rings = []
    for x,r,lo,hi in stations:
        # Inset base follows the carcass at the shoulder break.
        if r >= 495:
            bx,br = x*.954, r-24
        elif r >= 470:
            bx,br = x-16, r-16
        else:
            bx,br = wall(r)-3,r-2
        rings.append([xyz(sign*u,v,a+sign*(t+offset)/R) for u,v,t in
                      [(x,r,lo),(x,r,hi),(bx,br,hi+.9),(bx,br,lo-.9)]])
    return rings


for name,stations,offset in [("Hook",LONG,19),("Short",SHORT,0)]:
    for s in (-1,1):
        loft(f"{name} shoulder  /  {s:+}",[wrap(stations,i*STEP,s,offset)
             for i in range(PAIRS)],cap,bevel=.68)

# Low armor pads join paired shoulder fingers below the V-shaped cut.
shield = [(457,-24,62),(449,-32,53),(442,-40,50),(436,-46,45),
          (424,-55,35),(416,-66,26),(405,-72,17),(400,-73,11),(399,-39,7),(396,-33,0)]
for s in (-1,1):
    armor = []
    for i in range(PAIRS):
        armor.append([[xyz(s*(wall(r)+h),r,i*STEP+s*t/R)
                       for t,h in [(l,3.8),(u,3.8),(u,-1),(l,-1)]]
                      for r,l,u in shield])
    loft("Recessed shoulder webs",armor,rubber,bevel=.5)

# Three small molded witness ribs on alternating shoulder webs.
for s in (-1,1):
    ribs = []
    for i in range(0,PAIRS,2):
        for j in range(3):
            a = i*STEP+s*(-63+4*j)/R
            ribs.append([[xyz(s*(wall(r)+h),r,a+s*(t+(r-407)*.4)/R)
                          for t,h in [(0,4.35),(1.6,4.35),(1.6,3),(0,3)]]
                         for r in (404,413)])
    loft("Mold ticks",ribs,ink,bevel=.18)

# The size and generic low-relief markings follow the bead. No artwork.
def marking(label, angle, radius=255, height=10, spacing=.71):
    for i,ch in enumerate(label):
        if ch == " ":
            continue
        a = radians(angle) + (i-(len(label)-1)/2)*height*spacing/radius
        data = bpy.data.curves.new("Raised type", "FONT")
        data.body = ch
        data.align_x = data.align_y = "CENTER"
        data.size = height*.001
        data.extrude = .0008
        data.bevel_depth = .00014
        obj = bpy.data.objects.new("Mold  /  "+ch,data)
        tire.objects.link(obj)
        obj.location = xyz(wall(radius)+.12,radius,a)
        # From the +X side the upward radial vector is the glyph Y axis.
        radial = Vector((0,-cos(a),-sin(a)))
        normal = Vector((1,0,0))
        tangent = radial.cross(normal)
        slope = (wall(radius+1)-wall(radius-1))*.5
        up = (radial+normal*slope).normalized()
        obj.rotation_euler = Matrix((tangent,up,tangent.cross(up))).transposed().to_euler()
        data.materials.append(ink)


marking("40X12.50R17LT",0,height=15,spacing=.62)
marking("TUBELESS", -24, height=8)
marking("FOR RACING USE ONLY",-52,height=8)
marking("RADIAL", 128, height=8)
marking("40X12.50R17LT",180,height=11,spacing=.61)
marking("COMPETITION   /   17 INCH RIM",65,height=6.5)

# Detachable unbranded six-spoke studio wheel. Openings are modeled through
# the spokes, with a second layer of inset pockets in the locking ring.
def turned(name, profile, mat, bevel=1):
    return lathe(name, profile, mat, wheel, bevel, 160)


turned("Barrel",[(-120,206),(-120,223),(-112,223),(-109,B),(-74,B),
       (-50,203),(45,203),(75,B),(112,B),(116,223),(126,223),
       (126,198),(115,196),(77,201),(55,194),(-62,194),(-82,206)],bronze,1.3)
turned("Lock ring",[(121,195),(130,195),(137,199),(137,229),
                    (133,233),(122,233)],carbon,.9)
turned("Lock ring edge",[(131,232),(135,232),(137,230),(137,233),
                          (134,235),(131,235)],black,.55)
turned("Dish",[(28,40),(28,81),(60,94),(76,87),(99,74),(102,65),
               (102,42),(99,40)],bronze,2.1)
turned("Center bore",[(50,2),(50,43),(105,43),(110,39),(110,2)],carbon,1)
turned("Dust cap",[(109,1),(109,36),(112,36),(115,32),(115,1)],black,.6)


def plate(x,r,t,a):
    return (
        x*.001,(-r*cos(a)+t*sin(a))*.001,(-r*sin(a)-t*cos(a))*.001)


spokes=[]
for i in range(6):
    a = tau*i/6+pi/2
    for s in (-1,1):
        spoke=[]
        for r,x,p,q in [(70,87,-1,44),(86,86,-1,36),(94,88,-1,33),
                        (99,90,7,32),(110,94,10,31),(162,112,13,35),
                        (181,118,13,39),(188,120,10,43),(192,121,-1,46),
                        (202,122,-1,49)]:
            spoke.append([plate(u,r,t*s,a) for u,t in
                          [(x,p),(x,q),(x-34,q+3),(x-34,p)]])
        spokes.append(spoke)
loft("Six split spokes",spokes,bronze,wheel,2.05)


def bolts(name,count,x,r,d,h,n,mat,phase=0):
    solids=[]
    for i in range(count):
        a = tau*(i+phase)/count
        solids.append([[plate(u,r+d*cos(tau*j/n),d*sin(tau*j/n),a)
                        for j in range(n)] for u in [x,x+h]])
    loft(name,solids,mat,wheel,.42)


bolts("Seats",24,136,214,11,2,24,black)
bolts("Washers",24,138,214,8.4,1.3,24,steel)
bolts("Locks",24,139,214,7.4,5,6,gold)
bolts("Lug wells",6,101.5,59,13,2.5,32,black)
bolts("Lug seats",6,104,59,10,3,16,steel)
bolts("Drive nuts",6,106,59,9.5,10,6,carbon)
bolts("Socket",6,115.5,59,5.7,1,6,black)
bolts("Cap screws",6,110,38,2.4,3,8,steel)
slots = []
for i in range(24):
    a = (i+.5)*tau/24
    slots.append([[plate(x,r,t,a) for r,t in [(201,-5),(201,5),(226,6),(226,-6)]]
                  for x in (136,138)])
loft("Lock ring details",slots,black,wheel,.7)


scene.world = bpy.data.worlds.new("Softbox surround")
scene.world.use_nodes = True
scene.world.node_tree.nodes["Background"].inputs[0].default_value = (.58,.615,.66,1)
scene.world.node_tree.nodes["Background"].inputs[1].default_value = .38
floor = material("Porcelain",(.33,.36,.4),.78)
z = -R*.001
ground = bpy.data.meshes.new("Floor")
backdrop = [(.1,z),(3.4,z)] + [(3.4+1.6*sin(i*pi/40),z+1.6*(1-cos(i*pi/40)))
                               for i in range(1,21)]+[(5,6)]
verts = [(r*cos(tau*j/96),r*sin(tau*j/96),h) for r,h in backdrop for j in range(96)]
faces = [(k+j,k+(j+1)%96,k+96+(j+1)%96,k+96+j)
         for k in range(0,len(verts)-96,96) for j in range(96)]
ground.from_pydata(verts,[],faces+[tuple(range(96))])
ground.polygons.foreach_set("use_smooth",[True]*len(ground.polygons))
ground.materials.append(floor)
studio.objects.link(bpy.data.objects.new("Shadow floor",ground))


def point(obj,loc,target):
    obj.location = loc
    obj.rotation_euler = (Vector(target)-Vector(loc)).to_track_quat("-Z","Y").to_euler()


def softbox(name,loc,watts,width,height,color):
    data = bpy.data.lights.new(name,"AREA")
    data.shape = "RECTANGLE"
    data.size = width
    data.size_y = height
    data.energy = watts
    data.color = color
    obj = bpy.data.objects.new(name,data)
    studio.objects.link(obj)
    point(obj,loc,(0,0,0))


softbox("Key", (1.45,-1.55,2.4),115,1.35,2.4,(1,.965,.91))
softbox("Strip",(-1.6,-.6,1.3),112,.55,2.2,(.82,.9,1))
softbox("Edge",(.25,1.65,1.45),180,1.6,1.4,(1,.96,.91))
softbox("Bounce",(1.6,.6,.35),34,1.1,1.8,(.93,.96,1))
softbox("Front",(0,-2,.1),14,1.4,1.8,(.95,.96,1))


def camera(name,loc,target,scale,lens=None):
    data = bpy.data.cameras.new(name)
    if lens:
        data.lens = lens
    else:
        data.type = "ORTHO"
        data.ortho_scale = scale
    data.clip_start = .01
    obj = bpy.data.objects.new(name,data)
    cameras.objects.link(obj)
    point(obj,loc,target)
    return obj


scene.camera = camera("01  Product",(2.75,-2.46,.026),(0,0,-.006),1.2,110)
camera("02  Crown",(0,-3,.001),(0,0,0),1.16)
camera("03  Profile",(3,0,.001),(0,0,0),1.16)
camera("04  Hook",(.85,-1.23,.49),(.085,-.445,.164),.45,93)
camera("05  Bare",(1.95,-3.15,1.12),(0,0,.005),1.2,112)
camera("06  Rake",(.13,-1.44,.63),(0,-.434,.22),.45,87)
scene.view_settings.exposure = -.30
scene.render.engine = "CYCLES"
scene.cycles.samples = 16
scene.cycles.max_bounces = 5
scene.cycles.use_denoising = True
scene.render.resolution_x = scene.render.resolution_y = 1600
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.render.filepath = "//../../renders/tire40/01_product.png"
scene["reference"] = "Nominal 40x12.50R17. Photo-derived tread, review only."
scene["pairs"] = PAIRS
if bpy.context.window:
    bpy.context.window.scene = scene
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.overlay.show_overlays = False
            space.shading.type = "SOLID"
            space.shading.color_type = "MATERIAL"
            space.shading.light = "STUDIO"
            space.shading.show_cavity = True
            space.region_3d.view_distance = 1.65
            space.region_3d.view_location = (0,0,0)
            space.region_3d.view_rotation = scene.camera.rotation_euler.to_quaternion()
            space.region_3d.view_perspective = "ORTHO"
            space.clip_start = .001
            bpy.data.objects["Shadow floor"].hide_set(True)
if bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath:
    # Batch export uses a dedicated factory session, never the interactive file.
    for old in list(bpy.data.scenes):
        if old != scene:
            bpy.data.scenes.remove(old)
    bpy.ops.wm.save_as_mainfile(filepath=str(DEST), compress=True)
else:
    bpy.data.libraries.write(str(DEST),{scene},compress=True)
