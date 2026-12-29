"""Build the additive Stratos Baja 40 option from the editable review file.
Use Blender -b --factory-startup -P scripts/blender/tire40_game.py.
"""
import json
import math
import sys
from pathlib import Path
import bpy
import bmesh
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).parent))
import mechanical as mech
import exterior

root = mech.ROOT
mod = mech.MOD_DIR
study = mech.VSPEC["tire_study_40"]
R = study["diameter"]/2
W = study["section"]
sp = mech.HP["spare"]
ys = mech.WB + sp["dy"]
zs = sp["z"] + R - mech.TIRE_R  # keep the original cradle contact height
output = root / "blender/production/STRATOS_TIRE40.blend"
assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
if output.exists() and "--rebuild-tire40" not in sys.argv:
    raise FileExistsError("Use --rebuild-tire40 to regenerate the derived production file")
bpy.ops.wm.read_factory_settings(use_empty=True)
col = bpy.context.scene.collection


def save(path, data):
    path.write_text(json.dumps(data,indent=2)+"\n",encoding="utf-8")


def load(name):
    return json.loads((mod/name).read_text(encoding="utf-8"))


def config():
    pc = load("electronics_baja.pc")
    mechanical = load("stratos_mechanical.jbeam")
    options = {}
    for axle,title in (("F","Front"),("R","Rear")):
        slot = "stratos_tire_"+axle
        part = mechanical[pc["parts"][slot]]
        part["information"]["name"] = title+" 40x12.50R17 Desert Race Tires"
        for row in part["flexbodies"][1:]:
            row[0] = row[0].replace("mech_tire","race40")
        cfg = next(row for row in part["pressureWheels"] if "tireWidth" in row)
        cfg.update(radius=R,tireWidth=W)
        key = slot+"_40x125_17"
        options[key] = part
        pc["parts"][slot] = key
    body = load("stratos_body.jbeam")["stratos_body"]
    body["information"]["name"] = "Prerunner body with twin 40-inch spares"
    for row in body["flexbodies"]:
        if row[0]=="stratos_mech_spares":
            row[0]="stratos_race40_spares"
        if row[0]=="stratos_spare_restraints":
            row[0]="stratos_race40_straps"
    for row in body["nodes"]:
        if isinstance(row,list) and row[0] in ("bal_spare_l","bal_spare_r"):
            row[3]=round(zs,5)
    options["stratos_body_40"] = body
    pc["parts"]["stratos_ballast"]="stratos_body_40"
    save(mod/"stratos_race40.jbeam",options)
    save(mod/"baja_40.pc",pc)
    info = load("info_electronics_baja.json")
    info.update(Configuration="Baja 40 - Desert Race",Description="40x12.50R17 race tires, 17-inch orange beadlocks and paired vertical spares. Rear-mid V8 with selectable 4WD.")
    save(mod/"info_baja_40.json",info)
    materials = {}
    for suffix,color,rough in [("wall",.244,.71),("tread",.269,.65),("mark",.17,.77)]:
        name = "stratos_race40_"+suffix
        mat = load("pbr.materials.json")["stratos_rubber_seal.skin.factory"]
        mat["name"]=mat["mapTo"]=name
        stage=mat["Stages"][0]
        stage.update(baseColorFactor=[color,color,color+.005,1],roughnessFactor=rough,
                     metallicFactor=0,detailScale=[10,10],detailNormalMapStrength=.22)
        stage.pop("detailMap",None)
        stage.pop("roughnessDetailMap",None)
        materials[name]=mat
    save(mod/"race40.materials.json",materials)
    return list(materials)


names = config()+["stratos_mech_anodized_black","stratos_mech_anodized_orange",
                  "stratos_mech_fastener_zinc","stratos_mech_chrome",
                  "stratos_carbon_composite","stratos_trim_gunmetal","stratos_armor_titanium"]
mats = [bpy.data.materials.new(name) for name in names]
idx = {m.name:i for i,m in enumerate(mats)}
for m,c in zip(mats,[.035,.047,.018,.02,.4,.42,.3,.04,.16,.29]):
    m.diffuse_color=(c,c,c,1)
mats[4].diffuse_color=(.88,.18,.016,1)
with bpy.data.libraries.load(str(root/"blender/master/STRATOS_40_REVIEW.blend")) as (src,dst):
    dst.collections = [n for n in src.collections if n.startswith("01 ")]
source=dst.collections[0]
template=bmesh.new()
for ob in source.objects:
    if ob.type!="MESH" or ob.name.startswith(("Mold line","Outer mold","Mold ticks")):
        continue
    mesh=ob.data
    if ob.name.startswith("Casing"):
        # Resample the surface of revolution, retaining the exact section.
        stride=len(mesh.vertices)//256
        ids=list(range(0,24,2))+[25,27,29,31,32,33,34,36,38,40,42,stride//2]
        ids=sorted(set(ids+[stride-i for i in ids if i]))
        rows=[[template.verts.new(mesh.vertices[i*stride+j].co) for j in ids] for i in range(0,256,4)]
        for a,b in zip(rows,rows[1:]+rows[:1]):
            for k in range(len(ids)):
                template.faces.new((a[k-1],a[k],b[k],b[k-1]))
    else:
        verts=[template.verts.new(ob.matrix_world @ v.co) for v in mesh.vertices]
        for poly in mesh.polygons:
            face=template.faces.new([verts[j] for j in poly.vertices])
            face.material_index=0 if ob.name.startswith("Recessed") else 1

# Small size lettering survives on the outboard side without high-res text bevels.
for ob in source.objects:
    if ob.type!="FONT" or ob.data.size<.014:
        continue
    col.objects.link(ob)
    ob.data.bevel_depth=0
    ob.data.resolution_u=2
bpy.context.view_layer.update()
for ob in source.objects:
    if ob.type=="FONT" and ob.data.size>=.014:
        data=ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
        verts=[template.verts.new(ob.matrix_world@v.co) for v in data.vertices]
        for poly in data.polygons:
            template.faces.new([verts[i] for i in poly.vertices]).material_index=2
        col.objects.unlink(ob)

bmesh.ops.remove_doubles(template,verts=list(template.verts),dist=.000002)
bmesh.ops.recalc_face_normals(template,faces=list(template.faces))
template.verts.index_update()


def rubber(bm,center,s):
    rot=Matrix.Rotation(math.pi if s<0 else 0,3,"Z")
    verts=[bm.verts.new(center+rot@v.co) for v in template.verts]
    for f in template.faces:
        bm.faces.new([verts[v.index] for v in f.verts]).material_index=f.material_index


objects=[]
stats={}
def finish(name,bm,origin):
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    for f in bm.faces:
        f.smooth=True
    for e in bm.edges:
        e.smooth=e.is_manifold and e.calc_face_angle(0)<math.radians(33)
    bad=sum(not e.is_manifold for e in bm.edges)
    # Planar projections with a shared texel scale for tileable rubber grain.
    uv=bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        axis=max(range(3),key=lambda j:abs(f.normal[j]))
        for loop in f.loops:
            d=loop.vert.co-origin
            loop[uv].uv=(.5+.75*d[(axis+1)%3],.5+.75*d[(axis+2)%3])
    obj=mech.finalize_bmesh_obj(name,bm,mats,col)
    obj.data.calc_loop_triangles()
    stats[name]=dict(vertices=len(obj.data.vertices),tris=len(obj.data.loop_triangles),non_manifold=bad)
    objects.append(obj)
    return obj


for axle,y in (("F",0),("R",mech.WB)):
    for side,s in (("L",1),("R",-1)):
        center=Vector((s*mech.WHEEL_X,y,mech.WHEEL_Z))
        bm=bmesh.new()
        rubber(bm,center,s)
        finish("stratos_race40_"+axle+side,bm,center)

spares=bmesh.new()
straps=bmesh.new()
for s in (1,-1):
    center=Vector((s*sp["x"],ys,zs))
    rubber(spares,center,s)
    mech._build_wheel_detail(spares,center,s,mech.HUB_R,mech.HUB_W,idx)
    # Keep both clevises fixed, re-wrap the web around the raised spare.
    rear=(exterior.TAIL_Y-.041,1.037)
    front=(3.124,1.507)
    def tangent(anchor,sign):
        du,dv=anchor[0]-ys,anchor[1]-zs
        return math.atan2(dv,du)+sign*math.acos((R+.004)/math.hypot(du,dv))
    arc=exterior.arc(tangent(rear,1),tangent(front,-1),36)
    path=[rear]+[(ys+(R+.004)*math.cos(t),zs+(R+.004)*math.sin(t)) for t in arc]+[front]
    rows=[]
    for i,(y,z) in enumerate(path):
        delta=Vector(path[min(i+1,len(path)-1)])-Vector(path[max(0,i-1)])
        ny,nz=delta.normalized()
        rows.append([Vector((center.x+x,y+h*nz,z-h*ny)) for x,h in
                     [(-.034,0),(.034,0),(.034,.008),(-.034,.008)]])
    exterior.add_loft_bm(straps,rows,idx["stratos_carbon_composite"])
    for y,z in [rear,front]:
        mech.add_cylinder_bm(straps,Vector((center.x-.046,y,z)),Vector((center.x+.046,y,z)),.036,mat_idx=8)
    mech.add_box_bm(straps,Vector((center.x,ys,zs+R+.014)),(.091,.091,.022),9)
    mech.add_box_bm(straps,Vector((center.x,ys,zs-R-.028)),(.260,.349,.054),7)
    mech.add_cylinder_bm(straps,Vector((center.x,ys-.176,.658)),Vector((center.x,ys+.176,.658)),.028,mat_idx=9)

template.free()
finish("stratos_race40_spares",spares,Vector((0,ys,zs)))
finish("stratos_race40_straps",straps,Vector((0,ys,zs)))
bpy.context.view_layer.update()
print(stats,flush=True)
dae=mech.export_collada_141(objects,mats,mod/"stratos_race40.dae",mech.Y_EXPORT_OFFSET)
dae.pop("animated_prop_nodes")
bpy.ops.wm.save_as_mainfile(filepath=str(output),compress=True)
save(root/"tests/validation/tire40_mesh.json",dict(meshes=stats,export=dae))

