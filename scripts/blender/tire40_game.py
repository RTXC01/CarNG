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
study = json.loads((root / "engineering/chassis/tire40.json").read_text())
assert study["bead"] == mech.VSPEC["wheel"]["bead"] == 2*mech.HUB_R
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
        wheel_slot = "stratos_wheel_"+axle
        wheel = mechanical[pc["parts"][wheel_slot]]
        wheel["information"]["name"] = title+" 17x9 Bronze Split-Spoke Beadlocks"
        wheel["slots2"][1][3:] = [key,title+" race tires"]
        for row in wheel["flexbodies"][1:]:
            row[0] = row[0].replace("mech_wheel","race40_rim")
        wheel_key = wheel_slot+"_17x9_bronze"
        options[wheel_key] = wheel
        pc["parts"][wheel_slot] = wheel_key
    body = load("stratos_body.jbeam")["stratos_body"]
    body["information"]["name"] = "Prerunner body with twin 40-inch bronze beadlock spares"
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
    info.update(Configuration="Baja 40 - Desert Race",Description="40x12.50R17 race tires, 17-inch bronze split-spoke beadlocks and paired vertical spares. Rear-mid V8 with selectable 4WD.")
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
    for suffix,rgb,metal,rough in [
        ("bronze",[.66,.541,.372],.86,.34),
        ("graphite",[.21,.22,.24],.68,.34),
        ("recess",[.09,.105,.126],.58,.4),
        ("zinc",[.825,.69,.426],.78,.29),
        ("machined",[.566,.575,.584],.88,.27),
    ]:
        name = "stratos_race40_"+suffix
        stage = dict(baseColorFactor=rgb+[1],metallicFactor=metal,roughnessFactor=rough)
        materials[name]={"name":name,"mapTo":name,"class":"Material","version":1.5,
                         "dynamicCubemap":True,"materialTag0":"beamng","materialTag1":"vehicle",
                         "Stages":[stage,{},{},{}],"translucentBlendOp":"None"}
    save(mod/"race40.materials.json",materials)
    return list(materials)


names = config()+["stratos_carbon_composite","stratos_trim_gunmetal","stratos_armor_titanium"]
mats = [bpy.data.materials.new(name) for name in names]
idx = {m.name:i for i,m in enumerate(mats)}
for m,c in zip(mats,[.035,.047,.018,.315,.04,.01,.65,.29,.04,.16,.29]):
    m.diffuse_color=(c,c,c,1)
with bpy.data.libraries.load(str(root/"blender/master/STRATOS_40_REVIEW.blend")) as (src,dst):
    dst.collections = sorted(n for n in src.collections if n.startswith(("01 ","02 ")))
source,display=dst.collections

# Keep the preview's spoke cutouts, lock ring, fasteners and offset.
# Reduce circumferential tessellation on the turned components only.
rim=bmesh.new()
finish_map={"Champagne bronze":"bronze","Graphite anodized":"graphite",
            "Recess":"recess","Zinc":"zinc","Machined":"machined"}
for ob in display.objects:
    surf=ob.data.materials[0]
    mi=idx["stratos_race40_"+finish_map[surf.name]]
    mats[mi].diffuse_color=surf.diffuse_color
    if ob.name in ("Barrel","Dish","Lock ring","Lock ring edge","Center bore","Dust cap"):
        stride=len(ob.data.vertices)//160
        step=2 if ob.name in ("Barrel","Lock ring","Lock ring edge") else 4
        rings=[[rim.verts.new(ob.matrix_world@ob.data.vertices[i*stride+j].co)
                for j in range(stride)] for i in range(0,160,step)]
        for a,b in zip(rings,rings[1:]+rings[:1]):
            for k in range(stride):
                rim.faces.new((a[k-1],a[k],b[k],b[k-1])).material_index=mi
    else:
        mesh=ob.data
        if ob.name=="Six split spokes":
            col.objects.link(ob)
            ob.modifiers["Mold radius"].segments=1
            bpy.context.view_layer.update()
            mesh=ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
        verts=[rim.verts.new(ob.matrix_world@v.co) for v in mesh.vertices]
        for poly in mesh.polygons:
            rim.faces.new([verts[j] for j in poly.vertices]).material_index=mi
        if ob.name=="Six split spokes":
            col.objects.unlink(ob)
rim.verts.index_update()


def beadlock(bm,center,s,axle=None):
    rot=Matrix.Rotation(math.pi if s<0 else 0,3,"Z")
    verts=[bm.verts.new(center+rot@v.co) for v in rim.verts]
    for f in rim.faces:
        bm.faces.new([verts[v.index] for v in f.verts]).material_index=f.material_index
    if axle:
        brakes=mech.SPEC["subsystems"]["brakes"]
        thickness=brakes[("front" if axle=="F" else "rear")+"_rotor_thickness_m"]
        hat=brakes["rotor_x_m"]+thickness/2+.022
        mech.add_hollow_tube_bm(bm,Vector((s*hat,center.y,center.z)),
                                center+Vector((s*.028,0,0)),.065,.041,segs=32,
                                mat_idx=idx["stratos_race40_graphite"])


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
        bm=bmesh.new()
        beadlock(bm,center,s,axle)
        finish("stratos_race40_rim_"+axle+side,bm,center)

spares=bmesh.new()
straps=bmesh.new()
for s in (1,-1):
    center=Vector((s*sp["x"],ys,zs))
    rubber(spares,center,s)
    beadlock(spares,center,s)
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
        mech.add_cylinder_bm(straps,Vector((center.x-.046,y,z)),Vector((center.x+.046,y,z)),.032,mat_idx=idx["stratos_trim_gunmetal"])
    mech.add_box_bm(straps,Vector((center.x,ys,zs+R+.014)),(.091,.091,.022),idx["stratos_armor_titanium"])
    mech.add_box_bm(straps,Vector((center.x,ys,zs-R-.028)),(.260,.349,.054),idx["stratos_carbon_composite"])
    mech.add_cylinder_bm(straps,Vector((center.x,ys-.176,.658)),Vector((center.x,ys+.176,.658)),.028,mat_idx=idx["stratos_armor_titanium"])

template.free()
rim.free()
finish("stratos_race40_spares",spares,Vector((0,ys,zs)))
finish("stratos_race40_straps",straps,Vector((0,ys,zs)))
bpy.context.view_layer.update()
# Static caliper fit and strap clearance in the same Stratos coordinates.
with bpy.data.libraries.load(str(root/"blender/production/STRATOS_MECHANICAL.blend")) as (src,dst):
    dst.objects=[n for n in src.objects if n.startswith("stratos_mech_caliper_")]


def tree(obj):
    return BVHTree.FromPolygons([obj.matrix_world@v.co for v in obj.data.vertices],
                                [p.vertices[:] for p in obj.data.polygons])


def gap(a,b):
    bv=tree(a)
    return dict(crossings=len(bv.overlap(tree(b))),
                sampled_gap_mm=round(1000*min(bv.find_nearest(b.matrix_world@v.co)[3]
                                     for v in b.data.vertices),3))


checks={cal.name:gap(bpy.data.objects["stratos_race40_rim_"+cal.name[-2:]],cal)
        for cal in dst.objects}
checks["straps"]=gap(objects[-2],objects[-1])
if checks["straps"]["crossings"]:
    print([tuple(round(c,4) for c in objects[-1].data.polygons[j].center)
           for i,j in tree(objects[-2]).overlap(tree(objects[-1]))],flush=True)
print(stats,checks,flush=True)
assert len(checks)==5 and all(not row["crossings"] for row in checks.values())
assert all(not row["non_manifold"] for row in stats.values())
dae=mech.export_collada_141(objects,mats,mod/"stratos_race40.dae",mech.Y_EXPORT_OFFSET)
dae.pop("animated_prop_nodes")
bpy.ops.wm.save_as_mainfile(filepath=str(output),compress=True)
save(root/"tests/validation/tire40_mesh.json",dict(meshes=stats,export=dae,static_checks=checks))
