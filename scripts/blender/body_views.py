"""Blender MCP diagnostics. Use an isolated STRATOS_EXTERIOR.blend session, never save it."""
from pathlib import Path
import json
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

root = Path(__file__).resolve().parents[2]
dest = root/'renders/body'
dest.mkdir(exist_ok=True)
parts = json.loads((root/'mod/vehicles/stratos/stratos_body.jbeam').read_text())
dy = -json.loads((root/'engineering/exterior/exterior_spec.json').read_text())['coordinate_systems']['beamng_export_offset_m'][1]
sc = bpy.context.scene
assert Path(bpy.data.filepath).name == 'STRATOS_EXTERIOR.blend'
camera = bpy.data.objects.new('Body diagnostic',bpy.data.cameras.new('Diagnostic'))
sc.collection.objects.link(camera)
sc.camera = camera
sc.render.engine = 'CYCLES'
sc.cycles.samples = 3
sc.cycles.max_bounces = 3
sc.cycles.use_denoising = True
sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = 960,600,100
sc.render.image_settings.file_format = 'PNG'
sc.world = bpy.data.worlds.new('Slate')
sc.world.color = (.10,.13,.17)
aim = Vector((0,dy,1.22))
lights = []
for pos,energy in [((4,-3,6),900),((-3,5,4),1250)]:
    light = bpy.data.lights.new('Softbox','AREA')
    light.energy, light.size = energy, 5
    ob = bpy.data.objects.new('Softbox',light)
    sc.collection.objects.link(ob)
    ob.location = pos
    ob.rotation_euler = (aim-ob.location).to_track_quat('-Z','Y').to_euler()
    lights.append(ob)

# Distance to outer skin triangles from active contacts only, in engineering axes.
meshes = [o for o in sc.objects if o.type=='MESH']
trees = {o.name:BVHTree.FromObject(o,bpy.context.evaluated_depsgraph_get()) for o in meshes}
report = {}
for key,p in parts.items():
    if not key.startswith('stratos_bp_'):
        continue
    pts = {r[0]:Vector((r[1],r[2]+dy,r[3])) for r in p['nodes'][1:] if isinstance(r,list)}
    names = [r[0].replace('stratos_bp_','stratos_') for r in p['flexbodies'][1:]]
    if key.endswith('barR'):
        names.append('stratos_bumper_R')
    if 'door' in key:
        names.append('stratos_mirror_'+key[-1])
    dist = {}
    mat = bpy.data.materials.new(key)
    mat.diffuse_color = (.06,.78,1,1) if ('cab' in key or 'door' in key) else (.99,.68,.05,1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get('Principled BSDF')
    shader.inputs['Base Color'].default_value = mat.diffuse_color
    shader.inputs['Emission Color'].default_value = mat.diffuse_color
    shader.inputs['Emission Strength'].default_value = .45
    curve = bpy.data.curves.new(key,'CURVE')
    curve.dimensions,curve.bevel_depth,curve.bevel_resolution = '3D',.007,2
    curve.materials.append(mat)
    wire = bpy.data.objects.new(key,curve)
    sc.collection.objects.link(wire)
    skin_nodes = {n for tri in p['triangles'][2:-1] for n in tri}
    for r in p['nodes'][1:]:
        if not isinstance(r,list) or (len(r)>4 and not r[4].get('collision',True)):
            continue
        if r[0] not in skin_nodes and not (key.startswith('stratos_bp_door') and r[0].endswith('_15')):
            continue
        pos = pts[r[0]]
        dist[r[0]] = round(1000*min(trees[n].find_nearest(pos)[3] for n in names if n in trees),2)
    report[key] = dist
    for tri in p['triangles'][2:-1]:
        spline = curve.splines.new('POLY')
        spline.points.add(2)
        spline.use_cyclic_u = True
        for v,name in zip(spline.points,tri):
            v.co = (*pts[name],1)
(root/'tests/validation/body_fit.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8',newline='\r\n')

def render(name,offset,width):
    camera.location = aim + Vector(offset)
    camera.rotation_euler = (aim-camera.location).to_track_quat('-Z','Y').to_euler()
    camera.data.type = 'ORTHO'
    camera.data.ortho_scale = width
    sc.render.filepath = str(dest/(name+'.png'))
    bpy.ops.render.render(write_still=True)

for ob in meshes:
    ob.visible_camera = False
    ob.visible_shadow = False
for view,offset,width in [('front',(0,-8,0),3.7),('rear',(0,8,0),3.7),('plan',(0,0,9),9),
                          ('side',(9,0,0),5.65),('nose',(5,-7,3),5.75),('tail',(-5,7,3),5.75)]:
    render(view,offset,width)
for ob in meshes:
    ob.visible_camera = True
    ob.visible_shadow = True
lights[0].location = (5,1,1.8)
lights[0].rotation_euler = (aim-lights[0].location).to_track_quat('-Z','Y').to_euler()
lights[0].data.shape = 'RECTANGLE'
lights[0].data.size_y = .25
render('raking_overlay',(6,-7,3.8),5.75)
report = {k:max(v.values()) for k,v in report.items()}
