"""Render the reopened production insert, in assembly order and exploded."""
import bpy, json, traceback, sys
from pathlib import Path
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view
sys.path.insert(0,str(Path(__file__).parent))
from transfer_insert import work, product, H, sha

diagnostic='--reflections' in sys.argv

def render():
    report=json.loads((work/'build.json').read_text())
    assert sha(product)==report['product'] and bpy.app.background
    bpy.ops.wm.open_mainfile(filepath=str(product),load_ui=False)
    sc=bpy.context.scene
    sc.render.engine='CYCLES'
    sc.cycles.samples=16
    sc.cycles.use_denoising=True
    sc.render.resolution_x=1440
    sc.render.resolution_y=810
    sc.render.resolution_percentage=100
    sc.render.image_settings.file_format='PNG'
    sc.view_settings.view_transform='AgX'
    sc.view_settings.look='AgX - Medium High Contrast'
    sc.world=bpy.data.worlds.new('Studio')
    sc.world.use_nodes=True
    bg=sc.world.node_tree.nodes.get('Background')
    bg.inputs[0].default_value=(.42,.51,.63,1)
    bg.inputs[1].default_value=.55
    nodes=sc.world.node_tree.nodes
    links=sc.world.node_tree.links
    mix=nodes.new('ShaderNodeMixRGB')
    mix.inputs[1].default_value=(.42,.51,.63,1)
    mix.inputs[2].default_value=(.028,.037,.052,1)
    links.new(nodes.new('ShaderNodeLightPath').outputs['Is Camera Ray'],mix.inputs[0])
    links.new(mix.outputs[0],bg.inputs[0])
    center=Vector(H['transfer']['center'])
    parts={o:o.location.copy() for o in sc.objects}
    def add(data,offset):
        o=bpy.data.objects.new(data.name,data)
        sc.collection.objects.link(o)
        o.location=center+Vector(offset)
        o.rotation_euler=(-Vector(offset)).to_track_quat('-Z','Y').to_euler()
        return o
    lights=[]
    for loc,power,u,v,color in [
        ((-.29,-.48,.65),11,.85,.23,(1,.85,.7)),
        ((.54,.38,.43),16,.74,.18,(.78,.9,1)),
        ((-.51,.14,-.27),6,.55,.09,(1,.58,.29)),
        ((.32,-.55,-.19),5,.42,.3,(.72,.87,1))]:
        d=bpy.data.lights.new('Softbox','AREA')
        d.shape='RECTANGLE'
        d.size,d.size_y=u,v
        d.energy=power
        d.color=color
        lights.append(add(d,loc))
    sc.camera=cam=add(bpy.data.cameras.new('Inspection'),(0,-2,0))
    cam.data.type='ORTHO'
    views=dict(lands=(.22,-1,.49),hero=(.39,-1,.49),face=(0,-1,0),aft=(0,1,0),top=(0,-.001,1),
               closed=(.43,-1,.49),joint=(1,-.66,.47),unfastened=(.64,-1,.52),train=(-.38,-1,.42),exploded=(.34,-1,.72),case=(.46,1,.48),
               open_case=(.36,-1,.65),raking=(.39,-1,.49),
               case_raking=(.46,1,.48),closed_raking=(.43,-1,.49),open_raking=(.36,-1,.65),inside=(.23,-1,.44),
               idler=(.77,-1,.44),thrust=(.96,-.66,.35),carrier=(.93,-.62,.35))
    for title,direction in views.items():
        if diagnostic and title!='closed_raking': continue
        if '--withdrawal' in sys.argv and title!='unfastened': continue
        for o,base in parts.items():
            o.location=base
            role=o['role']
            tie='tie' in o
            if title=='lands':
                o.hide_render=role not in ('bond','shell_aft','post_aft','carrier_aft')
                if role=='bond': o.location.y-=.056
                continue
            if role=='bond':
                o.hide_render=title not in ('closed','closed_raking','case','case_raking','unfastened')
                continue
            if title=='joint':
                o.hide_render=not tie or o.get('tie')!=1
                if tie: o.location.y+=dict(screw=-.109,post_fore=-.015,post_aft=.012)[role]
                continue
            if title=='unfastened':
                o.hide_render=False
                if role.endswith('_fore'): o.location.y-=.090
                if role=='screw': o.location.y-=.193
                continue
            if tie:
                o.hide_render=title not in ('face','closed','closed_raking','case','case_raking','open_case','open_raking','inside')
                if title in ('open_case','open_raking','inside'): o.hide_render=role!='post_aft'
                continue
            if role.startswith('shell'):
                o.hide_render=not (title in ('case','case_raking','closed','closed_raking') or
                                   title in ('open_case','open_raking','inside') and role=='shell_aft')
                continue
            o.hide_render=title=='inside' or (title=='train' and role!='rotor')
            if title=='carrier':
                o.hide_render=o['station']!=1 or role not in ('carrier_aft','bearing_aft','seal_aft')
                if role=='bearing_aft': o.location.y-=.078
                if role=='seal_aft': o.location.y+=.046
            if title=='exploded' and role!='rotor':
                o.location.y+=(-1 if role.endswith('fore') else 1)*dict(
                    bearing=.067,carrier=.135,seal=.189,thrust=.241)[role.split('_')[0]]
            if title in ('idler','thrust'):
                o.hide_render=o['station']!=1 or (title=='idler' and role!='rotor' and
                                                 not role.startswith('thrust'))
                if role!='rotor':
                    offset=dict(bearing=.057,carrier=.116,seal=.172,thrust=.235)[role.split('_')[0]]
                    o.location.y+=(-1 if role.endswith('fore') else 1)*(.068 if title=='idler' else offset)
        if title=='raking' or diagnostic:
            lights[0].data.energy=.35
            lights[1].data.energy=30
            lights[3].data.size_y=.035
        d=Vector(direction).normalized()
        cam.location=center+2*d
        cam.rotation_euler=(-d).to_track_quat('-Z','Y').to_euler()
        bpy.context.view_layer.update()
        local=cam.matrix_world.inverted()
        coords=[local @ (o.matrix_world @ ve.co) for o in parts if not o.hide_render for ve in o.data.vertices]
        x,y,_=zip(*coords)
        delta=Vector(((min(x)+max(x))/2,(min(y)+max(y))/2,0))
        cam.location+=cam.matrix_world.to_3x3()@delta
        cam.data.ortho_scale=1.12*max(max(x)-min(x),(max(y)-min(y))*16/9)
        bpy.context.view_layer.update()
        if title=='face':
            (work/'projection.json').write_text(json.dumps(dict(
                x=cam.location.x,z=cam.location.z,width=cam.data.ortho_scale)))
        if diagnostic:
            # Keep camera, exposure and shaft silhouette fixed. Change just
            # glossy-ray visibility of the output rotor within each pair.
            sc.render.resolution_percentage=60
            shaft=bpy.data.objects['stratos_output_rotor']
            strip=lights[3]
            for index,height in enumerate((-.32,-.19,-.06)):
                offset=Vector((.32,-.55,height))
                strip.location=center+offset
                strip.rotation_euler=(-offset).to_track_quat('-Z','Y').to_euler()
                for glossy in (True,False):
                    shaft.visible_glossy=glossy
                    name=f'strip_{index}_{int(glossy)}'
                    sc.render.filepath=str(work/(name+'.png'))
                    bpy.ops.render.render(write_still=True)
                    print(name,flush=True,file=log)
            continue
        sc.render.filepath=str(work/(title+'.png'))
        bpy.ops.render.render(write_still=True)
        print(title,flush=True,file=log)
    print('OK',file=log)

with (work/('reflections.log' if diagnostic else 'withdrawal.log' if '--withdrawal' in sys.argv else 'render.log')).open('w') as log:
    try:render()
    except Exception:
        traceback.print_exc(file=log)
        raise
