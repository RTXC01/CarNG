"""Studio and registered service views from reopened production meshes."""
import bpy
from mathutils import Vector
from saddle_layout import CENTER, OUT, PAD, ARMS, DEPTH, WIDTH, P, Y


def render(work,product,insert,master,log):
    # The inspection scene is already registered to the vehicle master.
    sc=bpy.context.scene
    parts={}
    for o in sc.objects:
        o.hide_render=True
        if o.name.startswith('stratos_') or o.name in ('Cassette bracket','CV housing','CV register'):
            parts[o]=o.location.copy()
    lights,cam=studio(sc,Vector((OUT,Y,.45)))
    views=dict(fork=((.8,-1,.7),.345,.45),raking=((.8,-1,.7),.345,.45),
               underside=((.6,-.9,-1),.34,.45),side=((1,0,0),.30,.45),
               released=((.5,-1,.32),.425,.394),anchor=((.28,-.45,-1),.38,.447),
               installed=((.62,1,-.38),.48,.503),overlay=((0,1,0),.30,.489),
               nose=((-1,-.58,-.34),.425,.504))
    for title,(direction,width,z) in views.items():
        for o,base in parts.items():
            n=o.name
            o.location=base
            single=n.startswith(('stratos_fork','stratos_ring','stratos_anchor','stratos_shoe'))
            o.hide_render=not single and title not in ('installed','overlay','nose')
            if title=='overlay' and n=='Cassette bracket': o.hide_render=True
            if title=='released':
                if n=='stratos_shoe': o.location.z+=.04
                if n.startswith('stratos_ring'): o.location.z-=.028
                if n.startswith('stratos_anchor'): o.location.z-=.085
        for i,(o,p) in enumerate(lights):
            o.data.energy=p*([.1,2.4,.15,1][i] if title=='raking' else 1)
        cam.location=Vector((OUT,Y,z))+Vector(direction)
        cam.rotation_euler=(-Vector(direction)).to_track_quat('-Z','Y').to_euler()
        cam.data.ortho_scale=width
        sc.render.filepath=str(work/(title+'.png'))
        bpy.ops.render.render(write_still=True)
        print(title,file=log,flush=True)


def studio(sc,center):
    sc.render.engine='CYCLES'
    sc.cycles.samples=12
    sc.cycles.use_denoising=True
    sc.render.resolution_x=1200
    sc.render.resolution_y=900
    sc.render.resolution_percentage=100
    sc.render.image_settings.file_format='PNG'
    sc.render.film_transparent=False
    sc.view_settings.view_transform='AgX'
    sc.view_settings.look='AgX - Medium High Contrast'
    sc.world=bpy.data.worlds.new('Saddle studio')
    sc.world.use_nodes=True
    nt=sc.world.node_tree
    bg=nt.nodes.get('Background')
    mix=nt.nodes.new('ShaderNodeMixRGB')
    mix.inputs[1].default_value=(.32,.42,.55,1)
    mix.inputs[2].default_value=(.024,.033,.053,1)
    nt.links.new(nt.nodes.new('ShaderNodeLightPath').outputs['Is Camera Ray'],mix.inputs[0])
    nt.links.new(mix.outputs[0],bg.inputs[0])
    def add(d,offset):
        o=bpy.data.objects.new(d.name,d)
        sc.collection.objects.link(o)
        o.location=center+Vector(offset)
        o.rotation_euler=(-Vector(offset)).to_track_quat('-Z','Y').to_euler()
        return o
    lights=[]
    for loc,p,u,v,c in [((.23,-.35,.39),6,.55,.13,(1,.86,.75)),
                          ((-.34,.26,.18),6,.4,.07,(.78,.9,1)),
                          ((-.12,-.22,-.33),4,.5,.21,(.89,.94,1)),
                          ((.34,.31,-.1),3,.25,.06,(1,.62,.34))]:
        d=bpy.data.lights.new('Strip','AREA')
        d.shape='RECTANGLE'
        d.size,d.size_y=u,v
        d.color=c
        lights.append((add(d,loc),p))
    sc.camera=cam=add(bpy.data.cameras.new('Fit'),(0,-1,0))
    cam.data.type='ORTHO'
    return lights,cam
