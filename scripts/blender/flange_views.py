"""Production rail details and installed projections in the saddle studio."""
import bpy
from mathutils import Vector
from flange_layout import X,Y,Z,HALF,HEIGHT
from saddle_views import studio


def render(work,log):
    sc=bpy.context.scene
    parts={}
    for o in sc.objects:
        o.hide_render=True
        if o.name.startswith('stratos_'): parts[o]=o.location.copy()
    top=Z+HALF+HEIGHT/2
    bottom=Z-HALF-HEIGHT/2
    lights,cam=studio(sc,Vector((X,Y,top)))
    sc.world.name='Flange studio'
    views=dict(detail=((.52,-1,.59),.19,top),raking=((.52,-1,.59),.19,top),
               nuts=((-1,1.4,.53),.20,top),end=((1,0,0),.087,top),
               exploded=((.47,-1,1.35),.232,top),lower=((-1,1.6,-1.2),.255,bottom),
               assembly=((-1,-2,.85),.823,Z),elevation=((0,-1,0),.72,Z))
    for title,(direction,width,z) in views.items():
        for o,base in parts.items():
            n=o.name
            o.location=base
            single='_upper_' in n
            o.hide_render=not single if title in ('end','exploded') else False
            if title=='exploded':
                if 'fore' in n: o.location.y-=.014
                if 'aft' in n: o.location.y+=.014
                if 'clamp' in n: o.location.y-=.057
                if 'lock' in n: o.location.y+=.037
        for i,(o,p) in enumerate(lights):
            o.location.z+=z-top
            o.data.energy=p*([.08,2.4,.12,1][i] if title=='raking' else 1)
        cam.location=Vector((X,Y,z))+Vector(direction)
        cam.rotation_euler=(-Vector(direction)).to_track_quat('-Z','Y').to_euler()
        cam.data.ortho_scale=width
        sc.render.filepath=str(work/(title+'.png'))
        bpy.ops.render.render(write_still=True)
        for o,p in lights: o.location.z-=z-top
        print(title,file=log,flush=True)
