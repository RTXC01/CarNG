group('80   /   Studio')
ground=mat('Stage',(.26,.281,.312),0,.76)
floor=box('Cyclorama',(0,1,-.052),(200,200,.1),ground,0)
floor.hide_set(True)
world=bpy.data.worlds.new('Studio fill')
world.use_nodes=True
world.node_tree.nodes.get('Background').inputs[0].default_value=(.51,.573,.68,1)
world.node_tree.nodes.get('Background').inputs[1].default_value=.49
sc.world=world
target=Vector((0,mid,1))
def aim(ob,p,t=target):
    ob.location=p
    ob.rotation_euler=(Vector(t)-Vector(p)).to_track_quat('-Z','Y').to_euler()
for name,loc,power,w,h,color in [
 ('Silk',(3.8,-2.4,6.6),595,5,3.8,(1,.91,.8)),
 ('Strip',(-3,4,5),785,5.5,1.1,(.83,.9,1)),
 ('Nose',(-3,-4.5,3.3),400,4,3.3,(1,1,1)),
 ('Rim',(2,6.8,4.2),580,4,2,(1,.89,.76))]:
    d=bpy.data.lights.new(name,'AREA')
    d.energy=power
    d.shape='RECTANGLE'
    d.size=w
    d.size_y=h
    d.color=color
    o=put(name,d)
    aim(o,loc)
    o.hide_set(True)
# Soft interior bounce opens the dark seat silhouettes behind tinted glass.
d=bpy.data.lights.new('Dash bounce','AREA')
d.energy=16
d.size=.69
o=put('Dash bounce',d)
aim(o,(0,1.08,1.52),(0,1.76,1.31))
o.hide_set(True)
group('81   /   Matched cameras')
cameras={}
view=V['view']
for name,offset in dict(front=(0,-12,0),rear=(0,12,0),side=(12,0,0),top=(0,0,12),hero=(8.58,-7.91,3.58),chase=(6.25,7.77,3.62)).items():
    d=bpy.data.cameras.new(name)
    cam=put(name,d)
    cameras[name]=cam
    t=Vector((0,mid,view['center_z']))
    aim(cam,t+Vector(offset),t)
    if name=='top': cam.rotation_euler=(0,0,pi/2)
    if name in view:
        w,h=view[name]
        d.type='ORTHO'
        d.ortho_scale=w/view['ppm']
        bg=d.background_images.new()
        bg.image=bpy.data.images.load(str(root/'references/calibrated'/f'{name}.png'))
        bg.image.pack()
        bg.alpha=.4
        bg.display_depth='FRONT'
        d.show_background_images=False
        d.passepartout_alpha=1
    else:
        w,h=1200,800
        d.lens=65 if name=='hero' else 55
    cam['width']=w
    cam['height']=h
    cam.hide_set(True)
    cam['description']='Set output to width by height before aligning a reference plate'
sc.camera=cameras['hero']
sc.render.engine='CYCLES'
sc.cycles.samples=12
sc.cycles.max_bounces=4
sc.cycles.use_denoising=True
sc.render.resolution_percentage=100
sc.render.resolution_x=1200
sc.render.resolution_y=800
sc.render.image_settings.file_format='PNG'
sc.view_settings.view_transform='AgX'
sc.view_settings.look='AgX - Medium High Contrast'
sc.render.filepath='//../../renders/progress/hero.png'
for area in bpy.context.screen.areas if bpy.context.screen else []:
    if area.type=='VIEW_3D':
        space=area.spaces.active
        space.overlay.show_overlays=False
        space.shading.color_type='MATERIAL'
        space.shading.show_cavity=True
        space.region_3d.view_distance=7.6
        space.region_3d.view_location=target
        space.region_3d.view_rotation=sc.camera.rotation_euler.to_quaternion()
bpy.context.view_layer.update()
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(root/'builds/STRATOS_MASTER.blend'),compress=True)
