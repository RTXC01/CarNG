"""Expose part origins, design inputs and optional drive pitch solids in the master."""
import hashlib
sc['spec_sha256']=hashlib.sha256((root/'engineering/vehicle_spec.json').read_bytes()).hexdigest()
sc['layout_sha256']=hashlib.sha256((root/'engineering'/V['layout']).read_bytes()).hexdigest()
sc['axes']='X left / Y aft / Z up • ground below front axle'
for key in ['vehicle_spec.json',V['layout']]:
    data=bpy.data.texts.new(key)
    data.write((root/'engineering'/key).read_text())
group('91   /   Drive section • pitch model').hide_render=True
sys.path.insert(0,str(root/'scripts/automation'))
from section import stage
for key,m in [('primary',copper),('transfer',case)]:
    pitch,radii,_,_,_=stage(key)
    center=H[key]['center'][1]
    drive=H['drive_section'][key]
    width=drive['face']
    for i,((x,z),radius) in enumerate(zip(pitch,radii)):
        disc=rod(key+' pitch '+str(i+1),(x,center-width/2,z),(x,center+width/2,z),radius,m,48,.002)
        disc['teeth']=drive['teeth'][i]
        disc['purpose']='Pitch diameter only'
        for s in sides:
            a=center+s*(width/2+.001)
            rod(key+' bearing OD',(x,a,z),(x,a+s*drive['bearing_width'],z),drive['bearing_OD']/2,silver,32)
        rod(key+' journal',(x,center-.055,z),(x,center+.055,z),drive['journal_OD']/2,metal,32)
for ob in col.objects: ob.hide_set(True)
# Generated world-space surfaces receive useful edit pivots. Never translate
# linked wheels, oriented hardware or meshes already constructed about a datum.
bpy.context.view_layer.update()
for ob in sc.objects:
    if ob.parent or ob.type!='MESH' or ob.data.users>1 or ob.location.length>1e-6: continue
    pivot=sum((Vector(p) for p in ob.bound_box),Vector())/8
    if ob.name.startswith('Door skin'):
        pivot=Vector((copysign(.952,pivot.x),.778,1.083))
    if ob.name=='Hood crown': pivot=Vector((0,.575,1.44))
    ob.data.transform(Matrix.Translation(-pivot))
    ob.location=pivot
    ob.data.update()
for name in ['gearbox','engine','converter','front_diff','transfer','primary','radiator','supercharger']:
    bpy.data.objects[name]['nominal_center_m']=H[name]['center']
