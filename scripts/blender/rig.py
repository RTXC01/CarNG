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
def annulus(name,x,y1,y2,z,inner,outer,m):
    return loft(name,[[(x+r*cos(a),y,z+r*sin(a)) for y,r in [(y1,inner),(y1,outer),(y2,outer),(y2,inner)]]
        for a in arc(0,tau,64)[:-1]],m,.0006,True,False,True)
design=H['drive_section']
for key,m in [('primary',copper),('transfer',case)]:
    pitch,radii,_,_,_=stage(key)
    center=H[key]['center'][1]
    drive=design[key]
    width=drive['face']
    for i,((x,z),radius) in enumerate(zip(pitch,radii)):
        concentric=(key,i)==('transfer',0)
        journal=(design['return_OD'] if concentric else drive['journal_OD'])/2
        disc=annulus(key+' pitch '+str(i+1),x,center-width/2,center+width/2,z,journal,radius,m)
        disc['teeth']=drive['teeth'][i]
        disc['purpose']='Pitch diameter only'
        for side in sides:
            a=center+side*(width/2+design['bearing_gap'])
            end=a+side*drive['bearing_width']
            annulus(key+' bearing',x,a,end,z,journal,drive['bearing_OD']/2,silver)
            annulus(key+' seal',x,end,end+side*design['seal_width'],z,journal,journal+.006,black)
        if concentric:
            annulus('Hollow output sleeve',x,center-.055,H['rear_output'][1]+design['return_engagement'],z,design['return_bore']/2,journal,case)
        else:
            end=center+.055
            if (key,i)==('primary',0):end=H['converter']['center'][1]-H['converter']['size'][1]/2
            if (key,i)==('primary',2):end=H['rear_output'][1]+design['input_engagement']
            if (key,i)==('transfer',2):end=H['rear_output'][1]
            start=design['dog']['center'][1]-.006 if key=='transfer' and i==2 else center-.055
            rod(key+' journal '+str(i+1),(x,start,z),(x,end,z),journal,metal,48,.001)
dog=design['dog']
x,y,z=dog['center']
rod('Front dog input',(x,y-.054,z),(x,y-.006,z),.0375,metal,48)
annulus('Sliding dog sleeve',x,y-.032,y-.009,z,.0375,.049,case)
annulus('Sliding dog flange',x,y-.019,y-.009,z,.049,.066,case)
annulus('Fixed dog flange',x,y+.007,y+.023,z,.0375,.066,case)
for i in range(dog['dogs']):
    a=i*tau/dog['dogs']
    t=a+pi/dog['dogs']
    rod('Fixed lug',(x+dog['pcd']/2*cos(t),y-.009,z+dog['pcd']/2*sin(t)),(x+dog['pcd']/2*cos(t),y+.007,z+dog['pcd']/2*sin(t)),dog['lug_diameter']/2,metal,8)
    rod('Dog lug',(x+dog['pcd']/2*cos(a),y-.009,z+dog['pcd']/2*sin(a)),(x+dog['pcd']/2*cos(a),y-.009+dog['engagement'],z+dog['pcd']/2*sin(a)),dog['lug_diameter']/2,silver,8)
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

# Guides use exactly the same rigid solutions as the clearance checker.
from linkage import front as front_pose,rear as rear_pose
group('90   /   Solved wheel travel').hide_render=True
def wheel_guide(name,c,axis):
    center,ax=Vector(c),Vector(axis)
    o=rod(name,center-ax*B,center+ax*B,R,amber,48,0)
    o['hub_m']=list(center)
    o['axis']=list(ax)
    o.display_type='WIRE'
    o.hide_set(True)
for s in sides:
    side='L' if s>0 else 'R'
    k=V['suspension']['front']
    for label,dz in [('Bump',k['bump']),('Droop',-k['droop'])]:
        for steer in [-k['lock_deg'],0,k['lock_deg']]:
            p=front_pose(dz,steer*s)
            wheel_guide(f'F{side} {label} {steer:+}°',p['c']*[s,1,1],p['M'][:,0]*[s,1,1])
    k=V['suspension']['rear']
    a,b=k['bump'],-k['droop']
    for label,l,r in [('Bump',a,a),('Droop',b,b),('Cross L',a,b),('Cross R',b,a)]:
        p=rear_pose(l,r)
        wheel_guide('R'+side+' '+label,p['c']+p['M'][:,0]*s*W,p['M'][:,0]*s)
group('92   /   Occupant study').hide_render=True
occ=H['occupant']
def joint(a,b,l1,l2,up):
    a,b=Vector(a),Vector(b)
    v=b-a
    d=v.length
    v.normalize()
    u=(Vector(up)-v*v.dot(Vector(up))).normalized()
    x=(d*d+l1*l1-l2*l2)/(2*d)
    return a+x*v+sqrt(l1*l1-x*x)*u
for s in sides:
    side='L' if s>0 else 'R'
    c=Vector(reflect(s,[occ['helmet_center']])[0])
    rx,ry,rz=occ['helmet_radii']
    o=loft('Helmet '+side,[[c+Vector((rx*cos(a)*cos(t),ry*cos(a)*sin(t),rz*sin(a))) for t in arc(0,tau,48)[:-1]] for a in arc(-1.57,1.57,30)],amber,0,True,True)
    eye=put('Eye '+side,None)
    eye.location=reflect(s,[H['seat']['eye']])[0]
    eye.empty_display_size=.032
    hip=Vector(reflect(s,[H['seat']['hip']])[0])
    shoulder=Vector(reflect(s,[occ['shoulder']])[0])
    pipe('Occupant axis '+side,[hip,shoulder,c],.04,amber)
    for j in sides:
        offset=Vector((j*occ['leg_spacing'],0,0))
        ankle=Vector(reflect(s,[occ['ankle']])[0])+offset
        pedal=Vector(reflect(s,[occ['pedal']])[0])+offset
        knee=joint(hip+offset,ankle,occ['thigh'],occ['shank'],(0,0,1))
        pipe('Leg '+side,[hip+offset,knee,ankle,pedal],.037,amber)
        if s>0:
            grip=Vector((cx+j*wr,cy,cz))
            start=shoulder+Vector((j*occ['shoulder_half'],0,0))
            elbow=joint(start,grip,occ['upper_arm'],occ['forearm_grip'],(0,0,-1))
            pipe('Arm '+side,[start,elbow,grip],.032,amber)
for o in col.objects:
    o.display_type='WIRE'
    o.hide_set(True)
