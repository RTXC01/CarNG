"""Measure occupant wire studies against evaluated seat, cabin and controls."""
import bpy
from math import degrees,acos,radians,sin,cos
def check_fit(sc,geom,getmesh,h):
    def surfaces(*names):
        return [(n,t) for n,(a,t) in geom.items() if t and n.startswith(names)]
    def nearest(pts,*names):
        pairs=surfaces(*names)
        return min((round(tree.find_nearest(p)[-1]*1000,2),name) for name,tree in pairs for p in pts)
    def bend(a,j,b):
        return round(degrees((a-j).angle(b-j)),2)
    result={}
    for s in [-1,1]:
        side='L' if s==1 else 'R'
        o=sc.objects['Helmet '+side]
        ob,data,pts=getmesh(o)
        ob.to_mesh_clear()
        eye=sc.objects['Eye '+side].location
        sides=['Roof V','Occupant cell','Bulkhead','Rear stay','Rear hoop']
        roof=['Composite roof','Painted cant rail']
        measures={'helmet_to_tube_mm':nearest(pts,*sides),'helmet_to_roof_mm':nearest(pts,*roof),
                  'helmet_to_headrest_mm':nearest(pts,'Head restraint')}
        for _,tree in surfaces(*sides,*roof,'Head restraint'):
            from mathutils.bvhtree import BVHTree
            if tree.overlap(BVHTree.FromObject(o,bpy.context.evaluated_depsgraph_get())):
                raise AssertionError('Helmet overlap '+side)
        # Clear glazing is intentionally excluded. First opaque central ray
        # below horizontal bounds the forward ground blind distance.
        opaque=surfaces('Hood crown','Carbon extractor','Extractor recess','Cowl slots','Fascia volume','Steering rim',
            'Composite roof','Glass frit','Front clamshell','Heat vent','Light bridge','Aperture seal','Painted cant rail','Occupant cell')
        def ray(deg):
            d=(0,-cos(radians(deg)),-sin(radians(deg)))
            hits=[(distance,n) for n,t in opaque if (distance:=t.ray_cast(eye,d,8)[3]) is not None]
            return min(hits)[1] if hits else None
        measures['horizontal_blocker']=ray(0)
        for k in range(1,151):
            name=ray(k/10)
            if name:
                measures['first_downward_blocker']=name
                measures['first_blocked_deg']=k/10
                measures['ground_intercept_from_front_axle_m']=round(eye.z*cos(radians(k/10))/sin(radians(k/10))-eye.y,2)
                break
        for tag in ['Leg','Arm']:
            limbs=[]
            for obj in sc.objects:
                if not obj.name.startswith(tag+' '+side):continue
                a,j,b,*tip=[obj.matrix_world@p.co.xyz for p in obj.data.splines[0].points]
                row={'joint_deg':bend(a,j,b),'reach_mm':round((b-a).length*1000,2)}
                if tag=='Leg':
                    dist,part=nearest([j],'Fascia volume','Steering rim','Column','Wheel hub')
                    row.update(knee_gap_mm=round(dist-1000*h['occupant']['knee_radius'],2),limiter=part,ankle_to_ball_mm=round((tip[0]-b).length*1000,2))
                    if s>0:row.update(pedal_center_to_face_mm=nearest(tip,'Pedal face')[0])
                else:
                    row.update(grip_to_surface_mm=nearest([b],'Steering rim')[0])
                limbs.append(row)
            measures[tag]=limbs
        result[side]=measures
    return result
