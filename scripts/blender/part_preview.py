"""Light the reopened production part in the master studio. Do not save scene changes."""
import bpy,hashlib,json,sys
from mathutils import Vector
from pathlib import Path
root=Path(__file__).resolve().parents[2]
assert bpy.app.background
stage='--stage' in sys.argv
folder=root/('builds' if stage else 'blender/production')
scene=bpy.context.scene
def sha(file):
    return hashlib.sha256(Path(file).read_bytes()).hexdigest()
info=json.loads((root/('builds' if stage else 'tests/validation')/'production.json').read_text())
assert sha(folder/'STRATOS_CELL.blend')==info['part_sha256']
assert sha(bpy.data.filepath)==info['master_sha256']
for o in scene.objects:
    if o.type in ('MESH','CURVE') and o.name!='Cyclorama':o.hide_render=True
with bpy.data.libraries.load(str(folder/'STRATOS_CELL.blend'),link=False) as (source,dest):
    assert source.objects==['stratos_fuel_cell']
    dest.objects=source.objects
part=dest.objects[0]
scene.collection.objects.link(part)
assert part['source_sha256']==info['master_sha256']
assert len(part.data.polygons)==info['triangles'] and all(len(p.vertices)==3 for p in part.data.polygons)
assert all(m for m in part.data.materials) and len(part.data.uv_layers)==1
cam=scene.camera
from bpy_extras.object_utils import world_to_camera_view
bpy.context.view_layer.update()
center=sum((part.matrix_world@Vector(p) for p in part.bound_box),Vector())/8
direction=Vector((.88,-1.34,.83))
cam.rotation_euler=(-direction).to_track_quat('-Z','Y').to_euler()
for step in range(50):
    cam.location=center+(1+.025*step)*direction
    bpy.context.view_layer.update()
    projected=[world_to_camera_view(scene,cam,part.matrix_world@v.co) for v in part.data.vertices]
    if all(.065<v.x<.935 and .065<v.y<.935 for v in projected):break
else:raise RuntimeError('Preview clipping')
scene.cycles.samples=22
scene.render.filepath=str(root/'renders/comparison/cell_production.png')
bpy.ops.render.render(write_still=True)
