"""Compare both reopened production files in a disposable Blender process."""
from pathlib import Path
import bpy,hashlib,json,traceback
root=Path(__file__).resolve().parents[2]

def snapshot(obj):
    m=obj.data
    assert len(m.uv_layers)==1 and all(len(f.vertices)==3 for f in m.polygons)
    return {
        'transform':[tuple(row) for row in obj.matrix_world],
        'positions':[tuple(v.co) for v in m.vertices],
        'triangles':[tuple(f.vertices) for f in m.polygons],
        'corner_uv':[tuple(c.uv) for c in m.uv_layers.active.data],
        'corner_normals':[tuple(c.vector) for c in m.corner_normals],
        'material_slots':[mat.name for mat in m.materials],
        'material_indices':[f.material_index for f in m.polygons]
    }

def compare(a,b):
    for k in a:
        assert a[k]==b[k],k

def reopen(folder,report):
    path=root/folder/'STRATOS_CELL.blend'
    info=json.loads((root/report).read_text())
    assert hashlib.sha256(path.read_bytes()).hexdigest()==info['part_sha256']
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False)
    assert len(bpy.data.objects)==1
    obj=bpy.data.objects['stratos_fuel_cell']
    assert obj['source_sha256']==info['master_sha256']
    return snapshot(obj)

def verify(log):
    assert bpy.app.background
    saved=reopen('blender/production','tests/validation/production.json')
    rebuilt=reopen('builds','builds/production.json')
    compare(saved,rebuilt)
    for k,values in saved.items():print(k,len(values),file=log)
    # Mutations only affect the in-memory background copy. Neither file is saved.
    part=bpy.data.objects['stratos_fuel_cell']
    for field,coord in [('positions',part.data.vertices[0].co),('corner_uv',part.data.uv_layers.active.data[0].uv)]:
        initial=coord[0]
        coord[0]+=.001
        try:compare(saved,snapshot(part))
        except AssertionError as error:
            assert str(error)==field,error
            print('Rejected changed',field,file=log)
        else:raise RuntimeError('Undetected change in '+field)
        finally:coord[0]=initial
    compare(saved,snapshot(part))
    print('OK',file=log)

with (root/'builds/compare_part.log').open('w') as log:
    try:verify(log)
    except Exception:
        traceback.print_exc(file=log)
        raise
