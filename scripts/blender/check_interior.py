"""Read-only Blender check. Run from the repository root in background mode."""
import json
from pathlib import Path
import bpy

root = Path(__file__).resolve().parents[2]
report = json.loads((root / "tests/validation/interior_mesh.json").read_text())
result = {}
for key in ("source_blend", "production_blend"):
    bpy.ops.wm.open_mainfile(filepath=str(root / report[key]))
    objects = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    assert len(objects) == 34
    assert any(i.packed_file and i.name.startswith("stratos_instruments") for i in bpy.data.images)
    mods = sum(len(o.modifiers) for o in objects)
    assert mods == (11 if key == "source_blend" else 0)
    if key == "production_blend":
        assert all(len(o.data.uv_layers) == 1 for o in objects)
        assert sum(len(o.data.loop_triangles) for o in objects) == report["topology_and_uv"]["total_triangles"]
    result[key] = sorted(o.name for o in objects)
assert result["source_blend"] == result["production_blend"]
(root / "builds/interior/reopened.log").write_text("OK 34 meshes per file, 11/0 modifiers, packed atlas, production UVs and tris")
