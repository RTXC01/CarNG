"""Stratos front lamp pair. Run in isolated Blender 5.3 with --factory-startup -b.
See docs/HEADLIGHTS.md. Design coordinates below are mm, Blender coordinates are m.
"""

import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

args = sys.argv[sys.argv.index("--") + 1 :]
root = Path(args[0])
spec = json.loads((root / "engineering/vehicle_spec.json").read_text())
nose = -1000 * spec["front_overhang"]
draft = "draft" in args
out = root / ("builds" if draft else "renders/headlights")
out.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.name = "STRATOS  /  Headlamp studio"
sc.unit_settings.system = "METRIC"


def collection(name, parent=None):
    c = bpy.data.collections.new(name)
    (parent or sc.collection).children.link(c)
    return c


context = collection("80  |  Vehicle reference  /  excluded from production")
studio = collection("90  |  Studio")
for lib in ["EXTERIOR", "MECHANICAL", "INTERIOR", "DRIVEABLE_PROTOTYPE", "ELECTRONICS"]:
    chassis = lib == "DRIVEABLE_PROTOTYPE"
    with bpy.data.libraries.load(
        str(root / f"blender/production/STRATOS_{lib}.blend")
    ) as (src, dst):
        dst.objects = [
            n
            for n in src.objects
            if (chassis or n.startswith("stratos_"))
            and not n.startswith(
                (
                    "stratos_headlight",
                    "stratos_fender_F",
                    "stratos_tire_",
                    "stratos_wheel_",
                    "stratos_front_fascia",
                    "stratos_elec_hl_",
                    "stratos_powertrain_proxy",
                )
            )
        ]
    for obj in dst.objects:
        if obj and obj.type == "MESH":
            context.objects.link(obj)
            if chassis:
                obj.location.y += spec["wheelbase"] / 2


for m in bpy.data.materials:
    if (
        m.name.startswith(("stratos_elec_lightbar_F_led", "stratos_led_white"))
        and m.node_tree
    ):
        bs = m.node_tree.nodes.get("Principled BSDF")
        if bs:
            bs.inputs["Emission Strength"].default_value = 0


def finish(name, rgb, metal=0, rough=0.35, emit=0, clear=0):
    m = bpy.data.materials.new("HL / " + name)
    m.use_nodes = True
    m.diffuse_color = (*rgb, 1)
    tree = m.node_tree
    bs = tree.nodes.get("Principled BSDF")
    for key, val in [
        ("Base Color", (*rgb, 1)),
        ("Metallic", metal),
        ("Roughness", rough),
        ("Emission Color", (*rgb, 1)),
        ("Emission Strength", emit),
    ]:
        bs.inputs[key].default_value = val
    if clear:
        # Thin clearcoat over a tinted, shadow-transmissive cover.
        trans = tree.nodes.new("ShaderNodeBsdfTransparent")
        trans.inputs[0].default_value = (0.962, 0.981, 0.995, 1)
        fres = tree.nodes.new("ShaderNodeFresnel")
        fres.inputs[0].default_value = clear
        mix = tree.nodes.new("ShaderNodeMixShader")
        for i, n in enumerate((fres, trans, bs)):
            tree.links.new(n.outputs[0], mix.inputs[i])
        # Avoid false total internal reflection on the back of a straight-through sheet.
        geom = tree.nodes.new("ShaderNodeNewGeometry")
        back = tree.nodes.new("ShaderNodeMixShader")
        tree.links.new(geom.outputs["Backfacing"], back.inputs[0])
        tree.links.new(mix.outputs[0], back.inputs[1])
        tree.links.new(trans.outputs[0], back.inputs[2])
        tree.links.new(back.outputs[0], tree.nodes.get("Material Output").inputs[0])
    return m


paint = bpy.data.materials["stratos_paint_orange"]
rubber = finish("EPDM", (0.009, 0.011, 0.014), 0, 0.56)
case = finish("Graphite PA", (0.021, 0.026, 0.035), 0.24, 0.33)
piano = finish("Obsidian", (0.008, 0.012, 0.019), 0.36, 0.18)
titan = finish("Smoked titanium", (0.165, 0.20, 0.249), 0.79, 0.25)
alu = finish("Bright cut", (0.79, 0.84, 0.89), 0.82, 0.18)
dark = finish("Black baffle", (0.004, 0.006, 0.009), 0.04, 0.48)
copper = finish("Anodized ember", (0.74, 0.155, 0.022), 0.68, 0.25)
shield = finish("Hardcoat PC", (0.79, 0.9, 1), 1, 0.085, clear=1.36)
milk = finish("Opal", (0.49, 0.57, 0.66), 0.32, 0.21)
units = {}
sockets = {}
objects = []
profiles = {}


def face(x, z):
    return nose + 106 + 0.00092 * (x - 500) ** 2 + 0.036 * (1140 - z)


def xyz(x, z, depth):
    return Vector((sign * x, face(x, z) + depth, z)) * 0.001


def make(name, mat, verts, faces, smooth=38, fixed=False):
    me = bpy.data.meshes.new(name + "." + side)
    me.from_pydata(verts, [], faces)
    me.materials.append(mat)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    for f in bm.faces:
        f.smooth = True
    for e in bm.edges:
        e.smooth = e.calc_face_angle(3.14) < math.radians(smooth)
    bm.to_mesh(me)
    bm.free()
    me.update()
    ob = bpy.data.objects.new(me.name, me)
    (socket if fixed else unit).objects.link(ob)
    if not fixed:
        ob.parent = pivot
        ob.location = -pivot.delta_location
    objects.append(ob)
    return ob


def contour(points, inset=0, radius=8, cuts=3, step=42):
    """Clockwise x/z outline, parallel inset lines and quadratic tangent corners."""
    pts = list(map(Vector, points))
    ring = []
    for i, p in enumerate(pts):
        a = (p - pts[i - 1]).normalized()
        b = (pts[(i + 1) % len(pts)] - p).normalized()
        v = (a + b) / (1 + a.dot(b))
        center = p + Vector((v.y, -v.x)) * inset
        r = radius[i] if isinstance(radius, list) else radius
        ring.append((center - a * r, center, center + b * r))
    path = []
    for i, (a, p, b) in enumerate(ring):
        for j in range(cuts + 1):
            t = j / cuts
            path.append(a * (1 - t) ** 2 + p * 2 * t * (1 - t) + b * t * t)
        n = (
            step[i]
            if isinstance(step, list)
            else math.ceil((pts[(i + 1) % len(pts)] - pts[i]).length / step)
        )
        for j in range(1, n):
            path.append(b.lerp(ring[(i + 1) % len(pts)][0], j / n))
    return path


def cap(loop, offset):
    # Constrained Delaunay fill respects the re-entrant orange fender notch.
    from mathutils.geometry import delaunay_2d_cdt

    pts = [Vector((abs(p.x), p.z)) for p in loop]
    _, _, faces, orig, _, _ = delaunay_2d_cdt(pts, [], [list(range(len(pts)))], 1, 1e-8)
    assert len(faces) == len(loop) - 2
    return [tuple(offset + orig[k][0] for k in f) for f in faces]


def loft(name, mat, loops, closed=True, fixed=False, smooth=38):
    n = len(loops[0])
    assert all(len(row) == n for row in loops)
    faces = []
    for i in range(len(loops) if closed else len(loops) - 1):
        a, b = n * i, n * ((i + 1) % len(loops))
        for j in range(n):
            k = (j + 1) % n
            faces.append((a + j, a + k, b + k, b + j))
    if not closed:
        for i in [0, len(loops) - 1]:
            faces.extend(cap(loops[i], n * i))
    verts = [p for row in loops for p in row]
    if not closed and len(loops[0]) == sum(counts) + 3 * len(counts):
        # Split broad cap triangles so the cover follows the swept face, including inside the notch.
        for _ in range(3):
            mids, refined = {}, []
            for f in faces:
                if len(f) != 3:
                    refined.append(f)
                    continue
                edges = [(f[i - 1], f[i]) for i in range(3)]
                a, b = max(
                    edges, key=lambda pair: abs(verts[pair[0]].x - verts[pair[1]].x)
                )
                if abs(verts[a].x - verts[b].x) < 0.046:
                    refined.append(f)
                    continue
                # Neighboring triangles must share the split. Handle all long edges together below.
                for a, b in edges:
                    if abs(verts[a].x - verts[b].x) > 0.046:
                        key = tuple(sorted((a, b)))
                        if key not in mids:
                            m = (verts[a] + verts[b]) * 0.5
                            m.y -= (
                                0.00092 * ((verts[a].x - verts[b].x) * 500) ** 2 * 0.001
                            )
                            mids[key] = len(verts)
                            verts.append(m)
                work = [f]
                for a, b in edges:
                    mid = mids.get(tuple(sorted((a, b))))
                    if mid is not None:
                        tri = next(q for q in work if a in q and b in q)
                        work.remove(tri)
                        c = next(k for k in tri if k not in (a, b))
                        work.extend([(a, mid, c), (mid, b, c)])
                refined.extend(work)
            faces = refined
    return make(name, mat, verts, faces, smooth, fixed)


def shape(name, mat, pts, layers, rad=8, cuts=3, step=42, solid=False, fixed=False):
    return loft(
        name,
        mat,
        [
            [xyz(x, z, d) for x, z in contour(pts, gap, rad, cuts, step)]
            for gap, d in layers
        ],
        not solid,
        fixed,
    )


def rect(x, z, w, h, slope=0):
    return [
        (x + u * w / 2, z + v * h / 2 + u * w / 2 * slope)
        for u, v in [(-1, 1), (1, 1), (1, -1), (-1, -1)]
    ]


def radial(name, mat, x, z, layers, n=24, solid=False):
    loops = [
        [
            xyz(
                x + rx * math.cos(t * math.tau / n),
                z + rz * math.sin(t * math.tau / n),
                d,
            )
            for t in range(n)
        ]
        for rx, rz, d in layers
    ]
    return loft(name, mat, loops, not solid)


def ribbon(name, mat, path, depth, back):
    # Variable-width light pipe with rolled shoulders and sealed ends.
    rows = []
    for i, (x, z, w) in enumerate(path):
        a = Vector(path[max(0, i - 1)][:2])
        b = Vector(path[min(len(path) - 1, i + 1)][:2])
        tangent = (b - a).normalized()
        normal = Vector((-tangent.y, tangent.x))
        row = []
        for u, d in [
            (-1, back),
            (-1, depth + 1),
            (-0.78, depth),
            (0.78, depth),
            (1, depth + 1),
            (1, back),
        ]:
            p = Vector((x, z)) + normal * w * 0.5 * u
            row.append(xyz(*p, d))
        rows.append(row)
    faces = [
        (j + i * 6, (j + 1) % 6 + i * 6, (j + 1) % 6 + i * 6 + 6, j + i * 6 + 6)
        for i in range(len(rows) - 1)
        for j in range(6)
    ]
    faces += [tuple(range(6)), tuple(range(len(rows) * 6 - 6, len(rows) * 6))]
    make(name, mat, [v for row in rows for v in row], faces, 50)


# Front orthographic, origin at the axle. Each corner has three tangent spans.
outline = [
    (480, 1143),
    (960, 1260),
    (888, 992),
    (617, 950),
    (731, 1018),
    (672, 1099),
    (575, 1092),
]
counts = [17, 10, 10, 5, 4, 3, 4]
rounds = [13, 12, 17, 14, 10, 8, 11]


def shoulder(aperture):
    """Continue the aperture into the original shoulder grid as one welded fender."""
    sl = ext.SPEC["panel_standards"]["shut_lines"]
    ys = ext.arc(-0.745, sl["fender_to_door_y_m"] - sl["fender_to_door_gap_m"] / 2, 34)
    verts, faces = [], []

    def vertex(p):
        verts.append(p)
        return len(verts) - 1

    grid = {}
    for j, y in enumerate(ys):
        dx = (sl["hood_to_fender_gap_m"] / 2 + 0.0014) * (
            1 - ext.smoothstep(0.57, 0.63, y)
        )
        for k, raw in enumerate(ext.shoulder_row(y, dx)):
            if (j < 5 and k > 3) or (j >= 33 and k == 12):
                continue
            x, dy, z = ext.fit_flare(raw)
            grid[j, k] = vertex(Vector((sign * x, dy, z)))
            if j and k and (j - 1, k) in grid:
                faces.append(
                    (grid[j - 1, k - 1], grid[j, k - 1], grid[j, k], grid[j - 1, k])
                )

    def point(x, y, z):
        return vertex(Vector((x * sign, y, z)) * 0.001)

    # Ordered boundary along bonnet, shoulder, wheel opening, valance and grille.
    border = {
        i: point(*p)
        for i, p in {
            0: (469, -786, 1138),
            1: (465, -782, 1146),
            2: (447, -768, 1169),
            3: (445, -747, 1190),
            4: (492, -747, 1194),
            5: (528, -747, 1189),
            6: (554, -747, 1181),
            31: (962, -551, 975),
            32: (943, -564, 938),
            33: (923, -577, 909),
            34: (907, -588, 893),
            35: (893, -597, 888),
            36: (872, -610, 884),
            37: (854, -622, 884),
            38: (831, -635, 885),
            39: (806, -646, 889),
            40: (777, -663, 892),
            41: (745, -685, 897),
            42: (712, -707, 903),
            43: (678, -729, 909),
            44: (645, -746, 914),
            45: (614, -755, 918),
            46: (591, -762, 920),
            47: (581, -766, 922),
            48: (566, -769, 933),
            49: (559, -770, 945),
            50: (558, -770, 952),
            51: (558, -770, 960),
            52: (558, -770, 967),
            53: (556, -770, 974),
            54: (556, -770, 981),
            55: (555, -771, 989),
            56: (553, -772, 996),
            57: (551, -773, 1003),
            58: (547, -774, 1011),
            59: (543, -775, 1019),
            60: (538, -776, 1027),
            61: (534, -777, 1035),
            62: (530, -778, 1043),
            63: (526, -779, 1051),
            64: (522, -780, 1059),
            65: (517, -781, 1067),
            66: (513, -782, 1075),
            67: (509, -783, 1083),
            68: (505, -784, 1090),
            69: (500, -785, 1097),
            70: (495, -786, 1105),
            71: (487, -787, 1116),
            72: (480, -788, 1124),
            73: (474, -788, 1132),
        }.items()
    }
    for i, k in enumerate([0, 1, 2, 3], 7):
        border[i] = grid[0, k]
    for i, j in enumerate([1, 1, 2, 2, 3, 3, 4, 4, 5], 11):
        border[i] = grid[j, 3]
    for i, k in enumerate([4, 4, 5, 6, 7, 7, 8, 9, 10, 10, 11], 20):
        border[i] = grid[5, k]

    prev = []
    for t in (0, 0.08, 0.23, 0.46, 0.74, 1):
        row = []
        for i, (x, z) in enumerate(aperture):
            p = xyz(x, z, 0.6)
            q = verts[border[i]]
            v = p.lerp(q, t)
            # Round the leading shoulder into the upper surface, without a cap or vertical step.
            if i <= 23:
                weight = min(1, i / 3, (24 - i) / 4)
                v.y -= weight * (q.y - p.y) * 0.65 * t * (1 - t)
                v.z += weight * max(0, q.z - p.z) * 0.62 * t * (1 - t)
            elif 34 <= i <= 44:
                # Sweep the valance behind the upper bumper tube.
                factor = max(0, min(1, (i - 33) / 3, (45 - i) / 3))
                v.y += factor * 0.042 * math.sin(math.pi * t)
                v.z += (
                    factor
                    * 0.020
                    * math.sin(math.pi * t)
                    * max(0, min(1, (42 - i) / 2))
                )
            elif i <= 33:
                v.x += sign * 0.008 * math.sin(math.pi * t)
            row.append(vertex(v) if t < 1 else border[i])
        if prev:
            for i in range(len(row)):
                faces.append(
                    tuple(dict.fromkeys((prev[i - 1], prev[i], row[i], row[i - 1])))
                )
        prev = row
    # Fair the longitudinal highlights without moving the lip, wheel cut or hood seam.
    for _ in range(5):
        old = [p.copy() for p in verts]
        for j in range(2, 5):
            for i in range(6, 34):
                k = len(verts) - (5 - j) * len(aperture) + i
                verts[k] = old[k].lerp((old[k - 1] + old[k + 1]) * 0.5, 0.37)
    fender = make("01  /  Integral fender", paint, verts, faces, 68, True)
    bm = bmesh.new()
    bm.from_mesh(fender.data)
    if (
        max(
            bm.faces,
            key=lambda f: f.calc_area() if f.calc_center_median().z > 1.38 else 0,
        ).normal.z
        < 0
    ):
        bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
    bm.to_mesh(fender.data)
    bm.free()
    shell = fender.modifiers.new("3.4 mm return", "SOLIDIFY")
    shell.thickness = 0.0034
    shell.offset = -1
    shell.use_even_offset = False
    bpy.context.view_layer.update()
    deps = bpy.context.evaluated_depsgraph_get()
    baked = bpy.data.meshes.new_from_object(fender.evaluated_get(deps))
    # Keep the aperture wall parallel to the removal path around both acute tips.
    n = len(verts)
    for k in range(n):
        pos = baked.vertices[k].co
        if pos.y < -0.752 and (
            pos.x * sign < 0.51
            and pos.z < 1.151
            or (0.564 < pos.x * sign < 0.66 and pos.z < 0.978)
        ):
            baked.vertices[k + n].co = pos + Vector((0, 0.0034, 0))
    # Recess the cut edge back along Y to keep the rolled edge out of the seal.
    for i in list(range(6, 10)) + list(range(35, 45)) + list(range(65, 69)):
        k = n - 5 * len(aperture) + i
        pos = baked.vertices[k].co
        baked.vertices[k + n].co = pos + Vector((0, 0.0034, 0))
    baked.update()
    fender.modifiers.clear()
    fender.data = baked


lugs = [(586, 1136), (916, 1204), (846, 1017)]


def surround():
    aperture = contour(outline, -3.6, rounds, 3, counts)
    profiles[side] = aperture
    shoulder(aperture)
    shape(
        "02  /  Recess return",
        rubber,
        outline,
        [(-3.2, 2), (-3.2, 36), (-0.7, 36), (-0.7, 4)],
        rounds,
        3,
        counts,
        fixed=True,
    )
    shape(
        "03  /  Receiver ledge",
        case,
        outline,
        [(-0.6, 34), (-0.6, 38), (7, 38), (7, 35), (5, 34)],
        rounds,
        3,
        counts,
        fixed=True,
    )

    shape(
        "04  /  Dust shield",
        case,
        outline,
        [(2, 45), (2, 48)],
        rounds,
        3,
        counts,
        True,
        True,
    )
    for k, (x, z) in enumerate(lugs):
        shape(
            f"05  /  Key seat {k}",
            titan,
            rect(x, z, 24, 17),
            [(0, 43.5), (0, 45)],
            4,
            2,
            40,
            True,
            True,
        )
        shape(
            f"06  /  Key pocket {k}",
            dark,
            rect(x, z, 16, 10),
            [(0, 43.2), (0, 43.5)],
            3,
            2,
            40,
            True,
            True,
        )
    for k in range(2):
        shape(
            "05  /  Plug receiver " + str(k),
            rubber if k else titan,
            rect(787, 1062, 54 - 10 * k, 33 - 8 * k),
            [(0, 44.5 - 0.2 * k), (0, 45 - 0.2 * k)],
            4,
            2,
            60,
            True,
            True,
        )


def housing():
    def shell(label, material, layers, solid=False):
        shape(label, material, outline, layers, rounds, 3, counts, solid)

    shell(
        "10  /  Perimeter seal",
        rubber,
        [(0, 1.4), (1, 0.6), (2.8, 0.6), (3, 7), (0, 7)],
    )
    shell(
        "11  /  Carrier", case, [(0.5, 7), (0.5, 29), (2, 33), (6, 33), (8, 25), (8, 7)]
    )
    shell(
        "12  /  Frit", piano, [(3, 0.6), (4, 0.1), (6.6, 0.1), (7, 1), (7, 7), (3, 7)]
    )
    shell("13  /  Continuous cover", shield, [(7.1, 1), (7.1, 3.4)], True)
    shell("14  /  Shadow box", dark, [(6.3, 26), (6.3, 32.8)], True)
    shell(
        "15  /  Internal chamfer", titan, [(7, 4), (8, 4), (11, 11), (10, 26), (8, 26)]
    )
    for k, (x, z) in enumerate(lugs):
        shape(
            f"18  /  Key boss {k}",
            case,
            rect(x, z, 27, 19),
            [(0, 32.8), (1, 37)],
            4,
            2,
            40,
            True,
        )
        shape(
            f"18  /  Dowel {k}",
            titan,
            rect(x, z, 15, 9),
            [(0, 37), (0, 41), (1, 42)],
            3,
            2,
            40,
            True,
        )
    for k in range(10):
        x = 660 + 21 * k
        shape(
            f"17  /  Cooling fin {k + 1:02d}",
            case,
            rect(x, 1143 + (x - 660) * 0.17, 5, 51),
            [(0, 32.8), (0, 37), (1, 39)],
            1,
            1,
            80,
            True,
        )
    for k, (w, h, d, col) in enumerate(
        [
            (49, 30, 36, case),
            (45, 27, 38, copper),
            (41, 22, 42, case),
            (32, 15, 42.5, dark),
        ]
    ):
        shape(
            f"19  /  Plug {k}",
            col,
            rect(787, 1062, w, h),
            [(0, [32.8, 36, 38, 42][k]), (0, d)],
            3,
            2,
            60,
            True,
        )
    for i in range(5):
        shape(
            f"19  /  Contact {i}",
            alu,
            rect(775 + 6 * i, 1062, 2, 5),
            [(0, 42.5), (0, 43)],
            0.5,
            1,
            10,
            True,
        )


def optics():
    for k, (x, z, w, h) in enumerate(
        [(610, 1145, 69, 21), (716, 1166, 83, 32), (837, 1190, 96, 44)]
    ):
        p = [
            (x - w * 0.5 + 10, z + h * 0.5 - w * 0.102),
            (x + w * 0.5 + 10, z + h * 0.5 + w * 0.102),
            (x + w * 0.5 - 5, z - h * 0.5 + w * 0.07),
            (x - w * 0.5 - 5, z - h * 0.5 - w * 0.07),
        ]

        def cell(label, mat, layers, solid=False, k=k, p=p):
            shape(f"3{k}  /  " + label, mat, p, layers, 3, 2, 35, solid)

        cell(
            "Socket",
            case,
            [(-6, 25.9), (-6, 13), (-4, 10), (0, 10), (1, 15), (1, 25.9)],
        )
        cell("Bright edge", alu, [(-3, 9.9), (-1, 9.9), (2, 17), (-1, 17)])
        cell("Collimator", high if k == 0 else low, [(1.2, 12), (0, 15), (0, 23)], True)
        for t in range(1, 6):
            a = Vector(p[0]).lerp(Vector(p[1]), t / 6)
            b = Vector(p[3]).lerp(Vector(p[2]), t / 6)
            ribbon(
                f"3{k}  /  Flute {t}",
                milk,
                [(*a.lerp(b, 0.1), 1.25), (*b.lerp(a, 0.1), 1.25)],
                11.4,
                12.5,
            )
    pod = [(708, 1090), (859, 1108), (840, 1024), (754, 1011)]
    shape(
        "35  /  Lower projector well",
        piano,
        pod,
        [(0, 26), (0, 15), (4, 10), (12, 10), (16, 19), (16, 26)],
        11,
        3,
        43,
    )
    shape(
        "36  /  Lower reflector",
        titan,
        pod,
        [(11, 9.7), (14, 9.7), (17, 18), (14, 19)],
        10,
        3,
        43,
    )
    for i, count in enumerate((4, 5, 6)):
        for j in range(count):
            x = 794 - 3 * i + (j - (count - 1) / 2) * 13.2
            z = 1047 + i * 13.4 + (x - 788) * 0.13
            radial(
                f"37  /  Pixel {i}.{j}",
                titan,
                x,
                z,
                [(6, 6, 25.9), (6, 6, 15), (4.5, 4.5, 17), (4.5, 4.5, 25.9)],
                8,
            )
            radial(
                f"38  /  Lens {i}.{j}",
                amber,
                x,
                z,
                [(2, 2, 13), (4, 4, 16), (4, 4, 23)],
                8,
                True,
            )


def guides():
    brow = [
        (522, 1138, 3),
        (558, 1127, 11),
        (582, 1119, 14),
        (594, 1119, 14),
        (639, 1125, 14),
        (691, 1132, 15),
        (744, 1139, 16),
        (796, 1146, 17),
        (851, 1154, 18),
        (906, 1162, 19),
    ]
    blade = [
        (926, 1233, 14),
        (917, 1200, 19),
        (907, 1162, 20),
        (898, 1127, 21),
        (888, 1088, 22),
        (876, 1040, 22),
        (872, 1026, 22),
        (867, 1020, 22),
        (859, 1017, 22),
        (818, 1010, 21),
        (777, 1002, 19),
        (739, 994, 14),
        (666, 967, 3),
    ]
    for label, path in [("Brow", brow), ("Blade", blade)]:
        ribbon(
            "20  /  " + label + " bezel",
            titan,
            [(x, z, w + 5) for x, z, w in path],
            10,
            25,
        )
        ribbon(
            "21  /  " + label + " diffuser",
            milk,
            [(x, z, w + 1) for x, z, w in path],
            8.4,
            12,
        )
        ribbon("22  /  " + label, drl, path, 6.6 if label == "Brow" else 6, 9)


sys.path.insert(0, str(root / "scripts/blender"))
import exterior as ext

for sign, side in [(1, "L"), (-1, "R")]:
    socket = sockets[side] = collection(f"10{side}  |  Fixed socket")
    unit = units[side] = collection(f"20{side}  |  Headlamp module")
    pivot = bpy.data.objects.new("REMOVE_" + side, None)
    pivot.empty_display_type = "PLAIN_AXES"
    pivot.empty_display_size = 0.045
    pivot.delta_location = xyz(710, 1090, 30)
    pivot["installed_location"] = list(pivot.delta_location)
    pivot["service"] = "G Y -0.22 to withdraw. Alt G to seat"
    pivot.lock_location = (True, False, True)
    unit.objects.link(pivot)
    drl = finish("DRL " + side, (0.69, 0.88, 1), 0.05, 0.24, 5)
    amber = finish("Signal " + side, (0.09, 0.13, 0.17), 0.64, 0.15, 0.025)
    low = finish("Low " + side, (0.59, 0.78, 1), 0.42, 0.15, 2.5)
    high = finish("High " + side, (0.59, 0.78, 1), 0.42, 0.15, 2.5)
    surround()
    housing()
    guides()
    optics()
bpy.context.view_layer.update()


def studio_setup():
    sc.render.engine = "CYCLES"
    sc.cycles.samples = 4 if draft else 12
    sc.cycles.max_bounces = 5
    sc.cycles.use_denoising = True
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = -0.64
    sc.world = bpy.data.worlds.new("Softbox")
    sc.world.use_nodes = True
    bg = sc.world.node_tree.nodes.get("Background")
    bg.inputs[0].default_value = (0.31, 0.38, 0.52, 1)
    bg.inputs[1].default_value = 0.38
    cam = bpy.data.objects.new("Inspection", bpy.data.cameras.new("Inspection"))
    studio.objects.link(cam)
    cam.data.clip_start = 0.008
    sc.camera = cam
    for name, pos, target, power, w, h, color in [
        ("Skylight", (-1, -1, 4.7), (0, 0, 1), 480, 4, 1.9, (1, 0.94, 0.87)),
        ("Strip", (2.8, 0.4, 2.4), (0.7, -0.6, 1.1), 380, 3, 0.44, (0.76, 0.86, 1)),
        ("Return", (-2, 3, 3), (0, 1, 1), 550, 3, 1, (0.69, 0.83, 1)),
        ("Key", (-2.2, -3.3, 1.65), (0.7, -0.7, 1.1), 200, 1.6, 1.1, (1, 0.94, 0.9)),
        ("Card", (1.4, -2.4, 2.5), (0.7, -0.7, 1.1), 110, 1.7, 0.14, (0.87, 0.93, 1)),
    ]:
        lamp = bpy.data.lights.new(name, "AREA")
        lamp.energy = power
        lamp.shape = "RECTANGLE"
        lamp.size, lamp.size_y, lamp.color = w, h, color
        ob = bpy.data.objects.new(name, lamp)
        ob.location = pos
        ob.rotation_euler = (
            (Vector(target) - ob.location).to_track_quat("-Z", "Y").to_euler()
        )
        studio.objects.link(ob)
    ground = bpy.data.meshes.new("Cyclorama")
    ground.from_pydata(
        [(-100, -100, 0), (100, -100, 0), (100, 100, 0), (-100, 100, 0)],
        [],
        [(0, 1, 2, 3)],
    )
    ground.materials.append(finish("Slate", (0.043, 0.052, 0.067), 0.08, 0.46))
    studio.objects.link(bpy.data.objects.new("Floor", ground))


views = {
    "detail": ((1.24, -1.89, 1.31), (0.716, -0.76, 1.106), 67),
    "front": ((0, -5.95, 1.31), (0, -0.1, 1.04), 63),
    "corner": ((2.78, -2.07, 1.54), (0.74, -0.69, 1.106), 97),
    "service": ((1.94, -1.87, 1.62), (0.72, -0.87, 1.105), 54),
    "module": ((1.29, -1.96, 1.43), (0.765, -0.74, 1.105), 66),
    "rear": ((1.24, 0.39, 1.48), (0.719, -0.761, 1.115), 68),
    "orthographic": ((0, -4, 1.085), (0, 0, 1.085), 50),
    "night": ((-1.6, -3.98, 1.46), (0, -0.53, 1.13), 52),
}


def compose(key):
    pos, target, lens = views[key]
    sc.camera.location = pos
    sc.camera.rotation_euler = (
        (Vector(target) - Vector(pos)).to_track_quat("-Z", "Y").to_euler()
    )
    sc.camera.data.type = "ORTHO" if key == "orthographic" else "PERSP"
    sc.camera.data.ortho_scale = 2.46
    sc.camera.data.lens = lens
    sc.render.resolution_x, sc.render.resolution_y = (
        (760, 450) if draft else (1600, 950)
    )
    if key == "orthographic":
        sc.render.resolution_y = 292 if draft else 616
    sc.render.filepath = str(out / (key + ".png"))


def tree(objs, shift=0):
    vertices, faces = [], []
    for ob in objs:
        if ob.type != "MESH":
            continue
        base = len(vertices)
        vertices.extend(
            [ob.matrix_world @ v.co + Vector((0, -shift, 0)) for v in ob.data.vertices]
        )
        faces.extend([tuple(base + i for i in p.vertices) for p in ob.data.polygons])
    return BVHTree.FromPolygons(vertices, faces)


def world_points(obs):
    return [
        ob.matrix_world @ v.co
        for ob in obs
        if ob.type == "MESH"
        for v in ob.data.vertices
    ]


def audit():
    import numpy as np

    report = {
        "blender": bpy.app.version_string,
        "triangles": 0,
        "non_manifold": 0,
        "degenerate": 0,
        "self_intersections": {},
        "sides": {},
    }
    for ob in objects:
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        report["non_manifold"] += sum(not e.is_manifold for e in bm.edges)
        report["degenerate"] += sum(f.calc_area() < 1e-12 for f in bm.faces)
        report["triangles"] += len(ob.data.loop_triangles)
        bm.free()
        geo = tree([ob])
        hits = geo.overlap(geo)
        if hits:
            report["self_intersections"][ob.name] = len(hits)
            print(
                "SELF",
                ob.name,
                [
                    (i, tuple(round(x * 1000) for x in ob.data.polygons[i].center))
                    for i, j in hits
                ][:12],
            )
    for s, mirror in [("L", 1), ("R", -1)]:
        moving = [o for o in units[s].objects if o.type == "MESH"]
        fixed = list(sockets[s].objects)
        nearby = [
            o
            for o in context.objects
            if any(
                0.3 < p.x * mirror < 1.25 and p.y < -0.36 and 0.7 < p.z < 1.5
                for p in world_points([o])
            )
        ]
        body = tree(nearby + fixed)
        module = tree(moving)
        cover = next(o for o in moving if o.name.startswith("13 "))
        glass = tree([cover])
        metrics = report["sides"][s] = {}
        optics = tree([ob for ob in moving if ob.name.startswith(("35 ", "36 "))])
        metrics["lower_array_contacts"] = [
            ob.name
            for ob in moving
            if ob.name.startswith(("37 ", "38 ")) and optics.overlap(tree([ob]))
        ]
        metrics["cover_contacts"] = [
            ob.name for ob in moving if ob != cover and glass.overlap(tree([ob]))
        ]
        metrics["body_contacts"] = [
            ob.name for ob in fixed + nearby if module.overlap(tree([ob]))
        ]
        metrics["socket_context_contacts"] = {
            o.name: len(hits)
            for o in nearby
            if (hits := tree(fixed).overlap(tree([o])))
        }
        # Test in engineering coordinates at full insertion and through the forward service stroke.
        metrics["withdrawal_mm"] = {
            str(d): len(tree(moving, d * 0.001).overlap(body))
            for d in [
                0,
                1,
                2,
                4,
                6,
                8,
                10,
                15,
                20,
                25,
                30,
                35,
                40,
                45,
                50,
                75,
                100,
                150,
                220,
            ]
        }
        metrics["nearest_body_vertex_sample_mm"] = round(
            1000 * min(body.find_nearest(v)[3] for v in world_points(moving)), 3
        )
        lip = tree([fixed[0]])
        seal = next(o for o in moving if o.name.startswith("10 "))
        reveal = [
            lip.find_nearest(v)[3] * 1000
            for v in world_points([seal])[: len(profiles[s])]
        ]
        metrics["seal_to_fender_vertex_sample_mm"] = [
            round(min(reveal), 3),
            round(max(reveal), 3),
        ]
        metrics["lamp_triangles"] = sum(len(o.data.loop_triangles) for o in moving)
        # Reuse the project's tire-cylinder envelope and linkage solutions.
        cloud = {"module": moving, "receiver": fixed[1:], "fender": [fixed[0]]}
        targets = {
            key: (tree(group), np.array(world_points(group)))
            for key, group in cloud.items()
        }
        sweep = {key: {"hits": 0, "min_vertex_mm": 9999} for key in cloud}
        metrics["front_tire"] = sweep
        poses = 0
        for dz in ext.solve_heights("front", 0.02):
            lock = spec["suspension"]["front"]["lock_deg"]
            for steer in np.linspace(-lock, lock, 9):
                poses += 1
                sol = ext.solve_front(float(dz), float(steer))
                center = sol["c"] * np.array([mirror, 1, 1])
                axis = sol["M"][:, 0] * np.array([mirror, 1, 1])
                tire, _ = ext.make_tire_cylinder_bvh(
                    center, axis, ext.R, ext.B, segs=40
                )
                for key, (geo, pts) in targets.items():
                    sweep[key]["hits"] += bool(geo.overlap(tire))
                    d = round(ext.cyl_dist_np(pts, center, axis) * 1000, 2)
                    if d < sweep[key]["min_vertex_mm"]:
                        sweep[key].update(
                            min_vertex_mm=d,
                            heave_m=round(float(dz), 3),
                            steer_deg=float(steer),
                        )
        metrics["poses"] = poses
    print(json.dumps(report), flush=True)
    return report


if "audit" in args or "save" in args:
    measured = audit()


def select_only(group):
    bpy.ops.object.select_all(action="DESELECT")
    for ob in group:
        ob.select_set(True)
    bpy.context.view_layer.objects.active = group[0]


def unwrap(group):
    select_only(group)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(
        angle_limit=math.radians(53),
        island_margin=0.0018,
        area_weight=0.3,
        correct_aspect=False,
        scale_to_bounds=False,
    )
    bpy.ops.object.mode_set(mode="OBJECT")


def inspect_uv(group):
    bad = collapsed = total = 0
    for ob in group:
        uv = ob.data.uv_layers.active.data
        for tri in ob.data.loop_triangles:
            a, b, c = [uv[k].uv for k in tri.loops]
            total += 1
            if any(u < -0.00001 or u > 1.00001 for p in (a, b, c) for u in p):
                bad += 1
            if abs((a - b).cross(c - b)) < 1e-13:
                collapsed += 1
                if collapsed < 5:
                    print("UV", ob.name, tri.index, flush=True)
    return {"triangles": total, "out_of_bounds": bad, "collapsed": collapsed}


def frame_view():
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.overlay.show_overlays = False
                space.clip_start = 0.002
                space.shading.color_type = "MATERIAL"
                space.shading.show_cavity = True
                space.region_3d.view_distance = 1.04
                space.region_3d.view_location = (0.718, -0.725, 1.10)
                space.region_3d.view_rotation = Vector((-0.41, 1, -0.16)).to_track_quat(
                    "-Z", "Y"
                )
    select_only([bpy.data.objects["REMOVE_L"]])
    for ob in objects:
        if ob.name.startswith("13 "):
            ob.display_type = "WIRE"


def save_assets():
    output = root / "builds" if draft else root / "blender"
    master = output / "master/STRATOS_HEADLIGHTS_SOURCE.blend"
    prod = output / "production/STRATOS_HEADLIGHTS.blend"
    for path in [master, prod]:
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() and not draft and "replace-generated" not in args:
            raise FileExistsError(f"Protecting existing work at {path}")
    for s in ["L", "R"]:
        for col in [units[s], sockets[s]]:
            unwrap([o for o in col.objects if o.type == "MESH"])
    measured["source_uv"] = inspect_uv(objects)
    print("SOURCE", measured["source_uv"], flush=True)
    compose("detail")
    frame_view()
    sc.render.filepath = "//../../renders/headlights/detail.png"
    bpy.ops.wm.save_as_mainfile(filepath=str(master), compress=True)
    # This runs only in an isolated background scene after writing the editable master.
    sc.camera = None
    for col in (context, studio):
        bpy.data.collections.remove(col)
    baked = []
    for s in ["L", "R"]:
        groups = {}
        for col in [sockets[s], units[s]]:
            for ob in col.objects:
                if ob.type != "MESH":
                    continue
                channel = ob.data.materials[0].name.split(" / ")[-1].split()[0]
                if col == sockets[s]:
                    name = "fender_F" if ob.name.startswith("01 ") else "hl_receiver_"
                elif channel in ("DRL", "Low", "High", "Signal"):
                    name = (
                        "elec_hl_"
                        + ("sig" if channel == "Signal" else channel.lower())
                        + "_"
                    )
                else:
                    name = (
                        "headlight_glass_"
                        if ob.name.startswith("13 ")
                        else "headlight_"
                    )
                groups.setdefault("stratos_" + name + s, []).append(ob)
        for name, group in groups.items():
            select_only(group)
            if len(group) > 1:
                bpy.ops.object.join()
            ob = bpy.context.active_object
            ob.name = ob.data.name = name
            bm = bmesh.new()
            bm.from_mesh(ob.data)
            bmesh.ops.triangulate(bm, faces=list(bm.faces), quad_method="SHORT_EDGE")
            bm.to_mesh(ob.data)
            bm.free()
            ob.data.update()
            baked.append(ob)
    select_only([bpy.data.objects["REMOVE_L"]])
    measured["baked_uv"] = inspect_uv(baked)
    measured["meshes"] = {o.name: len(o.data.polygons) for o in baked}
    print("PRODUCTION", measured["baked_uv"], flush=True)
    for s in ["L", "R"]:
        metrics = measured["sides"][s]
        module = tree(units[s].objects)
        metrics["baked_receiver_hits"] = len(module.overlap(tree(sockets[s].objects)))
        print("BAKED", s, metrics["baked_receiver_hits"])
    bpy.data.orphans_purge(do_recursive=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(prod), compress=True)
    evidence = (output if draft else root / "tests/validation") / "headlights.json"
    evidence.write_text(json.dumps(measured, indent=2) + "\n", encoding="utf-8")


studio_setup()
if "save" in args:
    assert not set(args).intersection({"all", *views}), "Render in a separate run"
    save_assets()
for key in views:
    if key not in args and "all" not in args:
        continue
    compose(key)
    context.hide_render = key in ("module", "rear")
    for s in ["L", "R"]:
        sockets[s].hide_render = key in ("module", "rear")
        units[s].hide_render = key in ("module", "rear") and s == "R"
        ob = bpy.data.objects["REMOVE_" + s]
        ob.location.y = -(0.22 if key == "service" and s == "L" else 0)
    if key == "night":
        for ob in studio.objects:
            if ob.type == "LIGHT":
                ob.data.energy *= 0.11
        sc.world.node_tree.nodes.get("Background").inputs[1].default_value = 0.04
    for s in ("L", "R"):
        for channel, strength in [("DRL", 5), ("High", 2.5), ("Low", 2.5)]:
            bs = bpy.data.materials["HL / " + channel + " " + s].node_tree.nodes.get(
                "Principled BSDF"
            )
            bs.inputs["Emission Strength"].default_value = (
                0 if key in ("service", "rear") else strength
            )
    bpy.ops.render.render(write_still=True)
