"""Build, reopen, inspect and render the X- output-end collared rail.
Stages only in builds/end_clamp. Never modifies master or promoted files.
"""
import bpy, sys, json, traceback
from pathlib import Path
from math import pi
from mathutils import Vector
root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).parent), str(root / 'scripts/automation')]
from saddle import material, select, block, cut, finish, bake, geometry, master, insert, sha
from flange import box_hits
from flange_service import triangles, sweep, tool as make_tool
from flange_layout import STATIONS as IDLER_STATIONS, HALF, SIDES
from collar_motion import box_gap, mating_gap, schedule, measure as measure_idler
from saddle_views import studio
from end_clamp_layout import (F, C_CFG, DEP, PITCH, HEIGHT, X, Y, Z, COUNT, SPAN,
                              ZC, Z_LO, Z_HI, X_END, X_BOLT, X_OUT, STATIONS_Z,
                              END_CHAMFER, WORK, np, inputs)

WORK.mkdir(exist_ok=True)
source = WORK / 'STRATOS_END_CLAMP_SOURCE.blend'
product = WORK / 'STRATOS_END_CLAMP.blend'
stage = '--stage' in sys.argv
support = root / ('builds/saddle' if stage else 'blender/production') / 'STRATOS_SADDLE.blend'
collars = root / ('builds/collar' if stage else 'blender/production') / 'STRATOS_COLLAR.blend'
ret_lib = root / ('builds/return' if stage else 'blender/production') / 'STRATOS_RETURN.blend'


def cyl_y(x, z, r, a, b, n=16):
    bpy.ops.mesh.primitive_cylinder_add(vertices=n, radius=r, depth=b - a,
        location=(x, Y + (a + b) / 2, z), rotation=(pi / 2, 0, 0))
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    return bpy.context.object


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = 'METRIC'
    alloy = material('End flange | magnesium grey', (.195, .242, .28), .74, .34)
    oxide = material('End fasteners | titanium bronze', (.43, .198, .064), .83, .28)
    steel = material('End nuts | blue steel', (.105, .142, .19), .8, .29)
    t = C_CFG['thickness']
    for tag, d in [('fore', -1), ('aft', 1)]:
        rail = block((X_END - HEIGHT / 2, Y + d * DEP / 2, ZC), (HEIGHT, DEP, SPAN))
        # Clip outer (-X) top and bottom corners before drilling, matching idler rails.
        for v in rail.data.vertices:
            if v.co.x < 0:
                v.co.z -= np.sign(v.co.z) * END_CHAMFER
        rail.data.update()
        for z in STATIONS_Z:
            cut(rail, cyl_y(X_BOLT, z, F['bore'], -.025, .025))
        finish(rail, 'end_rail_' + tag, alloy, .00042)
    for i, z in enumerate(STATIONS_Z):
        screw = cyl_y(X_BOLT, z, F['head'], -DEP - .006, -DEP - t / 2)
        cut(screw, cyl_y(X_BOLT, z, C_CFG['radius'], -DEP - t, -DEP), 'UNION')
        cut(screw, cyl_y(X_BOLT, z, F['shank'], -DEP - .001, F['grip'] - DEP), 'UNION')
        cut(screw, cyl_y(X_BOLT, z, .00289, -DEP - .007, -DEP - .002, 6))
        finish(screw, f'end_clamp_{i}', oxide, C_CFG['bevel'])
        nut = cyl_y(X_BOLT, z, F['nut_radius'], DEP + t / 2, DEP + F['nut_depth'], 6)
        cut(nut, cyl_y(X_BOLT, z, C_CFG['radius'], DEP, DEP + t), 'UNION')
        cut(nut, cyl_y(X_BOLT, z, F['thread'], DEP - .001, DEP + F['nut_depth'] + .001))
        finish(nut, f'end_lock_{i}', steel, C_CFG['bevel'])
    for k in ('powertrain/end_clamp.json', 'powertrain/collar.json',
              'powertrain/flange.json', 'hardpoints.json'):
        bpy.data.texts.new(k).write((root / 'engineering' / k).read_text())
    for o in bpy.context.scene.objects:
        o.modifiers['Machined edges'].segments = 1
    select(rail)
    report = bake(source, product, 'Output end rail',
                  lambda name: F['density_alloy' if '_rail_' in name else 'density_steel'])
    report.update(saddle=sha(support), collar=sha(collars), lower_return=sha(ret_lib))
    return report


def measure_end_motion(solids, end_tools):
    """Indexed ratchet and axial pull clearance bounds for all 6 X- fasteners."""
    report = dict(sequence=schedule(), sites={})
    rad = F['tool_radius']
    reach = C_CFG['bar_half_span']
    r = C_CFG['bar_radius']
    half_swing = max(rad, r + reach * np.sin(np.radians(C_CFG['stroke_deg'] / 2)))
    for i, z in enumerate(STATIONS_Z):
        key = f'end_{i}'
        bolt, nut = f'stratos_end_clamp_{i}', f'stratos_end_lock_{i}'
        screw, lock = solids[bolt], solids[nut]
        driver, socket = end_tools[i, -1], end_tools[i, 1]
        gaps = dict(driver=mating_gap(driver, screw),
                    socket=mating_gap(socket, lock),
                    opposed=socket[:, :, 1].min() - driver[:, :, 1].max())
        def radial(tr):
            return np.linalg.norm(tr[:, :, [0, 2]] - [X_BOLT, z], axis=2)
        tail = radial(screw)[screw[:, :, 1] >= Y + DEP - 1e-6].max()
        assert abs(tail - F['shank']) < 1e-6
        assert abs(radial(lock).min() - F['thread']) < 1e-6
        gaps['bore'] = radial(lock).min() * np.cos(np.pi / 16) - tail
        gaps['socket_shank'] = radial(socket).min() * np.cos(np.pi / 6) - tail
        assert gaps['socket_shank'] > 0 and max(radial(lock).max(), radial(socket).max()) < .008
        assert min(gaps.values()) > 0, (key, gaps)
        site = {k + '_um': int(np.floor(v * 1e6)) for k, v in gaps.items()}
        fixed = {k: v for k, v in solids.items() if k not in (bolt, nut)}
        for d, tag, body in ((-1, 'fore', driver), (1, 'aft', socket)):
            start = (d * (body[:, :, 1] - Y)).min()
            assert radial(body).max() < rad
            a, b = sorted(Y + d * np.array([start, DEP + .044 + .042]))
            site[tag + '_shaft'] = box_gap(fixed, np.array([X_BOLT - rad, a, z - rad]),
                                           np.array([X_BOLT + rad, b, z + rad]))
            a, b = sorted(Y + d * np.array([DEP + .044, DEP + .044 + .012 + .042]))
            # Single-arm handle pointing along -Z clears Cooling run and longeron.
            site[tag + '_bar'] = box_gap(solids,
                np.array([X_BOLT - half_swing, a, z - reach - r]),
                np.array([X_BOLT + half_swing, b, z + rad]))
        rail = 'stratos_end_rail_aft'
        assert abs(lock[:, :, 1].min() - fixed[rail][:, :, 1].max()) < .25e-6
        site['rotating_nut'] = box_gap({k: v for k, v in fixed.items() if k != rail},
            np.array([X_BOLT - rad, Y + DEP - 1e-6, z - rad]),
            np.array([X_BOLT + rad, Y + DEP + .048001, z + rad]))
        report['sites'][key] = site
    return report


def inspect(report):
    bpy.ops.wm.open_mainfile(filepath=str(master), load_ui=False)
    sc = bpy.context.scene
    groups = []
    for lib in (insert, support, collars, ret_lib, product):
        with bpy.data.libraries.load(str(lib)) as (src, dst):
            dst.objects = [n for n in src.objects if n != 'stratos_shoe']
        groups.append({o.name for o in dst.objects})
        for o in dst.objects:
            sc.collection.objects.link(o)
    transfer, saddle_set, idler_rails, lower_ret, added = groups
    # Build tool geometry for all 6 X- bolts (plus 2 negative-control tools) and 10 idler bolts.
    import flange_service as fs
    fs.collar = C_CFG
    end_tools = {(i, d): make_tool(X_BOLT, z, d, True)
                 for i, z in enumerate(STATIONS_Z) for d in (-1, 1)}
    sharp_ctrl = make_tool(X_BOLT, STATIONS_Z[0], -1, False)
    deep_ctrl = make_tool(X_BOLT, STATIONS_Z[0], 1, False)
    sharp_ctrl.hide_render = True
    deep_ctrl.hide_render = True
    idler_tools = {(row, i, d): make_tool(x, Z + s * (HALF + F['rise']), d, True)
                   for row, s in SIDES.items() for i, x in enumerate(IDLER_STATIONS) for d in (-1, 1)}
    tool_objs = set(end_tools.values()) | set(idler_tools.values()) | {sharp_ctrl, deep_ctrl}
    bpy.context.view_layer.update()
    g = bpy.context.evaluated_depsgraph_get()

    solids = {}
    trees = {}
    geom = {}
    skip = {'transfer', 'Service shoe', 'Service bolt', 'Service bolt.001'}
    count = 0
    for o in sc.objects:
        n = o.name
        if n in skip or o in tool_objs or o.type not in ('MESH', 'CURVE'):
            continue
        dog = n.startswith(('Fixed lug', 'Dog lug', 'Fixed dog', 'Front dog', 'Sliding dog'))
        if not dog and not n.startswith('stratos_') and int(o.users_collection[0].name[:2]) >= 80:
            continue
        count += 1
        pts, tree = geometry(o, g)
        if not len(pts):
            continue
        if np.any(pts.min(0) > [.30, Y + .22, .90]) or np.any(pts.max(0) < [-.52, Y - .22, -1.]):
            continue
        solids[n] = triangles(o, g)
        trees[n] = tree
        geom[n] = (pts, tree)

    report['screened'] = count
    assert (transfer | saddle_set | idler_rails | lower_ret | added) <= solids.keys()

    # 1. Zero unintended overlaps for all 14 new parts across the full vehicle scene.
    for n in added:
        if n == 'stratos_end_rail_fore':
            allowed = {n, 'stratos_end_rail_aft', 'stratos_shell_fore',
                       *(f'stratos_end_clamp_{i}' for i in range(COUNT))}
        elif n == 'stratos_end_rail_aft':
            allowed = {n, 'stratos_end_rail_fore', 'stratos_shell_aft',
                       *(f'stratos_end_lock_{i}' for i in range(COUNT))}
        elif n.startswith('stratos_end_clamp_'):
            allowed = {n, 'stratos_end_rail_fore'}
        else:
            allowed = {n, 'stratos_end_rail_aft'}
        for other, b in trees.items():
            if other not in allowed:
                assert not trees[n].overlap(b), (n, other)

    # 2. Root seating gauges against stratos_shell_fore/aft (210 opposed ray pairs per half).
    out_x = Vector((-1, 0, 0))
    along = Vector((0, 1, 0))
    report['roots'] = {}
    for tag, d in [('fore', -1), ('aft', 1)]:
        name = 'stratos_end_rail_' + tag
        pts, rail_t = geom[name]
        shell_pts, shell_t = geom['stratos_shell_' + tag]
        assert abs(pts[:, 0].max() - X_END) < 1e-6
        assert abs(pts[:, 0].min() - X_OUT) < 1e-6
        assert abs(min(d * (pts[:, 1] - Y))) < 1e-6 and abs(max(d * (pts[:, 1] - Y)) - DEP) < 1e-6
        assert abs(shell_pts[:, 0].min() - X_END) < 1e-6
        samples = []
        for z in np.linspace(Z_LO + .002, Z_HI - .002, 42):
            for dy in np.linspace(.002, DEP - .002, 5):
                p = Vector((X_END, Y + d * dy, z))
                a, na, _, _ = shell_t.ray_cast(p + .001 * out_x, -out_x, .002)
                b, nb, _, _ = rail_t.ray_cast(p - .001 * out_x, out_x, .002)
                assert a and b and na.dot(out_x) > .999 and nb.dot(out_x) < -.999
                samples.append((b - a).dot(out_x) * 1e6)
        assert max(map(abs, samples)) < 1.0
        report['roots'][name] = [len(samples), round(float(min(samples)), 5), round(float(max(samples)), 5)]

    # 3. Exact global film relief along X- (> 849 um).
    relief = geom['stratos_bond'][0][:, 0].min() - X_END
    assert relief > .000849
    report['end_relief_um'] = round(float(relief * 1e6), 4)

    # 4. 1 mm safety envelope check around all 14 parts vs fixed vehicle structure.
    fixed_env = {k: v for k, v in geom.items()
                 if k not in added and not k.startswith('stratos_shell_') and k != 'stratos_bond'}
    lo_env = np.array([X_OUT, Y - DEP - .006, Z_LO]) - .001
    hi_env = np.array([X_END, Y + F['grip'] - DEP, Z_HI]) + .001
    assert all(np.all((lo_env < geom[k][0]) & (geom[k][0] < hi_env)) for k in added)
    env_hits = list(box_hits(fixed_env, lo_env, hi_env))
    assert not env_hits, env_hits

    # Measure minimum clearance from the end rail + fasteners to Main longeron.
    longeron_t = trees['Main longeron']
    min_longeron = 1.0
    for k in added:
        for v in geom[k][0]:
            q, _, _, d = longeron_t.find_nearest(Vector(v))
            if q is not None and d < min_longeron:
                min_longeron = d
    assert min_longeron > .012
    report['longeron_clearance_mm'] = round(float(min_longeron * 1000), 4)

    # 5. Per-joint radial bore clearances, 72 opposed face pairs, and 80 mm straight access prisms.
    report['joints'] = []
    report['access'] = {}
    rail_trees = [trees['stratos_end_rail_fore'], trees['stratos_end_rail_aft']]
    rest_geom = {k: v for k, v in geom.items() if k not in added}
    for i, z in enumerate(STATIONS_Z):
        screw_pts, shaft = geom[f'stratos_end_clamp_{i}']
        nut_pts, thread = geom[f'stratos_end_lock_{i}']
        assert not shaft.overlap(thread)
        assert abs(screw_pts[:, 1].max() - Y - F['grip'] + DEP) < 1e-6
        assert abs(nut_pts[:, 1].min() - Y - DEP) < 1e-6
        assert abs(nut_pts[:, 1].max() - Y - DEP - F['nut_depth']) < 1e-6
        clear = []
        for dy, body in zip((-DEP / 2, DEP / 2, DEP + .003), [*rail_trees, thread]):
            gaps = []
            p = Vector((X_BOLT, Y + dy, z))
            for a in np.arange(128) * pi / 64:
                v = Vector((np.cos(a), 0, np.sin(a)))
                gaps.append(1000 * (body.ray_cast(p, v, .005)[3] - shaft.ray_cast(p, v, .005)[3]))
            assert min(gaps) > .09
            clear.append(round(float(min(gaps)), 5))
        seats = []
        for a, b, dy, radius in [(shaft, rail_trees[0], -DEP, .0044),
                                 (rail_trees[0], rail_trees[1], 0, .006),
                                 (rail_trees[1], thread, DEP, .0044)]:
            for angle in np.arange(24) * pi / 12:
                p = Vector((X_BOLT + radius * np.cos(angle), Y + dy, z + radius * np.sin(angle)))
                u, nu, _, _ = a.ray_cast(p + .0005 * along, -along, .001)
                v, nv, _, _ = b.ray_cast(p - .0005 * along, along, .001)
                assert u and v and nu.y > .999 and nv.y < -.999
                seats.append((v.y - u.y) * 1e6)
        assert max(map(abs, seats)) < 1.0
        report['joints'].append(dict(index=i, z_mm=round(float(z * 1000), 4), bore_mm=clear,
            face_pairs=len(seats), max_error_um=round(float(max(map(abs, seats))), 4),
            protrusion_mm=round(float(1000 * (screw_pts[:, 1].max() - nut_pts[:, 1].max())), 4)))
        for d, tag in [(-1, 'fore'), (1, 'aft')]:
            v = F['tool_radius']
            a, b = sorted([Y + d * DEP, Y + d * (DEP + .08)])
            low = np.array([X_BOLT - v, a, z - v])
            high = np.array([X_BOLT + v, b, z + v])
            hits = sorted(box_hits(rest_geom, low, high))
            report['access'][f'end_{i}_{tag}'] = hits
            assert not hits, (i, tag, hits)

    # 6. Negative tooling controls + 42 mm axial SAT sweeps (with primary installed!).
    sharp_t = triangles(sharp_ctrl, g)
    deep_t = triangles(deep_ctrl, g)
    assert sweep(sharp_t, {'stratos_end_clamp_0': solids['stratos_end_clamp_0']}, -1, .042) == {'stratos_end_clamp_0': 0.}
    assert sweep(deep_t, {'stratos_end_lock_0': solids['stratos_end_lock_0']}, 1, .042) == {'stratos_end_lock_0': 0.}
    report['tool_controls'] = dict(sharp_blocked_mm=0.0, deep_socket_blocked_mm=0.0)

    end_tool_tris = {k: triangles(o, g) for k, o in end_tools.items()}
    sat_sweeps = {}
    cooling_ceiling = {}
    for i in range(COUNT):
        bolt, nut = f'stratos_end_clamp_{i}', f'stratos_end_lock_{i}'
        drv, sck = end_tool_tris[i, -1], end_tool_tris[i, 1]
        obs_fore = {k: v for k, v in solids.items() if k != bolt}
        obs_aft = {k: v for k, v in solids.items() if k != nut}
        obs_aft_with_drv = {**obs_aft, 'driver': drv}
        h_drv = sweep(drv, solids, -1, .042)
        h_sck = sweep(sck, {**solids, 'driver': drv}, 1, .042)
        # Co-moving nut + keyed socket withdrawal against all obstacles including opposed driver.
        h_nut = sweep(np.concatenate([solids[nut], sck]), obs_aft_with_drv, 1, .042, .000002)
        h_blt = sweep(solids[bolt], {k: v for k, v in obs_fore.items() if k != nut}, -1, .042, .000002)
        assert not (h_drv or h_sck or h_nut or h_blt), (i, h_drv, h_sck, h_nut, h_blt)
        sat_sweeps[f'end_{i}'] = dict(driver=h_drv, socket=h_sck, nut_and_socket=h_nut, bolt=h_blt)
        # Measure finite fore withdrawal ceiling to Cooling run (200 mm travel probe).
        cool_hit = sweep(drv, {'Cooling run': solids['Cooling run']}, -1, .20)
        assert 'Cooling run' in cool_hit and cool_hit['Cooling run'] > 60.0, (i, cool_hit)
        cooling_ceiling[f'end_{i}'] = cool_hit['Cooling run']
    report['sat_sweeps'] = sat_sweeps
    report['fore_cooling_ceiling_mm'] = cooling_ceiling

    # 7. Indexed ratchet motion bounds for all 6 X- bolts (with primary installed!)
    # and re-verification of all 10 idler bolts (with primary removed).
    report['end_motion'] = measure_end_motion(solids, end_tool_tris)
    after = {n: v for n, v in solids.items() if n != 'primary'}
    report['idler_motion'] = measure_idler(after, {k: triangles(o, g) for k, o in idler_tools.items()})

    # 8. Combined 23-piece cover packs 90 mm bench extraction (retaining stratos_stepped_shoe).
    external = set(solids) - transfer - saddle_set - idler_rails - lower_ret - added
    detached = {n for n in external if n.startswith(('Fixed lug', 'Dog lug', 'Fixed dog', 'Front dog',
                'Sliding dog', 'CV '))} | {'primary', 'gearbox', 'Cooling run'}
    packs = {}
    for tag in ('fore', 'aft'):
        names = {n for n in transfer if sc.objects[n]['role'].endswith('_' + tag)}
        names.update(n for n in idler_rails | lower_ret | added if n.endswith('_' + tag))
        packs[tag] = {n: solids[n] for n in sorted(names)}
    report['packs'] = {}
    shoe = 'stratos_stepped_shoe'
    for tag, other, d in [('fore', 'aft', -1), ('aft', 'fore', 1)]:
        obstacles = ((external - detached) | {shoe} | set(packs[other]) |
                     {n for n in transfer if sc.objects[n]['role'] == 'rotor'})
        hits = sweep(np.concatenate(list(packs[tag].values())),
                     {n: solids[n] for n in obstacles}, d, .09, .000002)
        assert not hits, (tag, hits)
        report['packs'][tag] = dict(count=len(packs[tag]), hits=hits, removed=sorted(detached))

    # 9. Vertical drop sweeps for saddle anchors, rings and fork (220 mm).
    def drop(name, targets, travel, start=0.):
        return sweep(solids[name][:, :, [0, 2, 1]],
                     {n: solids[n][:, :, [0, 2, 1]] for n in targets}, -1, travel, start)
    report['drop'] = {}
    fork = 'stratos_fork'
    fixed_drop = set(solids) - saddle_set
    for i in range(2):
        anchor, ring = f'stratos_anchor_{i}', f'stratos_ring_{i}'
        report['drop'][anchor] = drop(anchor, fixed_drop | {fork, ring}, .07, .000002)
        report['drop'][ring] = drop(ring, fixed_drop | {fork}, .07, .000002)
    report['drop'][fork] = drop(fork, fixed_drop, .22, .000002)
    assert not any(report['drop'].values()), report['drop']

    # 10. Synthetic intrusion test on stratos_shell_fore at X_END.
    assert 'stratos_shell_fore' in list(box_hits(rest_geom,
        np.array([X_END - .003, Y - .008, ZC - .01]),
        np.array([X_END + .003, Y - .002, ZC + .01])))
    report['intrusion_detected'] = True
    return sc, end_tools, idler_tools


def render(sc, end_tools, idler_tools, log):
    # Style tools cleanly for access.png.
    drv_mat = material('Tool | chrome driver', (.58, .64, .70), .92, .22)
    sck_mat = material('Tool | black oxide socket', (.06, .08, .10), .78, .32)
    for (i, d), o in end_tools.items():
        o.data.materials.clear()
        o.data.materials.append(drv_mat if d < 0 else sck_mat)
    for o in idler_tools.values():
        o.hide_render = True
    parts = {}
    for o in sc.objects:
        o.hide_render = True
        if o.name.startswith('stratos_') or o.name in ('Main longeron', 'Cooling run', 'Cassette bracket', 'CV housing', 'CV register'):
            parts[o] = o.location.copy()
    lights, cam = studio(sc, Vector((X_END, Y, ZC)))
    sc.world.name = 'End clamp studio'
    sc.cycles.samples = 8
    views = dict(
        installed=((-.85, -1.55, .42), .48, -.235, .565),
        elevation=((0, -1, 0), .78, -.045, .575),
        detail=((-.95, -1.15, .36), .24, X_BOLT, ZC),
        raking=((-.95, -1.15, .36), .24, X_BOLT, ZC),
        nuts=((-.95, 1.35, .32), .24, X_BOLT, ZC),
        end=((0, 0, 1), .115, X_END - .006, ZC),
        exploded=((-.72, -1.05, .48), .28, X_BOLT, ZC),
        access=((-.45, -1.48, .32), .33, -.350, ZC),
    )
    for title, (direction, width, cx, cz) in views.items():
        for o, base in parts.items():
            n = o.name
            o.location = base
            is_end = n.startswith('stratos_end_')
            is_env = n in ('Main longeron', 'Cooling run')
            is_aux = n in ('Cassette bracket', 'CV housing', 'CV register')
            if title in ('end', 'exploded'):
                o.hide_render = not is_end
            elif title == 'access':
                o.hide_render = is_aux
            elif title == 'installed':
                o.hide_render = is_env
            else:
                o.hide_render = is_env or is_aux
            if title == 'exploded' and is_end:
                if 'fore' in n: o.location.y -= .014
                if 'aft' in n: o.location.y += .014
                if 'clamp' in n: o.location.y -= .056
                if 'lock' in n: o.location.y += .036
        for (i, d), o in end_tools.items():
            o.hide_render = (title != 'access')
        for i, (o, p) in enumerate(lights):
            o.location = Vector((cx, Y, cz)) + (o.location - Vector((X_END, Y, ZC)))
            o.data.energy = p * ([.08, 2.4, .12, 1][i] if title == 'raking' else 1)
        cam.location = Vector((cx, Y, cz)) + Vector(direction)
        cam.rotation_euler = (-Vector(direction)).to_track_quat('-Z', 'Y').to_euler()
        cam.data.ortho_scale = width
        sc.render.filepath = str(WORK / (title + '.png'))
        bpy.ops.render.render(write_still=True)
        for o, p in lights:
            o.location = Vector((X_END, Y, ZC)) + (o.location - Vector((cx, Y, cz)))
        print(title, file=log, flush=True)


if __name__ == '__main__':
    assert bpy.app.background and __debug__
    with (WORK / 'run.log').open('w', encoding='utf8') as log:
        try:
            before = inputs()
            report = build()
            report['inputs'] = before
            print(report, file=log, flush=True)
            sc, end_tools, idler_tools = inspect(report)
            (WORK / 'end_clamp.json').write_text(json.dumps(report, indent=2, default=float) + '\n')
            if '--render' in sys.argv:
                render(sc, end_tools, idler_tools, log)
            assert before == inputs()
            print('OK', file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
