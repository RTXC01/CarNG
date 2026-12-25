"""Audit the X- output-end collared rail assembly, seats, renders and 16-bolt studies."""
import sys
from itertools import product
from pathlib import Path
from PIL import Image, ImageChops
from evidence import sha, load
from end_clamp_layout import ROOT, WORK, COUNT, inputs, np
from end_clamp_load import VOID_MODES, WAVE_CORNERS, load_inputs, package
from end_clamp_overlay import diagram

VIEWS = 'installed elevation detail raking nuts end exploded access'.split()
ASSETS = {'source': 'blender/master/STRATOS_END_CLAMP_SOURCE.blend',
          'product': 'blender/production/STRATOS_END_CLAMP.blend'}
PARENTS = {'master': 'blender/master/STRATOS_MASTER.blend',
           'transfer': 'blender/production/STRATOS_TRANSFER.blend',
           'saddle': 'blender/production/STRATOS_SADDLE.blend',
           'collar': 'blender/production/STRATOS_COLLAR.blend',
           'lower_return': 'blender/production/STRATOS_RETURN.blend'}
REPORT = 'tests/validation/end_clamp.json'
SEATS_REPORT = 'tests/validation/end_clamp_seats.json'
STUDIES = ('cases', 'wave')


def files():
    paths = {p: WORK / Path(p).name for p in ASSETS.values()}
    paths[REPORT] = WORK / 'end_clamp.json'
    paths[SEATS_REPORT] = WORK / 'seats.json'
    for k in STUDIES:
        paths[f'tests/validation/end_clamp_{k}.json'] = WORK / (k + '.json')
    for v in VIEWS + ['fit']:
        paths[f'renders/end_clamp/{v}.png'] = WORK / (v + '.png')
    return paths


def expected_case_keys():
    keys = {f'ctrl10/2/12/64/idler/{sign}/nominal' for sign in (-1, 1)}
    for mm, sub, bands_list in [(5, 4, [16]), (3, 8, [36]), (2, 12, [64, 100]), (1.5, 12, [64])]:
        for void_mode in VOID_MODES:
            if mm != 2 and void_mode not in ('idler', 'output'):
                continue
            for bands in bands_list:
                if bands == 100 and void_mode not in ('idler', 'output'):
                    continue
                for sign in (-1, 1):
                    keys.add(f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/nominal')
                    if mm == 2 and bands == 64:
                        for tag in ('balanced', 'hot_proud', 'cold_recess', 'draw4.5', 'draw5.0'):
                            keys.add(f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/{tag}')
    return keys


def expected_wave_keys(wave_cases):
    draw_names = ('u4.5', 'c5.0', 'u5.0')
    coarse = {f'{vm}/12/{amp}/{dn}/{ph}/{sg}/{ck}'
              for vm, amp, dn, ph, sg, ck in product(
                  ('none', 'idler', 'output'), (5, 2), draw_names, range(8), (-1, 1), WAVE_CORNERS)}
    ref_keys = set()
    for vm in ('none', 'idler', 'output'):
        prev = {k: v for k, v in wave_cases.items() if k.startswith(f'{vm}/12/')}
        if not prev:
            continue
        for amp, dn in product((5, 2), draw_names):
            sub_prev = {k: v for k, v in prev.items() if k.startswith(f'{vm}/12/{amp}/{dn}/')}
            if not sub_prev:
                continue
            for pick in (
                min(sub_prev, key=lambda k: min(sub_prev[k]['pitch_N'])),
                min(sub_prev, key=lambda k: min(sub_prev[k]['pitch_N'][10:])),
                max(sub_prev, key=lambda k: sub_prev[k]['dry_fraction']),
                max(sub_prev, key=lambda k: max(sub_prev[k]['force_N'])),
                max(sub_prev, key=lambda k: sub_prev[k]['combined_MPa']),
                max(sub_prev, key=lambda k: sub_prev[k]['seat_MPa']),
            ):
                ref_keys.add(pick.replace('/12/', '/36/'))
    return coarse, ref_keys


def fit(mesh, seats_data, *, parent=None):
    assert mesh['inputs'] == inputs()
    if parent is None:
        for k, p in PARENTS.items():
            assert mesh[k] == sha(p), k
    else:
        assert mesh['master'] == parent['master_sha256']
        for k, p in PARENTS.items():
            if k != 'master':
                assert mesh[k] == parent['files'][p], k
    assert mesh['screened'] >= 1077 and mesh['intrusion_detected']
    assert mesh['longeron_clearance_mm'] > 12.0
    assert mesh['end_relief_um'] > 849.0
    for tag in ('fore', 'aft'):
        n_pairs, lo, hi = mesh['roots']['stratos_end_rail_' + tag]
        assert n_pairs == 210 and max(abs(lo), abs(hi)) < 1.0
        pack = mesh['packs'][tag]
        assert pack['count'] == 23 and not pack['hits'] and len(pack['removed']) == 44
    assert len(mesh['joints']) == COUNT
    for i, j in enumerate(mesh['joints']):
        assert j['index'] == i and j['face_pairs'] == 72 and j['max_error_um'] < 1.0
        assert min(j['bore_mm'][:2]) > 0.39 and j['bore_mm'][2] > 0.09
        assert abs(j['protrusion_mm'] - 2.0) < 0.01
    for i in range(COUNT):
        for tag in ('fore', 'aft'):
            assert not mesh['access'][f'end_{i}_{tag}']
        sw = mesh['sat_sweeps'][f'end_{i}']
        assert set(sw) == {'driver', 'socket', 'nut_and_socket', 'bolt'} and not any(sw.values()), (i, sw)
        assert mesh['fore_cooling_ceiling_mm'][f'end_{i}'] > 65.0
    assert len(mesh['fore_cooling_ceiling_mm']) == COUNT
    assert 65.0 < mesh['fore_cooling_ceiling_mm']['end_5'] < 67.0
    assert mesh['tool_controls'] == dict(sharp_blocked_mm=0.0, deep_socket_blocked_mm=0.0)
    # Indexed motion bounds for all 6 X- bolts (with primary installed!).
    em = mesh['end_motion']
    assert em['sequence']['clicks'] == 480 and len(em['sites']) == COUNT
    for i in range(COUNT):
        s = em['sites'][f'end_{i}']
        assert s['driver_um'] >= 50 and s['socket_um'] >= 100 and s['bore_um'] >= 40
        assert s['fore_shaft'][0] >= 1999 and s['aft_shaft'][0] >= 1999
        assert s['fore_bar'][0] >= 5000 and s['aft_bar'][0] >= 5000
        assert s['rotating_nut'][0] >= 1999
    # Verify all 10 idler collared bolts remain untouched against collar_motion.json.
    ref_motion = load('tests/validation/collar_motion.json')
    assert mesh['idler_motion'] == {k: ref_motion[k] for k in ('sites', 'sequence', 'inputs')}
    # Drop sweeps for saddle hardware remain clear.
    assert mesh['drop'] == {'stratos_' + n: {} for n in ('anchor_0', 'anchor_1', 'ring_0', 'ring_1', 'fork')}
    parts = mesh['parts']
    expected_parts = ({'stratos_end_rail_fore', 'stratos_end_rail_aft'} |
                      {f'stratos_end_clamp_{i}' for i in range(COUNT)} |
                      {f'stratos_end_lock_{i}' for i in range(COUNT)})
    assert set(parts) == expected_parts
    assert sum(o['triangles'] for o in parts.values()) == 6448
    mass = sum(o['kg'] for o in parts.values())
    assert 0.310 < mass < 0.325
    assert mesh['uv']['overlaps'] == 0 and mesh['uv']['minimum'] > 0 and 0.38 < mesh['uv']['area'] < 0.45
    # Verify 25 um bearing seat footprints.
    ec_seats = seats_data['end_clamp']
    assert ec_seats['product'] == mesh['product']
    assert len(ec_seats['seats']) == COUNT
    for i, s in enumerate(ec_seats['seats']):
        assert s['site'] == f'end_{i}' and 206000 < s['both'] < 208000


def mechanics(cases_bundle, wave_bundle, stage=False):
    ref_in = load_inputs(stage)
    assert cases_bundle['inputs'] == ref_in
    assert wave_bundle['inputs'] == ref_in
    cases = cases_bundle['cases']
    assert set(cases) == expected_case_keys()
    for k, v in cases.items():
        assert v['residual_N'] < 1e-4 and v['balance_N'] < 1e-3
        assert v['work_nJ'] < 1.0 and v['recovery_pm'] < 1.0
        nb = 10 if k.startswith('ctrl10/') else 16
        assert len(v['pitch_N']) == len(v['force_N']) == nb
        assert min(v['pitch_N']) >= 0 and min(v['force_N']) > 0
        assert v['peak_peel_MPa'] >= v['local_MPa'] > 0
        assert np.shape(v['tilt_mrad']) == (2, 3) and np.isfinite(v['tilt_mrad']).all()
    # Core engineering findings:
    # 1. Positive peel drops by ~59% (128.32 -> ~52.1 MPa) and stays damage-tolerant under X- void.
    ctrl_pos = cases['ctrl10/2/12/64/idler/1/nominal']
    end_pos = cases['end16/2/12/64/idler/1/nominal']
    end_pos_xv = cases['end16/2/12/64/output/1/nominal']
    end_pos_15 = cases['end16/1.5/12/64/idler/1/nominal']
    assert 128 < ctrl_pos['peak_peel_MPa'] < 129
    assert 51 < end_pos['peak_peel_MPa'] < 53
    assert abs(end_pos_xv['peak_peel_MPa'] - end_pos['peak_peel_MPa']) < 1.0
    assert abs(end_pos_15['peak_peel_MPa'] - end_pos['peak_peel_MPa']) < 1.0
    # 2. Reverse X- peel drops from ~82.8 to ~57-59 MPa, while Z- step-off remains ~104-105 MPa and lift persists.
    ctrl_rev = cases['ctrl10/2/12/64/idler/-1/nominal']
    end_rev = cases['end16/2/12/64/idler/-1/nominal']
    assert 105 < ctrl_rev['peak_peel_MPa'] < 106
    assert 104 < end_rev['peak_peel_MPa'] < 105.5
    assert end_rev['edge_peel_MPa']['X-'] < 62.0 < 82.0 < ctrl_rev['edge_peel_MPa']['X-']
    assert min(end_rev['seat_lift_mm']) > 0.44 and end_rev['tilt_mrad'][0][1] > 10.0
    # 2b. Hot proud thermal bounds across all 16 bolts.
    hp_out = cases['end16/2/12/64/output/1/hot_proud']
    assert 10000 < max(hp_out['force_N']) < 10100
    assert 90.0 < hp_out['seat_MPa'] < 92.0 and 505.0 < hp_out['combined_MPa'] < 509.0
    # 3. Negative control: discrete vertical M6 shoe hold-down bolts calibrated to 2.5 kN pry the split open.
    hd = cases_bundle['holddown_control']
    assert set(hd) == {'hd_draw_um', '0', '-1', '1'}
    assert 200.0 < hd['hd_draw_um'] < 300.0
    assert abs(hd['0']['mean_hd_bolt_N'] - 2500.0) < 1.0
    for sk in ('0', '-1', '1'):
        r = hd[sk]
        assert r['residual_N'] < 1e-4 and r['balance_N'] < 1e-3
        assert r['work_nJ'] < 1.0 and r['recovery_pm'] < 1.0
    assert hd['0']['peak_peel_MPa'] > 150.0 and hd['-1']['peak_peel_MPa'] > 170.0 and hd['1']['peak_peel_MPa'] > 180.0

    # Wave study checks: exact coarse + 36-element worst-case key sets.
    wcases = wave_bundle['cases']
    coarse, ref_keys = expected_wave_keys(wcases)
    assert len(coarse) == 3 * 2 * 3 * 8 * 2 * len(WAVE_CORNERS)
    assert set(wcases) == coarse | ref_keys
    for k, v in wcases.items():
        assert len(v['pitch_N']) == len(v['force_N']) == 16
        assert min(v['pitch_N']) >= 0 and min(v['force_N']) > 0
        assert 0 <= v['dry_fraction'] <= 1
        assert v['residual_N'] < 1e-4 and v['balance_N'] < 1e-3
        assert v['work_nJ'] < 1.0 and v['recovery_pm'] < 1.0
    # At +/-5 um and 36 elements/pitch, u4.5 and c5.0 collapse (<15 N), while +/-2 um u4.5 holds >600 N.
    w5_u45 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/5/u4.5/' in k]
    w5_c50 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/5/c5.0/' in k]
    w5_u50 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/5/u5.0/' in k]
    w2_u45 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/2/u4.5/' in k]
    w2_u50 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/2/u5.0/' in k]
    e5_u45 = [min(v['pitch_N'][10:]) for k, v in wcases.items() if '/36/5/u4.5/' in k]
    e2_u45 = [min(v['pitch_N'][10:]) for k, v in wcases.items() if '/36/2/u4.5/' in k]
    b2_u45 = [max(v['force_N']) for k, v in wcases.items() if '/36/2/u4.5/' in k]
    d2_u45 = [v['dry_fraction'] for k, v in wcases.items() if '/36/2/u4.5/' in k]
    assert min(w5_u45) < 5.0 and min(w5_c50) < 15.0
    assert min(w5_u50) > 200.0
    assert min(w2_u45) > 600.0 and min(w2_u50) > 1000.0
    assert min(e5_u45) > 350.0 and min(e2_u45) > 1100.0
    assert 8500.0 < max(b2_u45) < 8700.0 and max(d2_u45) < 0.08


def audit(stage, *, parent=None, replay=False):
    paths = {k: p if stage else ROOT / k for k, p in files().items()}
    mesh = load(paths[REPORT])
    seats_data = load(paths[SEATS_REPORT])
    for key, p in ASSETS.items():
        assert mesh[key] == sha(paths[p]), key
    if parent:
        assert mesh['master'] == parent['master_sha256']
        for k, p in PARENTS.items():
            if k != 'master':
                assert mesh[k] == parent['files'][p], k
        for name in ('flange_load', 'collar_motion', 'collar_seats', 'return'):
            p = f'tests/validation/{name}.json'
            assert parent['files'][p] == sha(p), p
    fit(mesh, seats_data, parent=parent)
    tables = {k: load(paths[f'tests/validation/end_clamp_{k}.json']) for k in STUDIES}
    mechanics(tables['cases'], tables['wave'], stage)
    directory = WORK if stage else ROOT / 'renders/end_clamp'
    for v in VIEWS:
        with Image.open(directory / (v + '.png')) as im:
            assert im.size == (1200, 900)
            im.verify()
    overlay = diagram(directory, mesh, tables['cases'], tables['wave'])
    with Image.open(directory / 'fit.png') as im:
        assert im.size == overlay.size and not ImageChops.difference(im.convert('RGB'), overlay).getbbox()
    if stage:
        assert (WORK / 'run.log').read_text().splitlines()[-9:] == VIEWS + ['OK']
    if replay:
        sys.path.insert(0, str(ROOT / 'builds/solver'))
        try:
            for k in STUDIES:
                assert package(k, stage) == tables[k], k
        finally:
            sys.path.pop(0)
    paths['tests/test_end_clamp.py'] = ROOT / 'tests/test_end_clamp.py'
    return {p: sha(f) for p, f in paths.items()}


def compare():
    a, b = load(WORK / 'end_clamp.json'), load(REPORT)
    for key in ASSETS:
        a.pop(key)
        b.pop(key)
    assert a == b
    sa, sb = load(WORK / 'seats.json'), load(SEATS_REPORT)
    assert sa['end_clamp']['seats'] == sb['end_clamp']['seats']
    for v in VIEWS + ['fit']:
        with Image.open(WORK / (v + '.png')) as x, Image.open(ROOT / f'renders/end_clamp/{v}.png') as y:
            assert x.size == y.size and not ImageChops.difference(x.convert('RGB'), y.convert('RGB')).getbbox()


if __name__ == '__main__':
    assert __debug__
    audit('--stage' in sys.argv, replay='--replay' in sys.argv)
    if '--compare' in sys.argv:
        compare()
    print('End clamp audit passed')
