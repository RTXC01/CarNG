"""Audit the integral internal cover ribs and lower-corner gusset assembly, renders and studies."""
import sys
from itertools import product
from pathlib import Path
from PIL import Image, ImageChops
from evidence import sha, load
from cover_ribs_layout import ROOT, WORK, CR_CFG, inputs, np
from cover_ribs_load import VOID_MODES, WAVE_CORNERS, load_inputs, package
from cover_ribs_overlay import diagram

VIEWS = 'installed elevation fore_inside aft_inside corner_detail raking section exploded'.split()
ASSETS = {'source': 'blender/master/STRATOS_COVER_RIBS_SOURCE.blend',
          'product': 'blender/production/STRATOS_COVER_RIBS.blend'}
PARENTS = {'master': 'blender/master/STRATOS_MASTER.blend',
           'transfer': 'blender/production/STRATOS_TRANSFER.blend',
           'saddle': 'blender/production/STRATOS_SADDLE.blend',
           'collar': 'blender/production/STRATOS_COLLAR.blend',
           'lower_return': 'blender/production/STRATOS_RETURN.blend',
           'end_clamp': 'blender/production/STRATOS_END_CLAMP.blend'}
REPORT = 'tests/validation/cover_ribs.json'
STUDIES = ('cases', 'wave')


def files():
    paths = {p: WORK / Path(p).name for p in ASSETS.values()}
    paths[REPORT] = WORK / 'cover_ribs.json'
    for k in STUDIES:
        paths[f'tests/validation/cover_ribs_{k}.json'] = WORK / (k + '.json')
    for v in VIEWS + ['fit']:
        paths[f'renders/cover_ribs/{v}.png'] = WORK / (v + '.png')
    return paths


def expected_case_keys():
    keys = set()
    for tag in ('ctrl_end16', 'gusset_only', 'ribs_only', 'narrow_flange', 'uncoupled'):
        for sign in (-1, 1):
            keys.add(f'{tag}/2/12/64/idler/{sign}/nominal')
    for mm, sub, bands_list in [(5, 4, [16]), (3, 8, [36]), (2, 12, [64, 100]), (1.5, 12, [64])]:
        for void_mode in VOID_MODES:
            if mm != 2 and void_mode not in ('idler', 'output'):
                continue
            for bands in bands_list:
                if bands == 100 and void_mode not in ('idler', 'output'):
                    continue
                for sign in (-1, 1):
                    keys.add(f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/nominal')
                    if mm == 2 and bands == 64:
                        for tag in ('balanced', 'hot_proud', 'cold_recess', 'draw4.5', 'draw5.0'):
                            keys.add(f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/{tag}')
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


def fit(mesh, *, parent=None):
    assert mesh['inputs'] == inputs()
    if parent is None:
        for k, p in PARENTS.items():
            assert mesh[k] == sha(p), k
    else:
        assert mesh['master'] == parent['master_sha256']
        for k, p in PARENTS.items():
            if k != 'master':
                assert mesh[k] == parent['files'][p], k
    assert mesh['screened'] >= 1090 and mesh['intrusion_detected']
    for tag in ('fore', 'aft'):
        n_r, lo_r, hi_r = mesh['rib_roots']['stratos_rib_grid_' + tag]
        assert n_r >= 120 and max(abs(lo_r), abs(hi_r)) < 1.0
        gg = mesh['gusset_gauges']['stratos_corner_gusset_' + tag]
        for gk, gcount in (('z_wall', 44), ('x_wall', 24), ('arc_wall', 40),
                           ('film', 50), ('x_film', 18), ('arc_film', 40)):
            assert gg[gk][0] == gcount and max(abs(gg[gk][1]), abs(gg[gk][2])) < 1.0, (tag, gk, gg[gk])
        pack = mesh['packs'][tag]
        assert pack['count'] == 25 and not pack['hits'] and len(pack['removed']) == 44
    gc = mesh['gear_clearance']
    assert gc['phases_checked'] == 96
    assert gc['rib_min_3d_mm'] >= CR_CFG['min_gear_axial_clearance'] * 1000.0
    assert gc['gusset_min_3d_mm'] >= CR_CFG['min_gear_radial_clearance'] * 1000.0
    parts = mesh['parts']
    expected_parts = {'stratos_rib_grid_fore', 'stratos_rib_grid_aft',
                      'stratos_corner_gusset_fore', 'stratos_corner_gusset_aft',
                      'stratos_corner_film'}
    assert set(parts) == expected_parts
    assert parts['stratos_rib_grid_fore']['triangles'] == parts['stratos_rib_grid_aft']['triangles']
    assert abs(parts['stratos_rib_grid_fore']['kg'] - parts['stratos_rib_grid_aft']['kg']) < 1e-5
    assert abs(parts['stratos_corner_gusset_fore']['kg'] - parts['stratos_corner_gusset_aft']['kg']) < 1e-5
    tot_tris = sum(o['triangles'] for o in parts.values())
    assert 2000 < tot_tris < 10000
    mass = sum(o['kg'] for o in parts.values())
    assert 0.90 < mass < 1.35
    assert mesh['uv']['overlaps'] == 0 and mesh['uv']['minimum'] > 0 and 0.15 < mesh['uv']['area'] < 0.85


def mechanics(cases_bundle, wave_bundle, stage_parents=False):
    ref_in = load_inputs(stage_parents)
    assert cases_bundle['inputs'] == ref_in
    assert wave_bundle['inputs'] == ref_in
    cases = cases_bundle['cases']
    assert set(cases) == expected_case_keys()
    for k, v in cases.items():
        assert v['residual_N'] < 1e-4 and v['balance_N'] < 1e-3
        assert v['work_nJ'] < 1.0 and v['recovery_pm'] < 1.0
        assert len(v['pitch_N']) == len(v['force_N']) == 16
        assert min(v['pitch_N']) >= 0 and min(v['force_N']) > 0
        assert v['peak_peel_MPa'] >= v['local_MPa'] > 0
        assert np.shape(v['tilt_mrad']) == (2, 3) and np.isfinite(v['tilt_mrad']).all()

    # Core engineering invariants:
    # 1. Zero-rib control matches end_clamp baseline (~52.1 pos, ~104.6 rev, ~10.5 mrad tilt).
    c_pos = cases['ctrl_end16/2/12/64/idler/1/nominal']
    c_rev = cases['ctrl_end16/2/12/64/idler/-1/nominal']
    r_pos = cases['ribbed16/2/12/64/idler/1/nominal']
    r_rev = cases['ribbed16/2/12/64/idler/-1/nominal']
    r_pos_15 = cases['ribbed16/1.5/12/64/idler/1/nominal']
    r_rev_15 = cases['ribbed16/1.5/12/64/idler/-1/nominal']
    r_xvo_p = cases['ribbed16/2/12/64/output/1/nominal']
    r_xvo_r = cases['ribbed16/2/12/64/output/-1/nominal']
    unc_r = cases['uncoupled/2/12/64/idler/-1/nominal']
    nf_r = cases['narrow_flange/2/12/64/idler/-1/nominal']
    ro_r = cases['ribs_only/2/12/64/idler/-1/nominal']
    go_r = cases['gusset_only/2/12/64/idler/-1/nominal']

    assert 51.0 < c_pos['peak_peel_MPa'] < 53.0 and 104.0 < c_rev['peak_peel_MPa'] < 105.5
    # 2. Ribbed + gusset cuts positive peel > 60% (< 20 MPa) and reverse peel > 60% (< 38 MPa).
    assert r_pos['peak_peel_MPa'] < 20.0 and r_rev['peak_peel_MPa'] < 38.0
    assert abs(r_pos_15['peak_peel_MPa'] - r_pos['peak_peel_MPa']) < 2.0
    assert abs(r_rev_15['peak_peel_MPa'] - r_rev['peak_peel_MPa']) < 2.0
    # 3. Damage tolerance under 60 mm X- output void.
    assert r_xvo_p['peak_peel_MPa'] < 22.0 and r_xvo_r['peak_peel_MPa'] < 40.0
    # 4. Fore idler tilt drops by > 75% (< 2.5 mrad composite, < 4.5 mrad uncoupled lower bound),
    #    and monotonic stiffness ordering: composite <= narrow_flange <= uncoupled < unribbed!
    assert r_pos['tilt_mrad'][0][1] < 2.5 and r_rev['tilt_mrad'][0][1] < 2.5
    assert r_rev['tilt_mrad'][0][1] < nf_r['tilt_mrad'][0][1] < unc_r['tilt_mrad'][0][1] < c_rev['tilt_mrad'][0][1]
    assert r_rev['peak_peel_MPa'] < nf_r['peak_peel_MPa'] < unc_r['peak_peel_MPa'] < c_rev['peak_peel_MPa']
    # 5. Ablation proof: ribs alone leave the unthickened corner spike (> 60 MPa) while gusset alone
    #    leaves unribbed idler tilt (> 9.5 mrad); only combining both resolves both simultaneously!
    assert ro_r['peak_peel_MPa'] > 60.0 and ro_r['tilt_mrad'][0][1] < 2.5
    assert go_r['tilt_mrad'][0][1] > 9.5 and go_r['peak_peel_MPa'] < 70.0
    # 6. Reverse vertical shoe pad lift drops > 45% (from ~0.456 mm to < 0.25 mm) but remains open.
    assert 0.15 < max(r_rev['seat_lift_mm']) < 0.25 < 0.44 < max(c_rev['seat_lift_mm'])
    # 7. Thermal hot proud bolt bounds remain safe (no overload from stiffer cover plates).
    hp = cases['ribbed16/2/12/64/output/1/hot_proud']
    assert 9800.0 < max(hp['force_N']) < 10300.0
    assert hp['seat_MPa'] < 95.0 and hp['combined_MPa'] < 520.0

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
    w5_u45 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/5/u4.5/' in k]
    w2_u45 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/2/u4.5/' in k]
    w2_u50 = [min(v['pitch_N']) for k, v in wcases.items() if '/36/2/u5.0/' in k]
    b2_u45 = [max(v['force_N']) for k, v in wcases.items() if '/36/2/u4.5/' in k]
    d2_u45 = [v['dry_fraction'] for k, v in wcases.items() if '/36/2/u4.5/' in k]
    assert 200.0 < min(w5_u45) < 400.0
    assert min(w2_u45) > 1000.0 and min(w2_u50) > 1400.0
    assert 8300.0 < max(b2_u45) < 8700.0 and max(d2_u45) < 0.05


def audit(stage, *, parent=None, replay=False):
    paths = {k: p if stage else ROOT / k for k, p in files().items()}
    mesh = load(paths[REPORT])
    for key, p in ASSETS.items():
        assert mesh[key] == sha(paths[p]), key
    if parent:
        assert mesh['master'] == parent['master_sha256']
        for k, p in PARENTS.items():
            if k != 'master':
                assert mesh[k] == parent['files'][p], k
        for name in ('flange_load', 'collar_seats', 'end_clamp_seats', 'end_clamp'):
            p = f'tests/validation/{name}.json'
            assert parent['files'][p] == sha(p), p
    fit(mesh, parent=parent)
    stage_parents = bool(stage and parent is not None)
    tables = {k: load(paths[f'tests/validation/cover_ribs_{k}.json']) for k in STUDIES}
    mechanics(tables['cases'], tables['wave'], stage_parents)
    directory = WORK if stage else ROOT / 'renders/cover_ribs'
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
                assert package(k, stage_parents) == tables[k], k
        finally:
            sys.path.pop(0)
    paths['tests/test_cover_ribs.py'] = ROOT / 'tests/test_cover_ribs.py'
    return {p: sha(f) for p, f in paths.items()}


def compare():
    a, b = load(WORK / 'cover_ribs.json'), load(REPORT)
    for key in ASSETS:
        a.pop(key)
        b.pop(key)
    assert a == b
    for v in VIEWS + ['fit']:
        with Image.open(WORK / (v + '.png')) as x, Image.open(ROOT / f'renders/cover_ribs/{v}.png') as y:
            assert x.size == y.size and not ImageChops.difference(x.convert('RGB'), y.convert('RGB')).getbbox()


if __name__ == '__main__':
    assert __debug__
    audit('--stage' in sys.argv, replay='--replay' in sys.argv)
    if '--compare' in sys.argv:
        compare()
    print('Cover ribs audit passed')
