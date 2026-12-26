"""Unit, mechanics, determinism and fault-injection tests for cover ribs and lower-corner gusset."""
import unittest, sys
from pathlib import Path
from copy import deepcopy
from PIL import Image, ImageChops

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts/automation'))
from cover_ribs_audit import audit, fit, mechanics, load, diagram, REPORT, STUDIES, ROOT, np
from cover_ribs_layout import (RIB_W, RIB_H, WALL_INNER_Y, RIB_TIP_Y, GEAR_HALF_FACE,
                               GUSSET_T, GUSSET_DEP, GUSSET_X_FULL, GUSSET_Z_FULL,
                               FLAT_HALF_X, FLAT_HALF_Z, rib_segments)
from cover_ribs_load import rib_section, rib_stiffness_matrix, dual_strip, inward_strip, assemble_ribbed, run_ribbed
from return_load import strip as ext_strip
from end_clamp_load import flexible_end
from saddle import section as stock_section
from housing import plate as orig_plate
from joints import REINFORCEMENT as R


class CoverRibs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = load(REPORT)
        cls.tables = {k: load(f'tests/validation/cover_ribs_{k}.json') for k in STUDIES}

    def test_artifacts(self):
        audit(False)

    def test_layout_invariants(self):
        segs = rib_segments()
        self.assertEqual(len(segs), 34)
        self.assertAlmostEqual(RIB_W, 0.006, places=12)
        self.assertAlmostEqual(RIB_H, 0.016, places=12)
        self.assertAlmostEqual(WALL_INNER_Y - RIB_TIP_Y, RIB_H, places=12)
        self.assertAlmostEqual(RIB_TIP_Y - GEAR_HALF_FACE, 0.006, places=12)
        self.assertAlmostEqual(GUSSET_T, 0.006, places=12)
        self.assertAlmostEqual(GUSSET_DEP, 0.014, places=12)
        for p0, p1 in segs:
            self.assertGreater(np.hypot(p1[0] - p0[0], p1[1] - p0[1]), 0.002)
            for px, pz in (p0, p1):
                self.assertLessEqual(abs(px), FLAT_HALF_X + 1e-9)
                self.assertLessEqual(abs(pz), FLAT_HALF_Z + 1e-9)

    def test_rib_section_monotonicity_and_rigid_modes(self):
        ei_comp, gj_c, kga_c = rib_section(RIB_W, RIB_H, 0.042, composite=True)
        ei_nar, _, _ = rib_section(RIB_W, RIB_H, 0.024, composite=True)
        ei_unc, gj_u, kga_u = rib_section(RIB_W, RIB_H, 0.0, composite=False)
        self.assertGreater(ei_comp, ei_nar)
        self.assertGreater(ei_nar, ei_unc)
        self.assertAlmostEqual(gj_c, gj_u, places=10)
        self.assertAlmostEqual(kga_c, kga_u, places=10)

        # Verify assembled K_rib is symmetric PSD and annihilates all 3 plate rigid-body modes
        # (w=1, w=x with gx=1, w=z with gz=1).
        ref = load('tests/validation/flange_load.json')
        captured = {}
        def cap(pts, grid, tr):
            captured['pts'] = pts; captured['grid'] = grid; captured['tr'] = tr
        orig_plate(0.005, ref['corner'], R['outer_flare']['foot_radius'], capture=cap)
        k_rib = rib_stiffness_matrix(captured['pts'], captured['grid'], captured['tr'], rib_segments())
        k_max = float(abs(k_rib).max())
        self.assertLess(abs(k_rib - k_rib.T).max() / k_max, 1e-13)
        pts, tr = captured['pts'], captured['tr']
        n_c = tr.shape[1]
        # Recover exact (x, z) of every condensed DOF from tr's linear rigid-disk transform.
        u_w = np.zeros(n_c); u_w[0::3] = 1.0
        self.assertLess(np.linalg.norm(k_rib @ u_w) / k_max, 1e-13)
        from transfer import AXES, S
        from joints import locations, CENTER, J
        centers = np.vstack([AXES, locations()]) - CENTER[::2]
        radii = [R['outer_flare']['foot_radius'], S['idler_flare']['foot_radius'],
                 R['outer_flare']['foot_radius']] + [J['boss_radius']] * 8
        outside = np.ones(len(pts), bool)
        for p_c, rad in zip(centers, radii):
            outside &= np.linalg.norm(pts - p_c, axis=1) > rad
        coords = np.vstack([centers, pts[outside]])
        assert len(coords) * 3 == n_c
        u_x = np.zeros(n_c); u_x[0::3] = coords[:, 0]; u_x[1::3] = 1.0
        u_z = np.zeros(n_c); u_z[0::3] = coords[:, 1]; u_z[2::3] = 1.0
        self.assertLess(np.linalg.norm(k_rib @ u_x) / k_max, 1e-13)
        self.assertLess(np.linalg.norm(k_rib @ u_z) / k_max, 1e-13)
        # Check positive semidefiniteness on random test vectors.
        rng = np.random.default_rng(42)
        for _ in range(10):
            v = rng.standard_normal(n_c)
            self.assertGreaterEqual(float(v @ (k_rib @ v)), -1e-7)

    def test_inward_strip_zero_extra_matches_stock_section(self):
        ref = load('tests/validation/flange_load.json')
        c0 = stock_section(ref['corner'], seats=True)
        c1 = inward_strip(ref['corner'], 0.0)
        for a, b in zip(c0, c1[:5]):
            np.testing.assert_allclose(a, b, atol=1e-9, rtol=1e-9)
        # Exterior-only dual_strip reproduces return_load.strip identically.
        ce_ref = ext_strip(ref['corner'], 0.006, True)
        ce_dual = dual_strip(ref['corner'], 0.006, 0.0)
        for a, b in zip(ce_ref, ce_dual):
            np.testing.assert_allclose(a, b, atol=1e-9, rtol=1e-9)
        # Thickening inward by 6 mm widens film land by +6 mm and stiffens split section.
        c6 = inward_strip(ref['corner'], GUSSET_T)
        self.assertAlmostEqual(c6[5] - c1[5], GUSSET_T, places=12)
        self.assertGreater(np.trace(c6[0]), np.trace(c1[0]))

    def test_zero_rib_control_matches_end_clamp_cases(self):
        ec = load('tests/validation/end_clamp_cases.json')['cases']
        cr = self.tables['cases']['cases']
        for sign in (-1, 1):
            a = ec[f'end16/2/12/64/idler/{sign}/nominal']
            b = cr[f'ctrl_end16/2/12/64/idler/{sign}/nominal']
            self.assertAlmostEqual(a['peak_peel_MPa'], b['peak_peel_MPa'], places=3)
            self.assertAlmostEqual(a['local_MPa'], b['local_MPa'], places=3)
            np.testing.assert_allclose(a['tilt_mrad'], b['tilt_mrad'], atol=1e-4)
            np.testing.assert_allclose(a['pitch_N'], b['pitch_N'], atol=5e-2)

    def test_live_coarse_solver_replays_saved_equilibrium(self):
        sys.path.insert(0, str(ROOT / 'builds/solver'))
        try:
            ref = load('tests/validation/flange_load.json')
            idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
            end_lands = load('tests/validation/end_clamp_seats.json')['end_clamp']['seats']
            a = assemble_ribbed(5, ref['corner'], 'output', 4, 0.65)
            pads = flexible_end(a, idler_lands, end_lands, 16, 48, 32)
            v = run_ribbed(a, pads, ref['centroid'], -1, temp=0, draw_N=4000., fit=0., share=.55)
            saved = self.tables['cases']['cases']['ribbed16/5/4/16/output/-1/nominal']
            self.assertEqual(v, saved)
            self.assertLess(v['residual_N'], 1e-4)
            self.assertLess(v['balance_N'], 1e-3)
            self.assertLess(v['work_nJ'], 1.0)
            self.assertLess(v['recovery_pm'], 1.0)
        finally:
            sys.path.pop(0)

    def test_reject_tampered_overlay(self):
        im = diagram(ROOT / 'renders/cover_ribs', self.mesh, self.tables['cases'], self.tables['wave'])
        with Image.open(ROOT / 'renders/cover_ribs/fit.png') as saved:
            self.assertIsNone(ImageChops.difference(im, saved.convert('RGB')).getbbox())
            bad = saved.convert('RGB').copy()
            r, g, b = bad.getpixel((10, 10))
            bad.putpixel((10, 10), ((r + 1) % 256, g, b))
            self.assertIsNotNone(ImageChops.difference(im, bad).getbbox())

    def test_reject_stale_or_interfering_mesh(self):
        for path, value in [
            (('inputs', 'scripts/blender/cover_ribs.py'), 'stale'),
            (('end_clamp',), 'other'),
            (('rib_roots', 'stratos_rib_grid_fore'), [193, -2.0, 0.0]),
            (('gusset_gauges', 'stratos_corner_gusset_aft', 'film'), [50, 0.0, 1.5]),
            (('gusset_gauges', 'stratos_corner_gusset_fore', 'arc_wall'), [40, 0.0, 1.5]),
            (('gusset_gauges', 'stratos_corner_gusset_aft', 'x_film'), [18, -1.5, 0.0]),
            (('gusset_gauges', 'stratos_corner_gusset_fore', 'arc_film'), [40, 0.0, 1.5]),
            (('gear_clearance', 'phases_checked'), 48),
            (('gear_clearance', 'rib_min_3d_mm'), 3.0),
            (('gear_clearance', 'gusset_min_3d_mm'), 5.0),
            (('packs', 'fore', 'count'), 23),
            (('packs', 'aft', 'hits'), {'stratos_output_rotor': 0.0}),
            (('intrusion_detected',), False),
            (('uv', 'overlaps'), 1),
        ]:
            m = deepcopy(self.mesh)
            target = m
            for key in path[:-1]:
                target = target[key]
            target[path[-1]] = value
            with self.assertRaises(AssertionError):
                fit(m)

    def test_reject_stale_or_altered_loads(self):
        for bundle_key in ('cases', 'wave'):
            t = deepcopy(self.tables)
            t[bundle_key]['inputs']['engineering/powertrain/cover_ribs.json'] = 'stale'
            with self.assertRaises(AssertionError):
                mechanics(t['cases'], t['wave'])
            t = deepcopy(self.tables)
            first = next(iter(t[bundle_key]['cases']))
            del t[bundle_key]['cases'][first]
            with self.assertRaises(AssertionError):
                mechanics(t['cases'], t['wave'])
        # Tamper ribbed peel benefit, tilt monotonicity, ablation, lift, or wave reserve.
        t = deepcopy(self.tables)
        t['cases']['cases']['ribbed16/2/12/64/idler/-1/nominal']['peak_peel_MPa'] = 80.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['cases']['ribbed16/2/12/64/idler/-1/nominal']['tilt_mrad'][0][1] = 8.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['cases']['ribs_only/2/12/64/idler/-1/nominal']['peak_peel_MPa'] = 25.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        for k in list(t['wave']['cases']):
            if '/36/2/u4.5/' in k:
                t['wave']['cases'][k]['pitch_N'] = [100.0] * 16
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        for k in list(t['wave']['cases']):
            if '/36/5/u4.5/' in k:
                t['wave']['cases'][k]['pitch_N'] = [0.0] * 16
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])


if __name__ == '__main__':
    unittest.main()
