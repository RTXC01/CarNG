"""Unit, mechanics, determinism and fault-injection tests for the X- output-end collared rail."""
import unittest, sys
from pathlib import Path
from copy import deepcopy
from PIL import Image, ImageChops

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts/automation'))
from end_clamp_audit import audit, fit, mechanics, load, diagram, REPORT, SEATS_REPORT, STUDIES, ROOT, np
from end_clamp_layout import X_END, X_BOLT, X_OUT, Z_LO, Z_HI, ZC, STATIONS_Z, COUNT, PITCH
from end_clamp_load import rail_beam, wave_field, pitch_compression, assemble_end, flexible_end, run_end


class EndClamp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = load(REPORT)
        cls.seats = load(SEATS_REPORT)
        cls.tables = {k: load(f'tests/validation/end_clamp_{k}.json') for k in STUDIES}

    def test_artifacts(self):
        audit(False)

    def test_layout_invariants(self):
        self.assertEqual(len(STATIONS_Z), COUNT)
        np.testing.assert_allclose(np.diff(STATIONS_Z), PITCH, atol=1e-14)
        self.assertAlmostEqual(STATIONS_Z.mean(), ZC, places=12)
        self.assertAlmostEqual(Z_HI - Z_LO, COUNT * PITCH, places=12)
        self.assertAlmostEqual(X_END, -0.331, places=12)
        self.assertAlmostEqual(X_BOLT, -0.341, places=12)
        self.assertAlmostEqual(X_OUT, -0.350, places=12)

    def test_rail_beam_symmetry_and_rigid_modes(self):
        nn = 25
        span = COUNT * PITCH
        k = rail_beam(nn, span, 0.65)
        np.testing.assert_allclose(k, k.T, atol=1e-6)
        eigs = np.linalg.eigvalsh(k)
        # Free beam in (w, twist, slope) has exactly 3 zero rigid modes: w=1, twist=1, w=z with slope=1.
        self.assertLess(abs(eigs[2]), 1e-5)
        self.assertGreater(eigs[3], 1.0)
        z = np.linspace(-span / 2, span / 2, nn)
        rigid_w = np.zeros(3 * nn); rigid_w[0::3] = 1.0
        rigid_t = np.zeros(3 * nn); rigid_t[1::3] = 1.0
        rigid_r = np.zeros(3 * nn); rigid_r[0::3] = z; rigid_r[2::3] = 1.0
        for mode in (rigid_w, rigid_t, rigid_r):
            self.assertLess(np.linalg.norm(k @ mode), 1e-6)

    def test_10bolt_control_matches_return_cases(self):
        ret = load('tests/validation/return_cases.json')['cases']
        ec = self.tables['cases']['cases']
        for sign in (-1, 1):
            a = ret[f'step/12/64/1/{sign}/nominal']
            b = ec[f'ctrl10/2/12/64/idler/{sign}/nominal']
            self.assertAlmostEqual(a['peak_peel_MPa'], b['peak_peel_MPa'], places=3)
            self.assertAlmostEqual(a['local_MPa'], b['local_MPa'], places=3)
            np.testing.assert_allclose(a['tilt_mrad'], b['tilt_mrad'], atol=1e-4)
            np.testing.assert_allclose(a['pitch_N'], b['pitch_N'], atol=5e-2)

    def test_wave_field_and_pitch_partition(self):
        grids = [np.linspace(-0.07, 0.07, 61), np.linspace(-0.07, 0.07, 61), np.linspace(-0.084, 0.084, 73)]
        w0 = wave_field(grids, 5e-6, 0)
        w4 = wave_field(grids, 5e-6, 4)
        np.testing.assert_allclose(w0, -w4, atol=1e-18)
        face_rows = [np.ones((61, 2)), np.ones((61, 2)), np.ones((73, 2))]
        pitches = pitch_compression(face_rows, 12)
        self.assertEqual(len(pitches), 16)
        self.assertAlmostEqual(pitches.sum(), sum(r.sum() for r in face_rows), places=10)

    def test_live_coarse_solver_replays_saved_equilibrium(self):
        sys.path.insert(0, str(ROOT / 'builds/solver'))
        try:
            ref = load('tests/validation/flange_load.json')
            idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
            end_lands = self.seats['end_clamp']['seats']
            a = assemble_end(5, ref['corner'], 'output', 4, 0.65, include_end_rail=True)
            pads = flexible_end(a, idler_lands, end_lands, 16, 48, 32)
            v = run_end(a, pads, ref['centroid'], 1, temp=0, draw_N=4000., fit=0., share=.55)
            saved = self.tables['cases']['cases']['end16/5/4/16/output/1/nominal']
            self.assertEqual(v, saved)
            self.assertLess(v['residual_N'], 1e-4)
            self.assertLess(v['balance_N'], 1e-3)
            self.assertLess(v['work_nJ'], 1.0)
            self.assertLess(v['recovery_pm'], 1.0)
        finally:
            sys.path.pop(0)

    def test_reject_tampered_overlay(self):
        im = diagram(ROOT / 'renders/end_clamp', self.mesh, self.tables['cases'], self.tables['wave'])
        with Image.open(ROOT / 'renders/end_clamp/fit.png') as saved:
            self.assertIsNone(ImageChops.difference(im, saved.convert('RGB')).getbbox())
            bad = saved.convert('RGB').copy()
            r, g, b = bad.getpixel((10, 10))
            bad.putpixel((10, 10), ((r + 1) % 256, g, b))
            self.assertIsNotNone(ImageChops.difference(im, bad).getbbox())

    def test_reject_stale_or_interfering_mesh(self):
        for path, value in [
            (('inputs', 'scripts/blender/end_clamp.py'), 'stale'),
            (('lower_return',), 'other'),
            (('longeron_clearance_mm',), 5.0),
            (('end_relief_um',), 500.0),
            (('roots', 'stratos_end_rail_fore'), [210, -2.0, 0.0]),
            (('joints', 0, 'max_error_um'), 2.5),
            (('access', 'end_0_fore'), ['Main longeron']),
            (('sat_sweeps', 'end_2', 'driver'), {'Main longeron': 10.0}),
            (('sat_sweeps', 'end_2', 'nut_and_socket'), {'driver': 0.0}),
            (('fore_cooling_ceiling_mm', 'end_5'), 40.0),
            (('end_motion', 'sites', 'end_5', 'fore_bar'), [200, 'Cooling run']),
            (('packs', 'fore', 'hits'), {'stratos_stepped_shoe': 0.0}),
            (('drop', 'stratos_fork'), {'stratos_end_rail_fore': 0.01}),
            (('uv', 'overlaps'), 1),
        ]:
            m = deepcopy(self.mesh)
            target = m
            for key in path[:-1]:
                target = target[key]
            target[path[-1]] = value
            with self.assertRaises(AssertionError):
                fit(m, self.seats)
        bad_seats = deepcopy(self.seats)
        bad_seats['end_clamp']['seats'][0]['both'] = 100000
        with self.assertRaises(AssertionError):
            fit(self.mesh, bad_seats)

    def test_reject_stale_or_altered_loads(self):
        for bundle_key in ('cases', 'wave'):
            t = deepcopy(self.tables)
            t[bundle_key]['inputs']['engineering/powertrain/end_clamp.json'] = 'stale'
            with self.assertRaises(AssertionError):
                mechanics(t['cases'], t['wave'])
            t = deepcopy(self.tables)
            first = next(iter(t[bundle_key]['cases']))
            del t[bundle_key]['cases'][first]
            with self.assertRaises(AssertionError):
                mechanics(t['cases'], t['wave'])
        # Tamper peel benefit, hot_proud demand, or negative holddown control & its equilibrium.
        t = deepcopy(self.tables)
        t['cases']['cases']['end16/2/12/64/idler/1/nominal']['peak_peel_MPa'] = 120.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['cases']['end16/2/12/64/output/1/hot_proud']['seat_MPa'] = 150.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['holddown_control']['-1']['peak_peel_MPa'] = 40.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['holddown_control']['-1']['balance_N'] = 10.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        t['cases']['holddown_control']['0']['mean_hd_bolt_N'] = 280.0
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        # Tamper wave reserve or hot-bolt ceiling.
        t = deepcopy(self.tables)
        for k in list(t['wave']['cases']):
            if '/36/5/u4.5/' in k:
                t['wave']['cases'][k]['pitch_N'] = [500.0] * 16
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])
        t = deepcopy(self.tables)
        for k in list(t['wave']['cases']):
            if '/36/2/u4.5/' in k:
                t['wave']['cases'][k]['force_N'] = [12000.0] * 16
        with self.assertRaises(AssertionError):
            mechanics(t['cases'], t['wave'])


if __name__ == '__main__':
    unittest.main()
