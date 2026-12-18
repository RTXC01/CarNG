"""Mechanical identities, coupled regression and evidence corruption tests."""
from copy import deepcopy
from pathlib import Path
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from saddle import (section,support_flex,contact,load,np,ROOT,REPORT,solve,discretize)
from saddle_audit import validate, audit, compare_images, VIEWS
sys.path.append(str(ROOT/'builds/solver'))
MESH=load('tests/validation/saddle.json')
DATA=load(REPORT)
INSERT=load('tests/validation/transfer.json')
SUPPORT=load('tests/validation/support.json')


class Saddle(unittest.TestCase):
    def test_curved_return(self):
        k,stress=section(.043)
        np.testing.assert_allclose(k,k.T,atol=1e-8)
        np.testing.assert_allclose(stress@[1,0,-1,0],0,atol=1e-8)
        # A symmetric slope change gives no relative radial translation.
        self.assertAlmostEqual((stress@[0,1,0,1])[0],0,places=7)
        self.assertGreater(np.linalg.eigvalsh(k)[1],1000)
        np.testing.assert_allclose(k,section(.043,steps=256)[0],rtol=.001)
        no_shear=section(.043,False)[0]
        np.testing.assert_allclose(no_shear@[0,1,0,-1],0,atol=1e-8)
        self.assertGreater(np.linalg.norm(k@[0,1,0,-1]),1000)

    def test_anchor_motion(self):
        h=support_flex(1)
        self.assertGreater(min(np.linalg.eigvalsh(h)),0)
        self.assertLess(h[0,2],0)
        # Equal pad thrust in both directions produces no net mount motion.
        np.testing.assert_allclose(h@np.ones(4),support_flex(.01)@np.ones(4))

    def test_all_pressure_sets(self):
        h=support_flex(.1)
        h=np.kron(np.eye(2),h)[:6,:6]
        for bits in range(64):
            expected=100*((bits & (1<<np.arange(6)))>0)
            gap=np.where(expected,0,.0001)
            p,g=contact(h,h@expected-gap)
            np.testing.assert_allclose(p,expected,atol=1e-8)
            np.testing.assert_allclose(g,gap,atol=1e-11)

    def test_vertical_condensation(self):
        k,stress,u,g,restore=section(.043,seats=True)
        self.assertGreater(min(np.linalg.eigvalsh(g)),0)
        np.testing.assert_allclose(u[0],np.roll(u[1],2),atol=1e-12)
        np.testing.assert_allclose(u@[1,0,-1,0],0,atol=1e-12)
        # A common vertical load creates no radial jump at a symmetric split.
        self.assertAlmostEqual(float(restore[0]@[1,1]),0.,places=10)
        np.testing.assert_allclose(section(.043)[0],k)

    def test_reject_seat_faults(self):
        for name,value in [('shell_fore',-20),('shell_aft',20),('bond',0)]:
            faulty=deepcopy(MESH)
            faulty['shoe_faces'][name]['signed_um']=[value,value]
            with self.subTest(name=name),self.assertRaises(AssertionError):
                validate(faulty,DATA,INSERT,SUPPORT)

    def test_reject_stale_overlay(self):
        from tempfile import TemporaryDirectory
        from PIL import Image
        with TemporaryDirectory() as tmp:
            a,b=Path(tmp)/'a',Path(tmp)/'b'
            for path in (a,b):
                path.mkdir()
                for view in [*VIEWS,'clearance']:
                    Image.new('RGB',(3,3)).save(path/(view+'.png'))
            compare_images(a,b)
            Image.new('RGB',(3,3),'white').save(a/'clearance.png')
            with self.assertRaisesRegex(AssertionError,'clearance'): compare_images(a,b)

    def test_reject_mismatched_trials(self):
        for case,key,value in [('balanced_free','fore_fraction',.51),('below_free','scale',1),
                               ('above_free','approach_um',[0]*4),('fork','shoe_N',[0,0]),
                               ('balanced','peak_mm',[1,1]),('share_high','pad_N',[0]*4)]:
            faulty=deepcopy(DATA)
            faulty['cases']['2_'+case+'_+1'][key]=value
            with self.subTest(case=case),self.assertRaises(AssertionError):
                validate(MESH,faulty,INSERT,SUPPORT)

    def test_registered_assets(self):
        files=audit(INSERT,SUPPORT,False)
        self.assertEqual(len(files),15)

    def test_fresh_bias(self):
        try: import scipy.sparse
        except ImportError: self.skipTest('Install local SciPy for solver replay')
        system=discretize(5,.043)
        trials=['fork','free','balanced','balanced_free','below','above','below_free','above_free']
        for name,sign,data in solve(system,.043,DATA['centroid_mm']*.001,True,.1,trials):
            self.assertEqual(data,DATA['cases'][f'5_{name}_{sign:+}'])

    def test_reject_fit_faults(self):
        for key,value in [('transfer','wrong'),('cv_margin_mm',5),('sweep_triangles',1),
                          ('pad_gap_um',[[0,0]]*4),('tube_sweep_reserve_mm',0),('anchors',[])]:
            with self.subTest(key=key),self.assertRaises(AssertionError):
                validate({**MESH,key:value},DATA,INSERT,SUPPORT)

    def test_reject_unphysical_reactions(self):
        for key,value in [('pad_N',[-10,0,0,0]),('gap_um',[1,1,1,1]),
                          ('peak_shear_MPa',0),('peak_mm',[5,5]),('work_error_J',1),
                          ('clamp_min_N',0),('imbalance_N',.01)]:
            faulty=deepcopy(DATA)
            faulty['cases']['2_fork_+1'][key]=value
            with self.subTest(key=key),self.assertRaises(AssertionError):
                validate(MESH,faulty,INSERT,SUPPORT)


if __name__=='__main__': unittest.main()
