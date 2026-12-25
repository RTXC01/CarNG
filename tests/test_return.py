"""Regression, virtual-work and evidence rejection tests for the lower joint."""
import unittest,sys
from pathlib import Path
from copy import deepcopy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from return_audit import audit,fit,mechanics,grid_check,load,REPORT,STUDIES,np
from return_layout import A,B,LEFT,RIGHT,depth,DROP,BREAK,X
from return_load import strip
from saddle import section,T


class LowerReturn(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh=load(REPORT)
        cls.tables={k:load(f'tests/validation/return_{k}.json') for k in STUDIES}
        cls.corner=load('tests/validation/flange_load.json')['corner']

    def test_artifacts(self):
        audit(False)

    def test_taper(self):
        x=[A-.001,A,(A+LEFT)/2,LEFT,X-.032,X+.032,RIGHT,(B+RIGHT)/2,B,B+.001]
        np.testing.assert_allclose(depth(x),DROP*np.array([0,0,.5,1,1,1,1,.5,0,0]),atol=1e-14)
        self.assertAlmostEqual(strip(self.corner,DROP)[-1],T+DROP-2*BREAK)

    def test_zero_drop_matches_original(self):
        ref=section(self.corner,seats=True)
        for stiff in (True,False):
            for a,b in zip(strip(self.corner,0,stiff)[:-1],ref,strict=True):
                np.testing.assert_allclose(a,b,rtol=1e-10,atol=1e-10)

    def test_work_and_rigid_shift(self):
        for h in np.linspace(0,DROP,7):
            k,f,u,g,r,b=strip(self.corner,h)
            np.testing.assert_allclose(k,k.T,atol=1e-8)
            np.testing.assert_allclose(k@[1,0,-1,0],0,atol=1e-8)
            self.assertGreater(np.linalg.eigvalsh(g).min(),0)
            q=np.array([.0001,.001,-.00015,.002])
            force=f@q
            self.assertAlmostEqual((k@q)[0],force[1])
            self.assertAlmostEqual((k@q)[2],force[1])
            self.assertGreater(q@k@q,0)
            np.testing.assert_allclose(u[0],u[1,[2,3,0,1]],atol=1e-12)

    def test_reject_stale_or_interfering_mesh(self):
        for path,value in [(('inputs','scripts/blender/lower_return.py'),'old'),
                           (('collar',),'other'),(('film_height','error_um'),[-2,0]),
                           (('gauges','stratos_return_fore','ramp_film','error_um'),[0,2]),
                           (('relief_mm','stratos_return_fore','shell_mm'),0.0),
                           (('relief_mm','stratos_return_aft','outboard_mm'),0.5),
                           (('relief_mm','stratos_return_fore','inboard_mm'),0.2),
                           (('relief_mm','stratos_return_aft','step_wall_mm'),1.0),
                           (('film_channel_mm',),0.85),
                           (('bracket_end_verts',),4),
                           (('drop','stratos_fork'),{'shoe':.01}),
                           (('packs','aft','hits'),{'idler':0.}),
                           (('tools','sites','lower_0','fore_bar'),[0,'fork'])]:
            m=deepcopy(self.mesh)
            target=m
            for key in path[:-1]: target=target[key]
            target[path[-1]]=value
            with self.assertRaises(AssertionError): fit(m)

    def test_reject_lost_or_false_reserve(self):
        for group,key,field,value in [
            ('cases','step/24/64/0/-1/wave5','pitch_N',[1]*10),
            ('paired','36/100/low/1/wave','dry_stations',[0,0]),
            ('paired','24/64/low/-1/wave','pitch_N',[0]*10),
            ('cases','step/12/64/1/1/nominal','peak_peel_MPa',80)]:
            tables=deepcopy(self.tables)
            tables[group]['cases'][key][field]=value
            with self.assertRaises(AssertionError): mechanics(**tables)
        for group in STUDIES:
            tables=deepcopy(self.tables)
            tables[group]['inputs']['scripts/automation/return_load.py']='stale'
            with self.assertRaises(AssertionError): mechanics(**tables)
            tables=deepcopy(self.tables)
            first=next(iter(tables[group]['cases']))
            del tables[group]['cases'][first]
            with self.assertRaises(AssertionError): mechanics(**tables)

    def test_reject_stale_or_altered_grid(self):
        grid=load('tests/validation/return_grid.json')
        grid_check(grid)
        for edit in [lambda g: g['inputs'].__setitem__('engineering/powertrain/return.json','old'),
                     lambda g: g['cases']['1/36/-50/1/phase4/low'].__setitem__('pitch_N',[220.]*10),
                     lambda g: g['cases']['0/12/-50/-1/phase4/low'].__setitem__('dry_fraction',-0.1),
                     lambda g: g['cases'].__setitem__('0/36/0/1/wave/low',g['cases']['0/12/0/1/wave/low']),
                     lambda g: g['cases'].pop('0/12/0/1/wave/low')]:
            bad=deepcopy(grid)
            edit(bad)
            with self.assertRaises(AssertionError): grid_check(bad)


if __name__=='__main__': unittest.main()
