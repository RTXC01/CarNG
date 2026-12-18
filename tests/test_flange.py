"""Paired replay, point-force, mesh and evidence regressions."""
from copy import deepcopy
from pathlib import Path
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from flange_audit import audit,geometry,mechanics,load,ROOT,np
from flange_load import (partition,clamps,solve_contact,BOLTS,STATIONS,X,PITCH,
                         F,R,study_grid,section)
sys.path.append(str(ROOT/'builds/solver'))


class Flange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh=load('tests/validation/flange.json')
        cls.data=load('tests/validation/flange_load.json')
        cls.baseline=load('tests/validation/saddle_load.json')

    def test_artifacts(self):
        audit(False)

    def test_component_recovery(self):
        B,wall,film=section(.043,components=True)
        k,stress=section(.043)
        np.testing.assert_allclose(np.linalg.solve(wall+film,B),stress,rtol=1e-10,atol=1e-7)
        np.testing.assert_allclose(B.T@stress,k,atol=1e-7)
        for m in (wall,film):
            self.assertGreater(min(np.linalg.eigvalsh(m)),0)

    def test_irregular_cells(self):
        axis=[-.22,-.064,-.048,-.026,.018,.036,.073,.22]
        intervals=[(1,sign,a,b) for sign in (-1,1) for a,b in zip(axis,axis[1:])]
        for width in (PITCH,2*F['head']):
            cells=list(partition(intervals,True,width))
            self.assertAlmostEqual(sum(w for _,w,j,lost,_ in cells if lost),R['defect_length'])
            for k,x in enumerate(np.tile(STATIONS-X,2)):
                patch=[(w,c) for i,w,j,lost,c in cells if j==k]
                self.assertAlmostEqual(sum(w for w,c in patch),width)
                self.assertAlmostEqual(sum(w*c for w,c in patch)/width,x)
            for k,(_,_,a,b) in enumerate(intervals):
                self.assertAlmostEqual(sum(w for i,w,*_ in cells if i==k),b-a)

    def test_both_clamp_limits_and_bare_edges(self):
        # Manufacture an exact mixed solution including a lifted seat,
        # unilateral bare edge, slack bolt and open flange.
        hardware=clamps(0,1)
        kb,km,preload,_=hardware
        gap=np.r_[-.0001,0.,0.,-.00003,np.linspace(-.0001,.0001,BOLTS)]
        t=np.maximum(preload+kb*gap[4:],0)
        c=np.maximum(preload-km*gap[4:],0)
        force=np.r_[0.,210.,756.,0.,t-c]
        h=1e-8*np.eye(len(force))+np.full((len(force),len(force)),1e-10)
        p,u,_,(a,b)=solve_contact(h,h@force+gap,hardware)
        for found,want in [(p,force),(u,gap),(a,t),(b,c)]:
            np.testing.assert_allclose(found,want,atol=1e-8)

    def test_preload(self):
        kb,km,p,_=clamps(0,1)
        self.assertAlmostEqual(p,6000)
        self.assertAlmostEqual((clamps(100,1)[2]-p)*(1/km+1/kb),30.8e-6)
        with self.assertRaises(AssertionError): clamps(-100,0.1)

    def test_reject_fit_faults(self):
        for fault in ('access','bore','seat','film','station'):
            mesh=deepcopy(self.mesh)
            if fault=='access': mesh['access']['upper_1_fore']=[]
            if fault=='bore': mesh['joints'][4]['bore_mm'][2]=0
            if fault=='seat': mesh['roots']['stratos_rail_upper_fore'][1]=-10
            if fault=='film': mesh['lower_relief_um']=0
            if fault=='station': mesh['joints'][8]['x_mm']+=.1
            with self.assertRaises(AssertionError): geometry(mesh)

    def test_reject_stale_loads(self):
        for key,field,value in [
            ('2_full_control_-1','peak_mm',[0.,0.]),('2_void_rail_-1','bare_gap_um',[1,5]),
            ('3_full_hot_+1','preload_N',6000),('5_full_rail_+1','pull_N',[0]*BOLTS),
            ('2_void_narrow_+1','edge_error_m',.01),('2_full_narrow_-1','local_peel_MPa',3)]:
            data=deepcopy(self.data)
            data['cases'][key][field]=value
            with self.assertRaises(AssertionError): mechanics(data,self.baseline)

    def test_recompute_damage(self):
        try: import scipy.sparse
        except ImportError: self.skipTest('Install local SciPy for solver replay')
        for key,r in study_grid(5,self.data['corner'],self.data['centroid'],True,2*F['head']):
            saved=self.data['cases'][key]
            for field in ('tilt_mrad','bare_N','bare_gap_um','local_peel_MPa','compression_N'):
                np.testing.assert_allclose(r[field],saved[field],rtol=1e-6,atol=1e-6)


if __name__=='__main__': unittest.main()
