"""Paired replay, point-force, mesh and evidence regressions."""
from copy import deepcopy
from pathlib import Path
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from flange_audit import audit,geometry,mechanics,service,load,ROOT,np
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
        _,_,_,arm=clamps(0,1)
        h=np.kron(np.eye(3),arm)+np.full((9,9),1e-10)
        force=np.array([0.,210.,756.,0.,0.,297.,1200.,345.,0.])
        gap=np.where(force>0,0.,-.00003)
        p,u,_=solve_contact(h,h@force+gap)
        np.testing.assert_allclose(p,force,atol=1e-8)
        np.testing.assert_allclose(u,gap,atol=1e-12)

    def test_differential_face_loading(self):
        from flange_load import LEGS
        np.testing.assert_allclose(LEGS@[1000,500,500],0,atol=1e-12)
        np.testing.assert_allclose(LEGS@[1000,1000,0],[0,0,4.75],atol=1e-12)
        broad=clamps(0,1)[-1]
        narrow=clamps(0,1,2*F['head'])[-1]
        for matrix in (broad,narrow,narrow-broad):
            self.assertGreater(min(np.linalg.eigvalsh(matrix)),0)
        self.assertNotEqual(broad[1,1],broad[2,2])

    def test_reject_bad_service(self):
        for fault in ('bit','nut','rotor','primary'):
            record=load('tests/validation/flange_service.json')
            if fault=='bit': record['sharp_bit']={}
            if fault=='nut': record['access']['upper_1']['nut_out']={'rail':.4}
            if fault=='rotor': record['packs']['aft']['rotors']={'idler':.01}
            if fault=='primary': record['access']['upper_3']['primary']['primary']=67
            with self.assertRaises(AssertionError): service(record,self.mesh)

    def test_preload(self):
        kb,km,p,_=clamps(0,1)
        self.assertAlmostEqual(p,6000)
        self.assertAlmostEqual((clamps(100,1)[2]-p)*(1/km+1/kb),30.8e-6)
        with self.assertRaises(AssertionError): clamps(-100,0.1)

    def test_mesh_contact(self):
        from flange_load import seat_response
        rows=load('tests/validation/flange_service.json')['lands']['lower_0_aft']['rows']
        area=sum(rows)*.025**2
        pressure,fraction,_=seat_response(rows,6000,0.)
        self.assertAlmostEqual(pressure,6000/area)
        self.assertEqual(fraction,1.)
        self.assertEqual(seat_response(rows,0,.03),(0.,0.,0.))
        p,f,c=seat_response(rows,200,.01)
        self.assertLess(f,1.)
        self.assertGreater(c,0.)
        self.assertGreater(p,200/area)
        np.testing.assert_allclose(seat_response(rows[::-1],200,-.01),(p,f,-c))

    def test_replay_roundoff(self):
        from flange_load import compare_replay
        sample={'cases':{'trial':{'work_error_J':1e-11,'peak_mm':[1.,2.]}}}
        changed=deepcopy(sample)
        trial=changed['cases']['trial']
        trial['work_error_J']+=6.4e-14
        compare_replay(sample,changed)
        trial['work_error_J']+=1e-11
        with self.assertRaises(AssertionError): compare_replay(sample,changed)
        trial['work_error_J']=1e-11
        trial['peak_mm'][0]+=1e-14
        with self.assertRaises(AssertionError): compare_replay(sample,changed)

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
            ('2_void_narrow_relaxed_-1','margin_N',120),('2_full_rail_+1','prying_Nm',[0]*BOLTS),
            ('2_full_control_-1','peak_mm',[0.,0.]),('2_void_rail_-1','bare_gap_um',[1,5]),
            ('3_full_hot_+1','preload_N',6000),('5_full_rail_+1','pull_N',[0]*BOLTS),
            ('2_void_narrow_rail_+1','edge_error_m',.01),('2_full_narrow_rail_-1','local_peel_MPa',3)]:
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
