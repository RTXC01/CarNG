"""Fast checks of cover mechanics and reopened transfer evidence."""
import copy
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from evidence import load
from withdrawal import cylinder,stroke
from housing import J, T, E, NU, element, reactions, joint, springs, validate, REPORT
from joints import fit, locations, LAND, CENTER, DEPTH
from transfer import AXES, calculate
from transfer_replay import validate as check_transfer, REPORT as TRANSFER


class Cover(unittest.TestCase):
    def test_patch(self):
        # Zero energy for three rigid modes, exact constant curvature and shear.
        dx,dz=.006,.0045
        K=element(dx,dz)
        x=np.array([0,dx,dx,0])
        z=np.array([0,0,dz,dz])
        ones=np.ones(4)
        def work(w,gx,gz):
            u=np.column_stack([w,gx*ones,gz*ones]).ravel()
            return u@K@u
        self.assertEqual(np.linalg.matrix_rank(K),9)
        self.assertTrue(np.allclose(K,K.T))
        self.assertGreater(np.linalg.eigvalsh(K).min(),-1e-5)
        self.assertAlmostEqual(work(.1+x+2*z,1,2),0,delta=1e-7)
        B=E*T**3/(12*(1-NU**2))*dx*dz
        self.assertAlmostEqual(work(x*x/2,x,0),B)
        self.assertAlmostEqual(work(x*z,z,x),2*(1-NU)*B)
        self.assertAlmostEqual(work(z,0,0),5/6*E*T/(2*(1+NU))*dx*dz)

    def test_reaction_reversal(self):
        a,b=[reactions(s,.034) for s in (1,-1)]
        for forces,moment in (a,b):
            self.assertTrue(np.allclose(forces.sum(axis=0),0))
            expected=[v['high_side_N'] for v in calculate()['supports'].values()]
            np.testing.assert_allclose(np.linalg.norm(forces,axis=1),expected,atol=.1)
            np.testing.assert_allclose(moment[1],forces[1]*(DEPTH-T/2-.034))
        np.testing.assert_allclose(a[0][1],-b[0][1])
        np.testing.assert_allclose((a[0]+b[0])[0]@np.diff(AXES,axis=0)[0]/np.linalg.norm(
            AXES[1]-AXES[0]),-calculate()['radial_N']*1.1)

    def test_joint_active_states(self):
        delta=np.array([-.0006,0,.0006])
        F,K,bolt,post=joint(delta,J['preload_N'])
        self.assertTrue((K>0).all())
        self.assertEqual(bolt[0],0)
        self.assertEqual(post[-1],0)
        self.assertEqual(bolt[1],J['preload_N'])
        self.assertEqual(F[1],0)
        kb,kp,kt=springs()
        np.testing.assert_allclose(F,kt*(delta-np.where(bolt>0,(bolt-J['preload_N'])/kb,
                                                         (J['preload_N']-post)/kp)))
        np.testing.assert_allclose(K,(joint(delta+1e-9,J['preload_N'])[0]-F)/1e-9,rtol=1e-8)

    def test_seats(self):
        data=fit()
        self.assertGreater(data['after_stack_mm'],4)
        self.assertAlmostEqual(data['engagement_mm']+data['bottom_mm'],J['tapped_depth']*1000)
        self.assertLess(J['tapped_depth'],LAND)
        for key,bad in [('length',.09),('recess',.003),('facets',20),('thread_radius',.0039),
                        ('offsets',[[0,0]]),('offsets',J['offsets']*2)]:
            with self.subTest(key=key),self.assertRaises(AssertionError):
                fit({**J,key:bad})
        delta=locations()-CENTER[::2]
        np.testing.assert_allclose(delta[:4],-delta[4:])

    def test_geometry_evidence(self):
        saved=load(TRANSFER)
        check_transfer(saved)
        self.assertEqual([i+1 for i,a in enumerate(saved['withdrawal']['tools']) if a['screw']],[1,2,3,4,6,7])
        for path in [('mesh','joints','seat_samples'),('mesh','joints','max_seat_error_um'),
                     ('mesh','joints','engagement_mm'),('mesh','screws_kg'),('sweep','gear_post_pairs')]:
            data=copy.deepcopy(saved)
            section=data
            for key in path[:-1]: section=section[key]
            section[path[-1]]=100
            with self.assertRaises(AssertionError): check_transfer(data)

    def test_swept_triangles(self):
        # Both endpoints clear. Normals alone would miss the coplanar edge case.
        tri=np.array([[[0.,0,0],[1,0,0],[0,0,1]]])
        self.assertEqual(stroke(tri,tri-[0,.045,0],.09),45.)
        self.assertIsNone(stroke(tri,tri-[0,.045,0],.0449))
        self.assertIsNone(stroke(tri,tri+[.8,-.045,.8],.09))
        along=tri[:,:,[0,2,1]]
        self.assertEqual(stroke(along,along-[0,1.05,0],.09),50.)
        self.assertIsNone(stroke(along,along+[0,-1.05,.001],.09))

    def test_driver_slab(self):
        # An obstacle can lie between the 4 and 8.5 mm sample circles.
        target=np.array([[[.006,-.05,0],[.0061,-.05,0],[.006,-.05,.0001]]])
        self.assertTrue(cylinder(target,0,0,-.09,0,.0085))
        self.assertFalse(cylinder(target,0,0,-.04,0,.0085))
        self.assertFalse(cylinder(target,0,0,-.09,0,.0059))
        face=np.array([[[-1.,0,-1],[0,0,1],[1,0,-1]]])
        self.assertTrue(cylinder(face,0,0,-.09,0,.0085))

    def test_sweep_only_hit(self):
        report=load(TRANSFER)
        # Miss every primary obstruction with sparse rays. Add a thin tab
        # between rays on the previously clear fifth screw path.
        report['access']=[dict(blocked=0,hits={}) for _ in locations()]
        service=report['withdrawal']
        tab=np.array([[[.006,-.05,0],[.0061,-.05,0],[.006,-.05,.0001]]])
        self.assertTrue(cylinder(tab,0,0,-.09,.0803,.0085))
        service['obstacles'].append('Tab')
        service['tools'][4]['screw']=['Tab']
        service['tools'][4]['driver'].append('Tab')
        check_transfer(report)
        service['obstacles'].remove('Tab')
        with self.assertRaises(AssertionError): check_transfer(report)

    def test_service_evidence(self):
        for fault in ('tool','contact','missing'):
            report=load(TRANSFER)
            data=report['withdrawal']
            if fault=='tool': data['tools'][4]['driver']=[]
            if fault=='contact': data['first_contact_mm']['Fixed dog flange']=60
            if fault=='missing': del data['first_contact_mm']['Fixed lug']
            with self.assertRaises((AssertionError,KeyError)): check_transfer(report)

    def test_installed_rim(self):
        report=load(REPORT)
        cases=report['cases']
        self.assertGreater(cases['installed_tight']['net_rim_N'],0)
        self.assertEqual(cases['installed_loose']['rim_range_um'],[50,50])
        self.assertEqual(cases['installed']['net_rim_N'],0)
        cases['2mm_contact_-1_loose']['initial_gap_um']=-50
        with self.assertRaises(AssertionError):
            validate(report,load(TRANSFER),load('tests/validation/support.json'))

    def test_contact_screen_outside_small_deflection_range(self):
        # Pin the rejection evidence. Revisit the engineering decision if
        # geometry changes and these cases cease to be disqualifying.
        cases=load(REPORT)['cases']
        for sign in ('+1','-1'):
            for fit in ('','_tight','_loose'):
                key='2mm_contact_'+sign+fit
                row=cases[key]
                one_side=(row['rim_range_um'][1]-row['initial_gap_um'])*.5e-6
                self.assertGreater(one_side,T)
                self.assertIn(0,cases[key+'_relaxed']['clamp_N'])

    def test_saved_solution(self):
        insert,support=load(TRANSFER),load('tests/validation/support.json')
        saved=load(REPORT)
        validate(saved,insert,support)
        cases=saved['cases']
        for sign in ('+1','-1'):
            name='2mm_contact_'+sign
            self.assertGreater(min(cases[name]['clamp_N']),0)
            self.assertEqual(min(cases[name+'_relaxed']['clamp_N']),0)
            self.assertGreater(cases[name]['tilt_mrad'][1],cases['2mm_joined_'+sign]['tilt_mrad'][1])
            for key in ('bolt_N','tilt_mrad','tie_travel_um','clamp_N'):
                case=copy.deepcopy(saved)
                case['cases'][name][key][0]+=1
                with self.assertRaises(AssertionError): validate(case,insert,support)


if __name__=='__main__': unittest.main()
