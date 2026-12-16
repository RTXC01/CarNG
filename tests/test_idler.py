"""Solid, thrust fit and reopened asset regressions. Requires only the base test dependencies."""
import json,sys,unittest
from math import pi
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from idler import C,E,NU,S,REPORT,loads,strain,validate,margins,np,pressure_weights
from transfer_replay import REPORT as INSERT,validate as validate_mesh,load


class Idler(unittest.TestCase):
    def test_patch(self):
        points=np.array([[[.02,0],[.04,0],[.04,.01],[.02,.01]]])
        for x,y in ((0,0),(.3,-.4),(-.577,.577)):
            for mode in (0,1,2):
                B,_=strain(points,mode,x,y)
                r,z=points[0].T
                # Uniform dilation, rigid lateral translation, then
                # uniform Cartesian pure shear expressed in polar coordinates.
                fields=[(r,r*0,z),(r*0+1,r*0-1,z*0),(r,-r,z*0)]
                exact=[[1,1,1,0,0,0],[0]*6,[1,-1,0,-2,0,0]]
                actual=B[0]@np.array(fields[mode]).T.ravel()
                np.testing.assert_allclose(actual,exact[mode],atol=1e-12)

    def test_lame(self):
        # Plane strain thick cylinder, unit length, inner pressure and free OD.
        a,b,p=.020,.045,70e6
        radii=np.linspace(a,b,49)
        K=np.zeros((len(radii),len(radii)))
        for i,(r,s) in enumerate(zip(radii,radii[1:])):
            points=np.array([[[r,0],[s,0],[s,1],[r,1]]])
            for xi in (-1/3**.5,1/3**.5):
                B,jac=strain(points,0,xi,0)
                radial=B[0,:,::3]
                shape=radial[:,:2]+radial[:,3:1:-1]
                K[i:i+2,i:i+2]+=4*pi*jac[0]*(shape.T@C@shape)
        force=np.zeros(len(K))
        force[0]=p*2*pi*a
        solution=np.linalg.solve(K,force)
        analytic=(1+NU)*p*a*a/(E*(b*b-a*a))*((1-2*NU)*radii+b*b/radii)
        np.testing.assert_allclose(solution,analytic,rtol=.0002)

    def test_balanced_reactions(self):
        for width in (.07,.15,.25):
            radial,tangent,bearing=loads(1,width,89010,41500)
            self.assertAlmostEqual(radial,0)
            self.assertAlmostEqual(-tangent,89010)
            self.assertAlmostEqual(bearing,tangent)
            self.assertEqual(loads(0,width,89010,41500)[1],0)

    def test_end_fit(self):
        report=json.loads(REPORT.read_text())
        validate(report)
        for key,bad in [('inner',.017),('outer',.045),('groove_radius',.023),
                        ('fit_each',.00011),('case_cte',.001),('float_each',.00003)]:
            config=dict(S,idler_thrust={**S['idler_thrust'],key:bad})
            with self.subTest(key=key),self.assertRaises(AssertionError):
                margins(report['cases'],config)

    def test_pressure_moment(self):
        x=np.linspace(0,1,65)
        for profile,factor in [('ramp',1/6),('smooth',2/pi**2),('symmetric',0)]:
            for b in (-.5,.5,.75):
                w=pressure_weights(x,b,profile)
                self.assertAlmostEqual(w.sum(),1)
                self.assertGreater(w.min(),0)
                self.assertAlmostEqual(x@w,.5+b*factor,places=7)
                if profile!='symmetric':
                    np.testing.assert_allclose(w[::-1],pressure_weights(x,-b,profile))

    def test_pressure_limits(self):
        data=json.loads(REPORT.read_text())
        self.assertEqual(data['margins']['exceeds_reference'],['severe_out'])
        self.assertLess(data['margins']['signed_margin_mrad'],0)
        for prefix in ('review_',''):
            for p in ('smooth','ramp'):
                a,b=[data['cases'][prefix+p+s] for s in ('_in','_out')]
                self.assertLess(a['surface_mrad'],b['surface_mrad'])
        data['cases']['smooth_out']['reaction_station_mm']=29
        with self.assertRaises(AssertionError):
            validate(data)

    def test_recomputed_severe_summary(self):
        for value in (.35,.501,.8):
            data=json.loads(REPORT.read_text())
            data['cases']['severe_out']['surface_mrad']=value
            data['margins']=margins(data['cases'])
            self.assertEqual(data['margins']['exceeds_reference'],[] if value<.5 else ['severe_out'])
            with self.subTest(value=value),self.assertRaisesRegex(AssertionError,'pressure superposition'):
                validate(data)

    def test_travel_envelopes(self):
        for label in ('tight','nominal','loose','thermal_proxy'):
            for key,bad in [('stroke_um',140),('poses',96),('stop_brackets',1)]:
                data=load(INSERT)
                data['sweep']['travel'][label][key]=bad
                with self.assertRaises(AssertionError):
                    validate_mesh(data)
            for key in ('bearing','seal','carrier','mesh_output','mesh_return','tip_cover'):
                data=load(INSERT)
                data['sweep']['travel'][label]['min_sampled_mm'][key]=0
                with self.assertRaises(AssertionError):
                    validate_mesh(data)

    def test_bad_evidence(self):
        for section,key,bad in [('refined','root_um',400),('edge','surface_mrad',.52),
                                ('edge','residual_below_1e_8',False),('selected','bore_mm',48),
                                ('smooth_out','profile','ramp'),('severe_out','surface_mrad',.35)]:
            data=json.loads(REPORT.read_text())
            data['cases'][section][key]=bad
            with self.subTest(key=key),self.assertRaises(AssertionError):
                validate(data)
        for key,bad in [('end_gaps_um',[0,0]),('thrust_rays',96),('shifted_poses',96),
                        ('overtravel_clashes',1)]:
            data=load(INSERT)
            data['sweep'][key]=bad
            with self.subTest(key=key),self.assertRaises(AssertionError):
                validate_mesh(data)


if __name__=='__main__':
    unittest.main()
