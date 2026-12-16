"""Fast load, geometric and evidence regressions for the internal candidate."""
import copy,sys,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from transfer import S,D,N,R,calculate,profile,layout
from transfer_replay import audit,sha,load,REPORT,validate


class Transfer(unittest.TestCase):
    def test_artifacts(self):
        audit(sha('blender/master/STRATOS_MASTER.blend'))

    def test_involute(self):
        from math import pi,radians,tan,acos,cos
        from numpy import diff
        contour=profile(S)
        self.assertTrue(all(diff(contour[:,0])>0))
        self.assertEqual(len(contour),21*N)
        phi=radians(S['pressure_deg'])
        base=R*cos(phi)
        for a,r in contour[:21]:
            if r<base-1e-10:continue
            local=acos(min(base/r,1))
            self.assertAlmostEqual(abs(a)+tan(local)-local-(tan(phi)-phi),
                                   pi/(2*N)-S['backlash']/(4*R))

    def test_support_sizing(self):
        data=calculate()
        self.assertAlmostEqual(data['tangential_N']*R,data['torque_Nm'],delta=.01)
        self.assertEqual(data['baseline_MPa'],load('tests/validation/packaging.json')['drive']['transfer']['pitch_contact_MPa'])
        for a in layout(S):
            b=a['bearing']
            result=data['supports'][a['name']]
            self.assertGreater(result['basic_L10_h'],400)
            self.assertAlmostEqual(result['basic_L10_h'],400*(b['Cr_N']/result['required_C_N'])**(10/3),delta=.1)
            self.assertFalse(any(row['within_table_basis'] for row in result['speed_screen']))
            self.assertAlmostEqual(a['shoulder']+b['C'],S['outer_station'])

    def test_catalog_limits(self):
        for key in ['Cr_N','C0r_N','Da_max']:
            for name in S['supports']:
                case=copy.deepcopy(S)
                case['catalog']['bearings'][name][key]*=.4
                with self.subTest(key=key,name=name), self.assertRaises(AssertionError):
                    calculate(case)

    def test_end_torsion(self):
        from math import pi
        data=calculate()
        for name,od,bore,count in [('return',.092,.060,1),('output',.075,0,2)]:
            support=data['supports'][name]
            ends=support['end_shear_MPa']
            self.assertEqual(len(ends),count)
            stress=16*data['torque_Nm']*od/(pi*(od**4-bore**4))/1e6
            for value in ends.values():
                self.assertAlmostEqual(value,stress,delta=.051)
                self.assertEqual(value,support['governing_nominal_shear_MPa'])
                self.assertGreater(value,support['journal_shear_MPa'])

    def test_journal_facets_and_gearbox(self):
        from math import pi,cos
        rows=list(layout(S))
        for a in rows:
            self.assertAlmostEqual(a['proxy']*cos(pi/(3*N))-a['seat'],S['proxy_radial_gap'])
        self.assertGreater(rows[0]['seat'],D['return_OD']/2)
        with patch.dict(D,return_OD=.096),self.assertRaises(AssertionError):
            calculate()
        with self.assertRaises(AssertionError):
            calculate({**S,'proxy_radial_gap':0})

    def test_reject_normal_regression(self):
        for key,value in [('max_normal_component_delta',.01),('unit_normal_fault_detected',False)]:
            case=load(REPORT)
            case[key]=value
            with self.assertRaises(AssertionError):validate(case)

    def test_bad_design(self):
        for k,bad in [('reaction_bias',1.20),('outer_station',.052),('backlash',0),
                      ('boss_wall',.020),('pocket_gap',.001),('idler_bore',.08),
                      ('pressure_deg',20),('tip_relief_axial',.034)]:
            with self.subTest(k=k),self.assertRaises(AssertionError):
                calculate({**S,k:bad})
        with patch.dict(D['rating'],roller_life_hours=600),self.assertRaises(AssertionError):
            calculate()

    def test_reject_false_report(self):
        for section,key,bad in [('sweep','steps_per_pitch',1),('sweep','surface_clashes',1),
                                ('sweep','support_pairs',0),('sweep','legacy_clashes_detected',11),
                                ('sweep','proxy_min_um',0),('gearbox','production_mm',[60,90,25]),
                                ('gearbox','bore_od_depth_mm',[60,92,24]),
                                ('sweep','input_rays',0),('mesh','shell_kg',0),
                                ('mesh','carrier_seat_rays',0),('mesh','shell_self_crossings',1),
                                ('sweep','measured_after_stack_mm',.9),
                                ('case','relieved_mm',.4),('sweep','measured_tip_gap_mm',.85),
                                ('calculation','contact_ratio',2)]:
            data=load(REPORT)
            data[section][key]=bad
            with self.subTest(key=key),self.assertRaises(AssertionError):
                validate(data)


if __name__=='__main__':unittest.main()
