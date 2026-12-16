"""Fast checks against the committed evidence, including deliberately damaged inputs."""
import copy,sys,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from package import H,D,read,ratings,interfaces,balance,report
from evidence import screen
from linkage import rear,L,R,V

class Packaging(unittest.TestCase):
    def setUp(self):
        self.check=read('tests/validation/blockout.json')
        self.shaft=read('tests/validation/rear_shaft.json')
        self.drive=read('tests/validation/drive_section.json')

    def test_analysis_replay(self):
        self.assertEqual(report(self.check),read('tests/validation/packaging.json'))

    def test_face_centres(self):
        self.assertAlmostEqual(H['pinion'][1],L-.185)
        self.assertAlmostEqual(H['pinion'][2]-R,.045)
        self.assertAlmostEqual(H['rear_output'][1],H['transfer']['center'][1]+H['transfer']['size'][1]/2)
        for key in ('ride','max_transfer','shortest','longest','max_pinion'):
            row=self.shaft[key]
            sol=rear(row['left_mm']/1000,row['right_mm']/1000)
            self.assertAlmostEqual(sol['length']*1000,row['length_mm'],delta=.00051)
            for k in ('transfer_deg','pinion_deg'):self.assertAlmostEqual(sol[k],row[k],delta=.00051)

    def test_short_slip_stroke(self):
        for field,value in [('slip_max',.89),('slip_min',.76),('boot_offset',.05),('working_deg',36)]:
            with self.subTest(field=field),patch.dict(H['joint_study'],{field:value}):
                with self.assertRaises(AssertionError):interfaces(self.drive,self.shaft)

    def test_reject_legacy_stack(self):
        d=copy.deepcopy(self.drive)
        d['transfer']['net_after_gap_and_seal_mm']=.5
        with self.assertRaises(AssertionError):ratings(d)

    def test_mass_transfer(self):
        m=balance(self.check['architecture']['frame_stock'])
        full=m['curb']
        self.assertAlmostEqual(full['kg']-m['empty']['kg'],m['fuel_kg'],delta=.011)
        self.assertAlmostEqual(full['kg'],full['front_kg']+full['rear_kg'],delta=.011)
        self.assertAlmostEqual(full['rear_kg']*V['wheelbase'],full['kg']*full['cg_m'][1],delta=.05)
        self.assertLess(full['rear_pct'],m['rear_tank_counterfactual']['rear_pct'])

    def test_screen_bad_geometry(self):
        for keys,value in [
            (('service','socket_box_obstructions','Service bolt'),['frame']),
            (('architecture','connections','Rear torque stay'),[]),
            (('architecture','fluid_gaps','Fuel feed','mm'),4),
            (('architecture','face_offsets_mm','CV register.001 / Final drive'),3)]:
            with self.subTest(error=keys):
                case=copy.deepcopy(self.check)
                target=case
                for k in keys[:-1]:target=target[k]
                target[keys[-1]]=value
                with self.assertRaises(AssertionError):screen(case,self.check['master_sha256'])

if __name__=='__main__':unittest.main()
