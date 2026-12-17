"""Production fit, paired plate mechanics, bare contact and rejection evidence."""
from copy import deepcopy
from pathlib import Path
import sys, unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from bond import (ROOT, np, R, E, T, DEPTH, REPORT, BASE, RADIUS, annulus,
                  bare_contact, strips, load, solve_pair, plate, VARIANTS)
from bond_audit import validate, validate_annulus, check_split
from transfer_replay import validate as check_mesh

INSERT=load('tests/validation/transfer.json')
SUPPORT=load('tests/validation/support.json')
sys.path.append(str(ROOT/'builds/solver'))
try:
    import scipy.sparse
except ImportError:
    scipy=None


class Bond(unittest.TestCase):
    def test_strip_series_and_taper(self):
        xy=np.array([[-.257,0],[.257,0]])
        ds=.003
        system=(None,None,np.ones(2)*E*T*ds/DEPTH,xy)
        k,area,film=strips(system,R['modulus_Pa'],1,False)
        self.assertLess(k[1],k[0])
        self.assertAlmostEqual(film.mean(),R['film'])
        self.assertAlmostEqual(np.ptp(film),2*R['thickness_variation'])
        np.testing.assert_allclose(1/k,(2*DEPTH-film)/(E*T*ds)+film/(R['modulus_Pa']*area))

    def test_annular_energy(self):
        theta=np.arange(128)*np.pi/64
        q=np.array([.00003,-.00035,.001])
        displ=q[0]+RADIUS*(np.cos(theta)*q[1]+np.sin(theta)*q[2])
        self.assertAlmostEqual(annulus(.1)@(q*q),.1*BASE*np.mean(displ**2))

    def test_bare_strip_exact(self):
        class Flex:
            def solve(self,f): return f*1e-8
        film=np.array([.0002])
        U=np.array([[-.00015,.0001],[-.00015,.0001]])
        F=bare_contact(Flex(),U,1,np.array([0]),np.array([.002]),film)
        expected=.0001/(2e-8+(.12-.0002)/(E*T*.002))
        self.assertAlmostEqual(F[0,0],expected)
        self.assertEqual(F[0,1],0)
        np.testing.assert_allclose(U.sum(axis=0),[-.0003+expected*2e-8,.0002])

    @unittest.skipIf(scipy is None,'Install the local SciPy wheel for solver tests')
    def test_exchanging_faces(self):
        system=plate(.005,.043,R['outer_flare']['foot_radius'])
        centroid=SUPPORT['cases']['fine']['summary']['centroid_mm']*.001
        original=dict(solve_pair(system,centroid,'soft_primary'))
        VARIANTS['swap']=(1,.1,.90,'modulus_Pa',0,False)
        try: swapped=dict(solve_pair(system,centroid,'swap'))
        finally: del VARIANTS['swap']
        for sign,a in original.items():
            b=swapped[sign]
            for field in ('tilt_mrad','center_um','gradients_mrad','root_N_Nm'):
                np.testing.assert_allclose(a[field],b[field][::-1],atol=.0002)
            np.testing.assert_allclose(a['tie_travel_um'],b['tie_travel_um'],atol=.0001)

    def test_change_measured_geometry(self):
        for key in ('boundary_edges','width_mm','film_um','area_mm2','output_carrier_aft','return_carrier_fore'):
            bad=deepcopy(INSERT)
            m=bad['mesh']
            if 'carrier' in key: m['flare_profiles_mm'][key][-1]-=1
            else: m['bond'][key]=0
            with self.assertRaises(AssertionError): check_mesh(bad)

    def test_reject_damaged_record(self):
        data=load(REPORT)
        validate(data,INSERT,SUPPORT)
        for key in ('contact_N','peak_strain','active_mm2','tension_MPa','contact_nodes'):
            change=deepcopy(data)
            change['cases']['2_flare_void_+1'][key]=0
            with self.assertRaises(AssertionError): validate(change,INSERT,SUPPORT)

    def test_reinforcements_at_stops(self):
        for label in ('tight','nominal','loose','thermal_proxy'):
            for name in ('film','output_flare_fore','output_flare_aft','return_flare_fore','return_flare_aft','count'):
                bad=deepcopy(INSERT)
                row=bad['sweep']['travel'][label]
                self.assertEqual(row['reinforcement_pairs'],960)
                if name=='count': row['reinforcement_pairs']-=1
                else: row['min_sampled_mm'][name]=0
                with self.subTest(stop=label,part=name),self.assertRaises(AssertionError):
                    check_mesh(bad)

    def test_mating_evidence(self):
        record=load(REPORT.parent/'annulus.json')
        validate_annulus(record,INSERT)
        for key in ('master','source','product','radius_mm','faces'):
            altered=deepcopy(record)
            altered[key]=0 if key!='faces' else {}
            with self.assertRaises(AssertionError): validate_annulus(altered,INSERT)
        for part in ('film','output_flare_aft'):
            altered=deepcopy(record)
            altered['radial_lower_mm'][part]=100
            with self.assertRaises(AssertionError): validate_annulus(altered,INSERT)
        for key in record['faces']:
            altered=deepcopy(record)
            altered['faces'][key]['measured_radius_mm'][1]+=.01
            with self.assertRaises(AssertionError): validate_annulus(altered,INSERT)

    def test_split_contact_and_deformation(self):
        cases=load(REPORT)['cases']
        for sign in ('+1','-1'):
            row=cases['2_flare_void_'+sign]
            self.assertEqual(row['bare_gap_um'][0]==0,sign=='+1')
            self.assertLess(row['film_change_um'][1],row['plate_edge_sum_um'][1])
            for key in ('plate_edge_sum_um','bare_gap_um','film_change_um','bare_strips'):
                bad=deepcopy(row)
                if key=='bare_strips':
                    # Damage an interior strip while retaining both extremes.
                    bad[key][len(bad[key])//2][-1]+=.01
                elif key=='plate_edge_sum_um': bad[key]=bad['film_change_um']
                else: bad[key][1]+=.1
                with self.subTest(sign=sign,field=key),self.assertRaises(AssertionError):
                    check_split(bad,'modulus_Pa',0,True)

    def test_design_tradeoff(self):
        c=load(REPORT)['cases']
        for mm in (3,2):
            for sign in ('+1','-1'):
                before,after=[c[f'{mm}_{k}_biased_{sign}'] for k in ('old','flare')]
                self.assertGreater(after['tension_MPa'],before['tension_MPa'])
                self.assertLess(after['tilt_mrad'][0][2],before['tilt_mrad'][0][2])
                self.assertGreater(min(after['peak_nodal_mm']),.8*T*1000)
                self.assertGreater(c[f'{mm}_flare_weak_{sign}']['peak_strain'],.15)
            self.assertGreater(c[f'{mm}_flare_void_+1']['contact_N'],1000)
            self.assertGreater(c[f'{mm}_flare_void_-1']['tension_MPa'],100)


if __name__=='__main__': unittest.main()
