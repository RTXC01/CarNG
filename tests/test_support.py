"""Coupled bearing model, independent contact checks and production regressions."""
import json, sys, unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch
from copy import deepcopy
from pathlib import Path
from math import pi
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from support import (ROOT, np, S, A, FT, CASES, MESHES, REPORT, mapped_strain, strips,
                     cover, profile_check, validate, balance, contact, summary)
from transfer_replay import validate as validate_mesh, load, REPORT as INSERT
from evidence import support_digest, publish
from seal_track import track

sys.path.append(str(ROOT/'builds/solver'))
try:
    import scipy.linalg
except ImportError:
    scipy=None


class Carrier(unittest.TestCase):
    def test_distorted_cell(self):
        points=np.array([[[.052,.033],[.061,.033],[.080,.054],[.052,.054]]])
        r,z=points[0].T
        for xi,eta in [(0,0),(.57,-.57),(-.7,.4)]:
            for n,field,expected in [(0,(r,0*r,z),[1,1,1,0,0,0]),
                                     (1,(r*0+1,r*0-1,z*0),[0]*6),
                                     (2,(r,-r,0*z),[1,-1,0,-2,0,0])]:
                B,_=mapped_strain(points,n,xi,eta)
                np.testing.assert_allclose(B[0]@np.array(field).T.ravel(),expected,atol=1e-12)

    def test_profile(self):
        f=S['idler_flare']
        for start,radius in [(.033,.080),(.035,.085),(.055,.078)]:
            with self.assertRaises(AssertionError):
                profile_check(start,radius)
        rz,q=cover(.0015,.095,True,.003)
        for z in np.unique(rz[:,1]):
            if z>=A['wall']: continue
            r=rz[rz[:,1]==z,0]
            self.assertAlmostEqual(max(r),np.interp(z,[f['start'],A['wall']],
                                                   [A['boss'],f['foot_radius']]))
        self.assertEqual(len(np.unique(q)),len(rz))

    def test_strip_resultant_and_moment(self):
        nodes=np.array([.009,.01,.021,.022,.035,.049])
        for n in [1,7,24]:
            W=strips(nodes,n)
            self.assertAlmostEqual(W.sum(),n)
            np.testing.assert_allclose(nodes@W,.009+.04*(np.arange(n)+.5)/n)

    @unittest.skipUnless(scipy,'SciPy required for solver checks')
    def test_load_separation_and_rigid_limit(self):
        # Only the first pad is in compression. Releasing the second pad
        # makes the force-controlled displacement positive.
        q,t=balance(np.eye(3),np.array([0.,-2.,0.]),np.array([1.,1.,-1.]),1.)
        np.testing.assert_allclose(q,[1.,0.,0.])
        self.assertAlmostEqual(t,1.)
        # Rigid circular journal against a zero-clearance linear foundation.
        # F = k A sum(max(cos,0)^2) * translation for equal arc bins.
        _,m,k,n=MESHES['coarse']
        stiff=1e12
        model=np.zeros((m+1,k+16,k+1))
        row=contact(model,model,n,stiff,0.)
        c=np.maximum(0,np.diff(np.sin(np.arange(n+1)*pi/n))*n/pi)
        travel=FT/(stiff*(2*pi*A['seat']*A['bearing']['C']/n)*(c@c))
        self.assertAlmostEqual(row['gauge_um'],travel*1e6,places=7)
        values=summary(row,('coarse',None,False,0.,stiff,0.,0.))
        np.testing.assert_allclose(values['projected_N'],FT/k,atol=.0001)
        self.assertEqual(values['active'],k*n//2)

    def test_report_and_sensitivity(self):
        data=json.loads(REPORT.read_text())
        validate(data)
        values={k:r['summary'] for k,r in data['cases'].items()}
        self.assertAlmostEqual(values['fine']['material_mean_mrad'],.43152,places=5)
        self.assertAlmostEqual(values['fine']['circle_fit_mrad'],.76368,places=5)
        self.assertGreater(values['soft']['circle_fit_mrad'],values['fine']['circle_fit_mrad'])
        self.assertGreater(values['fine']['relative_mrad'],.5)
        self.assertLess(values['fine']['previous_hot_um'],0)
        self.assertGreater(values['no_ring']['hot_land_um'],0)
        for key in ('thin','no_ring','far','soft','stiff','loose','crowned'):
            self.assertNotEqual(values[key],values['flare'])

    def test_raceway_fit_from_full_circumference(self):
        # Fit the linearized change in radius, center X and center Y
        # independently over a complete turn, including ovalization.
        theta=np.arange(1024)*2*pi/1024
        design=np.column_stack([np.ones_like(theta),np.cos(theta),np.sin(theta)])
        for key,row in json.loads(REPORT.read_text())['cases'].items():
            end_delta=np.array(row['shaft_um'])-np.array(row['seat_um'])
            count=len(row['bin_N'][0])
            radial=np.cos(np.outer(theta,np.arange(len(end_delta))))@end_delta[:,count]
            _,dx,dy=np.linalg.lstsq(design,radial,rcond=None)[0]
            fit=np.hypot(dx,dy)*.001/A['bearing']['C']
            self.assertAlmostEqual(fit,row['summary']['circle_fit_mrad'],delta=.0000051,msg=key)

    def test_rebuilt_axial_summary_cannot_refresh_manifest(self):
        actual=json.loads(REPORT.read_text())
        edited=deepcopy(actual)
        row=edited['cases']['no_ring']
        i=len(row['bin_N'][0])+2
        row['seat_um'][0][i:]=[v+80 for v in row['seat_um'][0][i:]]
        row['summary']=summary(row,CASES['no_ring'])
        self.assertAlmostEqual(row['summary']['hot_land_um'],138.8546,places=4)
        for entry in edited['envelope']:
            if entry[:-3]==row['parameters']:
                entry[-3:]=[row['summary'][k] for k in ('hot_land_um','open_um','circle_fit_mrad')]
        validate(edited)  # radial equilibrium alone cannot detect this change
        with TemporaryDirectory() as tmp, patch('support.study',return_value=actual) as solve:
            path=Path(tmp)/'altered.json'
            path.write_text(json.dumps(edited))
            with self.assertRaisesRegex(ValueError,'no_ring'):
                support_digest(path,stage=True)
            solve.assert_called_once_with()

    def test_combined_limits(self):
        data=json.loads(REPORT.read_text())
        grid=data['envelope']
        self.assertEqual(len(set(tuple(r[:-3]) for r in grid)),162)
        self.assertAlmostEqual(min(r[-3] for r in grid),53.7104)
        self.assertAlmostEqual(max(r[-2] for r in grid),660.9531)
        self.assertAlmostEqual(data['cases']['combined_fine']['summary']['hot_land_um'],53.8202)
        grid.pop()
        with self.assertRaises(AssertionError): validate(data)

    def test_seal_track(self):
        data=load(INSERT)
        travel=data['sweep']['travel']['thermal_proxy']['seal_tracks']
        for key in ('fore_aft','aft_fore'):
            self.assertEqual(travel[key]['band_overlap_mm'],1.25)
            self.assertEqual(travel[key]['outer_margin_mm'],.0458)
        for offset in (.0001,.0004,.001):
            with self.assertRaises(AssertionError):
                track((.007,.051),(.049,.051),-.00075,offset=offset)
        travel['fore_aft']['outer_margin_mm']=.2
        with self.assertRaises(AssertionError): validate_mesh(data)

    def test_rollback_on_write_error(self):
        with TemporaryDirectory() as tmp:
            dest=Path(tmp)/'mask'
            dest.write_bytes(b'old')
            new=Path(tmp)/'order'
            blocked=Path(tmp)/'manifest'
            blocked.mkdir()
            with self.assertRaises(OSError):
                publish({dest:b'changed',new:b'new',blocked:b'inaccessible'})
            self.assertEqual(dest.read_bytes(),b'old')
            self.assertFalse(new.exists())

    def test_bad_evidence(self):
        for fault in ('axial','gauge','load','balance','peak','clamp','hot'):
            data=json.loads(REPORT.read_text())
            row=data['cases']['fine']
            if fault=='axial': row['shaft_um'][0][-1]+=200
            if fault=='gauge': row['gauge_um']+=1
            if fault=='load': row['bin_N'][0][0]=-1
            if fault=='balance':
                # Preserve the projected resultant but break compatibility.
                row['bin_N'][0][0]+=1
                row['bin_N'][0][1]-=1
            if fault=='peak': row['summary']['peak_MPa']=5
            if fault=='clamp': row['parameters'][1]=.08
            if fault=='hot': row['summary']['hot_land_um']=0
            with self.subTest(fault=fault),self.assertRaises(AssertionError):
                validate(data)

    def test_production_interfaces(self):
        for field in ('flare_seat_rays','neighbor_flare_checks','fore','aft'):
            data=load(INSERT)
            if field in ('fore','aft'):
                data['mesh']['flare_profiles_mm']['idler_carrier_'+field][3]-=2
            else:
                data['sweep'][field]-=1
            with self.assertRaises(AssertionError):
                validate_mesh(data)


if __name__=='__main__': unittest.main()
