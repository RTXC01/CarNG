"""Independent beam, joint, service and negative evidence checks."""
import sys,unittest
from pathlib import Path
from copy import deepcopy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/automation'))
from collar_audit import audit,fit,mechanics,load,ROOT,np
from collar_load import (rail,SPAN,HEIGHT,DEP,E,G,J,lands_at,pixels,bearing,KB,
                         C,GRIP,assemble,contacts,run,arm_flex,ARM,section,EDGES)
sys.path.append(str(ROOT/'builds/solver'))


class Collar(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh=load('tests/validation/collar.json')
        cls.record=load('tests/validation/collar_service.json')
        cls.maps=load('tests/validation/collar_seats.json')
        cls.base=load('tests/validation/flange_service.json')
        cls.results=load('tests/validation/collar_load.json')

    def test_artifacts(self):
        audit(False)

    def test_mixed_assembly(self):
        from collar_audit import baseline
        evidence=load('tests/validation/evidence.json')
        files=evidence['files']
        master=evidence['master_sha256']
        baseline(master,files,self.mesh,self.maps)
        with self.assertRaises(AssertionError): baseline('other',files,self.mesh,self.maps)
        for path in (['blender/production/STRATOS_'+k+'.blend' for k in ('SADDLE','TRANSFER','FLANGE')]+
                     ['tests/validation/flange'+k+'.json' for k in ('','_load','_service')]):
            with self.assertRaises(AssertionError):
                baseline(master,{**files,path:'different'},self.mesh,self.maps)

    def test_spoke_tip(self):
        from collar_window import spokes
        root=.005
        length=C['radius']-root
        # A single radial bin places its point force halfway along the spoke.
        xy=(np.array([root+length/2]),np.zeros(1))
        matrix=spokes([xy,(xy[1],xy[0]),(np.array([.004]),xy[1])],root,48,1)
        t=C['thickness']
        a=length/2
        tip=(4*a**3/t**3+2*1.30*a/(t*5/6))/(J['steel_Pa']*2*np.pi*root/48)
        np.testing.assert_allclose(matrix,np.diag([tip,tip,0.]),rtol=1e-12)

    def test_independent_fit_window(self):
        import collar_window as w
        record=load(w.PATH)
        w.validate(record,'tests/validation/collar_seats.json')
        rows=np.array(record['rows'])
        self.assertEqual(len(rows),780)
        for fine in (0,1):
            batch=rows[rows[:,1]==fine]
            for draw in w.DRAWS:
                complete=batch[batch[:,2]==draw]
                self.assertEqual(min(complete[:,9]),0.)
                narrow=complete[abs(complete[:,3])<=5]
                self.assertGreater(min(narrow[:,9]),30.)
                self.assertLess(max(narrow[:,12]),254.)
                self.assertLess(max(narrow[:,10]),87.)
                self.assertLess(max(narrow[:,11]),481.)
                self.assertGreater(max(narrow[:,13]),90)
        record['rows'].pop()
        with self.assertRaises(AssertionError): w.validate(record,'tests/validation/collar_seats.json')

    def test_indexing_and_bounds(self):
        from collar_motion import box_gap,mating_gap,schedule
        from collar_audit import motion_check
        report=load('tests/validation/collar_motion.json')
        self.assertEqual(schedule()['clicks'],480)
        with self.assertRaises(AssertionError): schedule(teeth=36)
        tri=np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]])
        self.assertAlmostEqual(mating_gap(tri,tri+[0,0,.00013]),.00013)
        self.assertEqual(box_gap({'plate':tri},np.array([0.,0.,.0004005]),np.array([1.,1.,.001]))[0],400)
        with self.assertRaises(AssertionError): box_gap({'plate':tri},-np.ones(3),np.ones(3))
        report['sites']['upper_4']['bore_um']=-1
        with self.assertRaises(AssertionError): motion_check(report,self.record)

    def test_stale_tooling(self):
        from unittest.mock import patch
        from collar_audit import motion_check,collar_motion
        report=load('tests/validation/collar_motion.json')
        motion_check(report,self.record)
        for field,value in [('bar_half_span',.090),('bar_radius',.012),('socket_gap',.001)]:
            with patch.dict(collar_motion.C,{field:value}):
                with self.assertRaises(AssertionError): motion_check(report,self.record)
        for path in ('scripts/automation/collar_motion.py','scripts/blender/flange_service.py',
                     'engineering/powertrain/collar.json'):
            with patch.dict(report['inputs']['sources'],{path:'stale'}):
                with self.assertRaises(AssertionError): motion_check(report,self.record)

    def test_local_fit_and_draw(self):
        import collar_spatial as sp
        profiles=sp.profiles(61)
        self.assertEqual(len(profiles),10)
        for gap in profiles.values():
            self.assertEqual(gap.shape,(244,))
            self.assertLessEqual(max(abs(gap)),5e-6)
        slot=profiles['lower_short'].reshape(2,61,2)
        np.testing.assert_array_equal(slot[0,30],[5e-6]*2)
        np.testing.assert_array_equal(slot[1],-5e-6)
        np.testing.assert_array_equal(sp.patterns()['lower_weak'],[1,1,-1,1,1,1,1,1,1,1])
        forces=np.zeros((2,61,2))
        forces[0,12,1]=200
        forces[1,60,0]=120
        np.testing.assert_array_equal(sp.compression(forces),[100,100,0,0,0,0,0,0,0,120])
        data=load(sp.PATH)
        window=load('tests/validation/collar_window.json')
        sp.validate(data,'tests/validation/collar_seats.json',window)
        data['cases']['0/-50/-1/recess/low']['pitch_N']=[1]*10
        with self.assertRaises(AssertionError):
            sp.validate(data,'tests/validation/collar_seats.json',window)

    def test_free_rail(self):
        for n in (6,21,61):
            k=rail(n,1.)
            motion=np.column_stack([.04+.03*np.linspace(0,SPAN,n),np.ones(n)*.01,np.ones(n)*.03])
            np.testing.assert_allclose(k@motion.ravel(),0.,atol=2e-6)
            np.testing.assert_allclose(k,k.T)

    def test_cantilever(self):
        # Opposed tips under equal and opposite loads, both clamped at X minimum.
        for n in (2,9,61):
            k=rail(n,1.)[3:,3:]
            p=np.zeros(len(k))
            p[-3]=1200.
            p[-2]=7.
            u=np.linalg.solve(k,p)
            inertia=HEIGHT*DEP**3/12
            tip=2*1200*(SPAN**3/(3*E*inertia)+SPAN/(5/6*G*HEIGHT*DEP))
            self.assertAlmostEqual(u[-3]/tip,1.,places=9)
            self.assertAlmostEqual(u[-1],1200*SPAN**2/(E*inertia),places=9)
            self.assertGreater(u[-2],0.)

    def test_patch_quadrature(self):
        # Preserve force, both first moments and a bilinear twist field.
        for tag in ('small','collar'):
            land=self.maps[tag]['seats'][2]
            mask=pixels(land)
            z,x=(np.array(np.nonzero(mask))-319.5)*25e-6
            grid=np.linspace(-SPAN/2,SPAN/2,61)
            for n in (16,36,64,100):
                ar,r,shape=lands_at(land,n,grid,0.)
                self.assertAlmostEqual(sum(ar),len(x)*25e-6**2,places=14)
                np.testing.assert_allclose(ar@r/sum(ar),[x.mean(),z.mean()],atol=1e-14)
                q=np.column_stack([1+grid,.2+3*grid]).ravel()
                self.assertAlmostEqual(ar@shape@q/sum(ar),np.mean(1+x+(.2+3*x)*z),places=13)

    def test_moment_and_axial_modes(self):
        r=.004*np.array([[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
        area=20e-6*np.ones(4)
        matrix=bearing(area,r,C['core_diameter'])
        axial=1/KB+DEP/(E*sum(area))
        np.testing.assert_allclose(np.linalg.solve(matrix,np.full(4,4000*axial)),1000.)
        couple=np.array([100.,-100.,0.,0.])
        slope=(matrix@couple)[0]/.004
        ei=J['steel_Pa']*np.pi*C['core_diameter']**4/64
        self.assertAlmostEqual(slope,.8*GRIP/ei+100*DEP/(E*area[0]*.004))

    def test_condensed_root(self):
        # Direct 5x5 equilibrium vs. Schur complement, with film and with dry contact.
        _,wall,film=section(.043,components=True)
        b=np.array([1e-5,3e-5,.002])
        v=np.array([-2e-5,.001])
        for dry in (True,False):
            pressure=EDGES.T@np.array([812.,700.]) if dry else np.zeros(3)
            stiffness=np.zeros((3,3)) if dry else np.linalg.inv(film)
            system=np.block([[np.eye(3)+wall@stiffness,wall@ARM],[ARM.T,-arm_flex()]])
            y=np.linalg.solve(system,np.r_[b+wall@pressure,v])
            M=np.eye(3) if dry else np.eye(3)-wall@np.linalg.inv(wall+film)
            root=np.linalg.solve(arm_flex()+ARM.T@M@wall@ARM,ARM.T@M@(b+wall@pressure)-v)
            np.testing.assert_allclose(y[3:],root,rtol=1e-10)
            np.testing.assert_allclose(y[:3],M@(b+wall@(pressure-ARM@root)),atol=1e-13)

    def test_faulted_service(self):
        for fault in ('bar','socket','map'):
            record,maps=deepcopy(self.record),deepcopy(self.maps)
            if fault=='bar': record['handles']['upper_4_aft']['toward_negative_x']=['gearbox']
            if fault=='socket': record['deep_socket']={}
            if fault=='map': maps['collar']['seats'][3]['both']+=1
            with self.assertRaises(AssertionError): fit(self.mesh,record,maps,self.base)

    def test_faulted_solution(self):
        for key,value in [('force_N',[500.]*10),('moment_Nm',[[0,0]]*10),('face_peak_MPa',0),
                          ('pressure_MPa',[120.]*10),('compression_N',[[0.,0.]]*2)]:
            data=deepcopy(self.results)
            data['cases']['5_full_net_collar_nominal_-1'][key]=value
            with self.assertRaises(AssertionError): mechanics(data,self.maps)

    def test_replay_damaged(self):
        try: import scipy.sparse
        except ImportError: self.skipTest('Install local SciPy for solver replay')
        ref=load('tests/validation/flange_load.json')
        a=assemble(5,ref['corner'],True,4,.65)
        contact=contacts(a,self.maps['collar']['seats'],16,C['core_diameter'])
        for trial,sign in [('proud',1),('recess',-1)]:
            v=run(a,contact,ref['centroid'],sign,trial)
            expected=self.results['cases'][f'5_void_net_collar_{trial}_{sign:+}']
            for field in ('pressure_MPa','force_N','moment_Nm','max_gap_um','face_N','tilt_mrad'):
                np.testing.assert_allclose(v[field],expected[field],atol=1e-6)


if __name__=='__main__': unittest.main()

