import unittest
from dataclasses import replace
import numpy as np
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation
from geometry_dynamics.plant import (dictionary_reference, mass_properties, rotation,
                                     actuator_rate)


def state(v=(0,0,0), angles=(0,0,0), w=(0,0,0)):
    xyzw = Rotation.from_euler('xyz',angles).as_quat()
    return np.r_[np.zeros(3),v,xyzw[[3,0,1,2]],w]


class TestDynamics(unittest.TestCase):
    def setUp(self):
        self.p = dictionary_reference()

    def test_hover(self):
        x=state(); t=np.full(4,self.p.m*self.p.g/4)
        np.testing.assert_allclose(self.p.rhs(x,t),0,atol=1e-12)

    def test_legacy_equivalence(self):
        # Independent transcription of the original Newton-Euler force and moment equations.
        rng=np.random.default_rng(42); p=self.p
        for _ in range(250):
            v=rng.uniform(-15,15,3); w=rng.uniform(-10,10,3)
            phi,theta,psi=rng.uniform(-1.3,1.3,3); T=rng.uniform(0,9.0519,4)
            R=Rotation.from_euler('xyz',[phi,theta,psi]).as_matrix()
            vd=R.T@np.array([0.,0.,-p.g])+ (np.array([0.,0.,sum(T)])-p.Dv@v)/p.m-np.cross(w,v)
            M=np.vstack((p.rotor_r[:,1],-p.rotor_r[:,0],p.kq_over_t*p.reaction_sign))
            wd=np.linalg.solve(p.J,M@T-p.Dw@w-np.cross(w,p.J@w))
            s=state(v,[phi,theta,psi],w); d=p.rhs(s,T)
            np.testing.assert_allclose(d[:6],np.r_[R@v,vd],atol=1e-10)
            np.testing.assert_allclose(d[10:],wd,atol=1e-10)
            np.testing.assert_allclose(s[6:10]@d[6:10],0,atol=1e-12)

    def test_pitch_singularity(self):
        for theta in [np.pi/2-1e-8,np.pi/2,np.pi/2+1e-8,-np.pi/2]:
            s=state((3,4,5),(.2,theta,.3),(2,3,4))
            self.assertTrue(np.isfinite(self.p.rhs(s,np.ones(4))).all())
            R=rotation(s[6:10]);np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12)
        a=self.p.rhs(state(angles=(.2,np.pi/2-1e-8,.3),w=(2,3,4)),np.ones(4))
        b=self.p.rhs(state(angles=(.2,np.pi/2+1e-8,.3),w=(2,3,4)),np.ones(4))
        self.assertLess(np.linalg.norm(a-b),1e-5)

    def test_free_fall(self):
        p=replace(self.p,Dv=np.zeros((3,3)),Dw=np.zeros((3,3)))
        s=state((1,2,3),(.4,1.5,-.4),(4,5,6)); sol=solve_ivp(lambda t,x:p.rhs(x,np.zeros(4)),[0,.5],s,rtol=1e-10,atol=1e-12)
        t=sol.t[-1]; v0=rotation(s[6:10])@s[3:6]; end=sol.y[:,-1]
        np.testing.assert_allclose(end[:3],v0*t+[0,0,-p.g*t*t/2],atol=1e-8)
        np.testing.assert_allclose(rotation(end[6:10])@end[3:6],v0+[0,0,-p.g*t],atol=1e-8)

    def test_torque_free_conservation(self):
        J=np.array([[.0021,.0002,-.0001],[.0002,.0027,.0002],[-.0001,.0002,.0038]])
        p=replace(self.p,J=J,Dv=np.zeros((3,3)),Dw=np.zeros((3,3)))
        s=state(w=(2,3,4)); sol=solve_ivp(lambda t,x:p.rhs(x,np.zeros(4)),[0,2],s,rtol=1e-10,atol=1e-12)
        h0=J@s[10:]; e0=.5*s[10:]@h0
        for x in sol.y.T:
            w=x[10:];h=rotation(x[6:10])@J@w
            np.testing.assert_allclose(h,h0,atol=1e-9)
            self.assertAlmostEqual(.5*w@J@w,e0,places=9)
            self.assertAlmostEqual(np.linalg.norm(x[6:10]),1,places=9)

    def test_mass_properties(self):
        m,c,J=mass_properties([1,2],[[0,0,0],[1,1,0]],[np.eye(3)*.1,np.eye(3)*.2])
        self.assertEqual(m,3); np.testing.assert_allclose(c,[2/3,2/3,0]); self.assertAlmostEqual(J[0,1],-2/3)
        m2,c2,J2=mass_properties([1,2],[[4,5,6],[5,6,6]],[np.eye(3)*.1,np.eye(3)*.2])
        np.testing.assert_allclose(c2,c+[4,5,6]);np.testing.assert_allclose(J2,J)
        with self.assertRaises(ValueError):replace(self.p,J=np.diag([1.,1.,3.]))

    def test_wind_and_drag(self):
        p=replace(self.p,C2=np.array([.01,.02,.03])); s=state((10,0,0))
        t=np.zeros(4); no_drag=p.rhs(s,t,wind_I=[10,0,0]); calm=p.rhs(s,t)
        self.assertAlmostEqual(no_drag[3],0);self.assertAlmostEqual(calm[3],-(.15*10+.01*100)/p.m)
        F,Q=p.aerodynamic_wrench(np.array([2.,-3.,4.]),np.array([1.,2.,-1.]))
        self.assertLess(F@np.array([2.,-3.,4.])+Q@np.array([1.,2.,-1.]),0)
        with self.assertRaises(ValueError): replace(p,C2=[-1,0,0])

    def test_propulsive_wrench(self):
        p=self.p; T=np.array([2.,0,0,0]); F,M=p.propulsive_wrench(T)
        np.testing.assert_allclose(F,[0,0,2]); np.testing.assert_allclose(M,np.cross(p.rotor_r[0],F)+[0,0,1.2])
        with self.assertRaises(ValueError):p.propulsive_wrench([-1,0,0,0])
        with self.assertRaises(ValueError):replace(p,rotor_axis=np.zeros((4,3)))
        axis=np.tile([0.,0.,1.],(4,1));axis[0]=[0.,.6,.8]; q=replace(p,rotor_axis=axis)
        np.testing.assert_allclose(q.propulsive_wrench(T)[0],[0,1.2,1.6])

    def test_actuator_step(self):
        tau=.060538; gain=9.0519; u=np.full(4,.5)
        end=solve_ivp(lambda t,T:actuator_rate(T,u),[0,tau],np.zeros(4),rtol=1e-10,atol=1e-12).y[:,-1]
        np.testing.assert_allclose(end,gain*.5*(1-np.exp(-1)),atol=1e-9)
        np.testing.assert_allclose(actuator_rate(np.zeros(4),np.ones(4),limit_N=1.8639),np.full(4,1.8639/tau))


if __name__=='__main__':unittest.main()
