"""Invariant checks for the simulation-only response experiments."""
from collections import deque
import math,unittest
import numpy as np
from trim_control import attenuate,ramp,YAW_ACC,DT,DEG
from steering_delay import extend
from servo_audit import standby,MARGIN,STEP
from split_turn import trajectory,side

def edge(**kw):
    return dict(dict(tangent=0.,theta0=-.1,theta1=.1,L=1.,spin=False,hard=False,stop=True),**kw)

class ControlTests(unittest.TestCase):
    def test_straight_hard_spin_and_stop_are_identical(self):
        v=np.array((.04,.01,.01))
        r=[0,.5,.001,0.,.004,.2]
        for e in (edge(spin=True),edge(hard=True),edge(theta1=-.1),edge(L=.54)):
            cmd,ky,kw=attenuate([e],r,0.,.01,v,"both")
            self.assertIs(cmd,v)
            self.assertEqual((ky,kw),(1.,1.))
        e=edge(stop=False,L=.69)
        self.assertIs(attenuate([e,edge(hard=True)],r,0.,.01,v,"side")[0],v)

    def test_no_stationary_creep_or_boost(self):
        r=[0,.3,-.001,0.,.005,-.75]
        for speed in (0.,-.02,.17):
            u=np.array((speed,.0036,.01))
            out,_,_=attenuate([edge()],r,0.,.01,u,"both")
            np.testing.assert_array_equal(out,u)
        for yaw in np.linspace(-math.pi,math.pi,13):
            c,s=math.cos(yaw),math.sin(yaw)
            forward,side=np.array([c,-s]),np.array([s,c])
            u=np.r_[.035*forward+.0036*side,-.01]
            out,ky,kw=attenuate([edge()],r,yaw,-.01,u,"both")
            self.assertAlmostEqual(forward@out[:2],.035)
            self.assertAlmostEqual(side@out[:2],ky*.0036)
            self.assertLess(kw,1.)
            self.assertLess(ky,1.)
            self.assertLessEqual(abs(out[2]+.01),YAW_ACC*DT+1.e-12)
        r[2]=.008;r[4]=1.5*DEG
        self.assertIs(attenuate([edge()],r,0.,.01,u,"both")[0],u)

    def test_queue_origin(self):
        before=deque([5,6,7])
        for n,expected in enumerate(([],[7],[6,7],[5,6,7],[5,5,6,7],[5,5,5,6,7])):
            self.assertEqual(list(extend(before,n)),expected)
        self.assertEqual(list(before),[5,6,7])
        with self.assertRaises(ValueError):extend(deque(),3)

    def test_full_twenty_millisecond_clock_before_steering(self):
        f=np.zeros((22,5))
        f[:,1]=.15
        w=np.zeros((len(f),11,4))
        w[5,1,0]=.51
        valid,goal,ref,waiting=standby(dict(wheels=w,forwarded=f))
        self.assertTrue(valid.all())
        self.assertTrue(waiting[5:16].all())
        self.assertFalse(waiting[16])
        self.assertAlmostEqual(ref[16,1],STEP)
        self.assertTrue((ref[:16]==0.).all())
        self.assertLessEqual(abs(ref).max(),MARGIN)
        np.testing.assert_allclose(goal,np.pi/2)

    def test_static_sector_rejects_boundary_crossing(self):
        e=edge(x0=[0.,0.],x1=[1.,0.],shape="smooth",theta0=.13,theta1=.13)
        result=trajectory(e,True)
        self.assertIsNotNone(result)
        self.assertLess(result[2],1.e-9)
        bad=dict(e,theta0=-1.15,theta1=-2.0)
        self.assertIsNone(trajectory(bad,True))
        self.assertEqual(len(list(side({},dict(e,hard=True),True,1.2))),1)
