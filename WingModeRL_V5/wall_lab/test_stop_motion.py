"""Boundary and sign checks for the V5 experimental trajectory refinements."""
from collections import deque
from types import SimpleNamespace
import math,unittest
import numpy as np
import v5_control as control
from common import objhash
import flow_plan,wheel_pivot,pivot_motion,steering_delay,landing,turn_center,stop_motion
from wheel_pilot import case
from tour_study import direct

class Refinements(unittest.TestCase):
    def test_queue_at_handoff(self):
        x=deque([1,2,3])
        for delay,expected in ((0,[]),(1,[3]),(2,[2,3]),(3,[1,2,3]),(5,[1,1,1,2,3])):
            self.assertEqual(list(steering_delay.extend(x,delay)),expected)
        self.assertEqual(list(x),[1,2,3])
        with self.assertRaises(ValueError):steering_delay.extend(x,-1)

    def test_signed_spin_braking(self):
        for yaw in np.r_[np.linspace(-2*math.pi,2*math.pi,400),0.,1.e-10,-1.e-10]:
            rate=pivot_motion.angular_target(yaw)
            self.assertAlmostEqual(rate,-pivot_motion.angular_target(-yaw))
            self.assertGreaterEqual(yaw*rate,0.)
            loss=abs(rate)*pivot_motion.LAG+rate**2/(2*pivot_motion.BRAKE)
            self.assertLessEqual(loss,abs(yaw)+1.e-9)
            self.assertLessEqual(abs(rate),pivot_motion.MAX_W+1.e-10)

    def test_pivot_limiter_and_audit(self):
        raw=np.array((.020,-.013,.24))
        r=pivot_motion.adjust("joint",.25,raw,.004,.55)
        self.assertAlmostEqual(np.linalg.norm(r[:2]),pivot_motion.RADIUS*abs(r[2]))
        record=np.array([[5,0,.004,.55,.25,*raw,*r]])
        self.assertEqual(pivot_motion.validate(record,"joint")["altered"],1)
        record[0,10]*=-1.
        with self.assertRaises(AssertionError):pivot_motion.validate(record,"joint")
        self.assertEqual(pivot_motion.validate([],"joint")["eligible"],0)
        np.testing.assert_equal(raw[:2],pivot_motion.adjust("joint",.25,raw,.017,.55)[:2])

    def test_joint_plan_preserves_user_turns(self):
        # A return arrow requires a 180° reversal there. Add the full turn at
        # launch instead of replacing the reversal and conflicting with that arrow.
        for angle in (-360.,0.,360.):
            raw=case(0)[0]
            if angle:raw["spins"].insert(0,dict(vertex=0,delta_deg=angle))
            sc=direct(raw)[1]
            before=objhash(sc)
            out,notes=flow_plan.prepare(sc)
            wheel_pivot.invariant(sc,out)
            self.assertEqual(before,objhash(sc))
            self.assertEqual(out["raw_xy"],raw["path"])
            self.assertEqual(out["input"]["heading_constraints"],raw["heading_constraints"])
            rotations=[e["theta1"]-e["theta0"] for e in out["legs"] if e["directed"]]
            self.assertAlmostEqual(sum(rotations),math.radians(angle+180.))
            self.assertTrue(all(abs(v)<=math.pi+.000001 for v in rotations))

    def test_reject_conflicting_exit(self):
        from v5_task import Rejection
        raw=case(0)[0]
        raw["spins"][0]["delta_deg"]=360.
        with self.assertRaisesRegex(Rejection,"入口航向"):
            direct(raw)

    def test_user_forbids_optional_spin(self):
        raw=case(1)[0]
        sc=direct(raw)[1]
        sc["input"]["allow_stop_and_rotate"]=False
        result,notes=flow_plan.prepare(sc)
        self.assertIs(sc,result)
        self.assertEqual(notes,[])

    def test_landing_equation(self):
        d=np.linspace(-.01,.21,201)
        v=np.array([landing.braking(r) for r in d])
        self.assertGreaterEqual(v.min(),0.)
        self.assertTrue((np.diff(v)>=0.).all())
        np.testing.assert_allclose((v[v>0]+landing.A*landing.LAG)**2/(2*landing.A),d[v>0],atol=1.e-12)

    def test_landing_limits_and_no_creep(self):
        for theta in np.linspace(-3.5,3.5,7):
            p=dict(stop=True,spin=False,L=.4,theta0=0.,theta1=0.,speed=[.26,.26],comfort_mps=.26,
                   hard=False,tangent=theta)
            ref=[0,.394,0.,0.,0.,0.]
            self.assertIsNone(landing.project(p,ref,theta,0.,0.,np.zeros(3),.33,"landing"))
            self.assertIsNone(landing.project(dict(p,stop=False),ref,theta,.03,0.,np.zeros(3),.33,"landing"))
            self.assertIsNone(landing.project(p,ref,theta,.03,0.,np.zeros(3),.33,"cap"))
            for old in (.03,.06,.13):
                a,cmd,lim=landing.project(p,ref,theta,old,0.,np.zeros(3),.33,"landing")
                self.assertAlmostEqual(a[0],cmd)
                self.assertTrue(np.max(abs(a[1:]))<1.e-10)
                self.assertLessEqual(abs(old-cmd),control.ACC*.02+1.e-10)
                self.assertLessEqual(cmd,lim)
                self.assertLessEqual(lim,.26)

    def test_instantaneous_center_all_quadrants(self):
        for a in np.linspace(-3*math.pi,3*math.pi,11):
            for w in (-.28,-.08,0.,.006,.08,.28):
                for error in ((-.012,-.006),(0.,0.),(.0005,.001),(.008,0.)):
                    cmd=turn_center.velocity(error,a,w)
                    world=complex(*cmd)*np.exp(1j*a)
                    self.assertLessEqual(abs(world),turn_center.RADIUS*abs(w)+1.e-10)
                    self.assertAlmostEqual((world*complex(*error).conjugate()).imag,0.)
                    self.assertGreaterEqual((world*complex(*error).conjugate()).real,0.)

    def test_compose_and_release(self):
        prev=control.Tracker.command
        with self.assertRaisesRegex(RuntimeError,"dry run"):
            with stop_motion.apply(True,"landing","auto"):
                self.assertIsNot(control.Tracker.command,prev)
                raise RuntimeError("dry run")
        self.assertIs(control.Tracker.command,prev)

    def test_invalid_input_or_hold_still_zero(self):
        sc=direct(case(0)[0])[1]
        i=next(k for k,r in enumerate(sc["legs"]) if not r["spin"] and r["stop"])
        e=sc["legs"][i]
        p=SimpleNamespace(pose=np.array([*e["x1"],e["theta1"]]),valid=True)
        for valid,action in ((False,control.OMNI),(True,control.HOLD)):
            a=control.Tracker(sc,SimpleNamespace(interval=i),"V5-OMNI")
            a.v=.07
            p.valid=valid
            with stop_motion.apply(True,"landing","all") as t:
                np.testing.assert_equal(a.command(p,action),np.zeros(3))
            self.assertEqual(t.stops,[])
            self.assertEqual(t.pivots,[])
            self.assertEqual(t.centers,[])

if __name__=="__main__":unittest.main()
