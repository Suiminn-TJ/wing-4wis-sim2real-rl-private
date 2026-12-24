"""Regression tests on synthetic public receipts and paired, read-only archives."""
import unittest
import numpy as np
from integrity import DirectionCheck
from distance_check import TravelBuffer,TravelCheck
from wall_filter import WHY


def straight(deg, speed=.10, n=480):
    r=np.zeros((n,30))
    tick=np.arange(n)
    r[:,0]=tick
    r[:,5]=speed
    r[:,8]=r[:,29]=1.
    r[:,9]=.02*tick*speed
    r[:,12]=-1.
    r[5::5,12]=tick[5::5]-5
    r[5::5,14]=WHY.index("valid")
    r[5::5,18]=np.deg2rad(deg)
    r[5::5,20:22]=30
    return r


def monitor(method,r):
    test=method(1.+0j,.105-.022j)
    noticed=[event for i in range(len(r)) if (event:=test.step(r,i))]
    if test.first_alarm:assert noticed==[test.first_alarm]
    return test


class PublicDirection(unittest.TestCase):
    def test_causal_slow_and_fast(self):
        for bias in (-3.,3.):
            r=straight(bias)
            self.assertEqual(monitor(DirectionCheck,r).credible,0)
            result=monitor(TravelCheck,r)
            event=result.first_alarm
            self.assertAlmostEqual(event["degree"],bias,delta=.02)
            self.assertGreaterEqual(event["span_m"],.45)
            self.assertGreaterEqual(event["time_s"],4.8)
            self.assertIsNone(monitor(TravelCheck,r[:event["tick"]]).first_alarm)
            faster=monitor(DirectionCheck,straight(bias,.32))
            self.assertLess(faster.first_alarm["time_s"],event["time_s"])

    def test_small_difference_vs_no_evidence(self):
        for bias in (-1.,0.,1.):
            result=monitor(TravelCheck,straight(bias))
            self.assertIsNone(result.first_alarm)
            self.assertGreater(result.credible,0)
        r=straight(3.)
        r[:,20:22]=7
        for data in (r,straight(3.,0.)):
            test=monitor(TravelCheck,data)
            self.assertEqual(test.credible,0)
            self.assertIsNone(test.first_alarm)

    def test_gap_discards_partial_evidence(self):
        for field,value in ((8,0),(12,-1),(12,195),(14,0),(29,0)):
            r=straight(-3.,n=400)
            r[195,field]=value
            test=monitor(TravelCheck,r)
            self.assertEqual(test.credible,0)
            self.assertLess(len(test.trajectory),42)
        r=straight(3.)
        r[5,0]=4
        with self.assertRaises(ValueError):monitor(TravelCheck,r)

    def test_bounded_motion_memory(self):
        window=TravelBuffer(41)
        for i in range(200):window.append((0.,i*.001))
        self.assertEqual(len(window),151)
        self.assertAlmostEqual(window.length,.15)
        window.clear()
        self.assertEqual(window.length,0.)
        for i in range(210):window.append((i*.011,0.))
        self.assertLessEqual(window.length,1.)
        self.assertAlmostEqual(window.length,(len(window)-1)*.011)
        for i in range(180):window.append((0.,i*.035))
        self.assertEqual(len(window),41)


class ArchiveContract(unittest.TestCase):
    def test_warning_never_replaces_observed_loss(self):
        from replay_wall import detail,VIRTUAL
        x=detail(VIRTUAL/"P10_1045603__fresh_axis__1046705__V17")
        warning=x["plan"]["visibility"]["thin"][0]
        loss=x["plan"]["loss"]
        self.assertEqual((warning["segment"],warning["min_sectors"]),(1,3))
        self.assertEqual((loss["segment"],loss["sectors"],loss["age_ms"]),(2,2,220))
        self.assertAlmostEqual(loss["stamp_s"],25.10)
        self.assertAlmostEqual(loss["time_s"],25.22)
        self.assertFalse(x["replay"]["metrics"]["ok"])
        self.assertTrue(x["replay"]["metrics"]["released"])

    def test_personal_calibration_matches_registry(self):
        from one_wall import recipe,calibration_for
        from field_study import load,SPEC,FIXED
        checked=set()
        for job in load(SPEC/"jobs.json"):
            if job["method"]!="Z17":continue
            seed=job["seed"]
            profile=job["profile"] if job["profile"] in FIXED else (
                "check_m3" if job["sensor"]["drift_deg"]<0 else "check_p3")
            if (seed,profile) in checked:continue
            raw=recipe(profile,seed)
            cal=calibration_for("Z17",seed,profile)
            for key in ("config","sensor","stim","direction"):
                self.assertEqual(raw[key],job[key],job["tag"])
            self.assertEqual(cal["session"],job["cal_session"])
            self.assertEqual(cal["angle"],job["extrinsic"]["yaw"])
            checked.add((seed,profile))
        self.assertEqual(len(checked),25)
        for other in ("rolling","check_m1","crawl_p3","joint_drive"):
            with self.assertRaises(ValueError):calibration_for("Z17",1065101,other)
