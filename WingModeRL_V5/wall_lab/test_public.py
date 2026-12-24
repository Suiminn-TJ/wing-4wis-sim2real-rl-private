"""Small fail-closed tests for the NumPy-only measurement interface and preview."""
import unittest
import numpy as np
from public_replay import replay,validate,summary
from test_walls import rect,single
from sightline import check
from plan_wall import EXTRINSIC
import sweep_study as s
from anticipation import prepared,invariants

def still(lag=100):
    segments=rect(-.9,-.84,.76,.93)
    tick=np.arange(0,700,20,dtype=np.int64)
    n=len(tick)
    pose=np.zeros((n,3))
    pose[:,2]=np.deg2rad(3.)
    first=np.arange(0,700-lag,100,dtype=np.int64)
    return dict(segments=segments,pose=pose,twist=np.zeros_like(pose),valid=np.ones(n,bool),
            mount=np.zeros(3),tick_ms=tick,pose_ms=tick.copy(),direction=np.asarray(1),
            first_ms=first,arrival_ms=first+lag,units=np.tile(single(segments,np.zeros(3)),(len(first),1)))

class PublicReplay(unittest.TestCase):
    def test_reject_extra_keys_and_ambiguous_shape(self):
        data=still()
        for key in ("truth","target","task","x_true","map_rotation_deg"):
            with self.assertRaises(ValueError):replay(dict(data,**{key:1}))
        for x in (dict(units=data["units"].astype(float)),dict(direction=np.array(2)),
                  dict(mount=np.array([1.,2.])),dict(valid=np.full_like(data["tick_ms"],3)),
                  dict(pose=data["pose"][:-1]),dict(twist=data["twist"]*np.nan),
                  dict(segments=rect(0,0,0,1))):
            with self.assertRaises(ValueError):replay(dict(data,**x))

    def test_clocks(self):
        for key,where,val in (("first_ms",0,20),("pose_ms",0,20),("pose_ms",2,0),
                ("arrival_ms",0,80),("arrival_ms",2,200),("first_ms",3,100),("tick_ms",4,99),
                ("arrival_ms",-1,700),("first_ms",0,-20)):
            d=still()
            d[key][where]=val
            with self.assertRaises(ValueError):validate(d)

    def test_no_future_and_no_grace(self):
        d=still()
        a=replay(d)
        self.assertEqual(summary(d,a)["first_usable_ms"],100)
        self.assertLess(abs(np.rad2deg(a[-1]["yaw_rad"])),.15)
        # Late changes can have no retroactive effect on the returned rows.
        d["units"][3:]=0
        b=replay(d)
        self.assertEqual(a[:20],b[:20])
        self.assertEqual(b[20]["scan_age_ms"],200)
        self.assertEqual(b[21]["latched_error"],"wall_lost")
        self.assertTrue(all(not r["observation_valid"] for r in b[21:]))
        for lag in (100,120,140):
            d=still(lag)
            result=summary(d,replay(d))
            self.assertEqual(result["first_abort_ms"],220 if lag==140 else None)
            self.assertLessEqual(result["peak_usable_scan_age_ms"],200)

    def test_latch_pose_and_dropouts(self):
        d=still()
        d["pose_ms"][:12]=0
        rows=replay(d)
        self.assertTrue(rows[10]["observation_valid"])
        self.assertEqual(rows[11]["latched_error"],"stale_pose")
        self.assertFalse(rows[-1]["observation_valid"])
        d=still()
        d["valid"][7]=False
        rows=replay(d)
        self.assertEqual(rows[7]["latched_error"],"invalid_pose")
        self.assertFalse(rows[-1]["observation_valid"])
        d=still()
        d["units"][:]=0
        self.assertEqual(summary(d,replay(d))["valid_ticks"],0)

    def test_domain_and_free_pose(self):
        sc=s.scene("P10_1024102")
        narrow=check(sc,EXTRINSIC,1.7)
        self.assertTrue(narrow["complete"])
        self.assertEqual(narrow["alerts"][0]["segment"],4)
        self.assertEqual(narrow["alerts"][0]["first_supported_m"],2.4)
        self.assertFalse(check(sc,EXTRINSIC,3.4)["alerts"])
        raw=s.scene("P10_1024120")
        new,log=prepared(raw)
        self.assertTrue(log)
        invariants(raw,new)
        self.assertGreater(log[0]["after"]["slowest_m_s"],40*log[0]["before"]["slowest_m_s"])
        self.assertEqual(new["raw_xy"],raw["raw_xy"])
        self.assertEqual(new["input"],raw["input"])
