"""Independent calibration, placement and route-invariance tests for the isolated lab."""
from copy import deepcopy
import unittest
import numpy as np
from common import load,sha
from walls import DEG
from registration import angle_fit,calibrate
from calibration import dataset,CAL_SEEDS,source
from anticipation import prepared,invariants
from confirm import scene
from placement import guide
from one_wall import calibrated
from test_walls import rect
from walls import WallMap

class RegistrationTest(unittest.TestCase):
    def test_independent_rotation(self):
        a=np.arange(11)+.2j
        for theta in (-.1,.0,.055):
            actual,rms=angle_fit(a*np.exp(1j*theta)+55j,a)
            self.assertAlmostEqual(actual,theta)
            self.assertLess(rms,1.e-9)
        with self.assertRaises(ValueError):angle_fit(np.ones(5),np.ones(5))

    def test_distinct_sessions_and_missing_information(self):
        for i in CAL_SEEDS:
            self.assertNotEqual(calibrated(i)["session"],"left_"+str(i))
        for group in ("parallel","absent","left","right","nominal"):
            f,_=dataset(CAL_SEEDS[0],group)
            if group in ("parallel","absent"):
                self.assertFalse(f["qualified"])
                self.assertNotIn("calibrated_mount_deg",f)
            else:
                self.assertTrue(f["qualified"])
                self.assertLess(abs(f["residual_deg"]),.07)

    def test_recording_rejection(self):
        grid=WallMap(rect(-1,-1,1,1))
        public=np.zeros((30,5))
        ticks=np.arange(0,30,5)
        units=np.zeros((6,720),np.uint16)
        for stamps in (ticks[::-1],ticks+100,np.zeros_like(ticks),-ticks):
            with self.assertRaises(ValueError):calibrate(grid,public,stamps,units)
        with self.assertRaises(ValueError):calibrate(grid,public,ticks,units.astype(float))
        public[0,0]=np.nan
        with self.assertRaises(ValueError):calibrate(grid,public,ticks,units)

    def test_free_yaw_only_and_tamper_detection(self):
        old=scene("P10_978119")
        orig=deepcopy(old)
        new,changes=prepared(old)
        self.assertTrue(changes)
        self.assertEqual(old,orig)
        invariants(orig,new)
        modified=deepcopy(new)
        hard=next(r for r in modified["legs"] if r["hard"])
        hard["theta0"]+=.0001
        with self.assertRaises(AssertionError):invariants(old,modified)
        spin=deepcopy(scene("P9"))
        next(x for x in spin["legs"] if x["spin"])["directed"]=False
        if spin!=scene("P9"):
            with self.assertRaises(AssertionError):invariants(scene("P9"),spin)

    def test_public_only_start_guide(self):
        record=scene("P10_1009128")
        prior=deepcopy(record)
        profile=dict(layer="D2p")
        self.assertIsNone(guide(record,profile,{}))
        raw=np.zeros((1,35))
        self.assertFalse(guide(record,profile,{"wall_log":raw})["available"])
        raw[0,29]=1
        raw[0,20]=24
        raw[0,9:12]=record["knots"][0]
        result=guide(record,profile,{"wall_log":raw})
        self.assertEqual(result["observable_axes"],1)
        self.assertIn("仅一个",result["text"])
        self.assertEqual(record,prior)
