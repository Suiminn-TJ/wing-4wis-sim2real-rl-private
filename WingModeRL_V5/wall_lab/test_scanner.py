"""Checks that the independent and shared-instrument contracts cannot be silently interchanged."""
import unittest
from copy import deepcopy
import numpy as np
import common_axis as c
import common_study as s
import distance_trial as d
from common import load
from one_wall import recipe,calibration_for
from replay_wall import detail,VIRTUAL,unpack
from signal_preview import stress


class ScannerContract(unittest.TestCase):
    def test_no_leak_or_redraw(self):
        submitted=s.q.example()
        saved=deepcopy(submitted)
        for m in ("V17","Z17"):
            self.assertEqual(c.task(submitted,m,28.),saved)
        x=c.task(submitted,"X17",22.03)
        self.assertEqual(submitted,saved)
        self.assertEqual(x["device_yaw_deg"],22.03)
        self.assertEqual(dict(x,device_yaw_deg=25.),saved)
        for invalid in (None,np.nan,np.inf):
            with self.assertRaises(ValueError):c.task(submitted,"X17",invalid)
        for raw in (dict(submitted,device_yaw_deg=-17),dict(submitted,heading_constraints=[])):
            with self.assertRaises(ValueError):c.task(raw,"X17",22.)
        with self.assertRaises(ValueError):calibration_for("X34",1105201,"check_m3")

    def test_true_axis_is_additional(self):
        def read(method):
            return detail(VIRTUAL/("DeviceRight__same_m3__1105201__"+method))
        a,b,x=map(read,c.METHODS)
        for rec in (a,b,x):
            self.assertEqual(rec["task"],s.q.example())
            self.assertEqual(rec["replay"]["physicalDevice"],22)
            self.assertTrue(rec["replay"]["metrics"]["released"])
        self.assertLess(a["replay"]["metrics"]["max_constraint_deg"],.3)
        self.assertFalse(a["replay"]["metrics"]["ok"])  # cancellation cannot rescue original failure
        self.assertEqual(b["replay"]["priorVerdict"],"success")
        self.assertEqual(b["replay"]["metrics"]["failure"],"device_axis")
        self.assertGreater(b["replay"]["metrics"]["max_constraint_deg"],3.)
        self.assertEqual(b["replay"]["calibration"],x["replay"]["calibration"])
        self.assertEqual(b["plan"]["plannedDevice"],25.)
        self.assertEqual(x["plan"]["plannedDevice"],x["replay"]["calibration"]["angle"])
        self.assertLess(x["replay"]["metrics"]["max_constraint_deg"],.3)
        self.assertTrue(x["replay"]["metrics"]["ok"])

    def test_plot_support_and_physical_sign(self):
        from replay_wall import slice_trial
        for method in c.METHODS:
            out=slice_trial("DeviceRight__same_m3__1105201__"+method)
            arc=out["axisTrace"][0]
            self.assertEqual(out["device"],22.)
            self.assertEqual(out["metrics"]["max_constraint_deg"],arc["peak_deg"])
            values=np.asarray(arc["points"])
            self.assertTrue(np.all((values[:,0]>=arc["from_s"]-1e-8)&(values[:,0]<=arc["to_s"]+1e-8)))
            self.assertLessEqual(np.max(np.abs(values[:,1])),arc["peak_deg"]+.001)
            if method=="Z17":self.assertLess(values[:,1].mean(),-2.9)
            else:self.assertLess(abs(values[:,1].mean()),.20)

    def test_all_common_fixtures(self):
        seen=set()
        for job in s.registered():
            if job["method"]!="X17":continue
            seed=job["seed"]
            p=job["profile"]
            if p==s.FRESH:p="same_m3" if job["sensor"]["drift_deg"]<0 else "same_p3"
            if (p,seed) in seen:continue
            spec=recipe(p,seed)
            for k in ("sensor","config","direction","stim"):self.assertEqual(spec[k],job[k])
            m=calibration_for("X17",seed,p)
            self.assertEqual(m,calibration_for("X34",seed,p))
            self.assertEqual(m["angle"],job["extrinsic"]["yaw"])
            self.assertEqual(m["session"],job["cal_session"])
            seen.add((p,seed))
        self.assertEqual(len(seen),25)

    def test_range_only_no_extra_authority(self):
        a=d.registry()
        b=d.registered()
        self.assertEqual(len(a),300)
        self.assertEqual([d.extend(item) for item in a],b)
        for i in (0,149,150,299):
            old,new=a[i],b[i]
            self.assertEqual(new["sensor"]["range_m"],3.4)
            self.assertEqual(new["extrinsic"],old["extrinsic"])
            if i>=150:self.assertEqual(d.scene(new),s.scene(old))
            else:self.assertEqual(d.scene(new),s.f.scene(old["scene"]))
        self.assertEqual(len(set(v["scene"] for v in b)),60)

    def test_visibility_seed_and_limit(self):
        job=next(v for v in d.registry() if v["scene"]=="P10_1091215")
        sc=d.scene(job)
        short=stress(sc,job["extrinsic"],limit=3)
        self.assertFalse(short["complete"])
        self.assertEqual(short["samples"],3)
        self.assertEqual(short,stress(sc,job["extrinsic"],limit=3))
        with self.assertRaises(ValueError):stress(sc,job["extrinsic"],dropout=1.25)
        lost=stress(sc,job["extrinsic"],dropout=1.,limit=6)
        self.assertEqual(lost["failed"],6*lost["trials_per_pose"])
        self.assertTrue(lost["alerts"])
