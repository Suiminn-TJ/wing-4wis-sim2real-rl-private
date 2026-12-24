"""Checks for motion scheduling, including cases in which no edit is permitted."""
import math
from copy import deepcopy
import unittest
import numpy as np
import v5_control as control
import v5_plan as plan
from common import objhash
from tour_study import direct
from tour_cases import task
from wheel_diagnosis import episodes
import wheel_yaw as wheel
import wheel_pivot as pivot

class Wheels(unittest.TestCase):
    def test_heading_equivalence(self):
        line=np.radians([99,-99,125,-125])
        start=np.radians([-90,90,0,0])
        alpha,sign=wheel.allocate(line,start)
        np.testing.assert_allclose(np.degrees(alpha),[-81,81,-55,55])
        np.testing.assert_array_equal(sign,-np.ones(4))
        np.testing.assert_allclose(sign*np.exp(1j*alpha),np.exp(1j*line),atol=1e-12)
        target,velocity=wheel.allocate(np.array([math.pi/2,-math.pi/2,0.,math.pi]),np.zeros(4))
        np.testing.assert_array_equal(velocity,[1,1,1,-1])
        self.assertTrue(np.all(abs(target)<=math.radians(100)))

    def test_ramp_bounds_and_restoration(self):
        nominal=plan.curve,control.curve,dict(plan.SHAPE)
        f=np.linspace(0.,1.,20001)
        with wheel.law():
            y,dy=plan.curve(f,wheel.FLAT)
            self.assertTrue(np.all(np.diff(y)>=-1.e-12))
            self.assertEqual((y[0],y[-1],dy[0],dy[-1]),(0.,1.,0.,0.))
            self.assertLess(dy.max(),1.875/wheel.EXTENT)
            for index in (0,4,3801,10000,17843,19999):
                np.testing.assert_allclose((y[index],dy[index]),control.curve(f[index],wheel.FLAT))
            np.testing.assert_allclose(np.gradient(y,f)[1:-1],dy[1:-1],atol=3e-7)
        self.assertEqual(nominal,(plan.curve,control.curve,plan.SHAPE))

    def test_pause_order(self):
        self.assertEqual([x.tolist() for x in episodes([1,0,1,1,0,0,1])],[[0],[2,3],[6]])
        self.assertEqual(episodes([False,False]),[])

    def test_forbidden_stops(self):
        sc=direct(task(1271501,"return",0))[1]
        sc["input"]["allow_stop_and_rotate"]=False
        for name in pivot.KINDS:
            result,trace=pivot.prepare(sc,name)
            self.assertIs(result,sc)
            self.assertFalse(trace)

    def test_preserve_direction_labels_and_initial_pose(self):
        sc=direct(task(1271501,"return",0))[1]
        untouched=objhash(sc)
        new,events=pivot.prepare(sc)
        self.assertTrue(events and events[0]["departure"])
        self.assertEqual(untouched,objhash(sc))
        self.assertEqual(new["knots"][0],sc["knots"][0])
        self.assertEqual(new["raw_xy"],sc["raw_xy"])
        self.assertEqual(new["arrows"],sc["arrows"])
        self.assertEqual(new["input"]["spins"],sc["input"]["spins"])
        self.assertTrue(new["legs"][0]["spin"])
        self.assertEqual(new["legs"][0]["x0"],new["legs"][0]["x1"])
        self.assertGreaterEqual(new["legs"][0]["min_m"],pivot.MARGIN)
        manual=[x for x in new["legs"] if x["directed"]]
        self.assertEqual(len(manual),1)
        self.assertAlmostEqual(manual[0]["theta1"]-manual[0]["theta0"],math.pi)
        for edit in ("spins","arrows","x"):
            changed=deepcopy(new)
            if edit=="spins":changed["input"]["spins"][0]["delta_deg"]*=-1
            if edit=="arrows":changed["arrows"][0]["yaw0"]+=.4
            if edit=="x":changed["legs"][0]["x1"]=[1.,0.]
            with self.assertRaises(AssertionError):pivot.invariant(sc,changed)

    def test_all_heading_arrows_pinned(self):
        raw=task(1271502,"cross",0)
        raw["heading_constraints"]=[dict(segment=i,start_m=0.,end_m=math.dist(l,r),
            angle_deg=raw["start_yaw_deg"],axis="body",type="world",required=True,tolerance_deg=3.)
            for i,(l,r) in enumerate(zip(raw["path"],raw["path"][1:]))]
        sc=direct(raw)[1]
        out,edits=pivot.prepare(sc)
        self.assertIs(out,sc)
        self.assertEqual(edits,[])
