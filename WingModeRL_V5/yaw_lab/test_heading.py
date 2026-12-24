"""Deterministic sensor-only tests, separate from the closed-loop MuJoCo trials."""
import cmath
from dataclasses import dataclass
from types import SimpleNamespace
from unittest import TestCase
import math
import numpy as np
from unittest.mock import patch
from heading import Alignment,DEG,PERIOD
from sync_heading import Synchronized,phase
from drive import CAP,Trial,OMNI
from compare import joint_weights

def play(alg,signed=3,initial=179,angle=-25,speed=.31,rate=0.,lag=0,rotation=0.,scale=1.,seconds=5.,gap=False):
    h=alg()
    fits=[]
    v=cmath.rect(speed,angle*DEG)
    xy=5.8-3j
    data=[]
    for k in range(int(seconds/PERIOD)):
        t=k*PERIOD
        psi=initial*DEG+t*rate
        if k:xy+=cmath.rect(1.,psi-rate*PERIOD/2)*v*PERIOD*scale
        data.append((xy*cmath.rect(1.,rotation*DEG),phase(psi+signed*DEG)))
        stamp=max(0,(k-lag)//5)*5
        x,yaw=data[stamp]
        b=h.sample(t,stamp*PERIOD,x,yaw,v,rate,not gap or k<50)
        fits.append(b/DEG)
    return h,np.array(fits)

class AlignmentTests(TestCase):
    def test_yaw_sign_and_backward(self):
        for alg in (Alignment,Synchronized):
            for a in (-176,-90,0,45,180):
                for beta in (-5.,-3.,1.5,3.):
                    h,b=play(alg,beta,angle=a)
                    self.assertAlmostEqual(b[-1],beta,places=7)
                    self.assertLessEqual(max(abs(np.diff(b))),.10000001)
                    self.assertGreaterEqual(h.first,1.45)
                    self.assertTrue((b[:72]==0.).all())

    def test_low_speed_rotation_and_motion_mismatch(self):
        for alg in (Alignment,Synchronized):
            for kwargs in (dict(speed=0.),dict(speed=.04),dict(rate=.45),dict(scale=1.12),dict(signed=10.),dict(gap=True)):
                h,b=play(alg,**kwargs)
                self.assertTrue((b==0.).all())
                self.assertIsNone(h.first)
            self.assertTrue((play(alg,signed=.4)[1]==0.).all())
            with self.assertRaises(ValueError):alg(prior=9*DEG)

    def test_position_and_yaw_rotated_together_cannot_be_identified(self):
        for alg in (Alignment,Synchronized):
            h,b=play(alg,rotation=3)
            self.assertGreater(h.accepted,0)
            self.assertTrue((b==0.).all())
            self.assertIsNone(h.first)

    def test_fixed_latency_and_yaw_wrap(self):
        self.assertEqual(play(Alignment,lag=4)[0].accepted,0)
        for lag in (0,2,4,5):
            h,b=play(Synchronized,initial=175,rate=.20,lag=lag)
            self.assertAlmostEqual(h.raw_fit/DEG,3.,places=6)
            self.assertAlmostEqual(b[-1],3.,places=6)
        self.assertTrue((play(Synchronized,lag=7)[1]==0.).all())

    def test_frozen_no_invalid_update(self):
        for alg in (Alignment,Synchronized):
            h,b=play(alg)
            initial=h.bias
            self.assertEqual(initial,h.sample(5.,4.7,0j,0.,.31+0j,0.))
            self.assertEqual(h.reason,"timing")
            self.assertEqual(initial,h.sample(5.02,5.,0j,float("nan"),.31+0j,0.))
            self.assertEqual(h.reason,"invalid")
            self.assertEqual(len(h.history),0)
            self.assertEqual(initial,h.sample(5.04,5.04,0j,0.,0j,0.))

    def test_integral_limit_corner_and_saturation(self):
        unit=Trial("A",0.)
        p=SimpleNamespace(mode=5,valid=True,twist=np.array([.2,0.,0.]),pose=np.array([0.,.01,0.]))
        e=dict(spin=False,tangent=0.)
        u=np.array([.2,-.036,0.])
        unit.last_guard=.2+0j
        with patch("drive.reference",return_value=(0.,.01,0.,0.)):
            for _ in range(140):v=unit.feedback(p,e,u,OMNI,0.)
            self.assertAlmostEqual(unit.norm_i,-CAP)
            self.assertLessEqual(np.linalg.norm(v),np.linalg.norm(u)+1e-10)
            unit.norm_i=0.;unit.last_limit=True
            unit.feedback(p,e,u,OMNI,0.);self.assertEqual(unit.norm_i,0.)
            unit.last_limit=False
            unit.feedback(p,e,u,OMNI,0.);self.assertLess(unit.norm_i,0.)
            x=unit.norm_i
            unit.feedback(p,e,u*.01,OMNI,0.);self.assertEqual(unit.norm_i,x)
            e["tangent"]=math.pi/2
            unit.feedback(p,e,u,OMNI,0.);self.assertEqual(unit.norm_i,0.)
            unit.norm_i=.01;e["spin"]=True
            unit.feedback(p,e,u,OMNI,0.);self.assertEqual(unit.norm_i,0.)

    def test_resample_shared_seeds_and_disjoint_family(self):
        rows=[dict(scene=k,seed=i) for k in ("a","b") for i in (1,2,3)]
        rows.extend([dict(scene="c",seed=i) for i in (4,5,6)])
        w=joint_weights("regression",rows,n=50)
        self.assertTrue((w[:,:3]==w[:,3:6]).all())
        self.assertFalse((w[:,:3]==w[:,6:]).all())
        self.assertTrue((w.sum(axis=1)==9).all())
        shared=[dict(scene=k,seed=i) for k in range(30) for i in range(5)]
        w=joint_weights("unseen",shared,n=100).reshape(100,30,5)
        self.assertTrue(np.all(np.linalg.matrix_rank(w)==1))
