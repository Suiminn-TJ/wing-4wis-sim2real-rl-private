"""Estimator-only validation. The ray generator appears exclusively on the sensor side."""
import unittest
import math
import cmath
import numpy as np
from walls import WallMap,DT,DEG,wrap,BEAM
from wall_filter import Fusion,DETAIL
from ranger import Laser,Scan
from sensing import ranges

def rect(x0,y0,x1,y1,rotation=0.):
    q=np.array([complex(x0,y0),complex(x1,y0),complex(x1,y1),complex(x0,y1)])*cmath.rect(1.,rotation)
    a=np.column_stack([q.real,q.imag])
    return np.stack([a,np.roll(a,-1,axis=0)],axis=1)

def single(edges,pose,config=Scan()):
    laser=Laser(config,1141)
    return laser.emit(0,pose,edges)[1]

class Geometry(unittest.TestCase):
    def test_native_ranges(self):
        edges=rect(-1,-1,1,1)
        t=np.array([.02,.04,3.06])
        self.assertTrue(np.array_equal(single(edges,t),np.rint(ranges(t,edges)*500)))
    def test_orthogonal_frame_rotations_and_sign(self):
        for ref in (-73.,-25.,0.,17.,136.):
            edges=rect(-.8,-.85,.95,.87,ref*DEG)
            m=WallMap(edges)
            for true in (179.,-178.,0.,36.,89.,121.):
                for b in (-5.,3.,5.):
                    p=np.array([.04,.09,true*DEG])
                    r=single(edges,p)
                    estimate=complex(*p[:2])+.015-.01j
                    q=m.infer(.002*r,estimate,wrap(p[2]+b*DEG))
                    self.assertTrue(q.ok)
                    self.assertLess(abs(wrap(q.heading-p[2])),.15*DEG)
                    correction=complex(q.dx,q.dy)*m.rot.conjugate()
                    self.assertLess(abs(correction+.015-.01j),.003)
    def test_lever_arm_and_mount(self):
        edges=rect(-.8,-.9,.9,.8)
        m=WallMap(edges)
        config=Scan(mount_deg=34.,ox=.12,oy=-.045)
        t=np.array([.04,.1,2.54])
        r=single(edges,t,config)
        q=m.infer(.002*r,complex(*t[:2]),2.57,34.*DEG,.12-.045j)
        self.assertTrue(q.ok)
        self.assertLess(abs(wrap(q.heading-t[2])),.15*DEG)
        self.assertLess(abs(q.dx)+abs(q.dy),.002)
    def test_ambiguous_is_not_silent(self):
        e=rect(-1,-1,1,1)
        with self.assertRaises(ValueError):WallMap(np.concatenate([e,rect(-.4,-.4,.4,.4,.41)]))
        m=WallMap(e)
        self.assertFalse(m.infer(np.zeros(720),0j,0.).ok)
        self.assertFalse(m.infer(np.ones(720),0j,0.).ok)
        self.assertFalse(m.infer(single(e,np.array([0.,0.,0.]))*.002,0j,.26).ok)
    def test_pose_quadrant_is_an_assumption(self):
        e=rect(-1,-1,1,1)
        m=WallMap(e)
        q=m.infer(.002*single(e,np.array([0.,0.,0.])),0j,math.pi*.5)
        self.assertTrue(q.ok)
        ref=m.infer(.002*single(e,np.array([0.,0.,0.])),0j,0.)
        self.assertTrue(ref.ok)
        self.assertAlmostEqual(q.heading-ref.heading,math.pi*.5,places=10)
    def test_impossible_initial_association(self):
        m=WallMap(rect(-4,-4,4,4))
        a=Fusion(m,"hybrid")
        near=rect(-.7,-.7,.8,.8)
        for k in range(16):
            p=(k,single(near,np.zeros(3))) if k%5==0 else None
            a.step(k,k-k%5,0j,0.,0j,0.,True,p)
        self.assertEqual(a.abort,"wall_lost")
        self.assertFalse(a.ready)
        self.assertEqual(a.count,0)

class Timing(unittest.TestCase):
    def test_fixed_latency_step_and_wall_loss(self):
        edges=rect(-1.,-.68,4.,.72)
        m=WallMap(edges)
        laser=Laser(Scan(lag_ms=80,blackout_s=2.),138)
        est=Fusion(m,"hybrid")
        history=[]
        for k in range(131):
            x=.2*DT*k
            raw=cmath.rect(x,.05236)
            packet=laser.emit(k,np.array([x,0.,0.]),edges)
            p=est.step(k,k-k%5,raw,.05236 if k<70 else -.05236,.2+0j,0.,True,packet)
            history.append([est.ready,est.abort])
            if 5<=k<=100:
                self.assertLess(abs(p[2]),.15*DEG)
                self.assertLess(abs(p[1]),.004)
        self.assertFalse(history[3][0])
        self.assertTrue(history[4][0])
        self.assertTrue(history[105][0])
        self.assertFalse(history[106][0])
        self.assertEqual(history[-1][1],"wall_lost")
        self.assertEqual(len(est.log[-1]),len(DETAIL))

    def test_out_of_order_and_stale(self):
        e=rect(-1,-1,1,1)
        a=Fusion(WallMap(e),"hybrid")
        r=single(e,np.zeros(3))
        for k in range(16):
            a.step(k,k-k%5,0j,0.,0j,0.,True,(0,r))
        self.assertEqual(a.count,1)
        self.assertEqual(a.abort,"wall_lost")
        a=Fusion(WallMap(e),"hybrid")
        a.step(0,0,0j,0.,0j,0.,True,(0,r))
        a.step(1,2,0j,0.,0j,0.,True,None)
        self.assertEqual(a.abort,"clock_error")
        self.assertFalse(a.ready)
    def test_invalid(self):
        a=Fusion(WallMap(rect(-1,-1,1,1)))
        p=a.step(0,0,0j,np.nan,0j,0.,True)
        self.assertTrue(np.isfinite(p).all())
        self.assertEqual(a.abort,"invalid_pose")
        self.assertFalse(a.ready)
    def test_projection_cannot_create_a_fresh_scan(self):
        e=rect(-1,-1,1,1)
        a=Fusion(WallMap(e),"hybrid")
        r=single(e,np.zeros(3))
        for k in range(12):
            a.step(k,k-k%5,0j,0.,0j,0.,True,(0,r) if k==0 else None)
        self.assertEqual(a.wall_stamp,0)
        self.assertEqual(a.abort,"wall_lost")
