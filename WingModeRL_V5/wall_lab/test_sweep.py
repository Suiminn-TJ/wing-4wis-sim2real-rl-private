"""Synthetic, closed-form and timestamp checks independent of the trial matrix."""
import unittest
import numpy as np
from walls import RAYS,WallMap,BEAM,DT,DEG
from test_walls import rect,single
from ranger import Scan,Laser
from sweep import phases,bin_first,corrected_points,TimedFusion,relative_motion
from sweep_sensor import projection,SweepingLaser

class SweepTest(unittest.TestCase):
    def test_time_order(self):
        a=phases(1)
        b=phases(-1)
        self.assertEqual(a[0],0)
        self.assertLess(max(b),5)
        np.testing.assert_array_equal(a[1:],b[:0:-1])
        with self.assertRaises(ValueError):phases(0)
        with self.assertRaises(ValueError):relative_motion([[0.,0.,0.]]*5)

    def test_static_reference_and_closed_bins(self):
        e=rect(-.71,-.8,.79,.88)
        q=np.array([.04,.02,-.91])
        x=Scan(noise_mm=3,dropout=.1,ox=.105,oy=-.022,mount_deg=25.)
        l=Laser(x,372)
        r=l.emit(0,q,e)[1]
        opts=Scan(**{**vars(x),"lag_ms":100,"cadence":1})
        for sign in (-1,1):
            scanner=SweepingLaser(opts,372,direction=sign)
            for i in range(5):self.assertIsNone(scanner.emit(i,q,e))
            stamp,out=scanner.emit(5,q,e)
            self.assertEqual(stamp,0)
            np.testing.assert_array_equal(out,r)
            pts=corrected_points(out,np.zeros((6,3)),phases(sign),.7,.1+.03j)
            np.testing.assert_array_equal(bin_first(pts),r)
        cloud=np.zeros(RAYS,complex)
        cloud[0],cloud[1]=.25+0j,.11+0j
        bins=bin_first(cloud)
        self.assertEqual(bins[0],55)
        self.assertEqual(np.count_nonzero(bins),1)

    def test_body_motion_and_lever_arm(self):
        mount=25*DEG
        offset=.105-.022j
        dist=np.full(RAYS,450,np.uint16)
        for sign in (-1,1):
            for v,w in ((0j,.30),(.22-.16j,0.),(-.11j,-.26)):
                t=phases(sign)*DT
                raw=corrected_points(dist,np.tile([v.real,v.imag,w],(6,1)),phases(sign),mount,offset)
                exact=v*t if not w else v*np.expm1(1j*w*t)/(1j*w)
                expected=.9*BEAM*np.exp(1j*w*t)+(exact+offset*np.expm1(1j*w*t))*np.exp(-1j*mount)
                self.assertLess(abs(raw-expected).max(),3.e-6)

    def test_scan_anchor_never_refreshed_by_propagation(self):
        e=rect(-.77,-.82,.83,.81)
        units=single(e,np.array([0,0,0]),Scan())
        for delay,final in ((5,""),(6,""),(7,"wall_lost")):
            fit=TimedFusion(WallMap(e),"hybrid",deskew=True)
            for tick in range(23):
                pkt=(tick-delay,units) if tick>=delay and (tick-delay)%5==0 else None
                fit.step(tick,tick-tick%5,0j,0.,0j,0.,True,pkt)
                if tick<delay:self.assertFalse(fit.ready)
                if fit.ready:self.assertLessEqual(tick-fit.wall_stamp,10)
                if delay==7 and tick==11:self.assertEqual(fit.abort,"wall_lost")
            self.assertEqual(fit.abort,final)

    def test_no_lookahead(self):
        fit=TimedFusion(WallMap(rect(-1,-1,1,1)),"hybrid",deskew=True)
        r=np.ones(720,np.uint16)*420
        for k in range(4):
            fit.step(k,0,0j,0.,0j,0.,True,(0,r) if k==3 else None)
        self.assertFalse(fit.ready)
        self.assertEqual(fit.coverage[-1][3],0)
