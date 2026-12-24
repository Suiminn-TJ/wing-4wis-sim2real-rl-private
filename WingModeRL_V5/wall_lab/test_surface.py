import unittest
import numpy as np
import walls
from walls import WallMap,BEAM,LEFT,MID,RIGHT,DEG,Parameters,wrap
from surface import supported,SurfaceMap,SurfaceFusion
from test_walls import rect,single,Scan

class Surface(unittest.TestCase):
    def test_unsupported_midpoint(self):
        p=Parameters()
        a=np.zeros(720)
        a[:17]=1./BEAM[:17].real
        # Use the 16-degree chord. Three collinear endpoints alone are insufficient.
        n=240
        a[:33]=1./BEAM[:33].real
        self.assertIn(n,supported(a,p)[0])
        a[3:13]+=.18
        self.assertNotIn(n,supported(a,p)[0])
        a[3:13]=0.
        a[1:16]=0.
        self.assertNotIn(n,supported(a,p)[0])
        self.assertTrue(np.all(a[[0,16,32]]>0))
    def test_invariance_and_restoration(self):
        for ref in (0.,17.,-45.):
            e=rect(-1,-1,1,1,ref*DEG)
            m=SurfaceMap(WallMap(e))
            for a in (-178.,21.,48.,125.):
                pose=np.array([.05,.02,a*DEG])
                obs=single(e,pose,Scan(dropout=.15,noise_mm=3.,mount_deg=12.,ox=.07))
                q=m.infer(.002*obs,.05+.02j,wrap(pose[2]+.043),12.*DEG,.07+0j)
                self.assertTrue(q.ok)
                self.assertLess(abs(wrap(q.heading-pose[2])),.4*DEG)
                self.assertIs(walls.LEFT,LEFT)
                self.assertIs(walls.RIGHT,RIGHT)
                self.assertIs(walls.MID,MID)
    def test_reject_missing_and_bad_axes(self):
        e=rect(-.9,-1,1,1)
        m=SurfaceMap(WallMap(e))
        for r in [np.zeros(720),np.ones(720),np.full(720,np.nan),np.ones(719)]:
            self.assertFalse(m.infer(r,0j,.3).ok)
        f=SurfaceFusion(WallMap(e))
        for i in range(12):
            f.step(i,i-i%5,0j,.01,0j,0.,True,(i,np.zeros(720,dtype=np.uint16)) if not i%5 else None)
        self.assertEqual(f.abort,"wall_lost")
        self.assertFalse(f.ready)
        self.assertEqual(len(f.map.counts),12)
