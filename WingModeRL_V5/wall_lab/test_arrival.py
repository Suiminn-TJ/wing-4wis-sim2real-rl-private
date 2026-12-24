"""Geometry, exact path, and stop-authority regression tests. No alterations to the source plan."""
from copy import deepcopy
import math,unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from wing_mj.v4.shield import GAP
from scenes import fixture
from sensing import SurveyDistance,route_view
from common import objhash
from guard_witness import conflicts
from arrival_plan import candidate,protect,prepare,residual
import joined_study as jn
import drawing_check as d

class Entry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=jn.scene(dict(tag="P10_1148306__fresh_join__1149701__X17M"))
        cls.raw=jn.scene(dict(tag="P10_1148306__fresh_join__1149701__X17P"))
        cls.k,=[i for i,e in enumerate(cls.base["legs"]) if e.get("corner_pivot")]

    def test_approach_forecast(self):
        h=objhash(self.base)
        self.assertGreater(abs(math.degrees(residual(self.base["legs"][self.k-1]))),4.)
        updated,edits=protect(self.base)
        self.assertEqual(len(edits),1)
        self.assertEqual(h,objhash(self.base))
        self.assertEqual(objhash(updated),objhash(prepare(self.raw)[0]))
        self.assertEqual(residual(updated["legs"][self.k-1]),0)
        self.assertEqual(self.base["arrows"],updated["arrows"])
        for e,f in zip(self.base["legs"],updated["legs"]):
            for k in ("x0","x1","segment","start","end","hard","spin","directed","stop"):
                self.assertEqual(e[k],f[k])
            if e["hard"]:
                for k in ("theta0","theta1","shape"):self.assertEqual(e[k],f[k])
        self.assertAlmostEqual(sum(edits[0]["from_deg"]),edits[0]["turn_deg"])
        self.assertIs(protect(updated)[0],updated)

    def test_exclusions(self):
        for offset,key,value in ((-1,"directed",True),(0,"hard",True),(0,"corner_pivot",False),
                                 (0,"spin",False),(-1,"stop",False),(1,"hard",True),
                                 (-1,"theta0",self.base["legs"][self.k]["theta1"]-3.6),
                                 (-1,"theta0",self.base["legs"][self.k]["theta0"]-.3)):
            parts=deepcopy(self.base["legs"])
            parts[self.k+offset][key]=value
            orig=objhash(parts)
            self.assertIsNone(candidate(parts,self.k,self.base["world"]))
            self.assertEqual(orig,objhash(parts))
        b=deepcopy(self.base)
        b["input"]["allow_stop_and_rotate"]=False
        self.assertIs(protect(b)[0],b)
        with patch("arrival_plan.MARGIN",1.e3):
            self.assertIs(protect(self.base)[0],self.base)

class StaticWitness(unittest.TestCase):
    def test_against_actual_survey(self):
        for name,limit in (("T10_681039",.05020),("T10_681094",.04976)):
            sc=d.prepared(name)[0]
            h=objhash(sc)
            route=route_view(fixture(sc))
            z,=conflicts(sc,route)
            self.assertEqual(z["vertex"],4)
            self.assertAlmostEqual(z["any_yaw_upper_m"],limit,places=5)
            shield=SurveyDistance(SimpleNamespace(route=route))
            self.assertLessEqual(max(shield((*z["xy"],theta)) for theta in np.arange(0,math.pi,math.pi/360)),z["any_yaw_upper_m"]+1.e-12)
            self.assertAlmostEqual(z["shortfall_m"]+z["any_yaw_upper_m"],GAP)
            self.assertEqual(h,objhash(sc))

    def test_mid_segment_grazing(self):
        sc={"raw_xy":[[0.,0.],[1.,0.],[0.,0.]]}
        fake=SimpleNamespace(boundary=np.array([[.431,.265]]),clearance=lambda q:-.005)
        a,b=conflicts(sc,fake)
        self.assertAlmostEqual(a["at_m"],.431)
        self.assertAlmostEqual(b["at_m"],.569)
        self.assertIsNone(a["vertex"])
        self.assertEqual(b["segment"],1)
        fake.boundary[0,1]=.274
        self.assertEqual(conflicts(sc,fake),[])
        clear=d.prepared("T7A")[0]
        self.assertEqual(conflicts(clear,fixture(clear)),[])

if __name__=="__main__":unittest.main()
