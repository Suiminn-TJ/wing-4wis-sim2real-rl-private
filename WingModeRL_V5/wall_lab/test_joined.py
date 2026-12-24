"""Integration invariants for free-heading pivots and ordered progress monitoring."""
import math
import unittest
from copy import deepcopy
from unittest.mock import patch
from common import objhash
from joined_study import c, earlier, scene, updated
from joined_turn import merge_at, consolidate, prepare
from station_guard import StationWatch, STALL, STEP, fixture

class JointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        j=earlier()["P10_1129319__fresh_corner__1129701__X17C"]
        cls.sc=c.scene(c.reference(j))
        cls.before=c.scene(j)
        cls.after=scene(updated(j))

    def test_same_point_and_winding(self):
        a,b=self.sc,self.before
        h=(objhash(a),objhash(b))
        u,r=consolidate(a,b)
        self.assertEqual(len(r),1)
        self.assertEqual(h,(objhash(a),objhash(b)))
        self.assertEqual(objhash(u),objhash(self.after))
        self.assertEqual(objhash(u),objhash(prepare(a)[0]))
        self.assertEqual(objhash(u),objhash(consolidate(a,u)[0]))
        k,=[i for i,x in enumerate(u["legs"]) if x.get("corner_pivot")]
        v=r[0]
        self.assertEqual(u["legs"][k]["x0"],a["raw_xy"][v["vertex"]])
        self.assertAlmostEqual(v["turn_deg"],sum(v["from_deg"]))
        self.assertTrue(-180<v["turn_deg"]<-150)
        for x in [k-1,k+1]:
            self.assertEqual(u["legs"][x]["theta0"],u["legs"][x]["theta1"])
        for x in [k-1,k,k+1]:self.assertGreaterEqual(u["legs"][x]["min_m"],.075-1e-10)
        for key in ("input","raw_xy","arrows","world"):self.assertEqual(a[key],u[key])
        # Velocity limits propagate backwards when the next leg changes. Hard pose profiles must match.
        def hard(scene):
            return [tuple(l[k] for k in ("segment","start","end","theta0","theta1","shape","x0","x1","stop"))
                    for l in scene["legs"] if l["hard"]]
        self.assertEqual(hard(a),hard(u))

    def test_user_marked_rotation_is_never_replaced(self):
        import joined_study as jn
        t=jn.scene(dict(tag="P8__fixed_body__1149801__Z17M"))
        def motions(x):return [l for l in x["legs"] if l["directed"]]
        before=motions(t)
        self.assertTrue(before and all(e["spin"] and e["hard"] for e in before))
        self.assertEqual(motions(prepare(t)[0]),before)

    def test_user_veto_and_envelope(self):
        a=deepcopy(self.sc)
        a["input"]["allow_stop_and_rotate"]=False
        self.assertIs(prepare(a)[0],a)
        b=self.before
        i,=[k for k,e in enumerate(b["legs"]) if e.get("corner_pivot")]
        for offset,field,val in [(0,"directed",True),(0,"hard",True),(-1,"stop",False),
                                  (-1,"hard",True),(1,"hard",True),(1,"spin",True),
                                  (1,"theta1",b["legs"][i-1]["theta0"]-math.radians(181))]:
            legs=deepcopy(b["legs"])
            legs[i+offset][field]=val
            snapshot=deepcopy(legs)
            self.assertIsNone(merge_at(legs,i,b["world"]),(offset,field))
            self.assertEqual(legs,snapshot)
        with patch("joined_turn.MARGIN",100.):
            self.assertIs(consolidate(self.sc,b)[0],b)

class DeadlineTests(unittest.TestCase):
    def setUp(self):
        import joined_study as jn
        sc=jn.scene(dict(tag="P5__fixed_body__1149801__Z17M"))
        self.start=[*sc["raw_xy"][0],sc["legs"][0]["theta0"]]
        self.watch=StationWatch(fixture(sc))

    def test_out_and_back_do_not_use_global_nearest(self):
        w=self.watch
        self.assertFalse(w.observe(0.,self.start))
        self.assertFalse(w.observe(.02,self.start))
        self.assertEqual(w.leg,0)
        self.assertAlmostEqual(w.high,0)
        self.assertFalse(w.observe(STALL-.02,self.start))
        self.assertTrue(w.observe(STALL,self.start))

    def test_only_net_progress_resets_clock(self):
        w=self.watch
        pose=self.start.copy()
        pose[0]+=STEP*.8
        self.assertFalse(w.observe(1.,pose))
        self.assertEqual(w.last,0.)
        pose[0]+=STEP*.8
        self.assertFalse(w.observe(2.,pose))
        self.assertEqual(w.last,2.)
        self.assertFalse(w.observe(STALL,self.start))
        self.assertTrue(w.observe(STALL+2.,pose))

if __name__=="__main__":unittest.main()
