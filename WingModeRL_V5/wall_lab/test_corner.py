"""Regressions for the automatic stop option and original task preservation."""
import math, unittest
from copy import deepcopy
from unittest.mock import patch
import corner_plan as plan
import corner_study as c
from common import objhash
from phase_study import scene, registered

class CornerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.job=next(j for j in registered() if j["tag"]=="P10_1114229__fresh_phase__1116104__X17P")
        cls.sc=scene(cls.job)

    def test_turn_happens_only_at_existing_vertex(self):
        sc=self.sc
        frozen=objhash(sc)
        target,result,records=c.propose(self.job,sc)
        self.assertEqual(frozen,objhash(sc))
        self.assertEqual(objhash(result),objhash(c.scene(target)))
        self.assertEqual(c.reference(target),self.job)
        self.assertEqual(len(records),1)
        self.assertEqual(records[0]["vertex"],2)
        i,=[i for i,e in enumerate(result["legs"]) if e.get("corner_pivot")]
        rot=result["legs"][i]
        self.assertTrue(result["legs"][i-1]["stop"])
        self.assertEqual(rot["x0"],sc["raw_xy"][2])
        self.assertEqual(rot["x1"],rot["x0"])
        self.assertGreaterEqual(rot["min_m"],plan.MARGIN)
        self.assertAlmostEqual(math.degrees(rot["theta1"]-rot["theta0"]),records[0]["turn_deg"])
        plan.invariants(sc,result)
        for key in ("raw_xy","arrows","world","input"):self.assertEqual(sc[key],result[key])
        self.assertEqual([e for e in sc["legs"] if e["hard"]],[e for e in result["legs"] if e["hard"]])

    def test_vetoes(self):
        sc=deepcopy(self.sc)
        sc["input"]["allow_stop_and_rotate"]=False
        self.assertIs(plan.revise(sc)[0],sc)
        sc=deepcopy(self.sc)
        for i,_ in list(plan.candidates(sc)):sc["legs"][i]["hard"]=True
        self.assertIs(plan.revise(sc)[0],sc)
        with patch.object(plan,"MARGIN",1000.):
            self.assertIs(plan.revise(self.sc)[0],self.sc)
        with self.assertRaises(ValueError):plan.revise(sc,"shortcut")

    def test_tampering_fails_closed(self):
        modified,_=plan.revise(self.sc)
        for key in ("spin","directed","hard","min_m","x0"):
            b=deepcopy(modified)
            pivot=next(e for e in b["legs"] if e.get("corner_pivot"))
            pivot[key]={"spin":False,"directed":True,"hard":True,"min_m":.069,"x0":[4.,4.]}[key]
            with self.assertRaises(AssertionError):plan.invariants(self.sc,b)
        first=next(e for e in modified["legs"] if e["hard"])
        first["theta1"]+=.001
        with self.assertRaises(AssertionError):plan.invariants(self.sc,modified)

    def test_already_clear_and_idempotent(self):
        sc,edits=plan.revise(self.sc)
        self.assertTrue(edits)
        self.assertIs(plan.revise(sc)[0],sc)
        task=c.task(c.FIRST)
        self.assertEqual(task["path"],c.q.random_task(c.FIRST)["path"])
        self.assertEqual([(a["axis"],a["segment"]) for a in task["heading_constraints"]],[("body",1),("device",2)])
        for x in task["heading_constraints"]:self.assertTrue(x.get("required",True))

if __name__=="__main__":unittest.main()
