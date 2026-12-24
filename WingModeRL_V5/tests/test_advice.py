"""Small geometry and file contract tests. No change to registered conditions."""
from unittest import TestCase
import copy
from v5_cases import case
from v5_plan import compile_task
from v5_task import Rejection,from_csv
from v5_advice import explain


class TaskAdvice(TestCase):
    def test_stationary_solution_is_explicit(self):
        raw=case("P3")
        raw["start_yaw_deg"]=0.
        before=copy.deepcopy(raw)
        with self.assertRaises(Rejection) as problem:compile_task(raw)
        advice=explain(raw,problem.exception.record)
        self.assertEqual(advice["spin"],{"vertex":0,"delta_deg":30.})
        self.assertEqual(raw,before)
        other=dict(raw,spins=[advice["spin"]])
        sc=compile_task(other)
        self.assertEqual(raw["path"],sc["raw_xy"])
        self.assertEqual(raw["heading_constraints"],sc["input"]["heading_constraints"])
        self.assertGreaterEqual(sc["min_ref_m"],.05)
        raw["allow_stop_and_rotate"]=False
        self.assertNotIn("spin",explain(raw,problem.exception.record))

    def test_mandatory_heading_at_corner(self):
        raw=case("P3")
        raw["heading_constraints"][1]["angle_deg"]=-60
        with self.assertRaises(Rejection) as err:compile_task(raw)
        advice=explain(raw,err.exception.record)
        self.assertEqual(advice["spin"],dict(vertex=1,delta_deg=-90))

    def test_witnesses(self):
        for kind,proof in [("side","required_pose"),("roof","inscribed_disk"),("throat","inscribed_disk")]:
            raw=case("P11_"+kind)
            with self.assertRaises(Rejection) as e:compile_task(raw)
            q=explain(raw,e.exception.record)
            self.assertEqual(q.get("witness"),proof)
            self.assertNotIn("spin",q)

    def test_strict_interval_conflicts(self):
        raw=case("P11_conflict")
        with self.assertRaises(Rejection) as err:compile_task(raw)
        self.assertIn("1、2",explain(raw,err.exception.record)["advice"])

    def test_multi_turns_branch(self):
        raw=from_csv("x_m,y_m,yaw_deg\n0,0,0\n1,0,0\n1,0,-180\n1,0,-360\n0,0,-360\n","T1A")
        self.assertEqual([s["delta_deg"] for s in raw["spins"]],[-180,-180])
        self.assertEqual(raw["path"],[[0,0],[1,0],[0,0]])

    def test_static_guard_is_separate(self):
        from v5_advice import guard_warning
        from v5_task import Y,load
        for key in ("T10_681039","T10_681094"):
            scene=load(Y/"protocol"/"scenes"/(key+".json"))
            old=copy.deepcopy(scene)
            item=guard_warning(scene)
            self.assertEqual(old,scene)
            self.assertGreaterEqual(scene["min_ref_m"],item["floor_m"])
            self.assertTrue(item["worst"]["all_yaws_below_guard"])
            self.assertLess(item["worst"]["any_yaw_upper_m"],item["guard_m"])
        self.assertIsNone(guard_warning(compile_task(case("P1"))))
