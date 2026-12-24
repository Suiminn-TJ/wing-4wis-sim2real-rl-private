"""Ordered task, geometry, selector and trace invariants independent of success rates."""
import unittest
from collections import Counter
from copy import deepcopy
import numpy as np
from common import load,objhash
from v5_recovery import Fork
import arrival_study as a
import tour_study as t
import mode_study as m
from mode_fork import prefix
from one_wall import CODES,LABELS,ROLES,RANGES,ALL_APPROACH,ADVANCED,personal
from desk_wall import drawing,direct_cases
from mode_review import choices,check_candidate,QUALITY

class Tours(unittest.TestCase):
    def test_balanced_drawings(self):
        trials=t.tasks()
        self.assertEqual(Counter(x["kind"] for x in trials),dict.fromkeys(t.KINDS,50))
        self.assertEqual(Counter(x["seed"] for x in trials),dict.fromkeys(t.SEEDS,30))
        routes={x["scene"]:x["kind"] for x in trials}
        self.assertEqual(len(routes),30)
        geometry=set()
        signed=[]
        for name,kind in routes.items():
            raw=t.raw(name)
            self.assertFalse(raw["allow_path_deviation"])
            self.assertEqual(raw["mandatory_vertices"],list(range(len(raw["path"]))))
            self.assertEqual(len(raw["heading_constraints"]),5 if kind=="aisle" else 4)
            self.assertTrue(all(v.get("required",True) for v in raw["heading_constraints"]))
            if kind=="return":self.assertEqual(raw["path"][::-1],raw["path"])
            signed.extend(v["delta_deg"] for v in raw["spins"])
            geometry.add(objhash(raw["path"]))
        self.assertEqual(len(geometry),30)
        self.assertEqual(Counter(signed),{180:3,-180:2})

    def test_all_child_selectors_share_drawing(self):
        tags=direct_cases()
        self.assertEqual(len(tags),5270)
        rows=m.jobs()
        self.assertEqual(len({x["tag"] for x in rows}),750)
        for j in rows:
            file,code,seed=tags[j["tag"]]
            self.assertIn(code,ADVANCED)
            self.assertEqual((file.stem,CODES[code],seed),(j["scene"],j["method"],j["seed"]))
            self.assertTrue(m.stim(j).name.endswith("__V5-ENTRY"))
        for v in rows[:5]:
            replay=drawing(v["tag"])
            self.assertEqual(replay["method"],v["method"])
            self.assertEqual(replay["task"],t.raw(v["scene"]))
            self.assertEqual(replay["profile"],"D2")

    def test_acquisition_variants(self):
        for variant,meters in (("X17A",1.7),("X20A",2.),("X24A",2.4),("X34A",3.4)):
            self.assertIn(variant,ALL_APPROACH)
            self.assertEqual(LABELS[CODES[variant]],variant)
            self.assertEqual(ROLES[variant],"X17")
            self.assertEqual(RANGES[variant],meters)
        for v in ("OPT","EQUAL","41002"):
            with self.assertRaises(ValueError):personal({},"same_m3",v,1149701,None)
        for v in ("X20A","X24A"):
            with self.assertRaises(ValueError):personal({},"D2",v,1149701,None)

    def test_copy_arrival_and_tour(self):
        for cohort in (a,t):
            j=next(x for x in cohort.registered() if x["profile"]==cohort.FRESH and x["method"]=="X17A")
            item=drawing(j["tag"])
            self.assertEqual(item["task"],load(cohort.SPEC/"tasks"/(j["scene"]+".json")))
            self.assertEqual(item["method"],CODES["X17A"])
            self.assertEqual(item["seed"],j["seed"])

    def test_menu_and_public_are_distinct(self):
        tape=dict(mask=np.ones((3,5),bool),menu=np.array([[0,0,0,0,1],[0,0,1,0,0],[1,0,1,0,0]],bool),
                  decision=np.zeros((3,6)))
        tape["decision"][:,3]=1
        tape["decision"][:,4:]=[[4,4],[2,2],[2,2]]
        z=choices(tape,0,False)
        self.assertEqual([z[k] for k in ("public_multi_n","menu_multi_n","menu_one_n","no_movement_n","eligible_switch_n")],[3,1,1,1,1])
        tape["mask"][1,2]=False
        with self.assertRaises(AssertionError):choices(tape,0,False)

    def test_single_intervention(self):
        fork=Fork(dict(leg=0,t=.1,decision=1,before=5,requested=1))
        self.assertEqual(fork(0,0.,2,{2},2),2)
        self.assertEqual(fork(0,.1,0,{2,0},2),2)
        self.assertEqual(fork(0,.2,0,{2,0},2),2)
        self.assertEqual(fork(0,.3,0,{0},2),0)
        self.assertEqual(fork(0,.4,0,{0,2},2),0)
        self.assertEqual(fork.reason,"lost_eligibility")
        self.assertEqual(fork.visits,2)

    def test_prefix_identifies_public_and_true_state(self):
        tape=dict(initial=np.zeros(29),trace=np.array([[.02],[.04]]),exam_delta_1e7=np.zeros((40,3)),
           qpos_qvel=np.zeros((2,29)),wheels=np.zeros((2,11,4)),decision=np.zeros((2,21)),
           obs=np.zeros((2,270)),mask=np.ones((2,5)),menu=np.ones((2,5)))
        req=dict(t=.04,decision=1)
        ref=prefix(tape,req)
        for key in ("obs","menu","mask","wheels","qpos_qvel","initial","exam_delta_1e7"):
            alt=deepcopy(tape)
            alt[key].flat[-1]+=1
            self.assertNotEqual(ref,prefix(alt,req))
        tape["decision"][0,12:15]=1
        tape["decision"][1,5]=2
        self.assertEqual(ref,prefix(tape,req))

    def test_faster_with_safety_loss_cannot_promote(self):
        g=dict(method=m.OPT,unsafe=0,unreleased=0,collisions=0,stale_nonzero=0,rapid_return=0)
        rows=[dict(metric=k,subset="both",a=m.OPT,b=m.OMNI,lower=-1,upper=1,change_pct=0) for k in QUALITY]
        rows.append(dict(metric="elapsed_s",subset="both",a=m.OPT,b=m.OMNI,lower=-6,upper=-1,change_pct=-11))
        rows.append(dict(metric="ok",subset="all",a=m.OPT,b=m.OMNI,a_only=0,b_only=0))
        self.assertTrue(check_candidate(g,rows)["eligible"])
        self.assertFalse(check_candidate(dict(g,unreleased=1),rows)["eligible"])
        rows[0]["lower"]=.01
        self.assertFalse(check_candidate(g,rows)["eligible"])
        rows[0]["lower"]=-1
        rows[-1]["b_only"]=1
        self.assertFalse(check_candidate(g,rows)["eligible"])
