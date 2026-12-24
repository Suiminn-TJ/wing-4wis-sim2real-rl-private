"""Design-level and adversarial checks for interval semantics and immutable evidence."""
import unittest,copy,math
import numpy as np
from v5_task import from_csv,prepare,Rejection,Y,legacy
from v5_plan import compile_task,curve
from v5_cases import case,fixed,random_task
from v5_exam import inspect
from v5_prepare import disk_bound,sensed_scene

def simple(y,xx=None):
    x=np.linspace(0,10,len(y)) if xx is None else np.asarray(xx)
    return np.column_stack((x,np.zeros_like(x),np.radians(y)))

class TestModel(unittest.TestCase):
    def test_arrows(self):
        sc=compile_task(case("P1"))
        self.assertEqual(sc["raw_xy"],[[0,0],[10,0]])
        self.assertEqual([e["stop"] for e in sc["legs"]],[False,False,True])
        self.assertAlmostEqual(sc["knots"][1][2],-math.pi/2)
        self.assertEqual(sc["knots"][-1][2],sc["knots"][1][2])
        self.assertAlmostEqual(sc["length_m"],10)
        self.assertEqual(sc["legs"][0]["x1"],[3.,0.])

    def test_omitted_installation(self):
        t=case("P1")
        t["heading_constraints"][0]["axis"]="device"
        with self.assertRaisesRegex(Rejection,"安装偏角"):compile_task(t)
        t["device_yaw_deg"]=15.
        self.assertAlmostEqual(compile_task(t)["arrows"][0]["yaw0"],math.radians(-105))

    def test_original_csv(self):
        xy=from_csv("x_m,y_m\n0,0\n1,0")
        self.assertEqual(compile_task(xy)["length_m"],1.)
        v=from_csv("x_m,y_m,yaw_deg\n0,0,0\n1,0,0\n1,0,-180\n0,0,-180")
        sc=compile_task(v)
        self.assertEqual([e["directed"] for e in sc["legs"]],[False,True,False])
        self.assertAlmostEqual(sc["knots"][-1][2],-math.pi)
        with self.assertRaises(Rejection):from_csv("x_m,y_m,yaw_deg\n0,0,179\n1,0,-179")
        with self.assertRaises(Rejection):from_csv("x_m,y_m\nNaN,0\n1,0")

    def test_rejections(self):
        for n,t in fixed().items():
            if n.startswith("P11"):
                with self.subTest(n=n):
                    with self.assertRaises(Rejection):compile_task(t)
        with self.assertRaises(Rejection):compile_task(dict(case("P1"),allow_path_deviation=True))
        with self.assertRaises(Rejection):compile_task(dict(case("P1"),spins=[dict(vertex=8,delta_deg=75)]))
        with self.assertRaises(Rejection):compile_task(dict(case("P7"),mode=5))

    def test_geometry(self):
        for k in ("P1","P2","P3","P4","P5","P6","P7","P8","P9","T7A","T3B","T6B"):
            raw=case(k)
            copy0=copy.deepcopy(raw)
            sc=compile_task(raw)
            self.assertEqual(raw,copy0)
            self.assertGreaterEqual(sc["min_ref_m"],.05)
            self.assertEqual(sc["raw_xy"],raw["path"])
            self.assertEqual([e["segment"] for e in sc["legs"]],sorted(e["segment"] for e in sc["legs"]))
            self.assertTrue(all(any(np.allclose(p,k[:2]) for k in sc["knots"]) for p in raw["path"]))
        self.assertGreaterEqual(disk_bound(random_task(910001)),.05)

    def test_blind_map(self):
        t=case("P1")
        s=compile_task(t)
        blind=sensed_scene(t,s)
        self.assertEqual(s["world"],blind["world"])
        self.assertNotEqual(s["min_ref_m"],blind["min_ref_m"])
        self.assertEqual(blind["prior"],"walls_only")

    def test_interior_excursion_and_entry(self):
        sc=compile_task(case("P1"))
        t=np.linspace(0,40,10001)
        y=-90*np.minimum(1.,t/11)
        q=simple(y)
        self.assertTrue(inspect(sc,t,q)["intervals_ok"])
        for j in (3000,3001,4999,7000):
            x=q.copy();x[j,2]+=math.radians(3.001)
            self.assertFalse(inspect(sc,t,x)["intervals_ok"])
        for j in (2999,7001):
            x=q.copy();x[j,2]+=math.radians(5.)
            self.assertTrue(inspect(sc,t,x)["intervals_ok"])
        x=simple(np.zeros_like(y))
        self.assertFalse(inspect(sc,t,x)["intervals_ok"])

    def test_sequence_and_spin(self):
        raw=from_csv("x_m,y_m,yaw_deg\n0,0,0\n1,0,0\n1,0,-180\n0,0,-180")
        s=compile_task(raw)
        u=np.linspace(0.,1.,1001)
        x=np.r_[u,np.ones_like(u),1-u]
        y=np.r_[u*0,u*-180,u*0-180]
        t=np.arange(len(x))*.01
        self.assertTrue(inspect(s,t,simple(y,x))["directed_ok"])
        self.assertFalse(inspect(s,t,simple(-y,x))["directed_ok"])
        self.assertFalse(inspect(s,t,simple(y,x*0))["gates_verified"])
        self.assertFalse(inspect(s,t,simple(y,x*.93))["gates_verified"])
        excursion=x.copy()
        excursion[1500]+=.055
        self.assertFalse(inspect(s,t,simple(y,excursion))["directed_ok"])

    def test_turn_reference(self):
        for shape in ["smooth","early","late"]:
            u=np.linspace(.01,.99,50)
            a,d=curve(u,shape)
            numerical=(curve(u+.000001,shape)[0]-curve(u-.000001,shape)[0])/.000002
            self.assertTrue(np.allclose(d,numerical,atol=1.e-7))

    def test_release_is_not_arrival(self):
        from common import load
        from v5_exam import assess
        root=Y/"audit"/"abort"
        if not root.exists():self.skipTest("development fixture absent")
        with np.load(root/"P5.npz") as t:
            m=assess(load(root/"P5.scene.json"),load(root/"P5.json"),dict(t))
        self.assertTrue(m["released"])
        self.assertEqual(m["gates_passed"],0)
        self.assertEqual(m["ok"],0)
        self.assertEqual(m["failure"],"stale_pose")
