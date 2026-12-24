"""Safety and sampling invariants. Requires no external services or non-simulated input."""
import unittest
import numpy as np
from phase_scan import PhaseMap, SLOTS, choose, scarce, tape
import surface
from sweep import TimedFusion
from walls import WallMap,BEAM,RAYS,Parameters,Fix,DEG
import walls
from unittest.mock import patch

SQUARE=np.array([[[-1.,-1.],[1.,-1.]],[[1.,-1.],[1.,1.]],
    [[1.,1.],[-1.,1.]],[[-1.,1.],[-1.,-1.]]])
SCAN=1./np.maximum(abs(BEAM.real),abs(BEAM.imag))

class TestPhase(unittest.TestCase):
    def test_triples_live_or_unchanged(self):
        rng=np.random.default_rng(1114081)
        for fraction in (0.,.05,.20,.5,.85,1.):
            for _ in range(8):
                r=SCAN.copy()
                r[rng.random(RAYS)<fraction]=0.
                r[719]=np.nan
                r[35]=np.inf
                before=r.copy()
                live=np.isfinite(r)&(r>.05)
                updated=choose(r)
                np.testing.assert_array_equal(r,before)
                good=live[SLOTS].all(axis=0)
                shift=updated[0]!=SLOTS[0]
                self.assertTrue(live[updated[:,shift]].all())
                self.assertFalse(np.any(good&shift))
                delta=(updated-SLOTS+RAYS//2)%RAYS-RAYS//2
                self.assertTrue(np.all(abs(delta)<=1) and np.all(delta==delta[0]))
                np.testing.assert_array_equal(updated[1]//60,SLOTS[1]//60)
                self.assertEqual(len(set(map(tuple,updated.T))),SLOTS.shape[1])
                # Availability only, not the radial distances, determines phase.
                np.testing.assert_array_equal(choose(np.where(live,1.,0.)),updated)

    def test_supported_frame_unchanged(self):
        first=surface.SurfaceMap(WallMap(SQUARE))
        second=PhaseMap(WallMap(SQUARE))
        a=first.infer(SCAN,0j,0.)
        b=second.infer(SCAN,0j,0.)
        self.assertTrue(a.ok)
        self.assertEqual(a,b)
        self.assertEqual(first.counts,second.counts)
        self.assertEqual(tape(second).shape,(0,9))

    def test_absent_returns_are_not_evidence(self):
        for r in (np.zeros(RAYS),np.full(RAYS,np.nan),np.where(np.arange(RAYS)%3,SCAN,0.)):
            grid=PhaseMap(WallMap(SQUARE))
            self.assertFalse(grid.infer(r,0j,0.).ok)
            self.assertFalse(tape(grid)[:,-1].any())

    def test_fewer_than_three_directions(self):
        r=SCAN.copy()
        r[120:]=0.
        grid=PhaseMap(WallMap(SQUARE))
        value=grid.infer(r,0j,0.)
        self.assertGreaterEqual(value.support,16)
        self.assertLess(value.sectors,3)
        self.assertFalse(value.ok)
        self.assertFalse(tape(grid)[:,-1].any())

    def test_angular_conflicts_are_vetoes(self):
        cfg=Parameters()
        self.assertFalse(scarce(Fix(reason="ambiguous",coherence=cfg.concentration-.001),cfg))
        for reason in ("invalid","timing","wrong_axis","no_wall","innovation","short","overlap"):
            self.assertFalse(scarce(Fix(reason=reason,coherence=1.),cfg))
        grid=PhaseMap(WallMap(SQUARE))
        self.assertEqual(grid.infer(SCAN,0j,20*DEG).reason,"wrong_axis")
        self.assertEqual(grid.tests,[])

    def test_raw_inputs_work_and_indices_restore(self):
        # A partial square at fixed 0.5 degree spacing. Some slots have no middle sample.
        sample=SCAN.copy()
        sample[155:]=0.
        sample[1:155:5]=0.
        candidates=[]
        for stride in range(5,24):
            probe=sample.copy()
            probe[0:155:stride]=0.
            grid=PhaseMap(WallMap(SQUARE))
            estimate=grid.infer(probe,0j,0.)
            if estimate.ok and grid.tests and grid.tests[0][-1]:
                candidates.append(estimate)
                self.assertGreaterEqual(estimate.sectors,3)
                self.assertGreaterEqual(estimate.support,16)
                self.assertGreaterEqual(estimate.nx+estimate.ny,8)
        for module in (surface,walls):
            np.testing.assert_array_equal(np.stack([module.LEFT,module.MID,module.RIGHT]),SLOTS)
        self.assertTrue(candidates)

    def test_first_ray_clock_is_never_reset(self):
        packet=np.rint(SCAN*500).astype(np.uint16)
        for delay in (5,10,11):
            with patch.object(surface,"SurfaceMap",PhaseMap):
                f=TimedFusion(WallMap(SQUARE),deskew=True)
                for t in range(16):
                    f.step(t,t,0j,0.,0j,0.,True,(0,packet) if t==delay else None)
            a=np.asarray(f.log)
            self.assertEqual(bool(a[delay,29]),delay<=10)
            self.assertFalse(a[11:,29].any())
            self.assertEqual(f.abort,"wall_lost")

if __name__=="__main__":unittest.main()
