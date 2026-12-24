"""Compose command-only pre-stop and pivot laws within an isolated simulation process."""
from contextlib import contextmanager,nullcontext
from dataclasses import dataclass
import numpy as np
import landing,pivot_motion,turn_center

@dataclass
class Capture:
    pivots:object
    stops:object
    centers:object

    def save(self,arrays):
        for k,r,n in (("pivot_motion",self.pivots,11),("landings",self.stops,13),("turn_xy",self.centers,11)):
            if r is not None:arrays[k]=np.asarray(r,dtype=float).reshape(-1,n)

@contextmanager
def apply(auto,brake,centering):
    """No layer receives physics state or a true error. They refine the request before the shield."""
    pivot=pivot_motion.apply() if auto else nullcontext(None)
    center=turn_center.apply(centering) if centering is not None else nullcontext(None)
    stop=landing.apply(brake) if brake is not None else nullcontext(None)
    with pivot as history,center as corrections,stop as approaches:
        yield Capture(history,approaches,corrections)

def audit(sc,arrays,brake,centering):
    assert ("turn_xy" in arrays)==(centering is not None)
    assert ("landings" in arrays)==(brake is not None)
    a=landing.verify(sc,arrays,brake) if brake is not None else dict(samples=0,adjusted=0,continued=0)
    b=turn_center.verify(sc,arrays,centering) if centering is not None else dict(center_ticks=0,center_changed=0,center_mandatory=0)
    return {**{"brake_"+k:v for k,v in a.items()},**b}

def run(q,sc,unit,brake,centering):
    from ride_study import simulate
    with apply(unit["servo"],brake,centering) as ledger:
        h,t=simulate(q,"G" if unit["filtered"] else "A",sc)
    ledger.save(t)
    return h,t

def examine(q,sc,unit,h,t,brake,centering,checks=True):
    from flow_study import examine as inspect
    z,axes,events=inspect(q,"J" if unit["filtered"] else "A",sc,unit,h,t,checks)
    z.update(audit(sc,t,brake,centering))
    return z,axes,events
