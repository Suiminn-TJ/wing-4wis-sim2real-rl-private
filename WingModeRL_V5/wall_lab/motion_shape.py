"""Optional command shaping before the original V4 shield and wheel allocator.

Only the tracking request is shaped. The unfiltered pose, course cursor, data-age gate,
HOLD, emergency zero command, native shield and handover state machine stay independent.
"""
import cmath
import math
from collections import deque
from unittest.mock import patch
import numpy as np
from wing_mj.v4.control import OMNI
from v5_control import Tracker,along
from v5_plan import V,ACC
import v5_run
from walls import DT
from sweep_run import simulate as base_roll

def clip(z,r):
    return z*min(1.,r/max(1e-12,abs(z)))

class Ramp:
    """Translation references expressed in a common world frame. The optional joint filter also shapes yaw rate."""
    def __init__(self,kind):
        if kind not in ("fir","shaped","long","joint"):raise ValueError(kind)
        self.kind=kind
        self.taps=(1.,2.,3.,4.,5.,4.,3.,2.,1.) if kind in ("long","joint") else (1.,2.,3.,2.,1.)
        self.omega=deque(maxlen=len(self.taps))
        self.buffer=deque(maxlen=len(self.taps))
        self.reset()

    def reset(self):
        self.buffer.clear()
        self.buffer.extend([0j]*len(self.taps))
        self.omega.clear()
        self.omega.extend([0.]*len(self.taps))
        self.target=0j

    def step(self,raw,psi,enabled,distance,spin):
        if not enabled:
            self.reset()
            return raw.copy()
        u=complex(*raw[:2])
        world=cmath.rect(1.,psi)
        wanted=world*u
        if self.kind=="shaped":
            # Include group delay and one 20 ms actuator sample in the distance to a true stop.
            # Never apply this bound to the counter-translation of an in-place pivot.
            if not spin and distance>.001:
                margin=.35*.060
                maximum=math.sqrt(2*.35*max(0.,distance-.002)+margin**2)-margin
                wanted=clip(wanted,maximum)
            self.target+=clip(wanted-self.target,ACC*DT)
        else:self.target=wanted
        self.buffer.append(self.target)
        out=sum(u*x for u,x in zip(self.buffer,self.taps))/sum(self.taps)
        local=clip(out*world.conjugate(),.085 if spin else V)
        self.omega.append(raw[2])
        yaw=sum(u*x for u,x in zip(self.omega,self.taps))/sum(self.taps) if self.kind=="joint" else raw[2]
        return np.array([local.real,local.imag,yaw])

def simulate(sc,j):
    kind=j["shape"]
    if kind=="original":return base_roll(sc,dict(j,method="R"))
    trace=[]
    class Profiled(Tracker):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw)
            self.filter=Ramp(kind)

        def command(self,public,action):
            raw=super().command(public,action)
            leg=self.edges[self.exe.interval]
            s=along(leg,public.pose)[0]
            distance=leg["L"]-s+leg["tail"]
            enabled=action==OMNI and bool(public.valid)
            output=self.filter.step(raw,public.pose[2],enabled,distance,leg["spin"])
            trace.append([int(enabled),public.pose[2],distance,int(leg["spin"]),*raw,*output])
            return output

    with patch.object(v5_run,"Tracker",Profiled):row,z,t=base_roll(sc,dict(j,method="R"))
    assert len(trace)==len(t["trace"])
    t["shaping"]=np.array(trace)
    row["motion_filter"]=kind
    return row,z,t
