"""Simulated first-return source for a rotating, horizontal, 10 Hz scan.

Only this generator can access the five most recent physical intervals. A complete scan
can be delivered no earlier than its sixth 20 ms sample. The archived 1 ms poses allow
an independent check on linear interpolation. This is not an OS1 timing model.
"""
from collections import deque
import numpy as np
from sensing import _ray_distance,directions,RAY_ANGLES
from ranger import Laser
from sweep import phases,TICKS,STEPS
from walls import RAYS,DEG

def projection(poses,phase,spec):
    p=np.asarray(poses)
    if p.shape!=(6,3) or not np.isfinite(p).all():raise ValueError("simulator sweep interval")
    a=np.interp(phase,TICKS,np.unwrap(p[:,2]))
    xy=np.interp(phase,TICKS,p[:,0]+1j*p[:,1])
    origin=xy+np.exp(1j*a)*complex(spec.ox,spec.oy)
    return np.column_stack([origin.real,origin.imag]),directions(a+(spec.mount_deg+spec.drift_deg)*DEG+RAY_ANGLES)

class SweepingLaser(Laser):
    def __init__(self,spec,seed,*,direction=1,instant=False):
        super().__init__(spec,seed)
        if spec.cadence!=1 or spec.lag_ms<100:raise ValueError("sweep timestamps")
        self.phase=np.zeros(RAYS) if instant else phases(direction)
        self.poses=deque(maxlen=STEPS+1)
        self.tick=-1

    def emit(self,tick,pose,edges):
        if self.tick+1!=tick:raise ValueError("missing physical sample")
        self.tick=tick
        self.poses.append(np.array(pose,copy=True))
        s=self.spec
        if tick>=STEPS and tick%STEPS==0:
            origin,dirs=projection(self.poses,self.phase,s)
            d=_ray_distance(origin,dirs,edges)
            valid=np.isfinite(d)&(d<=s.range_m)&~self.blind
            if s.dropout:valid&=self.rng.random(RAYS)>=s.dropout
            if s.blackout_s>=0:valid&=(tick-STEPS+self.phase)*.020<s.blackout_s-1e-8
            if s.noise_mm:d=d+self.rng.standard_normal(RAYS)*s.noise_mm*.001
            u=np.where(valid,np.clip(np.rint(500*d),1,65535),0).astype(np.uint16)
            self.tape.append((tick-STEPS,u))
        if self.cursor>=len(self.tape):return None
        start,data=self.tape[self.cursor]
        if tick-start<s.lag_ms//20:return None
        self.cursor+=1
        return start,data
