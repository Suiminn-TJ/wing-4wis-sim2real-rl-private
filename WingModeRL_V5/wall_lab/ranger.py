"""Sensor simulator only. Actual pose and full obstacle geometry stop at the ray generator."""
from dataclasses import dataclass,asdict
import math
import cmath
import numpy as np
from sensing import ranges, RAY_ANGLES
from walls import DEG,RAYS

@dataclass(frozen=True)
class Scan:
    range_m:float=1.7
    noise_mm:float=0.
    dropout:float=0.
    blind_deg:float=0.
    lag_ms:int=0
    blackout_s:float=-1.
    drift_deg:float=0.
    mount_deg:float=0.
    ox:float=0.
    oy:float=0.
    cadence:int=5

class Laser:
    """The V4 720-ray, 2 mm quantised first-return model, with isolated nuisance factors."""
    def __init__(self,spec,seed):
        self.spec=spec
        if not 0<spec.range_m<60 or spec.lag_ms%20 or spec.lag_ms<0 or spec.cadence<1:
            raise ValueError("range, timestamp or period")
        self.rng=np.random.default_rng([seed,530701])
        self.blind=np.abs(np.angle(np.exp(1j*RAY_ANGLES)))<spec.blind_deg*DEG/2
        self.tape=[]
        self.cursor=0

    def emit(self,tick,pose,edges):
        s=self.spec
        if tick%s.cadence==0:
            a=pose[2]
            q=complex(*pose[:2])+cmath.rect(1.,a)*complex(s.ox,s.oy)
            sensor=np.array([q.real,q.imag,a+(s.mount_deg+s.drift_deg)*DEG])
            d=ranges(sensor,edges)
            valid=(d<=s.range_m)&np.isfinite(d)&~self.blind
            if s.dropout:valid&=self.rng.random(RAYS)>=s.dropout
            if s.blackout_s>=0 and tick*.020>=s.blackout_s-1e-8:valid[:]=False
            if s.noise_mm:d=d+self.rng.standard_normal(RAYS)*s.noise_mm*.001
            # Store exactly what the algorithm consumes. Zero is reserved for a missing return.
            r=np.where(valid,np.clip(np.rint(d*500),1,65535),0).astype(np.uint16)
            self.tape.append((tick,r))
        if self.cursor<len(self.tape):
            stamp,r=self.tape[self.cursor]
            if tick-stamp>=s.lag_ms//20:
                self.cursor+=1
                return stamp,r
        return None
