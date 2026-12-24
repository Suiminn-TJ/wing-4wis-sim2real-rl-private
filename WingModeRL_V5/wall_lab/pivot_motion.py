"""Experimental V5 automatic pivots. The public cursor, supervisor, rate limits,
steering allocation, deliberate user turns and motion elsewhere are unchanged.
"""
from contextlib import contextmanager
import math
from unittest.mock import patch
import numpy as np
import v5_control as v

KINDS=("brake","radius","joint")
DT=.02
MAX_W=.28
BRAKE=.44
LAG=.10
RADIUS=.030

def angular_target(error):
    """Solve omega*lag + omega**2/(2*a) = abs(error) with a finite terminal gain."""
    a=BRAKE*LAG
    eta=math.sqrt(a*a+2*BRAKE*abs(error))-a
    return math.copysign(min(eta,MAX_W,3.*abs(error)),error)

def adjust(mode,prior,raw,gap,error):
    out=raw.copy()
    if mode!="radius":
        out[2]=prior+v.sat(angular_target(error)-prior,v.YAW_ACC*DT)
    if mode!="brake" and gap<.014:
        # Prioritize an aligned spin for small centring corrections. Do not rely
        # on rotation alone for larger XY errors or during terminal recapture.
        omega=abs(out[2])
        power=math.hypot(*out[:2])
        if abs(error)>.01 and power>RADIUS*omega:
            out[:2]*=RADIUS*omega/power
    return out

@contextmanager
def apply(mode="joint"):
    if mode not in KINDS:raise ValueError(mode)
    original=v.Tracker.command
    archive=[]
    def command(self,public,action):
        old=self.w
        raw=original(self,public,action)
        i=self.exe.interval
        e=self.edges[i]
        if not (e["spin"] and not e["directed"] and not e["hard"] and public.valid and action==v.OMNI):
            return raw
        gap=math.dist(public.pose[:2],e["x1"])
        error=self.reference_log[-1][4]
        out=adjust(mode,old,raw,gap,error)
        self.w=float(out[2])
        archive.append([len(self.reference_log)-1,i,gap,error,old,*raw,*out])
        return out
    with patch.object(v.Tracker,"command",command):yield archive

def validate(clock,mode):
    rows=np.asarray(clock,dtype=float).reshape((-1,11))
    stamps=rows[:,0]
    assert np.all(np.isfinite(rows)) and np.all(np.diff(stamps)>0)
    for row in rows:
        _,_,gap,error,prior,x,y,before,u,w,rate=row
        if mode!="radius":
            mag=min(MAX_W,math.sqrt((LAG*BRAKE)**2+2*BRAKE*abs(error))-LAG*BRAKE,3.*abs(error))
            change=math.copysign(mag,error)-prior
            assert abs(rate-prior-v.sat(change,v.YAW_ACC*DT))<=1.e-10
        else:assert rate==before
        assert abs(rate-prior)<=v.YAW_ACC*DT+1.e-9
        assert abs(rate)<=max(abs(prior),MAX_W)+1.e-9
        assert math.hypot(u,w)<=math.hypot(x,y)+1.e-10 and x*u+y*w>=-1.e-10
        assert abs(x*w-y*u)<1.e-10
        if mode=="brake" or gap>=.014 or abs(error)<=.01:assert (x,y)==(u,w)
        else:assert math.hypot(u,w)<=RADIUS*abs(rate)+1.e-10
    return dict(eligible=len(rows),altered=int((abs(rows[:,5:8]-rows[:,8:11]).max(axis=1)>1.e-9).sum()))
