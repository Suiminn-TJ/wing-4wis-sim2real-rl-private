"""A passive direction-consistency check from measured wheel motion and surveyed wall normals.

All inputs are either receiver diagnostics or past public receipts. It never changes a pose,
revalidates stale observations or infers that a discrepancy must be a mounting error.
"""
from collections import deque
from dataclasses import dataclass
import cmath,math
import numpy as np
from walls import DT,DEG,wrap
from wall_filter import WHY

@dataclass(frozen=True)
class Limits:
    samples:int=18
    maximum:int=41
    normal_support:int=8
    span_m:float=.45
    spread_m:float=.125
    rms_mm:float=5.
    split_deg:float=.60
    discrepancy_deg:float=1.5
    sustained:int=3

def slope(a,b):
    """Fit a small signed rotation from an observable component, eliminating constant offsets."""
    a=a-a.mean()
    b=b-b.mean()
    d=float(a@a)
    if d<1.e-8:return math.nan,math.inf
    e=float(a@b)/d
    return e/DEG,1000*float(np.sqrt(np.mean((b-a*e)**2)))

def estimate(data,axis,p):
    # The predicted displacement must be rotated by -e. The derivative is -i * predicted.
    # On an x-normal, use the change in y; on a y-normal, the negative change in x.
    valid=data[:,axis+4]>=p.normal_support
    if valid.sum()<p.samples or not valid[-1]:return None
    u=data[valid,1-axis]*(1-2*axis)
    v=data[valid,2+axis]-data[valid,axis]
    span=float(np.ptp(u))
    if span<p.span_m or np.std(u)<p.spread_m:return None
    deg,mm=slope(u,v)
    if mm>p.rms_mm or not math.isfinite(deg):return None
    a,_=slope(u[::2],v[::2])
    b,_=slope(u[1::2],v[1::2])
    if not math.isfinite(a-b) or abs(a-b)>p.split_deg:return None
    return dict(axis="xy"[axis],degree=deg,rmse_mm=mm,span_m=span,n=int(valid.sum()),
                split_deg=abs(a-b),least_deg=min(abs(a),abs(b)) if a*b>0 else 0.)

class DirectionCheck:
    """10 Hz, 100 ms first-to-arrival. Missing support is unknown, never a passing calibration."""
    def __init__(self,rot,arm,limits=Limits()):
        self.rot,self.arm,self.p=rot,arm,limits
        self.last=-1
        self.prev=None
        self.trajectory=deque(maxlen=limits.maximum)
        self.pred=0j
        self.first_alarm=None
        self.credible=0
        self.streak=0
        self.history=[]

    def reset_window(self):
        self.trajectory.clear()
        self.prev=None
        self.pred=0j
        self.streak=0

    def step(self,log,index):
        row=log[index]
        tick=int(row[0])
        start=int(row[12])
        if tick!=index:raise ValueError("receipt tick mismatch")
        if start<0:return None
        if start>tick or self.last>start or tick-start!=5 or int(row[14])!=WHY.index("valid") or not row[29]:
            self.reset_window()
            self.last=tick
            return None
        # With this cadence no intervening packet has rewritten the acquisition cache.
        # No delayed observation is used before its arrival.
        self.last=tick
        source=log[start]
        if not source[8] or not row[8] or not math.isfinite(row[18]):
            self.reset_window()
            return None
        angle=row[18]
        arm=self.rot*self.arm*cmath.rect(1.,angle)
        observed=self.rot*complex(*source[9:11])+arm+.001*complex(*row[24:26])  # receiver diagnostics are in mm
        if self.prev is not None and start-self.prev[0]!=5:self.reset_window()
        if self.prev is not None:
            k0,a0=self.prev
            delta=wrap(angle-a0)
            for k in range(k0,start+1):
                if not log[k][8]:
                    self.reset_window()
                    return None
                v=complex(*log[k][5:7])
                self.pred+=DT*(.5 if k in (k0,start) else 1.)*v*self.rot*cmath.rect(1.,a0+delta*((k-k0)/5.))
        self.prev=start,angle
        z=self.pred+arm
        self.trajectory.append((z.real,z.imag,observed.real,observed.imag,row[20],row[21]))
        if len(self.trajectory)<self.p.samples:return None
        a=np.asarray(self.trajectory)
        choices=[v for axis in (0,1) if (v:=estimate(a,axis,self.p)) is not None]
        if not choices:
            self.streak=0
            return None
        best=max(choices,key=lambda x:x["span_m"])
        self.credible+=1
        sign=0
        if all(x["least_deg"]>self.p.discrepancy_deg for x in choices):
            if all(x["degree"]>0 for x in choices):sign=1
            if all(x["degree"]<0 for x in choices):sign=-1
        self.streak=self.streak+sign if sign*self.streak>0 else sign
        event=dict(best,tick=tick,time_s=tick*DT,streak=self.streak)
        self.history.append(event)
        if not self.first_alarm and abs(self.streak)>=self.p.sustained:
            self.first_alarm=event
            return event
        return None

def preview(log,rot,arm):
    check=DirectionCheck(rot,arm)
    for i in np.flatnonzero(log[:,12]>=0):
        if check.step(log,int(i)):break
    return check
