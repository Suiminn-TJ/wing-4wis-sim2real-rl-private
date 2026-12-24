"""Supplement. Use completed, time-aligned wheel intervals even under a fixed pose lag."""
import cmath
from collections import deque
import math

from heading import Alignment, DEG, PERIOD, Settings

def phase(angle):
    return math.atan2(math.sin(angle),math.cos(angle))

class Synchronized(Alignment):
    """Same fit, quality limits, slew and deadband as C/F.

    Wheel+gyro samples are stamped by their acquisition tick in this simulator.
    Pose fixes have an independent sensor stamp. Only use the *first* sample
    at a new pose stamp. Intermediate poses already contain wheel odometry.
    No support is assumed for delayed wheels with unknown acquisition times.
    """
    def __init__(self,settings=Settings(),prior=0.):
        super().__init__(settings,prior)
        self.ring=deque(maxlen=24)
        self.anchor=None
        self.lag=None

    def reset_window(self,reason):
        self.clear(reason)
        self.anchor=None
        self.ring.clear()
        self.lag=None
        self.distance=0j
        self.travel=0.
        self.span=0.

    def integrate(self,stamp,yaw):
        # Use only samples received by the current tick. Interpolate the small
        # endpoint gyro residual over the interval between independent fixes.
        begin,psi=self.anchor
        seg=[x for x in self.ring if begin-1.e-7<=x[0]<=stamp+1.e-7]
        if len(seg)<2 or abs(seg[0][0]-begin)>1.e-7 or abs(seg[-1][0]-stamp)>1.e-7:
            return False
        duration=stamp-begin
        if duration>.20000001:return False
        angles=[psi]
        for (t0,_,w0),(t1,_,w1) in zip(seg,seg[1:]):
            if abs(t1-t0-PERIOD)>1.e-7:return False
            angles.append(angles[-1]+.5*(t1-t0)*(w0+w1))
        error=phase(yaw-angles[-1])
        if abs(error)>2.*DEG:return False
        previous=None
        for (t,v,_),angle in zip(seg,angles):
            now=cmath.rect(1.,angle+error*(t-begin)/duration)*v
            if previous is not None:
                delta=(previous+now)*(.5*PERIOD)
                self.distance+=delta
                self.travel+=abs(delta)
            previous=now
        return True

    def sample(self,t,stamp,xy,yaw,velocity,omega,valid=True):
        if not valid or not all(math.isfinite(x) for x in (t,stamp,xy.real,xy.imag,yaw,velocity.real,velocity.imag,omega)):
            self.last=None
            self.reset_window("invalid")
            return self.bias
        dt=t-self.last if self.last is not None else PERIOD
        self.last=t
        age=t-stamp
        if (age< -1e-7 or age>.20000001 or abs(dt-PERIOD)>1.e-7 or
            self.anchor is not None and stamp<self.anchor[0]-1.e-7):
            self.reset_window("timing")
            return self.bias
        self.ring.append((t,velocity,omega))
        slow=abs(velocity)<self.s.min_speed
        turning=abs(omega)>self.s.max_omega
        if self.anchor is None:
            if age>1.e-7:
                # A new timestamp is necessary to distinguish a delayed fix from
                # extrapolated odometry during reacquisition.
                self.anchor=stamp,None
                self.reason="timing"
                return self.bias
            self.anchor=stamp,yaw
            self.history.append((stamp,xy,self.distance,self.travel))
            self.reason="baseline"
        elif stamp>self.anchor[0]+1.e-7:
            consistent=self.lag is None or abs(self.lag-age)<1.e-7
            if not consistent or self.anchor[1] is None or not self.integrate(stamp,yaw):
                self.clear("timing")
                self.distance=0j
                self.travel=0.
                self.span=0.
            self.lag=age
            self.anchor=stamp,yaw
            self.history.append((stamp,xy,self.distance,self.travel))
            while self.history and (self.travel-self.history[0][3]>self.s.history_m or stamp-self.history[0][0]>self.s.history_s):
                self.history.popleft()
            if self.history and not slow and not turning and self.ring[-1][0]>=stamp-1.e-7:
                self.estimate(t)
        # A slow sample freezes the correction, but does not discard valid displacement
        # on both sides of that sample. Straightness and scale still apply to the entire arc.
        if slow or turning:
            self.reason="low_translation" if slow else "high_rotation"
            return self.bias
        if self.reason=="accepted" and self.last_update is not None and 0<=t-self.last_update<.201:
            cap=self.s.slew_rad_s*dt
            self.bias+=max(-cap,min(cap,self.target-self.bias))
        return self.bias
