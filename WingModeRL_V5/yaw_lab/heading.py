"""Causal yaw alignment. No simulator, pose truth, task heading or injected perturbation is an input."""
from collections import deque
import cmath
import math
from dataclasses import dataclass
import numpy as np

DEG=math.pi/180.
PERIOD=.020

@dataclass(frozen=True)
class Settings:
    span_m:float=.45
    history_m:float=1.05
    min_samples:int=9
    history_s:float=15.
    min_speed:float=.055
    max_omega:float=.34
    max_residual_m:float=.006
    min_straight:float=.94
    max_scale_error:float=.05
    max_bias_rad:float=8.*DEG
    quiet_rad:float=.7*DEG
    slew_rad_s:float=5.*DEG
    update_tau_s:float=.45

class Alignment:
    """Fit yaw and translation jointly, with fresh position fixes at the same physical times.

    x_i is the measured map position. y_i is the integrated, yaw-rotated wheel velocity.
    arg sum(conj(x_i-xbar)*(y_i-ybar)) estimates measured minus actual yaw. A constant
    displacement of the map origin cancels. A rotated position frame or sustained lateral
    slip is not separately identifiable from yaw bias with just these two inputs.
    """
    def __init__(self,settings=Settings(),prior=0.):
        self.s=settings
        if not math.isfinite(prior) or abs(prior)>settings.max_bias_rad:
            raise ValueError("Invalid independent calibration")
        self.history=deque()
        self.travel=0.
        self.distance=0j
        self.last=None
        self.previous=None
        self.bias=self.target=self.raw_fit=prior
        self.span=0.
        self.residual=0.
        self.scale=1.
        self.last_update=None
        self.sigma=0.
        self.accepted=0
        self.first=None
        self.reason="waiting"

    def clear(self,reason):
        self.history.clear()
        self.previous=None
        self.reason=reason

    def sample(self,t,stamp,xy,yaw,velocity,omega,valid=True):
        """All times in seconds. Absolute position may only update when t coincides with stamp."""
        dt=t-self.last if self.last is not None else 0.
        self.last=t
        if not valid or not all(math.isfinite(v) for v in (t,stamp,yaw,omega,xy.real,xy.imag,velocity.real,velocity.imag)):
            self.clear("invalid")
            return self.bias
        if dt<0 or dt>1.5*PERIOD or stamp>t+1.e-7 or t-stamp>.20000001:
            self.clear("timing")
            return self.bias
        z=cmath.rect(1.,yaw)*velocity
        # Trapezoidal integration, over all 20 ms samples between independent fixes.
        if self.previous is not None:
            delta=(z+self.previous)*(.5*dt)
            self.distance+=delta
            self.travel+=abs(delta)
        self.previous=z
        if abs(velocity)<self.s.min_speed or abs(omega)>self.s.max_omega:
            self.clear("low_translation" if abs(velocity)<self.s.min_speed else "high_rotation")
            return self.bias
        if abs(t-stamp)<1e-6:
            self.history.append((t,xy,self.distance,self.travel))
            while self.history and (self.travel-self.history[0][3]>self.s.history_m or t-self.history[0][0]>self.s.history_s):
                self.history.popleft()
            self.estimate(t)
        # Never invent a correction between stale, unobservable or inconsistent fixes.
        if self.reason=="accepted" and self.last_update is not None and 0<=t-self.last_update<.201:
            cap=self.s.slew_rad_s*dt
            self.bias+=max(-cap,min(cap,self.target-self.bias))
        return self.bias

    def estimate(self,t):
        s=self.s
        h=self.history
        self.span=abs(h[-1][1]-h[0][1])
        if len(h)<s.min_samples or self.span<s.span_m:
            self.reason="baseline"
            return
        arc=h[-1][3]-h[0][3]
        if self.span<arc*s.min_straight:
            self.reason="direction_change"
            return
        x,y=np.array([(v[1],v[2]) for v in h],dtype=np.complex128).T
        x-=x.mean()
        y-=y.mean()
        moment=float(np.vdot(x,x).real)
        if moment<1e-6:
            self.reason="baseline"
            return
        z=np.vdot(x,y)/moment
        self.scale=abs(z)
        self.residual=math.sqrt(float(np.mean(abs(y-z*x)**2)))
        self.raw_fit=cmath.phase(z)
        # A quality gate, not a statistical confidence interval for correlated sensor outputs.
        self.sigma=max(.002,self.residual)/math.sqrt(moment)
        if abs(self.scale-1.)>s.max_scale_error or self.residual>s.max_residual_m:
            self.reason="inconsistent"
            return
        if abs(self.raw_fit)>s.max_bias_rad:
            self.reason="out_of_range"
            return
        want=self.raw_fit if abs(self.raw_fit)>=max(s.quiet_rad,3*self.sigma) else 0.
        a=1. if self.last_update is None else 1.-math.exp(-min(t-self.last_update,.2)/s.update_tau_s)
        self.target+=a*(want-self.target)
        self.last_update=t
        self.accepted+=1
        self.reason="accepted"
        if self.first is None and want:self.first=t
