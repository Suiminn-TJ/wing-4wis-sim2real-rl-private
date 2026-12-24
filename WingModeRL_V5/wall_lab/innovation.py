"""Command path only: attenuate high-frequency corrections to an already propagated local pose.
Public timestamps, interval cursor, perception, safety, handover and actuator rules do not change.
"""
from contextlib import contextmanager
from dataclasses import dataclass,replace
import cmath,math
from unittest.mock import patch
import numpy as np
from walls import DEG,DT,wrap
from drive import MotionFilter
import wall_run

TAU=.24
XY_CAP=.006
ANGLE_CAP=.75*DEG
OPTIONS=("position","bearing","combined")

class Correction:
    """The input pose is at control time, not the time of the last independent tag.
    A velocity-consistent displacement always passes through. Smooth only the
    remainder at command level. Never manufacture a new fix, age or validity.
    """
    def __init__(self,mode):
        if mode not in OPTIONS:raise ValueError(mode)
        self.mode=mode
        self.previous=None
        self.xy_residual=0j
        self.yaw_residual=0.
        self.original=MotionFilter()
        self.timeline=[]

    def command_pose(self,p,t,stamp,beta):
        # beta is zero in the wall-facing adapter, where the pose was already rotated.
        if beta!=0.:raise ValueError("The frame alignment must be applied exactly once.")
        self.timeline.append((t,stamp,p.valid))
        raw=p.pose
        age=t-stamp
        if (not p.valid or not -.0000001<=age<=.2000001 or
                not all(map(math.isfinite,(*raw,*p.twist,t,stamp)))):
            self.previous=None
            self.xy_residual=0j
            self.yaw_residual=0.
            self.original=MotionFilter()
            return p
        z=complex(*raw[:2])
        psi=raw[2]
        v=cmath.rect(1.,psi)*complex(*p.twist[:2])
        w=p.twist[2]
        old=self.previous
        self.previous=(t,stamp,z,psi,v,w)
        if old is None or abs(t-old[0]-DT)>1.e-6 or stamp<old[1]-1.e-7:
            self.original=MotionFilter()
            self.xy_residual=0j
            self.yaw_residual=0.
            return self.original.command_pose(p,t,stamp,beta)
        base=self.original.command_pose(p,t,stamp,beta)
        _,_,last,a,u,g=old
        dx=z-last-.5*DT*(u+v)
        da=wrap(psi-a-.5*DT*(g+w))
        if abs(dx)>.018 or abs(da)>2*DEG:
            # An abrupt relocalization takes precedence over ride quality.
            self.xy_residual=0j
            self.yaw_residual=0.
        else:
            decay=math.exp(-DT/TAU)
            shift=(self.xy_residual+dx)*decay
            self.xy_residual=shift*min(1.,XY_CAP/max(1e-12,abs(shift)))
            self.yaw_residual=max(-ANGLE_CAP,min(ANGLE_CAP,(self.yaw_residual+da)*decay))
        out=base.pose.copy()
        if self.mode!="bearing":out[:2]=[z.real-self.xy_residual.real,z.imag-self.xy_residual.imag]
        if self.mode!="position":out[2]=wrap(psi-self.yaw_residual)
        return replace(p,pose=out)

@contextmanager
def apply(mode):
    """Install only inside one isolated wall simulation."""
    tracker=Correction(mode)
    with patch.object(wall_run,"MotionFilter",lambda:tracker):yield tracker

def check(tape,mode):
    """Rebuild all command poses from public tuples only. No route, wall truth or simulator needed."""
    clock=tape["adjust_clock"]
    truth_free=tape["wall_log"][:len(clock)]
    assert len(truth_free)==len(clock)==len(tape["control_pose"])
    np.testing.assert_allclose(clock[:,:2],truth_free[:,:2]*DT,atol=1.e-7,rtol=0)
    np.testing.assert_array_equal(clock[:,2],truth_free[:,8])
    tracker=Correction(mode)
    actual=[]
    for r,(t,stamp,good) in zip(truth_free,clock):
        state=Packet(r[9:12],r[5:8],bool(good))
        actual.append(tracker.command_pose(state,t,stamp,0.).pose)
    np.testing.assert_allclose(actual,tape["control_pose"],atol=1e-9,rtol=0)
    difference=np.asarray(actual)-truth_free[:,9:12]
    xy=np.linalg.norm(difference[:,:2],axis=1)
    yaw=np.abs(np.arctan2(np.sin(difference[:,2]),np.cos(difference[:,2])))
    if mode!="bearing":assert xy.max()<=XY_CAP+1e-8
    if mode!="position":assert yaw.max()<=ANGLE_CAP+1e-8
    return dict(command_shift_mm=float(xy.max()*1000),command_shift_deg=float(yaw.max()/DEG),replayed=len(actual))

@dataclass(frozen=True)
class Packet:
    pose:np.ndarray
    twist:np.ndarray
    valid:bool
