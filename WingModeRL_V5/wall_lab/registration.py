"""Estimate a *constant* unknown scanner mounting angle from an isolated completed survey run.

Input arrays contain a public pose prior, body-frame wheel velocity and scanner ranges. No trajectory
truth, route direction, task heading, perturbation, control seed or target mount enters this function.
Metres, seconds, radians. The translation of the scanner in the body has to be known.
"""
from dataclasses import dataclass
import cmath,math
import numpy as np
from walls import DT,DEG,wrap
from surface import SurfaceMap

@dataclass(frozen=True)
class Qualification:
    observations:int=20
    span_m:float=1.50
    max_gap_s:float=.20
    max_offset_deg:float=7.
    split_deg:float=.50
    rms_mm:float=8.

def angle_fit(a,b):
    x=a-a.mean()
    y=b-b.mean()
    if abs(np.vdot(y,x))<1.e-7:raise ValueError("insufficient excitation")
    angle=cmath.phase(np.vdot(y,x))
    error=x*cmath.rect(1.,-angle)-y
    return angle,1000*float(np.sqrt(np.mean(abs(error)**2)))

def calibrate(grid,public,ticks,units,*,mount=0.,arm=0j,p=Qualification()):
    if (public.ndim!=2 or public.shape[1]!=5 or not np.isfinite(public).all()
          or len(ticks)==0 or np.any(ticks<0) or np.any(ticks>=len(public)) or np.any(np.diff(ticks)<=0)
          or units.shape!=(len(ticks),720) or units.dtype!=np.uint16):
        raise ValueError("malformed calibration recording")
    direction=[]
    both=[]
    points=[]
    checked=SurfaceMap(grid)
    for k,r in zip(ticks,units):
        xy=complex(*public[k,:2])
        fix=checked.infer(.002*r,xy,public[k,2],mount,arm)
        if not fix.ok:continue
        direction.append((k,fix.heading))
        if min(fix.nx,fix.ny)>=8:
            both.append(k)
            points.append(xy+arm*cmath.rect(1.,fix.heading)+complex(fix.dx,fix.dy)*grid.rot.conjugate())
    report=dict(qualified=False,seen=len(direction),two_axis=len(both))
    if len(both)<p.observations:return dict(report,reason="missing_normals")
    stamp,psi=np.array(direction).T
    if DT*max(np.diff(stamp))>p.max_gap_s+1.e-8:return dict(report,reason="stale")
    # The whole *calibration* recording has already finished. Do not use this interpolation online.
    psi=np.interp(np.arange(len(public)),stamp,np.unwrap(psi))
    rot=np.exp(1j*psi)
    v=(public[:,3]+1j*public[:,4])*rot
    translated=DT*np.r_[0j,np.cumsum(.5*(v[1:]+v[:-1]))]+rot*arm
    estimated,observed=translated[both],np.array(points)
    width=min(abs(estimated[-1]-estimated[0]),abs(observed[-1]-observed[0]))
    report.update(span_m=float(width))
    if width<p.span_m:return dict(report,reason="short_span")
    angle,residual=angle_fit(estimated,observed)
    # Repeat on disjoint measurements on each side of the limited field of view.
    first,_=angle_fit(estimated[::2],observed[::2])
    second,_=angle_fit(estimated[1::2],observed[1::2])
    diff=abs(wrap(first-second))/DEG
    report.update(fit_deg=angle/DEG,split_deg=diff,rms_mm=residual)
    if abs(angle/DEG)>p.max_offset_deg:return dict(report,reason="outside_prior")
    if diff>p.split_deg or residual>p.rms_mm:return dict(report,reason="inconsistent")
    return dict(report,qualified=True,reason="accepted",calibrated_mount_deg=(mount+angle)/DEG)
