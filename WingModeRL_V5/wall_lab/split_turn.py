"""Share a free, one-sign turn between one existing stationary point and its adjacent straight runs.
Never extend the path, move a user arrow, change the planned winding or touch an explicit spin.
"""
from copy import deepcopy
import math
from itertools import product
from unittest.mock import patch
import numpy as np
import v5_plan as plan
from v5_task import EPS,Rejection
from wheel_yaw import directions,allocate
import wheel_pivot
from corner_plan import MARGIN,change_allowed
from arrival_plan import residual
from geometry import WHEEL_XY

DEG=math.pi/180
# Use a 5-degree steering reserve, with a 0.15 rad allowance over 80 ms
# (60 ms delivery and one 20 ms cycle). This is a reference screen, not an override.
STEER_ROOM=95*DEG
SLEW=.15/.08
MIN_PIVOT=25*DEG
MIN_GAIN=.3
STEP_DEG=10

def trajectory(edge,after):
    """Estimate a continuous wheel branch, initialized from the preceding turn on departure.
    A wheel passing close to a zero-radius turn is ill-conditioned and is left out.
    """
    line,ratio=directions(edge)
    if ratio.min()<.5:return None
    turn=np.arctan2(WHEEL_XY[:,0],-WHEEL_XY[:,1])
    seed=allocate(turn,np.zeros(4))[0] if after else np.zeros(4)
    start=allocate(line[0],seed)[0]
    angle=np.unwrap(line,axis=0)+(start-line[0])
    peak=float(abs(angle).max())
    if peak>STEER_ROOM:return None
    delta=np.abs(np.diff(angle,axis=0))
    return angle,delta,float(delta.sum()/4),peak

def side(sc,e,after,turn):
    zero=dict(angle=0.,seconds=0.,score=0.,max_rate=0.,peak_deg=None,travel=0.)
    yield e,zero
    if not (change_allowed(e) and e["L"]>.2 and abs(e["theta1"]-e["theta0"])<EPS):return
    # For an incoming free run, the entire 50 mm entry disk must be stationary in yaw.
    shapes=("smooth","early")
    for angle in range(STEP_DEG,1+min(90,int((abs(turn)-MIN_PIVOT)/DEG)),STEP_DEG):
        rad=math.copysign(angle*DEG,turn)
        for shape in shapes:
            x=dict(e,shape=shape)
            if after:x["theta0"]-=rad
            else:x["theta1"]+=rad
            if not after and abs(residual(x))>1.e-9:continue
            data=trajectory(x,after)
            if data is None:continue
            line,delta,travel,peak=data
            try:plan.profile(x,sc["world"])
            except Rejection:continue
            if x["min_m"]<MARGIN or min(x["speed"])<.055:continue
            m=len(delta)
            speed=np.interp((np.arange(m)+.5)/m,np.linspace(0.,1.,len(x["speed"])),x["speed"])
            rate=float(np.max(delta*np.minimum(speed,x["comfort_mps"])[:,None])*m/e["L"])
            if rate>SLEW:continue
            cost=x["estimated_s"]-e["estimated_s"]
            saved=abs(rad)/.28
            # Time is secondary to a robust, smooth branch and a moving centre.
            gain=saved-cost-.32*travel-.18*(rate/SLEW)**2
            if gain<MIN_GAIN:continue
            yield x,dict(angle=math.degrees(rad),seconds=cost,score=gain,max_rate=rate,peak_deg=peak/DEG,travel=travel)

def share(sc,ix,legs):
    p=legs[ix]
    assert p.get("wheel_pivot") and p["spin"] and not p["directed"] and not p["hard"]
    delta=p["theta1"]-p["theta0"]
    left=legs[ix-1] if ix else None
    right=legs[ix+1]
    prior=list(side(sc,left,False,delta)) if left else [(None,dict(score=0.,angle=0.))]
    after=list(side(sc,right,True,delta))
    # Combined angular travel stays exactly the same and the rotation retains its sign.
    options=[]
    for (x,a),(y,b) in product(prior,after):
        if not a["angle"] and not b["angle"]:continue
        u=x["theta1"] if x else p["theta0"]
        v=y["theta0"]
        if math.copysign(1.,delta)*(v-u)<MIN_PIVOT:continue
        options.append((a["score"]+b["score"],x,dict(p,theta0=u,theta1=v),y,a,b))
    for gain,x,mid,y,a,b in sorted(options,key=lambda q:-q[0]):
        try:plan.profile(mid,sc["world"])
        except Rejection:continue
        if mid["min_m"]<MARGIN:continue
        if ix:legs[ix-1]=x
        legs[ix]=mid
        legs[ix+1]=y
        return dict(leg=ix,turn_deg=delta/DEG,remaining_deg=(mid["theta1"]-mid["theta0"])/DEG,
             approaching=a,leaving=b,expected=gain)
    return None

def prepare(original):
    baseline,points=wheel_pivot.prepare(original)
    if not points:return baseline,[]
    edits=[]
    legs=deepcopy(baseline["legs"])
    for i,e in enumerate(legs):
        if not e.get("wheel_pivot"):continue
        info=share(baseline,i,legs)
        if info:edits.append(info)
    if not edits:return baseline,[]
    try:
        with patch.object(plan,"search",lambda _:legs):result=plan.compile_task(baseline["input"])
    except Rejection:return baseline,[]
    wheel_pivot.invariant(original,result)
    for e in edits:
        i=e["leg"]
        if i:assert abs(residual(result["legs"][i-1]))<1.e-9
        assert abs(e["turn_deg"]-e["remaining_deg"]-e["approaching"]["angle"]-e["leaving"]["angle"])<1.e-8
    return result,edits
