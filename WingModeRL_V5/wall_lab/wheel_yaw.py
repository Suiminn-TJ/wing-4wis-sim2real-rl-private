"""Free-interval yaw scheduling that charges for the steering branch changes of a 4WIS chassis.

All annotated headings, geometric segments, existing pivots, speed caps, brakes,
safety FSM and the original chassis allocator are unchanged. No feedback data
from the evaluation tapes are inputs to this scheduling step.
"""
import math
from contextlib import contextmanager
from copy import deepcopy
from itertools import groupby
from unittest.mock import patch
import numpy as np
import v5_plan as plan
import v5_control as control
from v5_task import EPS,Rejection
from geometry import WHEEL_XY
from anticipation import change_allowed,options,SLOW,invariants

LIMIT=math.radians(100.)
FLAT="shoulder"
EXTENT=.91
EASE=.22
PLAIN=plan.curve
KINDS=("stock","pace","joint")
GAP=plan.GAP+.006

def curve(f,shape):
    # The rate ramps use a cubic smoothstep, integrated to obtain yaw.
    # End value and its first two derivatives are continuous. Never round an XY corner.
    if shape!=FLAT:return PLAIN(f,shape)
    array=isinstance(f,np.ndarray)
    u=np.clip(f/EXTENT,0.,1.) if array else min(1.,max(0.,f/EXTENT))
    w=np.minimum(u,1-u) if array else min(u,1-u)
    z=np.minimum(1.,w/EASE) if array else min(1.,w/EASE)
    tail=np.maximum(0.,w-EASE) if array else max(0.,w-EASE)
    h=(EASE*z**3*(1.-.5*z)+tail)/(1-EASE)
    return (np.where(u<=.5,h,1.-h) if array else h if u<=.5 else 1.-h),z*z*(3.-2.*z)/((1.-EASE)*EXTENT)

@contextmanager
def law():
    """Used only in a single simulator process, just as in v5_run. Geometry bound 1.875 is conservative."""
    assert 1./(1.-EASE)<=1.875
    with patch.dict(plan.SHAPE,{FLAT:(0.,EXTENT)}),patch.object(plan,"curve",curve),patch.object(control,"curve",curve):
        yield

def allocate(line,last):
    """SDK convention: nearest of the valid equivalent steering angles, positive rolling on ties."""
    choices=np.array([line,line-math.pi,line+math.pi])
    distances=np.where(np.abs(choices)<=LIMIT,np.abs(choices-last),np.inf)
    col=np.argmin(distances,axis=0)
    return choices[col,np.arange(4)],np.where(col==0,1,-1)

def directions(e):
    # Nominal per-distance inverse kinematics, sampled with the original sweep bound.
    q,_,der,_=plan.samples(e,.018)
    u=der[:,None]/e["L"]
    angle=(e["tangent"]-q[:,2])[:,None]
    vx=np.cos(angle)-u*WHEEL_XY[:,1]
    vy=np.sin(angle)+u*WHEEL_XY[:,0]
    return np.arctan2(vy,vx),np.hypot(vx,vy)

def price(e):
    """Score in seconds-equivalent. The branch prediction is a proxy, not a realized stop count."""
    line,speed=directions(e)
    # Initial branch = shortest admissible from centered. Follow the same unwrapped branch
    # until it crosses a mechanical limit. Resolve each wheel separately, charge simultaneous events once.
    bearing=np.unwrap(line,axis=0)
    first,_=allocate(line[0],np.zeros(4))
    path=bearing+(first-bearing[0])[None,:]
    breaks=np.zeros(len(line),bool)
    for k in range(4):
        pos=0
        while pos<len(line)-1:
            indexes=np.flatnonzero(np.abs(path[pos+1:,k])>LIMIT+1.e-10)
            if not len(indexes):break
            pos+=1+int(indexes[0])
            # At an infinitesimal wheel speed the steering axis may reverse without crossing a stop.
            # Keep the cost conservative and log these exceptional kinematic points separately.
            delta=path[pos,k]-path[pos-1,k]
            path[pos:,k]-=math.copysign(math.pi,delta)
            breaks[pos]=True
    travel=np.abs(np.diff(path,axis=0))
    total=float(np.sum(travel)*.25)
    flips=int(np.count_nonzero(travel>math.pi*.5))
    groups=int(np.count_nonzero(breaks[1:]&~breaks[:-1]))
    speed_plan=np.minimum(np.asarray(e["speed"]),e["comfort_mps"])
    crawl=float(e["L"]*np.mean(np.maximum(0.,1./speed_plan-1./SLOW)))
    rotation=abs(e["theta1"]-e["theta0"])
    # One event requires stopping, turning a near-half-turn, and restarting.
    score=e["estimated_s"]+crawl+1.25*groups+.25*total+.46*rotation
    return dict(score=float(score),turns=groups,flips=flips,travel_rad=total,
       plan_s=e["estimated_s"],slow_cost_s=crawl,minimum_ratio=float(speed.min()))

def combined(edges):
    vals=[price(e) for e in edges]
    return {k:sum(x[k] for x in vals) for k in ("score","turns","flips","travel_rad","plan_s","slow_cost_s")}

def schedule(old,world,variant):
    if variant not in KINDS:raise ValueError(variant)
    start,end=old[0]["theta0"],old[-1]["theta1"]
    total=sum(e["L"] for e in old)
    original=combined(old)
    guard=min(GAP,min(e["min_m"] for e in old))
    states={start:(0.,[])}
    length=0.
    for i,e in enumerate(old):
        length+=e["L"]
        if i==len(old)-1 or variant=="pace":targets=[e["theta1"]]
        else:
            delta=end-start
            targets=options([e["theta1"],start,end,start+delta*length/total,start+.5*delta])
        nxt={}
        for a,(prev,built) in states.items():
            for b in targets:
                if abs(b-a)>math.pi+EPS:continue
                if abs(b-a)<=EPS:shapes=("linear",)
                elif variant=="pace":shapes=(e["shape"],FLAT)
                else:shapes=("smooth","early","late")+((FLAT,) if variant=="joint" else ())
                for shape in shapes:
                    z=dict(e,theta0=a,theta1=b,shape=shape)
                    try:plan.profile(z,world)
                    except Rejection:continue
                    if z["min_m"]+1.e-12<guard:continue
                    score=prev+price(z)["score"]
                    if b not in nxt or score<nxt[b][0]-1.e-9:nxt[b]=score,built+[z]
        states=nxt
        if not states:return None
    score,best=states[end]
    if score+.35>original["score"]:return None
    replacement=combined(best)
    if replacement["turns"]>original["turns"]:return None
    if sum(abs(e["theta1"]-e["theta0"]) for e in best)>sum(abs(e["theta1"]-e["theta0"]) for e in old)+EPS:return None
    return best,original,replacement

def prepare(sc,variant="joint"):
    if variant not in KINDS:raise ValueError(variant)
    legs=deepcopy(sc["legs"])
    notes=[]
    with law():
        for free,group in groupby(range(len(legs)),lambda i:change_allowed(legs[i])):
            ix=list(group)
            if not free:continue
            lo,hi=ix[0],ix[-1]+1
            old=legs[lo:hi]
            # Freeze the approach into a turn. Do not shift timing at an explicitly directed motion.
            if hi<len(legs) and legs[hi]["spin"]:continue
            if not any(abs(e["theta1"]-e["theta0"])>math.radians(3.) for e in old):continue
            proposed=schedule(old,sc["world"],variant)
            if proposed is None:continue
            new,original,replacement=proposed
            legs[lo:hi]=new
            notes.append(dict(first=lo,last=hi-1,before=original,after=replacement,
                from_shape=[e["shape"] for e in old],to_shape=[e["shape"] for e in new],
                old_deg=[math.degrees(e["theta1"]) for e in old],new_deg=[math.degrees(e["theta1"]) for e in new]))
        if not notes:return sc,[]
        with patch.object(plan,"search",lambda _:legs):
            result=plan.compile_task(sc["input"])
    invariants(sc,result)
    return result,notes
