"""Monotone heading optimization in a free chain of straight runs.
Use the unchanged braking profile and mechanical steering screen. At most one
additional pivot, at the start or an existing stop. All prices are estimates.
"""
from copy import deepcopy
from functools import lru_cache
from itertools import groupby
from unittest.mock import patch
import math
import numpy as np
import v5_plan as plan
from v5_task import EPS,Rejection
from corner_plan import MARGIN,change_allowed,at_corner
from arrival_plan import residual
from split_turn import trajectory,SLEW,DEG
from wheel_yaw import price
import wheel_pivot

MIN_GAIN=1.
# Include the two changes of steering stance and stopping at a pivot.
# For through motions, recover the steering-limit penalty applied by wheel_yaw.
def price_s(e):
    if e["spin"]:return abs(e["theta1"]-e["theta0"])/.25+2.1
    a=price(e)
    return a["score"]

def motion(e,world,after):
    turn=abs(e["theta1"]-e["theta0"])
    if turn>90*DEG+EPS:return None
    kin=trajectory(e,after)
    if kin is None:return None
    line,delta,travel,peak=kin
    try:plan.profile(e,world)
    except Rejection:return None
    if e["min_m"]<MARGIN:return None
    n=len(delta)
    v=np.interp((np.arange(n)+.5)/n,np.linspace(0.,1.,len(e["speed"])),e["speed"])
    slew=float(np.max(delta*np.minimum(v,e["comfort_mps"])[:,None])*n/e["L"])
    if slew>SLEW or price(e)["turns"]:return None
    # A small secondary cost for approaching the steering lead limit.
    return price_s(e)+.18*(slew/SLEW)**2,e

def grid(es):
    start,end=es[0]["theta0"],es[-1]["theta1"]
    sign=1. if end>=start else -1.
    span=abs(end-start)
    original=[e["theta1"] for e in es[:-1]]
    values=[*original,*[start+sign*i*15*DEG for i in range(1,12)],
            *[end-sign*i*15*DEG for i in range(1,12)]]
    # Retain exact body alignments even if the sensor has a nonzero mounting angle.
    for e in es:
        k=round((start-e["tangent"])/(90*DEG))
        values.extend(e["tangent"]+(k+i)*90*DEG for i in range(-2,3))
    result=[start,end]
    for a in values:
        if EPS<(a-start)*sign<span-EPS and all(abs(a-b)>2*DEG for b in result):result.append(a)
    result.sort(reverse=sign<0)
    return result

def optimize(sc,task,es,launch,current):
    """Shortest path over monotone yaw and one optional stop. No traversal data."""
    yaw=grid(es)
    last=len(yaw)-1
    slots={i for i in range(1,len(es)) if at_corner(es[i-1],es[i])}
    if launch:slots.add(0)
    if not slots:return
    total=sum(map(price_s,current))
    @lru_cache(None)
    def pivot(i,j,k):
        if k<=j or abs(yaw[k]-yaw[j])<25*DEG:return
        p=plan.edge(task,dict(j=es[i]["segment"],s=0.,e=0.),yaw[j],yaw[k])
        p.update(wheel_pivot=True,corner_pivot=not(i==0 and launch))
        try:plan.profile(p,sc["world"])
        except Rejection:return
        if p["min_m"]>=MARGIN:return price_s(p),p
    @lru_cache(None)
    def paths(i,j,k,after):
        if k<j or abs(yaw[k]-yaw[j])>90*DEG+EPS:return []
        alternatives=[]
        for s in (("linear",) if k==j else ("smooth","early")):
            r=motion(dict(es[i],theta0=yaw[j],theta1=yaw[k],shape=s),sc["world"],after)
            if r:alternatives.append(r)
        return alternatives
    # State stores terminal angle, whether the pivot was used, and stationary
    # yaw in the full 50 mm gate for a possible following pivot.
    frontier={(0,False,True):(0.,[])}
    for i,e in enumerate(es):
        nxt={}
        for (j,used,settled),(base,built) in frontier.items():
            can=not used and settled and i in slots
            for a in (range(j,last+1) if can else (j,)):
                extra=0.;spin=[]
                if a!=j:
                    p=pivot(i,j,a)
                    if p is None:continue
                    extra,edge=p;spin=[edge]
                for k in ((last,) if i==len(es)-1 else range(a,last+1)):
                    if base+extra+e["L"]/plan.V>total-MIN_GAIN:continue
                    for cost,edge in paths(i,a,k,bool(spin)):
                        key=k,used or bool(spin),abs(residual(edge))<1.e-9
                        s=base+extra+cost
                        if s<=total-MIN_GAIN and (key not in nxt or nxt[key][0]>s):
                            nxt[key]=s,built+spin+[edge]
        frontier=nxt
        if not frontier:return
    cost,chosen=min(frontier.values(),key=lambda v:v[0])
    def angles(legs):return [round(e["theta1"]/DEG,4) for e in legs]
    return chosen,dict(predicted_gain_s=total-cost,old_s=total,new_s=cost,prior_deg=angles(current),
        planned_deg=angles(chosen),vertex=next((e["segment"] for e in chosen if e["spin"]),None),
        min_m=min(e["min_m"] for e in chosen))

def prepare(original):
    """Extend the W steering schedule only for a yaw sweep with steering branch risk."""
    reference,turns=wheel_pivot.prepare(original)
    if not original["input"].get("allow_stop_and_rotate",True):return reference,[]
    task=plan.prepare(original["input"])
    edges=original["legs"]
    built=[]
    notes=[]
    pos=0
    for isfree,g in groupby(range(len(edges)),lambda j:change_allowed(edges[j])):
        ix=list(g)
        lo=ix[0];hi=ix[-1]+1
        n=len(ix)+sum(1 for t in turns if t["first"]==lo)
        old=reference["legs"][pos:pos+n]
        pos+=n
        assert len([e for e in old if not e.get("wheel_pivot")])==len(ix)
        es=edges[lo:hi]
        delta=abs(es[0]["theta0"]-es[-1]["theta1"])
        if (isfree and 25*DEG<=delta<=math.pi+EPS and (lo==0 or not edges[lo-1]["spin"])
          and (hi==len(edges) or not edges[hi]["spin"]) and any(price(e)["turns"] for e in es)):
            pair=optimize(original,task,es,lo==0,old)
            if pair:
                old,item=pair
                notes.append(dict(first=lo,last=hi-1,**item))
        built.extend(old)
    assert pos==len(reference["legs"])
    if not notes:return reference,[]
    try:
        with patch.object(plan,"search",lambda _:deepcopy(built)):new=plan.compile_task(original["input"])
    except Rejection:return reference,[]
    wheel_pivot.invariant(original,new)
    for i,e in enumerate(new["legs"]):
        if i and e.get("wheel_pivot"):assert abs(residual(new["legs"][i-1]))<1.e-9
    return new,notes
