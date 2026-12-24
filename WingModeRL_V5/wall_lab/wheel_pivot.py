"""Compare a free yaw sweep with a rotation at a point already requiring zero translation.
No path subdivision, replacement of manual rotations, or use of measured episode outcomes.
"""
import math
from copy import deepcopy
from itertools import groupby
from unittest.mock import patch
import numpy as np
from v5_task import EPS,Rejection
from corner_plan import MARGIN,at_corner,change_allowed
import v5_plan as plan
from wheel_yaw import combined

KINDS=("point","departure","priced")

def invariant(old,new):
    for k in ("raw_xy","input","arrows","world","length_m","source_sha","fixed_heading","id"):
        assert old[k]==new[k],k
    for k in (0,-1):np.testing.assert_allclose(old["knots"][k],new["knots"][k],atol=1e-10,rtol=0)
    assert new["min_ref_m"]+1e-10>=min(MARGIN,old["min_ref_m"])
    original=old["legs"]
    cleaned=[e for e in new["legs"] if not e.get("wheel_pivot")]
    assert len(cleaned)==len(original)
    for a,b in zip(original,cleaned):
        for k in ("segment","x0","x1","L","tangent","start","end","spin","directed","hard","tail","stop"):
            assert a[k]==b[k],k
        if not change_allowed(a):
            for k in ("theta0","theta1","shape"):assert a[k]==b[k],k
    for i,e in enumerate(new["legs"]):
        if i:assert abs(new["legs"][i-1]["theta1"]-e["theta0"])<=EPS
        if not e.get("wheel_pivot"):continue
        assert e["spin"] and not e["directed"] and not e["hard"] and e["stop"]
        assert new["input"].get("allow_stop_and_rotate",True)
        assert e["min_m"]>=MARGIN and e["x0"]==e["x1"]==new["raw_xy"][e["segment"]]
        assert abs(e["theta1"]-e["theta0"])<=math.pi+EPS
        r=new["legs"][i+1]
        assert change_allowed(r) and r["start"]<EPS and r["segment"]==e["segment"]
        if i:
            l=new["legs"][i-1]
            assert l["stop"] and change_allowed(l) and l["segment"]+1==r["segment"]
            assert math.dist(l["x1"],r["x0"])<=EPS
        else:assert e["segment"]==0
    assert sum(abs(e["theta1"]-e["theta0"]) for e in new["legs"])<=sum(
             abs(e["theta1"]-e["theta0"]) for e in original)+1.e-8

def candidate(sc,task,ix,at,base):
    old=sc["legs"]
    a,b=old[ix[0]]["theta0"],old[ix[-1]]["theta1"]
    p=plan.edge(task,dict(j=old[at]["segment"],s=0.,e=0.),a,b)
    p["wheel_pivot"]=True
    p["corner_pivot"]=at>0
    left=[]
    for i in ix:
        h=a if i<at else b
        left.append(dict(old[i],theta0=h,theta1=h,shape="linear"))
    try:
        for edge in (p,*left):
            plan.profile(edge,sc["world"])
            if edge["min_m"]<MARGIN:return None
    except Rejection:return None
    # Existing mandatory station, plus independent heading motion. Charge both
    # wheel positioning operations; the final acceptance uses the real simulation.
    after=combined(left)
    extra=abs(b-a)/.25+2.1
    change=base["score"]-(after["score"]+extra)
    note=dict(first=ix[0],last=ix[-1],vertex=p["segment"],departure=at==0,turn_deg=math.degrees(b-a),
         before=base,after=after,planned_gain_s=change,turn_budget_s=extra,remaining_m=p["min_m"],
         old_deg=[math.degrees(old[k]["theta1"]) for k in ix],new_deg=[math.degrees(e["theta1"]) for e in left])
    return note,left,p

def prepare(sc,variant="priced"):
    if variant not in KINDS:raise ValueError(variant)
    if not sc["input"].get("allow_stop_and_rotate",True):return sc,[]
    old=sc["legs"]
    task=plan.prepare(sc["input"])
    legs=deepcopy(old)
    points={}
    notes=[]
    for free,group in groupby(range(len(old)),lambda k:change_allowed(old[k])):
        ix=list(group)
        if not free:continue
        if (ix[0] and old[ix[0]-1]["spin"]) or (ix[-1]+1<len(old) and old[ix[-1]+1]["spin"]):continue
        delta=abs(old[ix[-1]]["theta1"]-old[ix[0]]["theta0"])
        if delta<math.radians(25.) or delta>math.pi+EPS:continue
        slots=[i for i in ix[1:] if at_corner(old[i-1],old[i])]
        if not ix[0] and variant!="point":slots.append(0)
        if not slots:continue
        base=combined([old[i] for i in ix])
        if base["turns"]<2:continue
        options=[]
        for at in slots:
            result=candidate(sc,task,ix,at,base)
            if result is not None:
                note,edges,pivot=result
                if variant=="priced" and note["planned_gain_s"]<1.:continue
                options.append((note["planned_gain_s"],at,note,edges,pivot))
        if not options:continue
        _,at,note,edges,pivot=max(options,key=lambda r:(r[0],-r[1]))
        legs[ix[0]:ix[-1]+1]=edges
        points[at]=pivot
        notes.append(note)
    if not points:return sc,[]
    built=[]
    for k,e in enumerate(legs):
        if k in points:built.append(points[k])
        built.append(e)
    try:
        with patch.object(plan,"search",lambda _:built):result=plan.compile_task(sc["input"])
    except Rejection:return sc,[]
    invariant(sc,result)
    return result,notes
