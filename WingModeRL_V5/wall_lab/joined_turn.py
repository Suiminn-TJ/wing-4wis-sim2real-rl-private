"""Consolidate two same-direction rotations at an already reachable vertex, only in free yaw."""
from copy import deepcopy
from unittest.mock import patch
import math
from corner_plan import EPS, MARGIN, Rejection, critical, plan, revise, invariants, change_allowed

def merge_at(legs,i,world):
    """Return a change only after checking the two translations and the entire in-place sweep."""
    if not legs[i].get("corner_pivot") or i<=0 or i>=len(legs)-1:return None
    a,p,b=legs[i-1:i+2]
    if not (change_allowed(a) and change_allowed(b) and (critical(a) or critical(b))):return None
    if p["directed"] or p["hard"] or not p["spin"] or not a["stop"]:return None
    if not (math.dist(a["x1"],p["x0"])<EPS and p["x0"]==p["x1"]==b["x0"]):return None
    before=[l["theta1"]-l["theta0"] for l in (a,p,b)]
    angle=b["theta1"]-a["theta0"]
    if abs(angle)>math.pi+EPS or abs(angle)<EPS or any(d*angle<-EPS for d in before):return None
    # Preserve unwrapped winding and endpoints. User-specified rotations never enter this operation.
    assert abs(sum(before)-angle)<EPS
    trial=deepcopy([a,p,b])
    l,rotation,r=trial
    l.update(theta1=l["theta0"],shape="linear")
    rotation.update(theta0=l["theta0"],theta1=r["theta1"])
    r.update(theta0=r["theta1"],shape="linear")
    for updated in trial:
        try:plan.profile(updated,world)
        except Rejection:return None
        if updated["min_m"]<MARGIN:return None
    old=min(a["speed"]+b["speed"])
    if min(l["speed"]+r["speed"])<=old:return None
    legs[i-1:i+2]=trial
    return dict(vertex=b["segment"],from_deg=list(map(math.degrees,before)),turn_deg=math.degrees(angle),min_plan_mps=old)

def consolidate(original,pivot):
    """The input is the pre-pivot plan and its registered C version. Identity is an exact fallback."""
    if not original["input"].get("allow_stop_and_rotate",True):return original,[]
    invariants(original,pivot)
    if not any(e.get("corner_pivot") for e in pivot["legs"]):return pivot,[]
    legs=deepcopy(pivot["legs"])
    edits=[]
    for i in range(1,len(legs)-1):
        change=merge_at(legs,i,original["world"])
        if change:edits.append(change)
    if not edits:return pivot,[]
    try:
        with patch.object(plan,"search",lambda _:legs):result=plan.compile_task(original["input"])
    except Rejection:return pivot,[]
    invariants(original,result)
    assert len(pivot["legs"])==len(result["legs"])
    assert [e["segment"] for e in pivot["legs"] if e["spin"]]==[e["segment"] for e in result["legs"] if e["spin"]]
    return result,edits

def prepare(sc):
    pivot,first=revise(sc)
    merged,more=consolidate(sc,pivot)
    changes={z["vertex"]:z for z in more}
    return merged,[{**entry,**changes.get(entry["vertex"],{})} for entry in first]
