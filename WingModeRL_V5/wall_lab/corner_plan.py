"""Compare free-yaw transitions at existing obligatory corners. Preserve every user constraint."""
from copy import deepcopy
from unittest.mock import patch
import math
import numpy as np
import v5_plan as plan
from v5_task import EPS,Rejection
from anticipation import change_allowed

CRAWL=.018  # m/s, original low-speed planning reserve, not a new wheel or safety limit
MARGIN=plan.GAP+.006

def critical(leg):
    return (change_allowed(leg) and abs(leg["theta1"]-leg["theta0"])>math.radians(3)
            and min(leg["speed"])<CRAWL)

def at_corner(l,r):
    return (change_allowed(l) and change_allowed(r) and l["stop"] and
        r["segment"]==l["segment"]+1 and abs(r["start"])<EPS and
        math.dist(l["x1"],r["x0"])<EPS and abs(l["theta1"]-r["theta0"])<EPS)

def candidates(sc):
    for i,e in enumerate(sc["legs"]):
        if not critical(e):continue
        before=i>0 and at_corner(sc["legs"][i-1],e)
        after=i+1<len(sc["legs"]) and at_corner(e,sc["legs"][i+1])
        if before or after:yield i,"before" if before and (not after or e["shape"]=="early") else "after"

def invariants(a,b):
    # Existing stops, translation gates, labelled and directed motions may not disappear.
    for k in ("raw_xy","arrows","input","world","length_m","source_sha","id","fixed_heading"):
        assert a[k]==b[k],k
    for t in (0,-1):np.testing.assert_allclose(a["knots"][t],b["knots"][t],rtol=0,atol=1.e-9)
    original=a["legs"]
    rebuilt=[e for e in b["legs"] if not e.get("corner_pivot")]
    assert len(rebuilt)==len(original)
    for first,last in zip(original,rebuilt):
        for k in ("segment","start","end","x0","x1","tangent","L","hard","spin","directed","stop","tail"):
            assert first[k]==last[k],k
        if not change_allowed(first):
            for k in ("theta0","theta1","shape"):assert first[k]==last[k]
    for i,e in enumerate(b["legs"]):
        if i:assert abs(b["legs"][i-1]["theta1"]-e["theta0"])<EPS
        if not e.get("corner_pivot"):continue
        l,r=b["legs"][i-1],b["legs"][i+1]
        assert e["spin"] and not e["directed"] and not e["hard"]
        assert change_allowed(l) and change_allowed(r) and l["segment"]+1==r["segment"]
        assert e["x0"]==e["x1"]==r["x0"] and math.dist(l["x1"],e["x0"])<EPS
        assert e["min_m"]>=MARGIN and a["input"].get("allow_stop_and_rotate",True)
    assert b["min_ref_m"]+1.e-10>=min(a["min_ref_m"],MARGIN)

def revise(sc,mode="pivot"):
    if mode not in ("pivot","linear"):raise ValueError(mode)
    if mode=="pivot" and not sc["input"].get("allow_stop_and_rotate",True):return sc,[]
    slots=dict(candidates(sc))
    if not slots:return sc,[]
    parts=deepcopy(sc["legs"])
    turns={}
    changes=[]
    for i,side in slots.items():
        leg=parts[i]
        angle=leg["theta1"]-leg["theta0"]
        vertex=i if side=="before" else i+1
        if mode=="pivot" and (vertex in turns or abs(angle)>math.pi+EPS):continue
        old=min(leg["speed"])
        proposed=dict(leg,shape="linear")
        if mode=="pivot":
            # Use the outgoing vertex. The existing translation stops at exactly this location.
            nxt=parts[vertex]
            rotation=plan.edge(plan.prepare(sc["input"]),dict(j=nxt["segment"],s=0.,e=0.),
                               leg["theta0"],leg["theta1"])
            rotation["corner_pivot"]=True
            proposed["theta0" if side=="before" else "theta1"]=leg["theta1" if side=="before" else "theta0"]
        try:
            if mode=="pivot":plan.profile(rotation,sc["world"])
            plan.profile(proposed,sc["world"])
        except Rejection:continue
        if mode=="pivot" and rotation["min_m"]<MARGIN:continue
        if proposed["min_m"]<MARGIN or min(proposed["speed"])<=old:continue
        if mode=="pivot":turns[vertex]=rotation
        parts[i]=proposed
        changes.append(dict(leg=i,segment=leg["segment"],turn_deg=math.degrees(angle),
            mode=mode,vertex=parts[vertex]["segment"],min_plan_mps=old,shape=leg["shape"]))
    if not changes:return sc,[]
    new=[]
    for i,part in enumerate(parts):
        if i in turns:new.append(turns[i])
        new.append(part)
    # The original compiler rechecks exact clearance, steering, wheel and braking profiles.
    with patch.object(plan,"search",lambda _:new):
        updated=plan.compile_task(sc["input"])
    invariants(sc,updated)
    return updated,changes
