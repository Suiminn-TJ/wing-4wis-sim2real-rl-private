"""Hold the approach orientation throughout the entry disk of an automatic pivot.

The ordered gate may be reached anywhere on the 50 mm disk. A moving yaw
reference there is ambiguous. Combine a preceding same-sign free change and
the pivot, keeping the unwrapped endpoint and the complete outgoing profile.
"""
from copy import deepcopy
import math
from unittest.mock import patch
from wing_mj.v4.route import POSITION_TOLERANCE as RADIUS
from corner_plan import plan, EPS, MARGIN, Rejection, invariants, change_allowed
from joined_turn import prepare as joint

def residual(e):
    """Nominal radians left to finish at first contact with the preceding point gate."""
    if e["spin"] or not e["L"]:return 0.
    f=max(0.,1.-RADIUS/e["L"])
    a,_=plan.curve(f,e["shape"])
    return (1.-a)*(e["theta1"]-e["theta0"])

def candidate(legs,i,world):
    if i<=0 or i+1>=len(legs):return None
    a,p,b=legs[i-1:i+2]
    if not p.get("corner_pivot") or p["directed"] or p["hard"] or not p["spin"]:return None
    if not (change_allowed(a) and change_allowed(b) and a["stop"] and not a["directed"]):return None
    if not (math.dist(a["x1"],p["x0"])<EPS and p["x0"]==p["x1"]==b["x0"]):return None
    if abs(a["theta1"]-p["theta0"])>EPS or abs(b["theta0"]-p["theta1"])>EPS:return None
    remaining=residual(a)
    if abs(remaining)<=EPS:return None
    before=[l["theta1"]-l["theta0"] for l in (a,p)]
    whole=p["theta1"]-a["theta0"]
    if abs(whole)>math.pi+EPS or abs(whole)<EPS or any(d*whole<=0 for d in before):return None
    left=dict(a,theta1=a["theta0"],shape="linear")
    rotation=dict(p,theta0=left["theta1"])
    try:
        for updated in (left,rotation):
            plan.profile(updated,world)
            if updated["min_m"]<MARGIN:return None
    except Rejection:return None
    if min(left["speed"])+EPS<min(a["speed"]):return None
    assert abs(sum(before)-whole)<EPS and abs(residual(left))<EPS
    legs[i-1:i+1]=[left,rotation]
    return dict(vertex=b["segment"],gate_m=RADIUS,residual_deg=math.degrees(remaining),
        from_deg=list(map(math.degrees,before)),turn_deg=math.degrees(whole),
        min_plan_mps=min(a["speed"]),min_clearance_m=min(left["min_m"],rotation["min_m"]))

def protect(sc):
    if not sc["input"].get("allow_stop_and_rotate",True):return sc,[]
    if not any(e.get("corner_pivot") for e in sc["legs"]):return sc,[]
    parts=deepcopy(sc["legs"])
    changed=[]
    for i in range(1,len(parts)-1):
        entry=candidate(parts,i,sc["world"])
        if entry:changed.append(entry)
    if not changed:return sc,[]
    try:
        with patch.object(plan,"search",lambda _:parts):
            after=plan.compile_task(sc["input"])
    except Rejection:return sc,[]
    assert len(after["legs"])==len(sc["legs"])
    # The user task has no automatic pivots. Reconfirm its original ordered gates.
    template=dict(sc,legs=[x for x in sc["legs"] if not x.get("corner_pivot")])
    invariants(template,after)
    for a,b in zip(sc["legs"],after["legs"]):
        assert a.get("corner_pivot")==b.get("corner_pivot") and a["segment"]==b["segment"]
        if a["spin"]:assert a["theta1"]==b["theta1"] and a["x0"]==b["x0"] and a["x1"]==b["x1"]
    return after,changed

def prepare(sc):
    parent,moves=joint(sc)
    result,edits=protect(parent)
    if edits:invariants(sc,result)
    by_vertex={x["vertex"]:x for x in edits}
    return result,[{**x,**by_vertex.get(x["vertex"],{})} for x in moves]
