"""Local refinement after a planned stop which is already followed by a turning translation.

Do not add a turn to a straight leg, consume a new waypoint, or use a speed cap
different from the V5 profile. Optimise just the existing join inside its yaw grid cell.
"""
from copy import deepcopy
import math
from unittest.mock import patch
from flow_plan import motion,price_s,plan,Rejection,change_allowed,residual,DEG,EPS,MARGIN
from split_turn import MIN_PIVOT,MIN_GAIN
from wheel_pivot import invariant

def refine(p,e,world,follow,move_knot):
    yaw=p["theta1"]-p["theta0"]
    spare=e["theta1"]-e["theta0"]
    if not change_allowed(e) or spare*yaw<=EPS:return
    prior=price_s(p)+price_s(e)
    lean=abs(spare)/DEG
    best=None
    # Same total unwrapped rotation. Keep the moving turn in the current
    # 15-degree planning cell. Include the original knot with other curve shapes.
    for delta in (range(-7,8) if move_knot else (0,)):
        a=math.copysign((lean+delta)*DEG,yaw)
        pivot=spare+yaw-a
        if lean+delta<=0 or abs(pivot)<MIN_PIVOT or abs(pivot)>math.pi+EPS or a*pivot<0:continue
        k=e["theta1"]-a if delta else p["theta1"]
        turn=dict(p,theta1=k)
        try:plan.profile(turn,world)
        except Rejection:continue
        if turn["min_m"]<MARGIN:continue
        for shape in ("smooth","early","late"):
            line=dict(e,theta0=k,shape=shape)
            if abs(residual(line))>(1.e-9 if follow else .5*DEG):continue
            item=motion(line,world,True)
            if item is None:continue
            cost,line=item
            gain=prior-price_s(turn)-cost
            seconds=e["estimated_s"]-line["estimated_s"]+(abs(yaw)-abs(pivot))/.28
            if min(gain,seconds)<MIN_GAIN:continue
            if best and gain<=best[0]:continue
            best=(gain,turn,line,dict(score=gain,seconds=seconds,prior_turn_deg=yaw/DEG,
                pivot_deg=pivot/DEG,exit_deg=a/DEG,prior_shape=e["shape"],shape=shape,
                min_m=min(turn["min_m"],line["min_m"])))
    return best

def prepare(ref,sc,*,move_knot=False):
    legs=sc["legs"]
    chosen=list(legs)
    notes=[]
    for i,p in enumerate(legs[:-1]):
        if not p.get("wheel_pivot"):continue
        assert p["spin"] and not (p["hard"] or p["directed"])
        follow=i+2<len(legs) and legs[i+2]["spin"]
        option=refine(p,legs[i+1],sc["world"],follow,move_knot)
        if not option:continue
        _,turn,line,details=option
        assert abs(turn["theta1"]-line["theta0"])<EPS
        chosen[i:i+2]=[turn,line]
        notes.append(dict(leg=i,segment=line["segment"],**details))
    if not notes:return sc,[]
    try:
        with patch.object(plan,"search",lambda _:deepcopy(chosen)):new=plan.compile_task(sc["input"])
    except Rejection:return sc,[]
    invariant(ref,new)
    assert len(new["legs"])==len(legs)
    for k,v in enumerate(new["legs"]):
        if k and v.get("wheel_pivot"):assert abs(residual(new["legs"][k-1]))<1.e-9
        if v.get("directed") or v["hard"]:assert v==legs[k]
        if not move_knot:
            for field in ("theta0","theta1"):assert v[field]==legs[k][field]
    return new,notes
