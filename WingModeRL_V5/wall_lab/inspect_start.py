"""Independent start-placement diagnosis. Never changes the start pose of a trial."""
import argparse
from types import SimpleNamespace
import numpy as np
from common import write,table,load,sha
from scenes import fixture
from sensing import route_view,SurveyDistance
from wing_mj.v4.shield import GAP
from v5_exam import series
from v5_plan import samples
from replay_wall import registered,unpack,VIRTUAL
from placement import guide
from plan_wall import E
from wall_filter import WHY

def describe(tag):
    j=registered()[tag]
    sc,row,m,t=unpack(VIRTUAL/tag)
    bare=j["config"]["layer"]=="D3"
    dist=SurveyDistance(SimpleNamespace(route=route_view(fixture(sc,walls_only=bare))))
    true=series(t)[1][0]
    gap=dist(true)
    if "wall_log" in t:
        g=guide(sc,j["config"],t)
        initial=t["wall_log"][0,9:12]
    else:
        initial=t["decision"][0,16:19]
        g=None
    value=dist(initial)
    goal=np.asarray(sc["knots"][0])
    record=dict(tag=tag,scene=j["scene"],seed=j["seed"],method=j["method"],profile=j["profile"],
        ok=m["ok"],failure=m["failure"],released=m["released"],guard_block_s=m["guard_block_s"],
        start_truth_mm=1000*gap,start_observed_mm=1000*value,planned_center_mm=dist(goal)*1000,
        physical_clearance_mm=m["min_clearance_m"]*1000,guard_mm=1000*GAP,observable=bool(g and g["available"]),
        true_below_prediction=bool(gap<GAP),observed_below_prediction=bool(value<GAP),
        delta_x_mm=1000*(goal[0]-initial[0]),delta_y_mm=1000*(goal[1]-initial[1]),
        suggested_initial_deg=(g or {}).get("alternative_deg"),note=(g or {}).get("text") if not m["ok"] else None)
    return record

def check_static(key):
    from surface_plan import lookup
    sc=lookup(key)
    calc=SurveyDistance(SimpleNamespace(route=route_view(fixture(sc))))
    rows=[]
    for i,e in enumerate(sc["legs"]):
        poses,u,*_=samples(e,.005)
        values=np.array([calc(p) for p in poses])
        loc=int(values.argmin())
        rows.append(dict(scene=key,segment=e["segment"],leg=i,sample_count=len(poses),
            worst_s_m=e["start"]+u[loc]*e["L"],static_gap_mm=1000*values[loc],
            geometric_lower_bound_mm=e["min_m"]*1000,below_prediction=int(sum(values<GAP))))
    return rows

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--earlier",action="store_true")
    args=p.parse_args()
    variants=("H","S") if args.earlier else ("H","S","J")
    tags=[s for s,j in registered().items() if j["profile"]=="blocked" and j["method"] in variants]
    rows=list(map(describe,tags))
    assert len(rows)==10*len(variants)
    for v in variants:
        z=[r for r in rows if r["method"]==v]
        print(v,len(z),sum(q["ok"] for q in z),sum(q["released"] for q in z),
              "below at true pose",sum(q["true_below_prediction"] for q in z),
              "any agreement",sum(q["true_below_prediction"]==q["observed_below_prediction"] for q in z))
    table(E/"start.csv",rows)
    plan=[e for key in sorted(set(r["scene"] for r in rows)) for e in check_static(key)]
    table(E/"start_static.csv",plan)
    print([(r["scene"],r["planned_center_mm"],r["suggested_initial_deg"]) for r in rows if r["method"]=="H" and r["seed"] in (991401,986103)])
