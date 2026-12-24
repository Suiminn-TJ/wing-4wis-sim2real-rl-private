"""Development counterfactual. Preserve the failed attempt to move a turning join."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from contextlib import nullcontext
import argparse,fcntl
import numpy as np
from turn_pilot import compute,OUT,unit,DEV,s
from common import objhash,load,write,sha,table
from station_check import restore,write_branch
import stop_motion,departure,landing
from servo_audit import trace
from v5_control import ACC

BASE=DEV/"departure"
def candidate(parent,kind):
    if kind=="fixed":return parent["J"],[]
    return departure.prepare(parent["A"],parent["J"],move_knot=kind=="free")

def trial(args):
    ix,kind,law,key=args
    q,plans=compute(ix)
    sc,edits=candidate(plans,kind)
    name="_".join([str(ix),kind,law])
    dest=BASE/"records"/name
    mark=dict(design=key,tag=name,case=objhash(q),plan=objhash(sc))
    u=unit("J",sc)
    brake={"natural":None,"cap":"cap"}.get(law,"landing")
    previous=dest.with_suffix(".json").exists()
    parent=kind=="fixed" and law=="landing"
    ctx=patch.object(landing,"A",ACC) if law=="rate" else nullcontext()
    with ctx:
        if parent:
            loc=OUT/"failures"/(q["scene"]+"_"+str(q["seed"])+"_J_landing__auto")
            assert not any(e["spin"] and not s.automatic(e) for e in sc["legs"])
            h,t=restore(loc,{})
        elif previous:
            h,t=restore(dest,{})
            assert h["expect"]==mark
        else:h,t=stop_motion.run(q,sc,u,brake,"all")
        z,_,events=stop_motion.examine(q,sc,u,h,t,brake,"all")
    if not parent and not previous:write_branch(dest,{},mark,h["row"],h["stats"],t)
    x,active,go,wait,err,bad,jump,limit=trace(t)
    assert not bad.any()
    segment=t["tracking"][1:,0]==1
    used=active&~wait&segment
    f=np.flatnonzero(used)
    event=[]
    for i in f:
        event.append(dict(method=name,t_s=x[i],goal_rr=np.degrees(go[i,3]),issued_rr=np.degrees(t["wheels"][i+1,3,3]),
             sensed_rr=np.degrees(t["wheels"][i+1,0,3]),jump=int(jump[i].sum()),margin=int(limit[i])))
    x0=float(x[np.flatnonzero(segment)[0]])
    x1=float(x[np.flatnonzero(segment)[-1]])
    stats=dict(name=name,ix=ix,plan=kind,law=law,forecast_s=sum(a["seconds"] for a in edits),
        first_s=x1-x0+.02,swing_s=float(used.sum()*.02),branch=int(jump[used].sum()),limit_s=float(limit[used].sum()*.02),
        initial=z["initial_sha"],first=z["first_scan"],**{k:z[k] for k in ("physical_sha","plan_sha","ok","failure",
              "no_motion_s","active_s","elapsed_s","dense_rms_m","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg",
              "max_constraint_deg","min_clearance_m","sdk_changes","safe","released")})
    return stats,event,edits,events

def run(args):
    key=dict(lock=s.verify(),code={f:sha(s.W/f) for f in (
        "depart_check.py","departure.py","landing.py","turn_center.py","stop_motion.py","turn_pilot.py")})
    options=[("fixed","landing"),("free","landing"),("shape","landing"),
        ("fixed","natural"),("shape","natural"),("shape","cap"),("shape","rate")]
    cases=[(10,k,v,objhash(key)) for k,v in options]
    if (BASE/"design.json").is_file():assert load(BASE/"design.json")==key
    else:write(BASE/"design.json",key)
    rows=[]
    samples=[]
    edits={}
    events=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for stats,event,info,ev in pool.map(trial,cases):
            rows.append(stats)
            samples.extend(event)
            edits[stats["name"]]=info
            events.extend([dict(x,tag=stats["name"]) for x in ev])
            print(stats["name"],stats["failure"],[round(stats[k],4) for k in
                  ("forecast_s","first_s","swing_s","branch","limit_s","active_s","no_motion_s")],flush=True)
    for k in ("initial","first"):assert len(set(v[k] for v in rows))==1
    table(BASE/"comparison.csv",rows)
    table(BASE/"turn.csv",samples)
    table(BASE/"stops.csv",events)
    write(BASE/"edits.json",edits)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,8),default=2)
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
