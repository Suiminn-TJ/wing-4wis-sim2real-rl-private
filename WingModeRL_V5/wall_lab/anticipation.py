"""Plan only the unannotated yaw at the original vertices, pricing the realized wheel and speed profile."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from dataclasses import dataclass
from itertools import groupby
from unittest.mock import patch
import math,argparse,time
import numpy as np
from common import load,sha,table,write
from v5_task import Rejection,EPS
import v5_plan as planner
from v5_exam import assess
from surface_plan import lookup
from profile_wall import surface_sim
from plan_wall import W,E,SPEC,TYPICAL

# Price slow travel below 0.05 m/s. This affects the objective, never the safety shield.
SLOW=.05

def objective(e):
    speed=np.minimum(np.asarray(e["speed"]),e["comfort_mps"])
    crawl=e["L"]*np.mean(np.maximum(0.,1./speed-1./SLOW))
    angle=abs(e["theta1"]-e["theta0"])
    return float(e["estimated_s"]+crawl+.14*e["wheel_turn_rad"]+.22*e["wheel_flips"]/4+.46*angle)

def options(value):
    out=[]
    for a in value:
        if all(abs(a-old)>EPS for old in out):out.append(a)
    return out

def change_allowed(e):
    return not e["spin"] and not e["hard"]

def plan_range(old,building):
    # Both external boundary headings, all x/y coordinates, spin directions, and all hard intervals are immutable.
    start=old[0]["theta0"]
    end=old[-1]["theta1"]
    total=sum(e["L"] for e in old)
    base=sum(map(objective,old))
    min_gap=min(planner.GAP+.006,min(e["min_m"] for e in old))
    states={start:(0.,[])}
    along=0.
    for k,e in enumerate(old):
        nxt={}
        along+=e["L"]
        targets=[end] if k==len(old)-1 else options([e["theta1"],start,end,start+(end-start)*along/total])
        for a,(previous,chosen) in states.items():
            for b in targets:
                if abs(b-a)>math.pi+EPS:continue
                # A zero yaw change has no free angular shape parameter.
                shapes=("linear",) if abs(b-a)<EPS else ("smooth","early","late")
                for shape in shapes:
                    z=dict(e,theta0=a,theta1=b,shape=shape)
                    try:planner.profile(z,building)
                    except Rejection:continue
                    if z["min_m"]+1.e-12<min_gap:continue
                    cost=previous+objective(z)
                    if b not in nxt or cost<nxt[b][0]-1.e-9:nxt[b]=cost,chosen+[z]
        states=nxt
        if not states:return old
    cost,best=states[end]
    return best if cost<base-1.e-6 else old

def invariants(a,b):
    for k in ("raw_xy","arrows","world","source_sha","input","length_m","fixed_heading","id"):
        assert a[k]==b[k],k
    assert len(a["legs"])==len(b["legs"]) and a["knots"][0]==b["knots"][0]
    assert np.allclose(a["knots"][-1],b["knots"][-1],rtol=0,atol=1.e-10)
    for e,z in zip(a["legs"],b["legs"]):
        for k in ("segment","start","end","L","x0","x1","tangent","spin","directed","hard","stop","tail"):
            assert e[k]==z[k],(k,e,z)
        if not change_allowed(e):
            for k in ("theta0","theta1","shape"):assert e[k]==z[k],(k,e,z)
        assert z["min_m"]>=planner.FLOOR
    assert b["min_ref_m"]+1.e-12>=min(a["min_ref_m"],planner.GAP+.006)

def prepared(sc):
    if sc.get("prior")=="walls_only":raise ValueError("Replan on the walls-only input before restoring the D3 world")
    edges=deepcopy(sc["legs"])
    log=[]
    for free,group in groupby(range(len(edges)),lambda k:change_allowed(edges[k])):
        ix=list(group)
        if not free:continue
        old=edges[ix[0]:ix[-1]+1]
        # Rescore critical free intervals only. Hard headings are copied exactly, even if expensive.
        if not any(abs(e["theta1"]-e["theta0"])>EPS and min(e["speed"])<SLOW for e in old):continue
        new=plan_range(old,sc["world"])
        if new is old:continue
        edges[ix[0]:ix[-1]+1]=new
        def data(z):
            return dict(psi_deg=np.degrees([z[0]["theta0"]]+[e["theta1"] for e in z]).tolist(),
                 shapes=[e["shape"] for e in z],slowest_m_s=min(min(e["speed"]) for e in z),
                 estimated_s=sum(e["estimated_s"] for e in z),score=sum(map(objective,z)))
        log.append(dict(first=ix[0],last=ix[-1],before=data(old),after=data(new)))
    if not log:return sc,[]
    # Reuse the exact sweep, steering, acceleration, braking and tail propagation from the original compiler.
    with patch.object(planner,"search",lambda _task:edges):
        result=planner.compile_task(sc["input"])
    invariants(sc,result)
    return result,log

def trial(j):
    raw=lookup(j["scene"])
    start=time.perf_counter()
    revised,log=prepared(raw)
    seconds=time.perf_counter()-start
    results=[]
    for name,sc in (("J",raw),("K",revised)):
        row,m,t=surface_sim(sc,dict(j,method="J"))
        # Independent replay with the pre-change examiner. Only the intermediate FREE heading can change.
        original=assess(raw,row,t)
        for k in ("failure","gates_verified","angles","turns","ok","truth_period_ms"):
            assert original[k]==m[k],k
        record=dict(method=name,scene=j["scene"],seed=j["seed"],procedures=len(log),plan_ms=seconds*1.e3,
            ref_s=sc["estimated_s"],pred_gap_mm=sc["min_ref_m"]*1.e3,leg_count=len(sc["legs"]),
            **{k:m[k] for k in ("failure","elapsed_s","released","ok","min_clearance_m","dense_rms_m",
                               "max_constraint_deg","steering_total_deg","jerk_rms_m_s3","no_motion_s","slip_mean_m_s")})
        print(name,j["scene"],j["seed"],m["failure"],m["elapsed_s"],round(m["max_constraint_deg"],3))
        results.append(record)
        if not log:break
    return results,log

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scenes",nargs="+",default=["P10_978119","P9"])
    p.add_argument("--seeds",type=int,nargs="+",default=[972649])
    p.add_argument("--workers",type=int,default=2)
    p.add_argument("--name",default="approach")
    a=p.parse_args()
    assert a.name.isalnum()
    jobs=[dict(scene=name,seed=seed,config=dict(layer="D2p"),sensor=TYPICAL,extrinsic={},
               stim=dict(kind="constant",deg=-3 if seed%2 else 3)) for name in a.scenes for seed in a.seeds]
    with ProcessPoolExecutor(a.workers) as pool:
        rows=[]
        plans={}
        for j,(x,l) in zip(jobs,pool.map(trial,jobs)):
            rows+=x
            plans[j["scene"]]=l
    write(E/("dev_"+a.name+".json"),plans)
    table(E/("dev_"+a.name+".csv"),rows)
