"""Compare pre-stop speed laws only on the old nine development drawings and a diagnosed hard example."""
from concurrent.futures import ProcessPoolExecutor
from statistics import mean
import argparse,fcntl
from contextlib import nullcontext
import numpy as np
from common import load,write,table,sha,objhash
from station_check import restore,write_branch
from v5_watchdog import BUDGET
from error_components import profile,unit,sample,E as PARTS,DEV,s,run
from wheel_pilot import case
import landing

E=DEV/"landing"
METRICS=("no_motion_s","elapsed_s","jerk_rms_m_s3","dense_rms_m","dense_peak_m","steering_total_deg","slip_mean_m_s",
         "waypoint_max_m","pivot_drift_m","max_constraint_deg","min_clearance_m")

def run_case(q,sc,m,mode):
    ctx=landing.apply(mode) if mode!="prior" else nullcontext(None)
    z=unit(m,sc)
    with ctx as changes:h,t=run.simulate(q,m,sc,z["servo"])
    if mode!="prior":t["landings"]=np.asarray(changes,dtype=float).reshape((-1,13))
    return h,t

def measure(q,sc,m,mode,h,t):
    stats,axes,events=run.examine(q,m,sc,unit(m,sc),h,t,True)
    if mode!="prior":stats.update(landing.verify(sc,t,mode))
    return stats,axes,events

def pair(arg):
    ix,m,proof,smoke,available=arg
    challenge=ix>=9
    if challenge:
        q,=[z for z in s.jobs() if z["scene"]==s.HARD and z["seed"]==1219701+ix-9]
        plans,_=s.compute(q)
    else:q,plans=sample(ix)
    sc=plans[m]
    rows=[]
    for mode in ("prior",*landing.ALLOWED):
        tag="_".join([q["scene"],str(q["seed"]),m,mode])
        dest=E/"results"/(tag+".json")
        loc=E/"failed"/tag
        mark=dict(tag=tag,hashes=proof,plan=objhash(sc),case=objhash(q))
        if mode=="prior" and not challenge and available:
            src=load(PARTS/"results"/(q["scene"]+"__"+m+".json"))
            data=src["data"]
            assert src["sha"]==objhash(data) and src["stamp"]["plan"]==unit(m,sc)
            z=data["scores"]
        elif dest.exists():
            src=load(dest)
            z=src["data"]["scores"]
            assert src["stamp"]==mark and src["sha"]==objhash(src["data"])
            if not z["ok"]:
                h,t=restore(loc,{})
                replay=measure(q,sc,m,mode,h,t)[0]
                assert replay["physical_sha"]==z["physical_sha"] and replay["failure"]==z["failure"]
        else:
            h,t=run_case(q,sc,m,mode)
            z,_,_=measure(q,sc,m,mode,h,t)
            phases,spins=profile(sc,tag,z,t)
            data=dict(scores=z,parts=phases,turns=spins)
            if not smoke:
                if not z["ok"]:write_branch(loc,{},mark,h["row"],h["stats"],t)
                write(dest,dict(data=data,stamp=mark,sha=objhash(data)))
        row=dict(ix=ix,arm=m,mode=mode,tag=tag,ok=z["ok"],failure=z["failure"],
              initial=z["initial_sha"],scan=z["first_scan"],physical=z["physical_sha"],reserve_s=BUDGET-z["active_s"],
              adjusted=z.get("adjusted",0),continued=z.get("continued",0),
              **{k:z[k] for k in ("safe","collision","stale_nonzero","released","rapid_return_pairs",*METRICS)})
        if rows:assert row["initial"]==rows[0]["initial"] and row["scan"]==rows[0]["scan"]
        rows.append(row)
    return rows

def run_all(a):
    info=dict(flow=s.verify(),engine=sha(s.W/"landing.py"),analysis=sha(__file__),parts=sha(s.W/"error_components.py"))
    selected=[(i,m) for i in range(9) for m in ("A","J")]+[(9,"J"),(10,"J")]
    if a.smoke:selected=[(0,"J"),(0,"A")]
    if a.example:selected=[(10,"J")]
    if not a.smoke and not a.example:
        design=E/"design.json"
        if not design.exists():write(design,info)
        assert load(design)==info
    jobs=[(i,m,info,a.smoke,not a.smoke or (PARTS/"results"/(case(i)[0]["id"]+"__"+m+".json")).is_file()) for i,m in selected]
    rows=[]
    with ProcessPoolExecutor(a.workers) as p:
        for z in p.map(pair,jobs):
            rows.extend(z)
            print(z[0]["ix"],z[0]["arm"],[(x["failure"],round(x["elapsed_s"],3),round((x["dense_rms_m"] or 0)*1000,3),x["continued"]) for x in z],flush=True)
    if a.smoke or a.example:return
    groups=[]
    for arm in ("A","J"):
        indices={x["ix"] for x in rows if x["arm"]==arm and x["ix"]<9}
        common=indices-{x["ix"] for x in rows if x["arm"]==arm and not x["ok"]}
        for opt in ("prior",*landing.ALLOWED):
            z=[x for x in rows if x["ix"] in indices and x["arm"]==arm and x["mode"]==opt]
            assert len(z)==9
            a=[x for x in z if x["ix"] in common]
            groups.append(dict(arm=arm,mode=opt,n=len(z),passed=sum(x["ok"] for x in z),both=len(a),
                **{k:mean(x[k] for x in a if x[k]!=None) if any(x[k]!=None for x in a) else None for k in METRICS}))
            print(arm,opt,groups[-1]["passed"],[round(groups[-1][k],5) if groups[-1][k] is not None else None for k in METRICS])
    table(E/"trials.csv",rows)
    table(E/"groups.csv",groups)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=3,choices=range(1,9))
    g=p.add_mutually_exclusive_group()
    g.add_argument("--smoke",action="store_true")
    g.add_argument("--example",action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run_all(p.parse_args())
