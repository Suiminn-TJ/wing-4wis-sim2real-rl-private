"""Verify the horizon is the only changed component, then compare against the original sweep."""
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
import audit_wall
from common import write,load,table,sha
from sweep_audit import check_one
from reach_study import s,SPEC,read,E,verify,DISTANCE,DEV
from sightline import check
from plan_wall import EXTRINSIC
from review import subgroup,pairs
from compare import read as read_csv

def test(job):
    j,key=job
    meta,t=read(j,key)
    sc=s.scene(j["scene"])
    r=check_one(sc,dict(j,method="R"),t,meta)
    # Construct the expected original job by removing only the added sensor horizon.
    old=dict(j)
    del old["paired"]
    sensor=dict(j["sensor"])
    assert sensor.pop("range_m")==DISTANCE[j["method"]]
    old.update(tag=j["paired"],method="R",sensor=sensor)
    original=s.path(old)
    if not original.with_suffix(".json").exists():raise FileNotFoundError(original)
    base,a=s.read(old,sha(s.SPEC/"lock.json"))
    assert base["initial_sha"]==meta["initial_sha"]
    # At the first scan both variants are stationary and see identical near-range rays,
    # through the same noise and missing-return mask. Later trajectories may diverge.
    near=a["ray_units"][0]
    more=t["ray_units"][0]
    assert np.array_equal(near[near>0],more[near>0])
    delta=int(np.count_nonzero((near==0)&(more!=0)))
    return dict(r,method=j["method"],parent=old["tag"],range_m=DISTANCE[j["method"]],
        shared_initial_returns=int(np.count_nonzero(near)),additional_initial_returns=delta,
        changed_horizon_only=True,parent_verdict=base["stats"]["failure"])

def forecast(name):
    sc=s.scene(name)
    out={}
    for d in (1.7,2.4,3.4):
        info=check(sc,EXTRINSIC,d)
        assert info["complete"]
        out[str(d)]=info
    return out

def analyze():
    from insights import checked
    p=checked(s.E,s.verify())
    trials=checked(E,verify())
    earlier={r["tag"]:r for r in p}
    additions=defaultdict(list)
    outcomes=defaultdict(list)
    for r in trials:
        key=r["profile"],r["method"]
        additions[key].append(r)
        b=earlier[r["parent"]]
        assert b["scene"]==r["scene"] and b["initial_sha"]==r["initial_sha"] and b["failure"]==r["parent_verdict"]
        outcomes[(r["scene"],r["method"])].append(r)
    for r in p:
        if r["profile"] in ("rolling","sweep_unknown") and r["method"]=="R":
            outcomes[(r["scene"],r["method"])].append(r)
    overview=[]
    differences=[]
    for (profile,m),rows in additions.items():
        control=[earlier[r["parent"]] for r in rows]
        for method,arm in (("R",control),(m,rows)):
            v=subgroup(profile,method,arm)
            overview.append(dict(v,candidate=m))
            print(profile,m,method,v["passed"],"/",len(arm),v["failures"])
        if m=="R24":continue
        label="fresh_"+profile if profile=="sweep_unknown" else profile
        differences.extend(dict(d,group=profile) for d in pairs(label,control,rows,"R",m))
    table(E/"groups.csv",overview)
    table(E/"paired.csv",differences)
    fc=load(E/"forecast.json")
    report=[]
    for (name,method),rr in sorted(outcomes.items()):
        key=str(DISTANCE.get(method,1.7))
        result=fc[name][key]
        warnings=result["alerts"]
        report.append(dict(scene=name,method=method,range_m=float(key),profile=rr[0]["profile"],development=name in DEV,
            samples=result["samples"],static_warning=int(bool(warnings)),alerts=len(warnings),
            first_segment=warnings[0]["segment"]+1 if warnings else None,first_m=warnings[0]["from_m"] if warnings else None,
            last_m=warnings[0]["to_m"] if warnings else None,first_probe_m=warnings[0]["first_supported_m"] if warnings else None,
            n=len(rr),wall_lost=sum(x["failure"]=="wall_lost" for x in rr),
            any_loss=int(any(x["failure"]=="wall_lost" for x in rr)),passed=sum(x["ok"] for x in rr),
            failures=str(dict(Counter(x["failure"] for x in rr if not x["ok"])))))
    table(E/"forecast_vs_actual.csv",report)
    for arm in ("R","R34"):
        rr=[r for r in report if r["method"]==arm and r["profile"]=="sweep_unknown"]
        print(arm,"warning, any loss",Counter((q["static_warning"],q["any_loss"]) for q in rr))
    write(E/"summary.json",dict(groups=overview,sha=sha(E/"trials.csv"),forecast=sha(E/"forecast.json"),
              control_sha=sha(s.E/"trials.csv"),contrasts=[x for x in differences if x["metric"]=="success_pp"]))

def main(a):
    key=verify()
    jobs=load(SPEC/"jobs.json")
    if a.review:return analyze()
    if a.forecast:
        names=sorted({j["scene"] for j in jobs})
        with ProcessPoolExecutor(a.workers) as pool:result=dict(zip(names,pool.map(forecast,names)))
        write(E/"forecast.json",result)
        print(len(result),Counter(k for e in result.values() for k,v in e.items() if v["alerts"]))
        return
    if a.limit:jobs=jobs[:a.limit]
    rr=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for q in pool.map(test,((j,key) for j in jobs)):
            rr.append(q)
            if len(rr)%50==0:print(len(rr),"/",len(jobs))
    assert verify()==key
    print(Counter((z["method"],z["failure"]) for z in rr))
    if not a.limit:
        audit_wall.save(rr,key,E)
        if (s.E/"verification.json").exists():analyze()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=3,choices=range(1,9))
    p.add_argument("--limit",type=int)
    p.add_argument("--forecast",action="store_true")
    p.add_argument("--review",action="store_true")
    main(p.parse_args())
