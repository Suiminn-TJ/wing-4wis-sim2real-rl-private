"""Rebuild the anticipatory plans, replay the sensor history and score against pre-change tasks."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse
from common import load,write,sha,table
from anticipation import prepared,invariants
from v5_exam import assess
from v5_watchdog import screen
import auto_study as a
from review import subgroup,pairs
from audit_wall import save
from sweep_audit import check_one

def plan(name):
    sc=a.s.scene(name)
    proposal,notes=prepared(sc)
    assert notes==load(a.SPEC/"plans.json").get(name,[])
    assert proposal==a.scene(name)
    invariants(sc,proposal)
    return dict(scene=name,changed=int(bool(notes)),legs=len(sc["legs"]),t_before=sc["estimated_s"],t_after=proposal["estimated_s"],
                min_clearance_before=sc["min_ref_m"],min_clearance_after=proposal["min_ref_m"])

def examiner(sc,m,t):
    stats=assess(sc,m["row"],t)
    for k in ("ok","failure","gates_verified","ordered","directed_ok","turns","angles","gate_distances",
              "max_constraint_deg","safe","min_clearance_m","dense_rms_m","truth_period_ms","released"):
        assert stats[k]==m["stats"][k],(k,stats[k],m["stats"][k])
    return stats["failure"]

def case(work):
    j,key=work
    m,t=a.read(j,key)
    sc=a.scene(j["scene"])
    old=a.s.scene(j["scene"])
    invariants(old,sc)
    x=check_one(sc,dict(j,method="R"),t,m)
    original=examiner(old,m,t)
    module,source=a.parent(j)
    before=module.read(source,sha(module.SPEC/"lock.json"),False)[0]
    assert all(j[k]==source[k] for k in ("scene","seed","config","stim","profile","sensor","extrinsic","direction"))
    assert m["initial_sha"]==before["initial_sha"] and a.METHODS[j["method"]]==source["method"]
    if j.get("identical"):assert before==m and old==sc
    reason,cut,peak=screen(sc,t)
    return dict(x,tag=j["tag"],method=j["method"],source=j.get("identical","fresh"),parent=source["tag"],
                range_m=a.DISTANCE[j["method"]],changed=int("identical" not in j),original_verdict=original,
                parent_verdict=before["stats"]["failure"],watch=reason,watch_at_s=cut,stall_s=peak)

def analyze():
    from insights import checked
    groups={}
    for suite in (a.s,a.r,a):
        for row in checked(suite.E,suite.verify()):
            if row["profile"]!="sweep_unknown" or row["method"] in ("U","R24"):continue
            groups.setdefault(row["method"],[]).append(row)
    summaries=[]
    contrasts=[]
    for name,rr in groups.items():
        assert len(rr)==150
        sub=subgroup("sweep_unknown",name,rr)
        print(name,sub["passed"],len(rr),sub["failures"])
        summaries.append(sub)
    for x,y in (("R","K17"),("R34","K34"),("K17","K34"),("R","K34")):
        contrasts+=pairs("fresh_sweep_unknown",groups[x],groups[y],x,y)
    table(a.E/"groups.csv",summaries)
    table(a.E/"paired.csv",contrasts)
    write(a.E/"summary.json",dict(trials=sha(a.E/"trials.csv"),groups=summaries,
          comparisons=[r for r in contrasts if r["metric"]=="success_pp"]))

def main(args):
    key=a.verify()
    if args.review:return analyze()
    jobs=load(a.SPEC/"jobs.json")
    if args.scene:jobs=[j for j in jobs if j["scene"]==args.scene]
    assert len(jobs)>0
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        notes=list(pool.map(plan,sorted(set(j["scene"] for j in jobs))))
        for row in pool.map(case,((j,key) for j in jobs)):
            rows.append(row)
            if len(rows)%50==0:print(len(rows),len(jobs))
    print(Counter((v["method"],v["failure"],v["watch"]) for v in rows))
    assert a.verify()==key
    if args.scene:return
    table(a.E/"plans.csv",notes)
    save(rows,key,a.E)
    analyze()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--review",action="store_true")
    p.add_argument("--scene")
    p.add_argument("--workers",type=int,default=3,choices=range(1,8))
    main(p.parse_args())
