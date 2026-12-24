"""Audit every unique approach, replay decisions and require the same verdict under the original task geometry."""
from collections import defaultdict,Counter
from concurrent.futures import ProcessPoolExecutor
import argparse
from common import sha,load,write,table
from v5_exam import assess
from v5_watchdog import screen
from audit_wall import verify_one,save
from surface import SurfaceFusion
from anticipation import prepared,invariants
from confirm import E,SPEC,registry,scene,read,verify,reference
from review import subgroup,pairs
from compare import read as csv_read

def validate_plan(name):
    old=scene(name)
    candidate,log=prepared(old)
    assert scene(name,"K")==candidate
    assert log==load(SPEC/"plans.json").get(name,[])
    invariants(old,candidate)
    return dict(scene=name,changed=bool(log),intervals=len(log),original_s=old["estimated_s"],
        revised_s=candidate["estimated_s"],original_mm=1.e3*old["min_ref_m"],revised_mm=1.e3*candidate["min_ref_m"],
        legs=len(old["legs"]),mandatory=sum(e["hard"] for e in old["legs"]),turns=sum(e["spin"] for e in old["legs"]))

def check(work):
    j,key=work
    meta,t=read(j,key)
    original=scene(j["scene"])
    planned=scene(j["scene"],j["method"])
    invariants(original,planned)
    x=verify_one(planned,dict(j,method="H"),meta,t,SurfaceFusion)
    base=assess(original,meta["row"],t)
    for k in ("ok","failure","gates_verified","ordered","directed_ok","turns","angles","gate_distances",
              "max_constraint_deg","safe","min_clearance_m","dense_rms_m","truth_period_ms","released"):
        assert base[k]==meta["stats"][k],(j["tag"],k,base[k],meta["stats"][k])
    reason,at,peak=screen(planned,t)
    return dict(x,method=j["method"],tag=j["tag"],watch_reason=reason,watch_at_s=at,stall_s=peak,
        source=j["tag"] if reference(j) else "fresh",alternate_adjudication=base["failure"],
        changed=j["scene"] in load(SPEC/"lock.json")["changed"])

def compare(rows):
    cohorts=defaultdict(lambda:defaultdict(list))
    for v in rows:
        cohorts[v["profile"]][v["method"]].append(v)
        if v["profile"]=="ahead" and v["changed"]:cohorts["changed"][v["method"]].append(v)
    summary=[]
    deltas=[]
    for k,g in cohorts.items():
        for m in ("J","K"):
            values=subgroup(k,m,g[m])
            summary.append(values)
            print(k,m,values["passed"],"/",values["n"],values["failures"])
        # Subset results are descriptive only. Keep all 30 routes in the confirmatory estimate.
        if k=="changed":continue
        label="fresh_ahead" if k=="ahead" else k
        deltas.extend(dict(x,group=k) for x in pairs(label,g["J"],g["K"],"J","K"))
    table(E/"groups.csv",summary)
    table(E/"paired.csv",deltas)
    write(E/"summary.json",dict(trials_sha=sha(E/"trials.csv"),episodes=len(rows),groups=summary,
             comparisons=[x for x in deltas if x["metric"]=="success_pp"]))

def main(a):
    key=verify()
    jobs=[j for j in registry().values() if not a.stage or j["stage"] in a.stage]
    names=sorted(set(j["scene"] for j in jobs))
    if a.limit:jobs=jobs[:a.limit]
    real=[j for j in jobs if not j.get("identical")]
    with ProcessPoolExecutor(a.workers) as pool:
        checks=list(pool.map(validate_plan,names))
        print("Verified plans",len(checks),sum(x["changed"] for x in checks))
        tested={r["tag"]:r for r in pool.map(check,[(x,key) for x in real])}
    rows=[]
    initial={}
    for j in jobs:
        if j.get("identical"):
            item=registry()[j["identical"]]
            assert item["method"]=="J" and j["method"]=="K"
            assert all(item[k]==j[k] for k in ("profile","seed","scene","config","stim","sensor","extrinsic"))
            assert scene(item["scene"])==scene(j["scene"],"K")
            x=dict(tested[j["identical"]],tag=j["tag"],method="K",source=j["identical"])
        else:x=tested[j["tag"]]
        assert x["initial_sha"]==initial.setdefault(x["match_key"],x["initial_sha"])
        rows.append(x)
    assert verify()==key
    print("Re-examined",len(tested),"rows including same-plan references",len(rows),Counter(x["failure"] for x in rows))
    if len(rows)==len(registry()):
        save(rows,key,E)
        table(E/"plan_invariants.csv",checks)
        compare(csv_read(E/"trials.csv"))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",nargs="+")
    p.add_argument("--workers",type=int,default=4,choices=range(1,9))
    p.add_argument("--limit",type=int)
    main(p.parse_args())
