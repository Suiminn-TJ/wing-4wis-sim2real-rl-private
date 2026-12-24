"""Precise-pose isolation: test the drawing planner and unchanged omnidirectional executor without wall data."""
import argparse,fcntl,time,json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from common import sha,objhash,load,write,table,plain
from v5_task import Y,Rejection
from v5_prepare import PROTOCOL,verify as base_verify
from v5_batch import jobs as benchmark,query
from v5_plan import compile_task
from v5_exam import assess
from v5_run import episode
from corner_plan import invariants
from drawing_mode import compile_drawing,simulate
from station_check import restore,write_branch
from study import physical,array_sha
import joined_study as js
from joined_study import W

BASE=W/"drawing_check"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
ORIG="V5-OMNI"
PLUS="V5-OMNI+"
CONFIG={"layer":"D2"}
EXTRA="short_gap"

def jobs():
    j=[s for s in benchmark() if s["stage"] in ("nominal","regression") and s["method"]==ORIG and s["profile"]=="D2"]
    j.extend(dict(stage=EXTRA,scene=a["scene"],seed=a["seed"],profile="D2",method=ORIG,source="joined_check/spec/tasks",
             tag=f'{a["scene"]}__D2__{a["seed"]}__{ORIG}')
             for a in js.registered() if a["profile"]==js.FRESH and a["method"]=="X17P")
    assert len(j)==len({s["tag"] for s in j})==830
    return j

def identity():
    return dict(prior=js.verify(),protocol=base_verify(),files={k:sha(W/k) for k in ("drawing_mode.py","drawing_check.py")})

@lru_cache(maxsize=16)
def prepared(name):
    src=PROTOCOL/"tasks"/(name+".json")
    old=src.is_file()
    raw=load(src if old else js.SPEC/"tasks"/(name+".json"))
    a=compile_task(raw)
    b,advance,changes=compile_drawing(raw)
    if old:assert a==load(PROTOCOL/"scenes"/(name+".json"))
    invariants(a,b)
    return a,b,dict(scene=name,before=objhash(a),after=objhash(b),changed=int(objhash(a)!=objhash(b)),
                    ahead=advance,corners=changes)

def refusals():
    out=[]
    for path in sorted((PROTOCOL/"reject").glob("P11*.json")):
        old=load(path)
        try:compile_drawing(load(PROTOCOL/"tasks"/path.name))
        except Rejection as e:
            assert e.record["code"]==old["code"]
            out.append(dict(scene=path.stem,**e.record))
        else:raise AssertionError(path)
    assert out
    return out

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    record=identity()
    cases=jobs()
    assert load(PROTOCOL/"profiles.json")["D2"]==CONFIG
    plans={a:prepared(a)[2] for a in sorted({z["scene"] for z in cases})}
    write(SPEC/"plans.json",plans)
    table(SPEC/"refusals.csv",refusals())
    table(SPEC/"pairs.csv",cases)
    write(SPEC/"lock.json",dict(identity=record,total=len(cases),stages=dict(Counter(j["stage"] for j in cases)),
        question="D2 only. The same original clicks and device angles, no external scans or simulated registration error. Compare the original full V5-OMNI against V5-OMNI+ with an anticipatory free heading plan, conservative stops at existing turns and both progress monitors. Keep 1ms examiner, all actions, deadline, masks, wheel allocation and all drawing constraints. No training.",
        baselines="530 previously archived D2 runs on P and T families. 300 new D2 baselines for the separately registered short-gap drawings. Run all 830 plus cases physically. Differential storage may share exact prefixes only; retain all changed bytes. Bootstrap 10000 with frozen v5_stats.paired. Separate three denominators; do not pool copies across D2 and sensor studies.",
        files={n:sha(SPEC/n) for n in ("plans.json","pairs.csv","refusals.csv")}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["identity"]==identity()
    for n,d in lock["files"].items():assert sha(SPEC/n)==d
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")

def verify_score(sc,row,t):
    m=assess(sc,row,t)
    assert m["truth_period_ms"]==1 and not m["controller_masked"]
    if m["ok"]:
        assert m["released"] and not m["stale_nonzero"] and not m["collision"]
        assert m["max_constraint_deg"]<=3.000001 and m["min_clearance_m"]>=.05
        assert len(m["turns"])==sum(e["spin"] for e in sc["legs"])
        assert all(e["ok"] and max(e["drift_m"],e["radius_m"])<=.05 for e in m["turns"])
    # Hash on the same numeric representation as common.write, including NumPy booleans.
    return json.loads(json.dumps(m,default=plain,allow_nan=False))

def previous(j,scene,key,check):
    if j["stage"]!=EXTRA:
        dest=Y/"results"/j["stage"]/j["tag"]
        a=query(dest,sha(PROTOCOL/"matrix.lock.json"))
        assert a and all(a[k]==v for k,v in j.items())
        with np.load(dest.with_suffix(".npz"),allow_pickle=False) as z:t=dict(z)
        return a["metrics"],t,a["trace_sha"]
    dest=OUT/EXTRA/j["tag"]
    expect=dict(lock=key,job=j,plan=objhash(scene))
    if not dest.with_suffix(".json").exists():
        if check:raise FileNotFoundError(dest)
        r,t=episode(scene,CONFIG,j["seed"],ORIG)
        m=verify_score(scene,r,t)
        write_branch(dest,{},expect,r,m,t)
    h,t=restore(dest,{})
    assert h["expect"]==expect
    verified=verify_score(scene,h["row"],t)
    assert objhash(verified)==objhash(h["stats"])
    return verified,t,h["evidence"]

def one(arg):
    j,key,check=arg
    sc,new,edit=prepared(j["scene"])
    assert objhash(edit)==objhash(plans()[j["scene"]])
    old,t,source=previous(j,sc,key,check)
    dest=OUT/j["stage"]/(j["tag"]+"+")
    expect=dict(lock=key,job=j,parent=source,plan=objhash(new))
    if not dest.with_suffix(".json").exists():
        if check:raise FileNotFoundError(dest)
        row,u=simulate(new,CONFIG,j["seed"])
        assert array_sha(t["initial"])==array_sha(u["initial"])
        m=verify_score(new,row,u)
        write_branch(dest,t,expect,row,m,u)
    h,u=restore(dest,t)
    assert h["expect"]==expect and h["initial_sha"]==array_sha(t["initial"])
    m=verify_score(new,h["row"],u)
    assert objhash(m)==objhash(h["stats"])
    same=physical(t)==physical(u)
    def record(method,x,digest,pose):
        return dict({k:v for k,v in x.items() if not isinstance(v,(list,dict,tuple))},**dict(j,method=method,
            fit=0,tag=j["tag"]+("+" if method==PLUS else ""),file_sha=digest,physical_sha=pose,
            planned=int(edit["changed"] and method==PLUS),extra_turns=len(edit["corners"]) if method==PLUS else 0))
    return record(ORIG,old,source,physical(t)),record(PLUS,m,h["evidence"],h["state_sha"]),dict(tag=j["tag"],stage=j["stage"],
          scene=j["scene"],seed=j["seed"],same_physics=int(same),changed=edit["changed"],before=old["failure"],after=m["failure"],
          before_release=old["released"],after_release=m["released"],delta=int(m["ok"])-int(old["ok"]))

if __name__=="__main__":
    opts=argparse.ArgumentParser(description=__doc__)
    opts.add_argument("--freeze",action="store_true")
    opts.add_argument("--verify",action="store_true")
    opts.add_argument("--smoke",action="store_true")
    opts.add_argument("--workers",type=int,default=4,choices=range(1,9))
    args=opts.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        key=verify()
        todo=jobs()
        print(key,len(todo),len(refusals()))
        if args.smoke:
            extra=next(j["tag"] for j in todo if j["stage"]==EXTRA)
            subset=[]
            for name in ["P1","P8","P9","T7A"]:
                subset.append(next(j for j in todo if j["scene"]==name))
            todo=subset+[j for j in todo if j["tag"]==extra]
        start=time.monotonic()
        results=[]
        with ProcessPoolExecutor(args.workers) as pool:
            for outcome in pool.map(one,[(j,key,args.verify) for j in todo]):
                results.append(outcome)
                if args.smoke:print(outcome[-1])
                if len(results)%50==0:print(len(results),len(todo),round(time.monotonic()-start,1))
        assert key==verify()
        if not args.smoke:
            scores=[r for v in results for r in v[:2]]
            table(E/"trials.csv",scores)
            table(E/"pairs.csv",[r[2] for r in results])
            table(E/"failures.csv",[r for r in scores if not r["ok"]])
            print(Counter((r["stage"],r["method"],r["failure"]) for r in scores))
            write(E/"verification.json",dict(lock=key,recomputed_m=830,archived=530,recomputed_base=300,
                    files={k:sha(E/k) for k in ("trials.csv","pairs.csv","failures.csv")}))
