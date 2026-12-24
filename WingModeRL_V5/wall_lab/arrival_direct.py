"""D2 ablation of the pivot-entry rule. Reuse the original plus record only for byte-identical inputs."""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from collections import Counter
import pandas as pd
from common import load,write,table,objhash,sha
from compare import read
from study import physical,array_sha
from scenes import fixture
from v5_stats import paired
from v5_task import Rejection
from drawing_review import by_group
from station_check import write_branch,restore
from guard_witness import conflicts
from arrival_plan import protect
import arrival_study as a
import drawing_check as d
from drawing_check import compile_drawing,verify_score,simulate,PLUS,CONFIG,PROTOCOL
from corner_plan import invariants

BASE=a.W/"arrival_direct"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
NAME="V5-ENTRY"
FRESH=a.FRESH

def identity():
    return dict(arrivals=a.verify(),direct=d.verify(),code={n:sha(a.W/n) for n in ("arrival_direct.py","guard_witness.py")})

def tasks():
    old=d.jobs()
    new=[]
    for j in a.registered():
        if j["profile"]==FRESH and j["method"]=="X17M":
            new.append(dict(scene=j["scene"],seed=j["seed"],stage=FRESH,
                tag=f'{j["scene"]}__D2__{j["seed"]}__{PLUS}'))
    assert len(old)==830 and len(new)==150
    return old+new

@lru_cache(maxsize=8)
def prepare(name):
    new=a.SPEC/"tasks"/(name+".json")
    if new.is_file():
        raw=load(new)
        original=d.compile_task(raw)
        first,_,_=compile_drawing(raw)
    else:original,first,_=d.prepared(name)
    second,edits=protect(first)
    assert bool(edits)==(objhash(first)!=objhash(second))
    invariants(original,second)
    return first,second,dict(scene=name,before=objhash(first),after=objhash(second),edits=edits,
                            witnesses=conflicts(original,fixture(original)))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    stamp=identity()
    work=tasks()
    plans={s:prepare(s)[2] for s in sorted({j["scene"] for j in work})}
    failures=[]
    for f in sorted((PROTOCOL/"reject").glob("P11*.json")):
        try:protect(compile_drawing(load(PROTOCOL/"tasks"/f.name))[0])
        except Rejection as r:
            assert r.record["code"]==load(f)["code"]
            failures.append(dict(scene=f.stem,**r.record))
        else:raise AssertionError(f)
    assert len(failures)==5
    write(SPEC/"plans.json",plans)
    table(SPEC/"refusals.csv",failures)
    table(SPEC/"pairs.csv",work)
    table(SPEC/"clearance.csv",[dict(scene=n,**v) for n,z in plans.items() for v in z["witnesses"]])
    write(SPEC/"lock.json",dict(code=stamp,total=len(work),distribution=dict(Counter(j["stage"] for j in work)),
       question="D2 precise state. 830 prior plus cases (regression only) and a separate 30 by 5 mechanism challenge. No scan. Only move residual free yaw to an already planned pivot. No reference substitution except exact same plan and command path. No changes to controller, protection, ordered gates, axes, 1 ms truth tests or stored verdicts. 10000 paired replicates by the original D2 protocol. Static any-yaw survey conflicts are retained in failure denominators.",
       files={p.name:sha(p) for p in SPEC.iterdir() if p.is_file()}))

def verify():
    r=load(SPEC/"lock.json")
    assert r["code"]==identity()
    for n,h in r["files"].items():assert sha(SPEC/n)==h
    return sha(SPEC/"lock.json")
@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")

def replay(base,sc,seed,prior,expect,check):
    if not base.with_suffix(".json").is_file():
        if check:raise FileNotFoundError(base)
        row,data=simulate(sc,CONFIG,seed)
        z=verify_score(sc,row,data)
        write_branch(base,prior,expect,row,z,data)
    m,t=restore(base,prior)
    assert m["expect"]==expect
    z=verify_score(sc,m["row"],t)
    assert objhash(z)==objhash(m["stats"])
    return z,t,m["evidence"]

def one(item):
    j,key,check=item
    name,sd=j["scene"],j["seed"]
    before,after,doc=prepare(name)
    assert objhash(doc)==objhash(plans()[name])
    plus_id=f"{name}__D2__{sd}__{PLUS}"
    new_id=f"{name}__D2__{sd}__{NAME}"
    out=OUT/j["stage"]
    if j["stage"]==FRESH:
        expect=dict(lock=key,tag=plus_id,plan=doc["before"])
        x,t,src=replay(out/plus_id,before,sd,{},expect,check)
    else:
        orig=d.prepared(name)[0]
        _,t0,source=d.previous(j,orig,sha(d.SPEC/"lock.json"),True)
        old=d.OUT/j["stage"]/plus_id
        assert plus_id==j["tag"]+"+"
        expect=dict(lock=sha(d.SPEC/"lock.json"),job=j,parent=source,plan=doc["before"])
        x,t,src=replay(old,before,sd,t0,expect,True)
    if doc["edits"]:
        expect=dict(lock=key,tag=new_id,plan=doc["after"],parent=src)
        y,u,digest=replay(out/new_id,after,sd,t,expect,check)
        assert array_sha(t["initial"])==array_sha(u["initial"])
    else:
        assert before==after
        y,u,digest=x,t,src
    def row(m,method,tag,tape,h):
        z={k:v for k,v in m.items() if not isinstance(v,(list,tuple,dict))}
        z.update(stage=j["stage"],profile="D2",scene=name,seed=sd,method=method,tag=tag,fit=0,file_sha=h,
            physical_sha=physical(tape),planned=int(method==NAME and bool(doc["edits"])),
            exact_guard_conflict=int(bool(doc["witnesses"])),extra_turns=0)
        return z
    return row(x,PLUS,plus_id,t,src),row(y,NAME,new_id,u,digest)

def report(results,key):
    allrows=[z for r in results for z in r]
    assert len(allrows)==len({r["tag"] for r in allrows})==1960
    parent=load(d.E/"verification.json")
    assert parent["lock"]==sha(d.SPEC/"lock.json") and parent["files"]["trials.csv"]==sha(d.E/"trials.csv")
    lookup={r["tag"]:r for r in read(d.E/"trials.csv") if r["method"]==PLUS}
    assert len(lookup)==830
    for x,y in results:
        if x["stage"]!=FRESH:
            old=lookup[x["tag"]]
            for k in ("seed","ok","failure","physical_sha","file_sha","released"):assert x[k]==old[k],k
    z=pd.DataFrame(allrows)
    groups=[]
    stats=[]
    routes=[]
    for group,n in (("nominal",240),("regression",290),(d.EXTRA,300),(FRESH,150)):
        part=z[z.stage==group]
        assert len(part)==2*n
        for method,g in part.groupby("method"):
            result=dict(stage=group,method=method,**by_group(g))
            result.update(exact_guard_conflicts=int(g.exact_guard_conflict.sum()))
            groups.append(result)
            print(group,method,result["passed"],result["modified"],result["failures"],result["unreleased"])
            for name,r in g.groupby("scene"):routes.append(dict(stage=group,scene=name,method=method,**by_group(r)))
        stats.extend(paired(part[part.method==NAME],part[part.method==PLUS],group,NAME,PLUS))
    table(E/"trials.csv",allrows)
    table(E/"effects.csv",[dict(stage=x["stage"],scene=x["scene"],seed=x["seed"],before=x["failure"],after=y["failure"],
        changed=y["planned"],delta=y["ok"]-x["ok"],guard_conflict=y["exact_guard_conflict"],same_state=x["physical_sha"]==y["physical_sha"])
        for x,y in results])
    table(E/"groups.csv",groups);table(E/"paired.csv",stats);table(E/"by_route.csv",routes)
    table(E/"failures.csv",[z for z in allrows if not z["ok"]])
    write(E/"summary.json",dict(lock=key,total=len(results),groups=groups,
       unique_reruns=150+sum(x["planned"] for x in allrows),success_pp=[s for s in stats if s["metric"]=="ok"],
       files={p.name:sha(p) for p in E.glob("*.csv")}))

if __name__=="__main__":
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument("--workers",type=int,choices=range(1,9),default=4)
    for flag in ("freeze","spec","verify","smoke"):args.add_argument("--"+flag,action="store_true")
    opts=args.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if opts.freeze:freeze()
        key=verify()
        jobs=tasks()
        print(len(jobs),key,Counter(j["stage"] for j in jobs if plans()[j["scene"]]["edits"]))
        if opts.spec:raise SystemExit
        if opts.smoke:
            jobs=[next(j for j in jobs if j["scene"]==n) for n in ("P1","T10_681039","P10_1148306")]+[jobs[830]]
        out=[]
        with ProcessPoolExecutor(opts.workers) as pool:
            for k,r in enumerate(pool.map(one,[(j,key,opts.verify) for j in jobs]),1):
                out.append(r)
                if opts.smoke:print(r[0]["tag"],r[0]["failure"],r[1]["failure"])
                if k%50==0:print(k,len(jobs))
        if not opts.smoke:report(out,key)
