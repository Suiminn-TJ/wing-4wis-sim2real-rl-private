"""Matched mode-transfer experiment. All selectors receive precisely the frozen V5-ENTRY plan."""
import argparse,fcntl,time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from collections import Counter
import numpy as np
from common import sha,load,table,write,ROOT,HIST,objhash
from entry_modes import FITS,ENGINE,simulate
from station_check import restore,write_branch
from study import array_sha
from v5_recovery import decisions
import tour_study as s
from tour_study import W,d,FRESH

BASE=W/"mode_check"
E=BASE/"evidence"
SPEC=BASE/"spec"
OUT=BASE/"runs"
OMNI=s.DIRECT[1]
OPT=ENGINE["V5-OPT"]
EQUAL=ENGINE["V5-EQUAL"]
RL="ENTRY-RL"
METHODS=(OPT,EQUAL,*(ENGINE["V5-RL-"+str(f)] for f in FITS))

def identity():
    weights={}
    for k in FITS:
        h=sha(ROOT/"models"/str(k)/"actor.onnx")
        assert h==sha(HIST/f"actor-{k}.onnx")==load(HIST/f"training-{k}.json")["onnx"]["sha256"]
        weights[str(k)]=h
    return dict(parent=s.verify(),code={f:sha(W/f) for f in ("entry_modes.py","mode_study.py")},
        source={f:sha(W.parent/"src"/f) for f in ("v5_control.py","v5_watchdog.py","v5_exam.py","v5_select.py","v5_run.py","v5_recovery.py","v5_stats.py")},
        weights=weights)

def jobs():
    return [dict(ctrl,method=alias,selector=method,
                 tag=f'{ctrl["scene"]}__D2__{ctrl["seed"]}__{alias}',
                 fit=int(method.split("-")[-1]) if method.startswith("V5-RL-") else 0)
            for ctrl in s.tasks() for method,alias in ENGINE.items()]

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    key=identity()
    data=jobs()
    assert len({r["tag"] for r in data})==len(data)==750
    write(SPEC/"jobs.json",data)
    table(SPEC/"jobs.csv",data)
    write(SPEC/"lock.json",dict(parent=key,total=len(data),cases=len(s.tasks()),protocol="Secondary paired experiment on all 30 fresh_tour routes and 5 starts each. D2 ground-truth input only. V5-ENTRY reference from tour_study, original V5-OPT, V5-EQUAL and V4 PPO fits 41001/41002/41003 under the unmodified V5 selector menu. No retraining. No exclusions for success, length or predicted mode use. No additional safety authority. Full trajectories stored as lossless array suffixes to V5-ENTRY. Host timing not a platform estimate.",
        estimand="All methods use identical planned x,y,yaw and the same stopping supervisors. Selectors may change commands. Count independent starts separately from actor fits. Primary motion-quality comparisons conditional on paired success; 10000 paired bootstrap with actor seeds per v5_stats. A promotion requires no safety or success loss plus at least 10 percent improvement in a main quality index with no clear quality regression, or at least 10 percent faster under the same guardrails. No promotion based on post-hoc subgroups.",
        interventions="For every voluntary request in the optimizer and equal-speed control, keep the previous mode on that leg until infeasible or next leg. Replay other decisions. Hash prefix up to the fork and retain both outcomes. Optional diagnostics for the actor use the same rule. Prior benchmark and new planning comparisons remain separate.",
        files={v.name:sha(v) for v in SPEC.glob("jobs.*")}))

def verify():
    m=load(SPEC/"lock.json")
    assert m["parent"]==identity()
    assert jobs()==load(SPEC/"jobs.json")
    for name,h in m["files"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def stim(j):return s.OUT/"direct"/f'{j["scene"]}__D2__{j["seed"]}__{OMNI}'
@lru_cache(maxsize=2)
def original(name,seed):
    j=dict(scene=name,seed=seed)
    source=s.OUT/"direct"/f'{name}__D2__{seed}__{s.DIRECT[0]}'
    m,t=restore(source,{})
    base,u=restore(stim(j),t)
    sc=s.by_hash(s.originals()[name]["final"])
    expected=dict(lock=sha(s.SPEC/"lock.json"),tag=stim(j).name,plan=objhash(sc),prior=m["evidence"])
    assert base["expect"]==expected
    assert objhash(d.verify_score(sc,base["row"],u))==objhash(base["stats"])
    return base,u,sc

def path(j):return OUT/j["tag"]

def requests(j,m):
    return list(decisions(dict(stage=FRESH,profile="D2",scene=j["scene"],seed=j["seed"],tag=j["tag"],
         selection=m["row"]["selection"],events=m["row"]["events"],metrics=m["stats"])))

def result(j,key,check):
    base,t,sc=original(j["scene"],j["seed"])
    expect=dict(job=j,lock=key,parent=base["evidence"],plan=objhash(sc))
    dest=path(j)
    if not dest.with_suffix(".json").is_file():
        if check:raise FileNotFoundError(dest)
        row,u=simulate(sc,d.CONFIG,j["seed"],j["selector"])
        assert array_sha(u["initial"])==base["initial_sha"]
        z=d.verify_score(sc,row,u)
        write_branch(dest,t,expect,row,z,u)
    h,u=restore(dest,t)
    assert h["expect"]==expect and h["initial_sha"]==base["initial_sha"]
    assert objhash(h["stats"])==objhash(d.verify_score(sc,h["row"],u))
    assert u["mask"].shape==u["menu"].shape==(len(u["obs"]),5)
    assert not (u["menu"]&~u["mask"]).any()
    assert np.all(u["menu"][np.arange(len(u["menu"])),u["decision"][:,4].astype(int)])
    if j["fit"]:
        assert h["row"]["fit"]==j["fit"]
        assert np.allclose(u["prob"].sum(axis=1),1.,rtol=1.e-5)
        assert not np.any(u["prob"][~u["menu"]])
    return h,u

def work(items):
    j,key,only=items
    m,t=result(j,key,only)
    req=requests(j,m)
    return j["method"],m["stats"]["failure"],len(req),sum(r["voluntary"] for r in req)

def ready(j):return stim(j).with_suffix(".json").is_file()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for flag in ("freeze","spec","smoke","verify","ready"):p.add_argument("--"+flag,action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    z=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if z.freeze:freeze()
        key=verify()
        tasks=jobs()
        print(key,len(tasks))
        if z.spec:raise SystemExit
        if z.smoke:tasks=[x for x in tasks if x["seed"]==s.SEEDS[0] and x["scene"] in {s.tasks()[k]["scene"] for k in (0,50,100)}]
        if z.ready:tasks=[x for x in tasks if ready(x)]
        assert tasks and all(map(ready,tasks))
        count=Counter()
        voluntary=Counter()
        start=time.monotonic()
        with ProcessPoolExecutor(z.workers) as pool:
            for k,(name,out,n,r) in enumerate(pool.map(work,[(j,key,z.verify) for j in tasks]),1):
                count[name,out]+=1
                voluntary[name]+=r
                if k%40==0 or k==len(tasks):print(k,len(tasks),round(time.monotonic()-start,2))
        assert verify()==key
        print(count,voluntary)
