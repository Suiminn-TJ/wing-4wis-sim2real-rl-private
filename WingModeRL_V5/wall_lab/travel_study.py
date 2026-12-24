"""Slow inspection validation with a second set of initial conditions and fixed thresholds."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl,time
from common import load,write,sha,table
from travel_run import run,examine,CAP
import integrity_study as parent
from integrity_study import W,q,source,bare,store

BASE=W/"travel_trial"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
TASKS=("P3","P5","P7","T7A","DeviceRight")
SEEDS=tuple(range(1078201,1078206))
OFFSETS={name.replace("check_","crawl_"):error for name,error in parent.OFFSETS.items()}
GUARD="D17"

def identity():
    return dict(parent=parent.verify(),software={s:sha(W/s) for s in ("travel_study.py","distance_check.py","travel_run.py")})

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    key=identity()
    jobs=[]
    for profile,error in OFFSETS.items():
        for name in TASKS:
            for i,seed in enumerate(SEEDS):
                j=q.recipe(name,seed,"V17","joint_drive",3.*q.session_sign(i))
                j.update(profile=profile,sensor=dict(j["sensor"],drift_deg=error))
                for method in ("V17",GUARD):
                    jobs.append(dict(j,tag=f"{name}__{profile}__{seed}__{method}",method=method))
    assert len({j["tag"] for j in jobs})==len(jobs)==250 and set(SEEDS).isdisjoint(parent.SEEDS)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{s:j[s] for s in ("tag","profile","scene","seed","method")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=key,total=len(jobs),seeds=SEEDS,tasks=TASKS,cap_mps=CAP,offsets=OFFSETS,
        predeclared="Five fixed tasks and five new starts, five assembly angles, paired in the same combined stress case. Includes the known narrow T7A regression. Both arms cap the same original request at 0.100 m/s; no change to the task clock.",
        contrast="Physically compare V17 vs D17 exit veto. Also score I17 warnings passively from the V17 tape. No inferred I17 stop or release. Carry at most 1 m of motion, at least the latest 4 seconds when available, bounded by 15 seconds of continuous fixes. Fit thresholds unchanged. No retiming of measurement age.",
        expected="Measure signed +/-3 deg alert coverage, invalid commands, abort release and any lost successes. Report zero and +/-1 deg nuisance alarms separately. All aborts count as failures. Same alias rules and seed-block paired sampling as the parent.",
        entries={p.name:sha(p) for p in SPEC.iterdir() if p.is_file()}))

def verify():
    info=load(SPEC/"lock.json")
    assert identity()==info["identity"]
    for name,h in info["entries"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def path(j):return OUT/j["tag"]

def read(j,key,full=True):
    j=bare(j)
    p=load(path(j).with_suffix(".json"))
    if "ref" in p:
        assert j["method"]==GUARD and p["registration"]==key and p["job"]==j and p["ref"]==source(j)["tag"]
        m,t=read(source(j),key,full)
        assert p["evidence"]==m["evidence"]
        return m,t
    with patch.object(store,"path",path):return store.read(j,key,full)

@lru_cache(maxsize=1)
def registered():
    jobs=[]
    for j in load(SPEC/"jobs.json"):
        if j["method"]==GUARD:
            meta=load(path(j).with_suffix(".json"))
            if "ref" in meta:j=dict(j,identical=meta["ref"])
        jobs.append(j)
    return jobs

def worker(data):
    # Reuse the parent pair runner and its no-intervention checks. Scope all replacements to one process.
    physical=parent.physical
    def capped(j,key,compute,only):return physical(j,key,run,only)
    with patch.multiple(parent,OUT=OUT,SEEDS=SEEDS,read=read,examine=examine,physical=capped):
        outcome=parent.pair(data)
    return outcome

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=5,choices=range(1,9))
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    a=p.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if a.freeze:freeze()
        key=verify()
        jobs=load(SPEC/"jobs.json")
        print(key,len(jobs))
        work=[(j,k,key,a.verify) for j,k in zip(jobs[::2],jobs[1::2])]
        results=Counter()
        start=time.monotonic()
        with ProcessPoolExecutor(a.workers) as pool:
            for n,r in enumerate(pool.map(worker,work),1):
                results[r]+=1
                if n%10==0:print(n,len(work),round(time.monotonic()-start,1))
        assert key==verify()
        print(results)
