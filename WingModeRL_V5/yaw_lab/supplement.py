"""Post-diagnostic experiment, independent of the original lock and its 30 unseen routes."""
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from functools import lru_cache
from unittest.mock import patch
import argparse
import fcntl
import json

from common import load,table,write,sha,objhash
from v5_task import Rejection
from v5_prepare import PROTOCOL,disk_bound
from v5_cases import random_task
from v5_plan import compile_task
from registry import REG,LAB,validate,encode,session_sign,scene
from sync_heading import Synchronized
from compare import summary,compare,read
import drive
import study
import check

BASE=LAB/"followup"
P=BASE/"spec"
E=LAB/"evidence"
RAW=BASE/"runs"
REVISIT={"P10_936503","P10_936510","P10_936516","P10_936517"}
EXTRA=("low_mu","late_fix","over_age","jump","rotated_map")
SEEDS=tuple(range(991401,991406))

def identity():
    return dict(locked_experiment=validate(),code={f:sha(LAB/f) for f in ("sync_heading.py","supplement.py")})

def keep(j):
    return (j["method"]=="F" and (j["stage"]=="replication" or
       j["stage"]=="early" and j["scene"] in ("P3","P5","P6") or
       j["stage"]=="unseen" and j["scene"] in REVISIT or
       j["stage"]=="challenge" and j["profile"] in EXTRA))

def build():
    if P.exists():raise FileExistsError(P)
    previous=[j for j in load(REG/"schedule.json") if keep(j)]
    assert len(previous)==165
    seen={objhash(load(p)["raw_xy"]) for folder in (PROTOCOL,REG) for p in (folder/"scenes").glob("*.json")}
    seen.update(objhash(random_task(i)["path"]) for i in range(910001,910011))
    new=[]
    bank={}
    draws=[]
    k=957400
    while len(bank)<30:
        raw=random_task(k)
        k+=1
        reason="accepted"
        bound=disk_bound(raw)
        if objhash(raw["path"]) in seen:reason="duplicate"
        elif bound<.05:reason="disk"
        else:
            try:sc=compile_task(raw)
            except Rejection as exc:reason=exc.record["code"]
        draws.append(dict(raw=raw,decision=reason,bound=bound))
        if reason!="accepted":continue
        key=sc["id"]
        seen.add(objhash(raw["path"]))
        bank[key]=sc
        for ix,seed in enumerate(SEEDS):
            for method in ("F","S"):
                new.append(encode("new",key,seed,"new3",method,config=dict(layer="D2p"),
                              stim=dict(kind="constant",deg=3*session_sign(ix))))
    revisit=[]
    for row in previous:
        d=encode("challenge" if row["profile"] in EXTRA else "revisit",row["scene"],row["seed"],row["profile"],"S",
                config=row["config"],comparison=row["tag"],origin=row["stage"])
        if "stim" in row:d["stim"]=row["stim"]
        revisit.append(d)
    # Deliberately paired with the previously recorded F comparator, no duplicate baseline file.
    jobs=new+revisit
    assert len({j["tag"] for j in jobs})==len(jobs)
    lock=dict(identity=identity(),primary="S vs F, 30 unseen polylines x 5 seeds, +/- 3 degrees, cold start",
        secondary="paired fixed latency, stale observations, common frame, sign jump, reduced friction",
        other="Old problem routes only for regression. Scores are not mixed with the new set.",
        assessment="Frozen 1 ms examiner, unchanged safety, paired bootstrap with common seeds and crossed new routes.",
        assumption="20 ms synchronous wheel + gyro acquisition, independent absolute fixes at a known timestamp. No link jitter.",
        expected=len(jobs),selected=list(bank))
    P.mkdir(exist_ok=False,parents=True)
    for k,item in bank.items():write(P/"scenes"/(k+".json"),item)
    write(P/"draws.json",draws)
    write(P/"jobs.json",jobs)
    table(P/"jobs.csv",[{k:j.get(k) for k in ("stage","tag","scene","profile","method","seed","comparison")} for j in jobs])
    lock["entries"]={p.relative_to(P).as_posix():sha(p) for p in P.rglob("*") if p.is_file()}
    write(P/"lock.json",lock)
    print("New plan frozen",len(jobs),len(draws))

def verify():
    lock=load(P/"lock.json")
    assert lock["identity"]==identity()
    for name,h in lock["entries"].items():assert sha(P/name)==h
    return sha(P/"lock.json")

@lru_cache(maxsize=48)
def lookup(key):
    p=P/"scenes"/(key+".json")
    return load(p) if p.is_file() else scene(key)

def synchronized(sc,profile,seed,variant,*,prior_deg=0.):
    if variant=="F":return drive.run(sc,profile,seed,"F",prior_deg=prior_deg)
    if variant!="S" or set(profile)&{"link_ms","jitter_ms"}:raise ValueError("Not a synchronized acquisition")
    with patch.object(drive,"Alignment",Synchronized):
        row,t=drive.run(sc,profile,seed,"F",prior_deg=prior_deg)
    row["observer"]["variant"]="S"
    return row,t

@contextmanager
def local(variant):
    with patch.object(study,"OUT",RAW),patch.object(study,"run",synchronized),patch.object(study,"scene",lookup),\
         patch.object(check,"scene",lookup),patch.object(check,"Alignment",Synchronized if variant=="S" else drive.Alignment):
        yield

def job(work):
    j,key,action=work
    with local(j["method"]):
        if action=="check":return check.verify_trial((j,key,None))
        return study.run_job((j,key,None,False))

def evaluate(results,jobs):
    controls={x["tag"]:x for k in ("replication","unseen","early","challenge") for x in read(E/(k+".csv"))}
    key=verify()
    rows=[]
    groups=defaultdict(lambda:defaultdict(list))
    for a,j in zip(results,jobs):
        assert a["tag"]==j["tag"]
        if j["stage"]=="new":
            name="new"
        else:
            name=("retest_"+j["origin"] if j["stage"]=="revisit" else j["profile"])
            x=controls[j["comparison"]]
            assert x["method"]=="F" and x["initial_sha"]==a["initial_sha"] and x["match_key"]==a["match_key"]
            groups[name]["F"].append(x)
            rows.append(dict(x,cohort=name,source="registered"))
        groups[name][a["method"]].append(a)
        rows.append(dict(a,cohort=name,source="followup"))
    assert len(rows)==630
    values=[]
    deltas=[]
    for k,g in groups.items():
        for v in ("F","S"):
            g[v].sort(key=lambda x:x["match_key"])
            values.append(summary(k,v,g[v]))
        print(k,[(v["method"],v["passed"],v["n"],v["failures"]) for v in values[-2:]])
        # Use the original crossed route + common seed sampler on the 30 new routes.
        for diff in compare("unseen" if k=="new" else k,g,"F","S"):deltas.append(dict(diff,group=k))
    table(E/"sync_trials.csv",rows)
    table(E/"sync_groups.csv",values)
    table(E/"sync_paired.csv",deltas)
    write(E/"sync_summary.json",dict(lock=key,hash=sha(E/"sync_trials.csv"),runs=len(results),linked=len(rows)-len(results),
        steps=sum(r["examiner_steps"] for r in results),comparison=deltas[0],groups=values))

if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--freeze",action="store_true")
    a.add_argument("--action",choices=("run","check","verify"),default="run")
    a.add_argument("--workers",type=int,choices=range(1,9),default=4)
    a.add_argument("--stage",choices=("new","revisit","challenge"),nargs="+")
    args=a.parse_args()
    with open(__file__) as lock:
        fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:build()
        key=verify()
        jobs=[j for j in load(P/"jobs.json") if not args.stage or j["stage"] in args.stage]
        print(key,Counter(x["stage"] for x in jobs))
        if args.action!="verify":
            with ProcessPoolExecutor(args.workers) as pool:
                result=[]
                for v in pool.map(job,[(j,key,args.action) for j in jobs]):
                    result.append(v)
                    if len(result)%30==0:print(len(result),"/",len(jobs),flush=True)
            assert key==verify()
            if args.action=="check" and len(jobs)==465:evaluate(result,jobs)
            if args.action=="run":print(dict(Counter(result)))
