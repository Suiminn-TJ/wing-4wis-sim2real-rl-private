"""Disjoint closed-loop trial for advance heading planning. Always preserve the original user task."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from functools import lru_cache
import argparse,time,fcntl
from unittest.mock import patch
from common import load,sha,write,table,objhash
from v5_cases import random_task
from v5_task import Rejection
from v5_prepare import PROTOCOL,disk_bound
from v5_plan import compile_task
from registry import session_sign,REG
import supplement
import plan_wall as h
import surface_plan as jprev
from profile_wall import surface_sim
from anticipation import prepared,invariants
from study_wall import record
from robustness import read as preceding
import study_wall

W=h.W
BASE=W/"approach_trial"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
SEEDS=tuple(range(1010701,1010706))

def identity():
    return dict(parent=jprev.verify(),code={k:sha(W/k) for k in ("anticipation.py","confirm.py")})

def build():
    if SPEC.exists():raise FileExistsError(SPEC)
    ident=identity()
    paths={objhash(load(p)["raw_xy"]) for d in (PROTOCOL,REG,supplement.P,h.SPEC,jprev.SPEC) for p in (d/"scenes").glob("*.json")}
    for start,count in ((910001,10),(881900,30)):
        paths.update(objhash(random_task(i)["path"]) for i in range(start,start+count))
    cases={}
    draws=[]
    k=1009100
    while len(cases)<30:
        raw=random_task(k)
        bound=disk_bound(raw)
        status="accepted"
        if objhash(raw["path"]) in paths:status="duplicate"
        elif bound<.050:status="disk"
        else:
            try:sc=compile_task(raw)
            except Rejection as exc:status=exc.record["code"]
        draws.append(dict(seed=k,decision=status,bound_m=bound,raw=raw))
        k+=1
        if status!="accepted":continue
        paths.add(objhash(raw["path"]))
        cases[sc["id"]]=sc
    frozen=list(cases)
    known="P10_978119"
    cases[known]=jprev.lookup(known)
    prior=[j for j in load(jprev.SPEC/"jobs.json") if j["method"]=="J" and j["stage"] in ("named","tight")]
    assert len(prior)==85
    for j in prior:cases[j["scene"]]=jprev.lookup(j["scene"])
    alternatives={}
    reasons={}
    for key,sc in cases.items():
        with_change,log=prepared(sc)
        invariants(sc,with_change)
        if log:
            alternatives[key]=with_change
            reasons[key]=log
    todo=[]
    def add(j):
        a=dict(j,method="K",tag=j["tag"][:-1]+"K")
        if j["scene"] not in alternatives:
            a["identical"]=j["tag"]
        todo.extend([j,a])
    for name in [known,*frozen]:
        preset=name==known
        seeds=tuple(h.SHARED)+SEEDS if preset else SEEDS
        for i,sd in enumerate(seeds):
            d=3*session_sign(i%5)
            j=h.new_job("critical" if preset else "ahead",name,sd,"J",
                        dict(kind="constant",deg=d),stage="repeat" if preset else "new")
            j.update(sensor=h.TYPICAL,extrinsic={})
            add(j)
    for j in prior:add(j)
    assert len(todo)==490 and len(set(j["tag"] for j in todo))==len(todo)
    statement=dict(identity=ident,primary="J and K, 30 new random annotated polylines with 5 common seeds and signed 3-degree offsets",
        independent=frozen,development="P10_978119 is a diagnostic with 10 seeds. P1..P9, T7A and tight starts are regressions.",
        unchanged="Exact same scene is linked by hash only. No rerun or double counting of physical trajectories.",
        criteria="All original gates, requested and final yaw, spins and safety fixed. Also re-examine K with the original geometry and task.",
        bootstrap="10,000 paired crossed route and seed resamples. Motion quality on joint passes only.",
        seeds=SEEDS,total=len(todo),changed=list(alternatives),changed_new=[k for k in frozen if k in alternatives],
        reused=sum(bool(j.get("identical")) or j["stage"] in ("named","tight") and j["method"]=="J" for j in todo))
    SPEC.mkdir(parents=True)
    write(SPEC/"draws.json",draws)
    for name in frozen:write(SPEC/"scenes"/(name+".json"),cases[name])
    for name,sc in alternatives.items():write(SPEC/"revised"/(name+".json"),sc)
    write(SPEC/"plans.json",reasons)
    write(SPEC/"jobs.json",todo)
    table(SPEC/"jobs.csv",[{k:j.get(k) for k in ("scene","profile","stage","seed","method","tag","identical")} for j in todo])
    statement["entries"]={p.relative_to(SPEC).as_posix():sha(p) for p in SPEC.rglob("*") if p.is_file()}
    write(SPEC/"lock.json",statement)
    print("Frozen",len(frozen),len(statement["changed_new"]),len(todo),statement["reused"])

def verify():
    manifest=load(SPEC/"lock.json")
    assert manifest["identity"]==identity()
    for name,s in manifest["entries"].items():assert sha(SPEC/name)==s
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=160)
def scene(name,method="J"):
    alt=SPEC/"revised"/(name+".json")
    if method=="K" and alt.is_file():return load(alt)
    src=SPEC/"scenes"/(name+".json")
    return load(src) if src.is_file() else jprev.lookup(name)

@lru_cache(maxsize=1)
def registry():
    return {j["tag"]:j for j in load(SPEC/"jobs.json")}

def path(j):
    return OUT/j["stage"]/j["tag"]

def reference(j):
    return j["method"]=="J" and j["stage"] in ("named","tight")

def read(j,key,full=True):
    if j.get("identical"):
        old=registry()[j["identical"]]
        assert old["method"]=="J" and old["scene"]==j["scene"] and old["seed"]==j["seed"]
        assert scene(j["scene"])==scene(j["scene"],"K")
        return read(old,key,full)
    if reference(j):return preceding(j,sha(jprev.SPEC/"lock.json"),full)
    with patch.object(study_wall,"path",path):return study_wall.read(j,key,full)

def worker(data):
    j,key=data
    p=path(j)
    if p.with_suffix(".json").exists() or reference(j):
        rec,_=read(j,key,False)
        return "prior",rec["stats"]["failure"]
    get=lambda k:scene(k,j["method"])
    with patch.object(study_wall,"lookup",get),patch.object(study_wall,"simulate",surface_sim):
        rec=record(p,j,key)
    return "new",rec["stats"]["failure"]

def main(a):
    if a.freeze:build()
    key=verify()
    jobs=[j for j in registry().values() if not a.stage or j["stage"] in a.stage]
    assert jobs
    if a.spec:return
    real=[j for j in jobs if not j.get("identical")]
    print("Planned",len(jobs),"unique inputs",len(real))
    counts=Counter()
    with ProcessPoolExecutor(a.workers) as pool:
        for i,result in enumerate(pool.map(worker,[(j,key) for j in real]),1):
            counts[result]+=1
            if i%25==0 or i==len(real):print(i,len(real),dict(counts))
    starts={}
    for j in jobs:
        item,_=read(j,key,False)
        k=j["tag"][:-1]
        assert starts.setdefault(k,item["initial_sha"])==item["initial_sha"]
    assert key==verify()
    print(key,len(starts),"paired cases")

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--stage",nargs="+")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--workers",type=int,default=4,choices=range(1,9))
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
