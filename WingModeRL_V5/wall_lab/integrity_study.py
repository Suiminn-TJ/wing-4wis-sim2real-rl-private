"""Frozen paired stress study of a veto-only public direction check, independent of calibration."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
from dataclasses import asdict
import argparse,fcntl,time
from common import load,write,sha,table
from integrity import Limits
from integrity_run import run,examine
import qualify as q
import mount_roll as old
import study_wall as store

W=q.W
BASE=W/"integrity_trial"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
TASKS=(*old.TASKS,"P4","P8","T7A")
SEEDS=tuple(range(1065101,1065106))
OFFSETS={"check_m3":-3.,"check_p3":3.,"check_zero":0.,"check_m1":-1.,"check_p1":1.}

def identity():
    return dict(previous=old.verify(),software={s:sha(W/s) for s in ("integrity.py","integrity_run.py","integrity_study.py")})

def design():
    jobs=[]
    for profile,degrees in OFFSETS.items():
        for name in TASKS:
            for i,seed in enumerate(SEEDS):
                j=q.recipe(name,seed,"V17","joint_drive",3.*q.session_sign(i))
                j.update(profile=profile,tag=f"{name}__{profile}__{seed}__V17",sensor=dict(j["sensor"],drift_deg=degrees))
                jobs.append(j)
    controls=[dict(x,prior=True) for x in load(old.SPEC/"jobs.json") if x["method"]=="V17"]
    return [item for j in (controls+jobs) for item in (j,dict(j,method="I17",tag=j["tag"][:-3]+"I17"))]

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    parent=identity()
    jobs=design()
    assert len({j["tag"] for j in jobs})==len(jobs)==510
    assert set(SEEDS).isdisjoint({j["seed"] for f in (q,old) for j in load(f.SPEC/"jobs.json")})
    for task in TASKS:q.scene(task)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{k:j.get(k) for k in ("tag","scene","seed","profile","method","prior")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=parent,total=len(jobs),tasks=TASKS,seeds=SEEDS,limits=asdict(Limits()),
        profile_offsets=OFFSETS,paired="Known route regressions on the 30 earlier +3 deg nominal missions. Separate prospective 9 fixed routes x 5 new starts x 5 assembly errors under joint drive perturbation. All V17 and I17 share the same sensor and physical dynamics.",
        purpose="Veto only. Check for persistent disagreement between wall-normal motion and wheel odometry. An abort is never a success. Same 200 ms timeout and 69 mm protective rule. Do not infer cause or auto-correct mounting.",
        outcomes="Alarm rate at +/-3. No extra aborts at zero. Report +/-1 separately, including any failed goals despite no alarm. Release and post-trigger motion verified on every alarm, with identical 1 ms prefix. 10000 paired seed-block bootstrap for task success and release.",
        economy="Replay each public sequence causally. Simulate all interventions and the first start of every task/profile even without intervention. For remaining non-triggering pairs cite the original evidence with no new trial credit. No archive deletion.",
        limitations="Fixed routes and simulated error levels. Does not certify calibration, detect errors at rest, or independently verify the inspection device angle.",
        entries={f.name:sha(f) for f in SPEC.iterdir() if f.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert identity()==lock["identity"]
    for name,h in lock["entries"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def path(j):return OUT/j["tag"]

def bare(j):return {k:v for k,v in j.items() if k!="identical"}

def source(j):
    return dict(bare(j),method="V17",tag=j["tag"][:-3]+"V17")

def read(j,key,full=True):
    j=bare(j)
    if j.get("prior") and j["method"]=="V17":
        return old.read({k:v for k,v in j.items() if k!="prior"},sha(old.SPEC/"lock.json"),full)
    if j["method"]=="I17":
        p=load(path(j).with_suffix(".json"))
        if "ref" in p:
            assert p["registration"]==key and p["job"]==j and p["ref"]==source(j)["tag"]
            meta,t=read(source(j),key,full)
            assert p["evidence"]==meta["evidence"]
            return meta,t
    with patch.object(store,"path",path):return store.read(j,key,full)

@lru_cache(maxsize=1)
def registered():
    jobs=[]
    for j in load(SPEC/"jobs.json"):
        if j["method"]=="V17" and j.get("prior"):continue
        if j["method"]=="I17":
            desc=load(path(j).with_suffix(".json"))
            if "ref" in desc:j=dict(j,identical=desc["ref"])
        jobs.append(j)
    return jobs

def physical(j,key,compute,only):
    dest=path(j)
    if dest.with_suffix(".json").is_file() or j.get("prior") and j["method"]=="V17":
        return read(j,key,False)[0]
    if only:raise FileNotFoundError(dest)
    with patch.object(store,"simulate",compute),patch.object(store,"lookup",q.scene):
        return store.record(dest,j,key)

def pair(data):
    a,b,key,only=data
    assert a==source(b)
    ref=physical(a,key,q.integrated,only)
    sc=q.scene(a["scene"])
    meta,t=read(a,key)
    check=examine(sc,a,t)
    assert ref["evidence"]==meta["evidence"]
    dst=path(b).with_suffix(".json")
    same=check.first_alarm is None and a["seed"] not in (SEEDS[0],old.FIXED[0])
    if same:
        if not dst.exists():
            if only:raise FileNotFoundError(dst)
            write(dst,dict(registration=key,job=b,ref=a["tag"],evidence=meta["evidence"]))
        assert read(b,key,False)[0]["state_sha"]==meta["state_sha"] and "ref" in load(dst)
        candidate=meta
    else:
        candidate=physical(b,key,run,only)
        assert "ref" not in load(dst)
        assert candidate["initial_sha"]==meta["initial_sha"]
        assert candidate["row"]["direction_check"]["first_alarm"]==check.first_alarm
        if not check.first_alarm:assert meta["state_sha"]==candidate["state_sha"]
        if check.first_alarm:assert not candidate["stats"]["ok"]
    return a["profile"],bool(check.first_alarm),candidate["stats"]["failure"],candidate["stats"]["released"],same

def main(args):
    if args.freeze:freeze()
    key=verify()
    jobs=load(SPEC/"jobs.json")
    print(key,len(jobs))
    if args.spec:return
    work=[(i,j,key,args.verify) for i,j in zip(jobs[::2],jobs[1::2])]
    start=time.monotonic()
    counts=Counter()
    with ProcessPoolExecutor(args.workers) as pool:
        for n,item in enumerate(pool.map(pair,work),1):
            counts[item]+=1
            if n%15==0:print(n,len(work),item[0],round(time.monotonic()-start,1))
    assert key==verify() and len(registered())==480
    print(counts)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,9),default=6)
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
