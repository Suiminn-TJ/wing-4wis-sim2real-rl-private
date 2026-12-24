"""Moving loss of all returns inside a 100 ms scan. Physical stops on five fixed tasks.

A stress replay on the exact zero-assembly-error controls of the direction check.
The loss times are fixed before running, selected from the baseline course timing.
"""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from unittest.mock import patch
import argparse,fcntl
from common import load,write,sha,table
import integrity_study as p
from integrity_study import W,store,q

BASE=W/"lost_signal"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
ONSET={"DeviceRight":22.0,"P4":8.1,"P7":12.0,"T7A":25.0,"P8":24.0}
PHASE={"blank_00":0,"blank_40":40,"blank_80":80}

def identity():return dict(parent=p.verify(),code=sha(W/"interruption.py"))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    parent=identity()
    jobs=[]
    for source in load(p.SPEC/"jobs.json"):
        name=source["scene"]
        if source["profile"]!="check_zero" or name not in ONSET or source["method"]!="V17":continue
        meta=p.read(source,parent["parent"],False)[0]
        assert meta["stats"]["ok"] and meta["stats"]["elapsed_s"]>ONSET[name]+.1
        for profile,phase in PHASE.items():
            t=round(ONSET[name]+.001*phase,3)
            jobs.append(dict(source,profile=profile,sensor=dict(source["sensor"],blackout_s=t),
                tag=f"{name}__{profile}__{source['seed']}__V17",prior_tag=source["tag"],prior_sha=meta["evidence"]))
    assert len({j["tag"] for j in jobs})==len(jobs)==75
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],prior=j["prior_tag"],phase=PHASE[j["profile"]],
                 scene=j["scene"],time_s=j["sensor"]["blackout_s"],seed=j["seed"]) for j in jobs])
    write(SPEC/"lock.json",dict(identity=parent,first_beams_s=ONSET,phase_offsets_ms=PHASE,
       question="During motion on DeviceRight, P4, P7, T7A and the P8 pivot, how long and how far after a total loss of ranges until command withdrawal, standstill and release?",
       matched="V17 with combined perturbations, surveyed map and correct mounting. Five paired initial states drawn from check_zero. Same physical engine, control, prior noise and shield before onset. Keep mixed frames and all incomplete outcomes. A requested stop has no task credit.",
       boundaries="Synthetic blackout at 0, 40 or 80 ms into a 100 ms horizontal sweep, followed by continuous empty frames, no cable or scheduling model. Fixed fault windows selected from already known control timing. Repeated windows per seed are not independent draws.",
       total=len(jobs),entries={x.name:sha(x) for x in SPEC.iterdir() if x.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert identity()==lock["identity"]
    for name,h in lock["entries"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def path(j):return OUT/j["tag"]

def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(work):
    j,key,only=work
    dest=path(j)
    if dest.with_suffix(".json").is_file():meta=read(j,key,False)[0]
    elif only:raise FileNotFoundError(dest)
    else:
        with patch.object(store,"simulate",q.integrated),patch.object(store,"lookup",q.scene):
            meta=store.record(dest,j,key)
    z=meta["stats"]
    return j["profile"],z["failure"],z["released"]

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=4)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    args=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        key=verify()
        jobs=load(SPEC/"jobs.json")
        print(key,len(jobs))
        with ProcessPoolExecutor(args.workers) as pool:
            matches=list(pool.map(worker,((j,key,args.verify) for j in jobs)))
        assert key==verify()
        print(Counter(matches))
