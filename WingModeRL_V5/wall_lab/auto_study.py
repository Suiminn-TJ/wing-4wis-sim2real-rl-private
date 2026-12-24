"""Factorial cross-check of the locked anticipatory plan and the two rolling sensor horizons."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl,time
from common import sha,load,write,table
import sweep_study as s
import reach_study as r
import study_wall as store
from anticipation import prepared,invariants

W=s.W
BASE=W/"auto_trial"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
METHODS={"K17":"R","K34":"R34"}
DISTANCE={"K17":1.7,"K34":3.4}

def identity():
    return dict(reach=r.verify(),script=sha(W/"auto_study.py"))

@lru_cache(maxsize=1)
def controls():
    return {j["tag"]:j for suite in (s,r) for j in load(suite.SPEC/"jobs.json")
            if j["profile"]=="sweep_unknown" and j["method"] in METHODS.values()}

def parent(job):
    base=s if job["method"]=="K17" else r
    return base,controls()[job["paired"]]

def schedule(changed):
    for tag,b in controls().items():
        m="K17" if b["method"]=="R" else "K34"
        j=dict(b,method=m,tag=tag.rsplit("__",1)[0]+"__"+m,paired=tag)
        if b["scene"] not in changed:j["identical"]=tag
        yield j

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    lock=identity()
    edits={}
    for name in load(s.SPEC/"lock.json")["tasks"]:
        original=s.scene(name)
        plan,log=prepared(original)
        invariants(original,plan)
        if log:
            edits[name]=log
            write(SPEC/"scenes"/(name+".json"),plan)
        else:assert plan==original
    jobs=list(schedule(edits))
    assert len({j["tag"] for j in jobs})==len(jobs)==300
    write(SPEC/"plans.json",edits)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{k:j.get(k) for k in ("tag","scene","method","profile","seed","paired","identical")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=lock,total=len(jobs),changed=list(edits),n_new=sum("identical" not in j for j in jobs),
        status="Post-hoc interaction analysis after seeing long stalls on P10_1024120. K was fixed before the original sweep.",
        primary="All 30 previously observed sweep routes and all 5 starts. R vs K17 and R34 vs K34 isolate the free heading plan. K17 vs K34 isolates sensing horizon.",
        original="Same raw ordered polyline, hard heading intervals, spins, controller, shield, public timing, dynamics and independent 1 ms examiner. No new live monitor.",
        denominator="Reference identical plans by original lock, job, start, state and evidence SHA. Do not count as new simulations.",
        statistics="10,000 joint resamples of route and session. Quality on mutual successes only.",
        entries={p.relative_to(SPEC).as_posix():sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    for p,h in info["entries"].items():assert sha(SPEC/p)==h
    assert list(schedule(info["changed"]))==load(SPEC/"jobs.json")
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=40)
def scene(name):
    p=SPEC/"scenes"/(name+".json")
    return load(p) if p.is_file() else s.scene(name)

def path(job):return OUT/job["method"]/job["tag"]

def read(j,key,full=True):
    if "identical" in j:
        module,b=parent(j)
        assert b["tag"]==j["identical"] and scene(j["scene"])==s.scene(j["scene"])
        assert all(j[k]==b[k] for k in ("scene","seed","profile","stim","sensor","config","extrinsic","direction"))
        return module.read(b,sha(module.SPEC/"lock.json"),full)
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(data):
    j,key,only=data
    dest=path(j)
    if "identical" in j or dest.with_suffix(".json").is_file():m=read(j,key,False)[0]
    elif only:raise FileNotFoundError(dest)
    else:
        with patch.object(store,"simulate",r.longer),patch.object(store,"lookup",scene):
            m=store.record(dest,j,key)
    return j["method"],m["stats"]["failure"],m["stats"]["released"]

def main(a):
    if a.freeze:freeze()
    key=verify()
    jobs=load(SPEC/"jobs.json")
    if not a.verify:jobs=[j for j in jobs if "identical" not in j]
    if a.scene:jobs=[j for j in jobs if j["scene"]==a.scene]
    assert jobs
    print(key,len(jobs))
    if a.spec:return
    start=time.monotonic()
    total=Counter()
    with ProcessPoolExecutor(a.workers) as pool:
        for n,res in enumerate(pool.map(worker,[(j,key,a.verify) for j in jobs]),1):
            total[res]+=1
            if n%25==0:print(n,len(jobs),round(time.monotonic()-start,1),dict(total))
    assert key==verify()
    print("Finished",dict(total))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--scene")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,9),default=3)
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
