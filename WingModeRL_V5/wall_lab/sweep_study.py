"""Preregistered study of scan acquisition time and motion distortion."""
import argparse,fcntl,time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
from common import sha,load,table,write,objhash
from v5_cases import random_task
from v5_task import Rejection
from v5_plan import compile_task
from v5_prepare import PROTOCOL,disk_bound
from registry import REG,session_sign
import supplement
import plan_wall as h
import surface_plan as j
import confirm as k
import study_wall as store
from sweep_run import make,simulate
from sweep import STEPS
from walls import DT

W=h.W
BASE=W/"sweep_trial"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
FIXED=tuple(range(1026301,1026311))
FRESH=tuple(range(1026501,1026506))
SETTINGS={
 "rolling":dict(direction=1,lag=100,kind="constant"),
 "sweep_reverse":dict(direction=-1,lag=100,kind="constant"),
 "sweep_map":dict(direction=1,lag=100,kind="rotated_map"),
 "sweep_120":dict(direction=1,lag=120,kind="constant"),
 "sweep_140":dict(direction=1,lag=140,kind="constant"),
 "sweep_unknown":dict(direction=1,lag=100,kind="rotated_map"),
}

def identity():
    return dict(parent=k.verify(),code={f:sha(W/f) for f in ("sweep.py","sweep_sensor.py","sweep_run.py","sweep_study.py")})

def bank():
    used={objhash(load(p)["raw_xy"]) for root in (PROTOCOL,REG,supplement.P,h.SPEC,j.SPEC,k.SPEC)
          for p in (root/"scenes").glob("*.json")}
    used.update(objhash(random_task(s)["path"]) for p in (range(910001,910011),range(881900,881930)) for s in p)
    routes={}
    draws=[]
    seed=1024100
    while len(routes)<30:
        raw=random_task(seed)
        path=objhash(raw["path"])
        bound=disk_bound(raw)
        choice="accept"
        if path in used:choice="duplicate"
        elif bound<.050:choice="space"
        else:
            try:sc=compile_task(raw)
            except Rejection as problem:choice=problem.record["code"]
        draws.append(dict(seed=seed,raw=raw,bound_m=bound,choice=choice))
        if choice=="accept":
            routes[sc["id"]]=sc
            used.add(path)
        seed+=1
    return routes,draws

def schedule(routes):
    for group,settings in SETTINGS.items():
        fixed=group=="rolling"
        unseen=group=="sweep_unknown"
        cases=h.KNOWN if fixed else tuple(routes) if unseen else h.ADDED
        methods="GUR" if fixed else "R" if group in ("sweep_120","sweep_140") else "UR"
        for name in cases:
            seeds=FRESH if unseen else FIXED[:10 if fixed and name in h.HARD else 5]
            for i,sd in enumerate(seeds):
                angle=3.*session_sign(i%5)*(1 if i<5 else -1)
                for m in methods:
                    yield make(name,sd,m,group,angle,stage="random" if unseen else "named" if fixed else "exposure",**settings)

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    routes,draws=bank()
    jobs=list(schedule(routes))
    assert len({u["tag"] for u in jobs})==len(jobs)==675
    manifest=dict(identity=identity(),settings=SETTINGS,total=len(jobs),groups=dict(Counter(x["profile"] for x in jobs)),
         tasks=list(routes),fixed_seeds=FIXED,unseen_seeds=FRESH,
         question="First-return geometry recorded over 100 ms. Can causal body twists undo motion distortion?",
         primary="R versus U on 75 fixed routes/starts, and separately on 30 unseen paths x 5 starts under a rotated pose frame.",
         comparisons="G freezes all rays at the oldest time. U uses uncorrected rotating rays. R projects them back to the first ray. All align to the first ray; same delivered time.",
         qualification="No post-hoc trial exclusion. Active-pose RMS uses ready samples only. Motion quality only for mutual passes. Success uses the same truth exam.",
         exposure="100 / 120 / 140 ms from first acquisition, including the complete sweep. Compare the same subset from rolling. No retiming or age reset.",
         source="Simulated 720 planar first returns. Interpolate 20 ms physical states per beam. Measure the interpolation error on the archived 1 ms truth tape. No hardware claims.",
         control="J planner unchanged. No K or calibration. Known 25 deg sensor mount and (105,-22) mm offset, independent 3 mm range noise, 10 percent missing returns.",
         resampling="10,000 paired replicates. Common five-seed blocks. Cross route and seed for the 30 unseen routes.",
         dt=DT,steps=STEPS)
    for name,sc in routes.items():write(SPEC/"scenes"/(name+".json"),sc)
    write(SPEC/"draws.json",draws)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{w:x[w] for w in ("tag","scene","method","seed","profile","stage","direction")} for x in jobs])
    manifest["entries"]={p.relative_to(SPEC).as_posix():sha(p) for p in SPEC.rglob("*") if p.is_file()}
    write(SPEC/"lock.json",manifest)

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    for p,d in info["entries"].items():assert sha(SPEC/p)==d
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=50)
def scene(name):
    p=SPEC/"scenes"/(name+".json")
    return load(p) if p.is_file() else k.scene(name)

def path(job):return OUT/job["stage"]/job["tag"]

def read(job,lock,full=True):
    with patch.object(store,"path",path):
        return store.read(job,lock,full)

def worker(data):
    j,key,verify_only=data
    dst=path(j)
    if dst.with_suffix(".json").is_file():m,_=read(j,key,False)
    elif verify_only:raise FileNotFoundError(dst)
    else:
        with patch.object(store,"simulate",simulate),patch.object(store,"lookup",scene):
            m=store.record(dst,j,key)
    return m["initial_sha"],m["stats"]["failure"]

def main(a):
    if a.freeze:freeze()
    key=verify()
    todo=[j for j in load(SPEC/"jobs.json") if not a.stage or j["stage"] in a.stage]
    print(key,len(todo),Counter(x["profile"] for x in todo))
    if a.spec:return
    start=time.monotonic()
    summary=Counter()
    states={}
    assert len(todo)
    with ProcessPoolExecutor(a.workers) as pool:
        for n,(job,(initial,outcome)) in enumerate(zip(todo,pool.map(worker,((u,key,a.verify) for u in todo))),1):
            assert states.setdefault((job["scene"],job["seed"]),initial)==initial
            summary[job["profile"],job["method"],outcome]+=1
            if n%25==0:print(n,"/",len(todo),job["profile"],round(time.monotonic()-start,1))
    assert key==verify()
    print(dict(summary))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",nargs="+",choices=("named","exposure","random"))
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--workers",type=int,default=4,choices=range(1,9))
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
