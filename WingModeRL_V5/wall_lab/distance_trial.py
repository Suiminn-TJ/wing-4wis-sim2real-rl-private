"""Range-only contrasts under joint stress. The primary studies remain scored at 1.7 m."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse,fcntl,time
from unittest.mock import patch
import numpy as np
from common import load,sha,write,table,objhash
from signal_preview import preview
import common_study as co
import field_study as f
from field_study import W,store,q,mp

BASE=W/"range_check"
OUT=BASE/"runs"
SPEC=BASE/"spec"
E=BASE/"evidence"
VARIANTS={"Z34":"Z17","X34":"X17"}
PROFILES={f.GROUP:"Z17",co.FRESH:"X17"}

def identity():
    return dict(common=co.verify(),software={k:sha(W/k) for k in ("distance_trial.py","signal_preview.py")})

def extend(j):
    m=j["method"][0]+"34"
    assert j["method"]==VARIANTS[m] and j["sensor"].get("range_m",1.7)==1.7
    return dict(j,method=m,tag=j["tag"][:-3]+m,sensor=dict(j["sensor"],range_m=3.4))

def source(j):
    m=VARIANTS[j["method"]]
    return dict(j,method=m,tag=j["tag"][:-3]+m)

def scene(j):
    if j["profile"]==co.FRESH:return co.scene(source(j))
    return f.scene(j["scene"])

def registry():
    return [j for module in (f,co) for j in module.registered() if PROFILES.get(j["profile"])==j["method"]]

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    old=registry()
    assert len(old)==300
    jobs=[extend(j) for j in old]
    assert len({j["tag"] for j in jobs})==300
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],before=a["tag"],profile=j["profile"],scene=j["scene"],seed=j["seed"],
                range_m=j["sensor"]["range_m"],cal_session=j["cal_session"]) for j,a in zip(jobs,old)])
    write(SPEC/"lock.json",dict(identity=code,total=len(jobs),contrast="Each calibrated controller on all 30 x 5 pairs. No censoring. Compare fixed 1.7 vs 3.4 m; X uses one sensor, Z independent. Same mounting record, path, free heading plan, noise and dynamics. Simulated range only. No recalibration or changes of velocity, validity thresholds, clearance or scoring.",
       design="Follow-up motivated by two unseen drawings with complete loss in fresh_service. All other cases retained to detect regressions. Separate scores per cohort. 10000 crossed route/start paired resamples.",
       prediction="Additional static stress warning. Every 10 cm (including turns and knots), repeat 8 public-map predictions with specified independent dropout and noise. Alert on any unsupported static observation. Compare the ideal visibility gap, weak 3-sector criterion and stress alarm against dynamic wall_lost on both cohorts. No online intervention. No exemption from failure.",
       files={k:sha(SPEC/k) for k in ("jobs.json","jobs.csv")}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["identity"]==identity()
    for k,h in lock["files"].items():assert sha(SPEC/k)==h
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")
def path(j):return OUT/j["tag"]
def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def simulate(sc,j):
    record=mp.fit_for(j["cal_session"])
    assert record["seed"]!=j["seed"] and record["calibrated_mount_deg"]==j["extrinsic"]["yaw"]
    if j["method"]=="X34":assert sc["input"]["device_yaw_deg"]==j["extrinsic"]["yaw"]
    return q.integrated(sc,dict(j,method="V34"))

def worker(work):
    j,key,only=work
    p=path(j)
    if p.with_suffix(".json").is_file():meta=read(j,key,False)[0]
    elif only:raise FileNotFoundError(p)
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",simulate):
            meta=store.record(p,j,key)
    return j["method"],meta["stats"]["failure"],meta["stats"]["released"]

def smoke():
    from sweep_audit import check_one
    from study import array_sha,physical
    raw=q.example()
    for a in co.make("DeviceRight",1103102,"same_m3",1,-3.)[1:]:
        j=extend(a)
        _,sc,_=co.prepare(raw,j["method"][0]+"17",j["extrinsic"]["yaw"])
        row,z,t=simulate(sc,j)
        meta=dict(row=row,stats=z,job=j,initial_sha=array_sha(t["initial"]),state_sha=physical(t),evidence=None)
        check_one(sc,dict(j,method="R"),t,meta)
        risk=preview(sc,j["extrinsic"],j["sensor"])
        print(j["method"],z["failure"],risk["samples"],risk["failed"])
    for name in ("P10_1091213","P10_1091215"):
        a=next(j for j in registry() if j["scene"]==name)
        for j in (a,extend(a)):
            risk=preview(scene(j),j["extrinsic"],j["sensor"])
            print(name,j["method"],risk["samples"],risk["failed"],risk["alerts"][:1])

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,9),default=6)
    args=p.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.smoke:smoke();raise SystemExit
        if args.freeze:freeze()
        key=verify()
        jobs=registered()
        assert jobs==[extend(j) for j in registry()]
        print(len(jobs),key)
        now=time.monotonic()
        stats=Counter()
        with ProcessPoolExecutor(args.workers) as pool:
            for i,result in enumerate(pool.map(worker,[(j,key,args.verify) for j in jobs]),1):
                stats[result]+=1
                if not i%30:print(i,len(jobs),round(time.monotonic()-now,1))
        print("Original exam. See distance_review for physical scanner direction.",stats)
        assert key==verify()
