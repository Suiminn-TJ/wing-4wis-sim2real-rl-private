"""Dual use of one simulated rigid sensor. Paired, separately sealed from independent-device trials."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl,time
from common import load,write,table,objhash,sha
from common_axis import FIXED,FRESH,PROFILES,METHODS,task,score
from field_study import W,mp,q,store
import field_study as f

BASE=W/"same_lidar"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
SEEDS=tuple(range(1105101,1105106))
STARTS=tuple(range(1105201,1105206))
FIRST=1103400

def identity():
    return dict(parent=f.verify(),sha={k:sha(W/k) for k in ("common_axis.py","common_study.py","quality.py")})

def bank():
    s=q.a.s
    specs=(s.PROTOCOL,s.REG,s.supplement.P,s.h.SPEC,s.j.SPEC,s.k.SPEC,s.SPEC,q.SPEC,f.SPEC)
    seen={objhash(load(p)["raw_xy"]) for base in specs for p in (base/"scenes").glob("*.json")}
    seen.update(objhash(q.random_task(n)["path"]) for ix in (range(910001,910011),range(881900,881931)) for n in ix)
    routes={"DeviceRight":q.example()}
    draws=[]
    seed=FIRST
    while len(routes)<31:
        raw=q.random_task(seed)
        k=len(routes)-1
        raw["device_yaw_deg"]=mp.EXTRINSIC["yaw"]
        axes=(("device","device"),("body","device"),("device","body"),("device","device"))[k%4]
        for item,axis in zip(raw["heading_constraints"],axes):item["axis"]=axis
        bound=q.disk_bound(raw)
        h=objhash(raw["path"])
        choice="accepted"
        if h in seen:choice="duplicate"
        elif bound<.05:choice="disk_clearance"
        else:
            try:q.compile_task(raw)
            except q.Rejection as exc:choice=exc.record["code"]
        draws.append(dict(seed=seed,input=raw,bound_m=bound,choice=choice))
        if choice=="accepted":
            seen.add(h)
            routes[raw["id"]]=raw
        seed+=1
    return routes,draws

def make(name,sd,profile,index,drift):
    assert profile in PROFILES
    v=q.recipe(name,sd,"V17","joint_drive",3.*q.session_sign(index))
    v.update(profile=profile,stage="new" if profile==FRESH else "fixed",
       tag=f"{name}__{profile}__{sd}__V17",sensor=dict(v["sensor"],drift_deg=drift))
    _,z=f.add_pair(v,index)
    return v,z,dict(z,method="X17",tag=z["tag"][:-3]+"X17")

def schedule(names):
    for profile,drift in FIXED.items():
        for i,sd in enumerate(STARTS):yield from make("DeviceRight",sd,profile,i,drift)
    for k,name in enumerate(names):
        for i,sd in enumerate(SEEDS):
            yield from make(name,sd,FRESH,i,3. if (i+k)%2 else -3.)

def prepare(raw,method,yaw):
    adapted=task(raw,method,yaw)
    assert dict(adapted,device_yaw_deg=raw["device_yaw_deg"])==raw
    native=q.compile_task(adapted)
    result,notes=q.prepared(native)
    q.invariants(native,result)
    assert result["raw_xy"]==raw["path"]
    return native,result,notes

def key_for(j):
    return j["scene"]+("__"+j["cal_session"] if j["method"]=="X17" else "__nominal")

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    routes,draws=bank()
    names=list(routes)[1:]
    jobs=list(schedule(names))
    assert len({j["tag"] for j in jobs})==len(jobs)==495
    assert len(set(SEEDS+STARTS+tuple(mp.CAL_SEEDS)))==15
    for name,raw in routes.items():write(SPEC/"tasks"/(name+".json"),raw)
    plans={}
    for j in jobs:
        k=key_for(j)
        if k in plans:continue
        raw=routes[j["scene"]]
        _,scene,changes=prepare(raw,j["method"],j["extrinsic"]["yaw"])
        plans[k]=dict(changes=changes,digest=objhash(scene),planning_deg=scene["input"]["device_yaw_deg"])
        write(SPEC/"scenes"/(k+".json"),scene)
    write(SPEC/"plans.json",plans)
    write(SPEC/"draws.json",draws)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],scene=j["scene"],method=j["method"],seed=j["seed"],profile=j["profile"],
        assembly_error=j["sensor"]["drift_deg"],calibration=j.get("cal_session"),pose_input=j["extrinsic"]["yaw"],
        axis_input=plans[key_for(j)]["planning_deg"]) for j in jobs])
    write(SPEC/"lock.json",dict(identity=code,scenes=names,total=len(jobs),first=FIRST,starts=SEEDS,fixed_starts=STARTS,
       design="30 further unseen XY drawings x 5 starts; 15 mixed and 15 two-device-arrow tasks; crossed mounting errors -3/+3, 75 each. Also DeviceRight, 5 starts x {-3,0,+3}. All arms use joint disturbances and the same nominal +25 deg scanner fixture. Registration and wheel conditions shared.",
       estimate="V17 nominal in both consumers. Z17 earlier independent calibration for localization only. X17 same estimate also used for task-to-body conversion. First verify the frozen adjudicator, then require the actual physical scanner axis within each requested interval. Never rescue a pre-existing failure. No truth in controller.",
       analysis="Primary X17 vs Z17 on fresh_common; V17 controls and pre-axis outcomes separately. 10000 paired route x start bootstrap, same five independent calibration sessions per mounting condition shared across routes. Calibration occurs before task, report cost separately. No retraining.",
       files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    m=load(SPEC/"lock.json")
    assert m["identity"]==identity()
    for k,h in m["files"].items():assert sha(SPEC/k)==h
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")
def path(j):return OUT/j["tag"]
def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def scene(j):
    return load(SPEC/"scenes"/(key_for(j)+".json"))

def simulate(sc,j):
    if j["method"]=="X17":
        assert sc["input"]["device_yaw_deg"]==j["extrinsic"]["yaw"]
        j=dict(j,method="Z17")
    return mp.run(sc,j)

def worker(work):
    j,key,only=work
    dest=path(j)
    if dest.with_suffix(".json").is_file():meta=read(j,key,False)[0]
    elif only:raise FileNotFoundError(dest)
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",simulate):
            meta=store.record(dest,j,key)
    return meta["initial_sha"],j["method"],meta["stats"]["failure"],meta["stats"]["released"]

def smoke():
    from sweep_audit import check_one
    from study import array_sha,physical
    import numpy as np
    raw=q.example()
    for i,j in enumerate(make("DeviceRight",1103101,"same_p3",0,3.)):
        old,sc,_=prepare(raw,j["method"],j["extrinsic"]["yaw"])
        row,z,t=simulate(sc,j)
        meta=dict(row=row,stats=z,job=j,initial_sha=array_sha(t["initial"]),state_sha=physical(t),evidence=None)
        check_one(sc,dict(j,method="R"),t,meta)
        final,axes=score(sc,t,z,j["sensor"],j["tag"])
        if not i:state=meta["initial_sha"];raw0=t["ray_units"][0]
        assert state==meta["initial_sha"]
        np.testing.assert_array_equal(raw0,t["ray_units"][0])
        print(j["method"],z["failure"],z["max_constraint_deg"],final["failure"],axes[0]["max_error_deg"])

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=7,choices=range(1,9))
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    a=p.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if a.smoke:smoke();raise SystemExit
        if a.freeze:freeze()
        key=verify()
        jobs=registered()
        print(key,len(jobs))
        now=time.monotonic()
        counts=Counter()
        with ProcessPoolExecutor(a.workers) as pool:
            for i,(initial,m,z,release) in enumerate(pool.map(worker,[(j,key,a.verify) for j in jobs])):
                if i%3:assert initial==first
                else:first=initial
                counts[m,z,release]+=1
                if not (i+1)%30:print(i+1,len(jobs),round(time.monotonic()-now,1))
        print("Original internal verdicts only. See common_review for the additional actual-axis test.",counts)
        assert verify()==key
