"""Independent calibration under combined disturbances. All runs are synthetic MuJoCo trials."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl,time
from common import load,write,sha,table,objhash
import integrity_study as ip
import mount_roll as mp
from integrity_study import W,store,q

BASE=W/"calibrated_trial"
E=BASE/"evidence"
SPEC=BASE/"spec"
OUT=BASE/"runs"
GROUP="fresh_service"
FIXED=("check_m3","check_p3","check_zero")
SEEDS=tuple(range(1092401,1092406))
FIRST=1091200

def identity():return dict(ip=ip.verify(),code=sha(W/"field_study.py"))

def bank():
    # Same generator, geometric screen and heading rules as the earlier 30 x 5, independent seed stream.
    s=q.a.s
    all_specs=(s.PROTOCOL,s.REG,s.supplement.P,s.h.SPEC,s.j.SPEC,s.k.SPEC,s.SPEC,q.SPEC)
    seen={objhash(load(p)["raw_xy"]) for f in all_specs for p in (f/"scenes").glob("*.json")}
    seen.update(objhash(q.random_task(n)["path"]) for part in (range(910001,910011),range(881900,881931)) for n in part)
    draws=[]
    routes={}
    seed=FIRST
    while len(routes)<30:
        item=q.random_task(seed)
        i=len(routes)
        axes=(("body","body"),("device","body"),("device","device"))[i%3]
        if "device" in axes:item["device_yaw_deg"]=25. if i%2==0 else -17.
        for label,axis in zip(item["heading_constraints"],axes):label["axis"]=axis
        bound=q.disk_bound(item)
        digest=objhash(item["path"])
        reason="accept"
        if digest in seen:reason="duplicate"
        elif bound<.050:reason="insufficient_disk"
        else:
            try:sc=q.compile_task(item)
            except q.Rejection as exc:reason=exc.record["code"]
        draws.append(dict(seed=seed,raw=item,bound_m=bound,choice=reason))
        if reason=="accept":
            routes[sc["id"]]=sc
            seen.add(digest)
        seed+=1
    return routes,draws

def session_name(error,index):
    # The simulated fixture determines which independent recording belongs to the same assembly.
    # This mapping is outside the fitter. The receiver only sees the estimated mount.
    return {-3.:"right",0.:"nominal",3.:"left"}[error]+"_"+str(mp.CAL_SEEDS[index])

@lru_cache(maxsize=15)
def fitted(slug):
    item=mp.fit_for(slug)
    return item["calibrated_mount_deg"]

def add_pair(j,i):
    label=session_name(j["sensor"]["drift_deg"],i)
    return [j,dict(j,tag=j["tag"][:-3]+"Z17",method="Z17",extrinsic=dict(j["extrinsic"],yaw=fitted(label)),cal_session=label)]

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    key=identity()
    routes,draws=bank()
    plans={}
    jobs=[]
    for t in load(ip.SPEC/"jobs.json"):
        if t["method"]!="V17" or t["profile"] not in FIXED:continue
        jobs+=add_pair(t,ip.SEEDS.index(t["seed"]))
    assert len(jobs)==270
    for u,(name,original) in enumerate(routes.items()):
        final,changes=q.prepared(original)
        q.invariants(original,final)
        write(SPEC/"scenes"/(name+".json"),original)
        if changes:
            write(SPEC/"planned"/(name+".json"),final)
            plans[name]=changes
        for i,sd in enumerate(SEEDS):
            error=3. if (u+i)%2 else -3.
            j=q.recipe(name,sd,"V17","joint_drive",3.*q.session_sign(i))
            j.update(profile=GROUP,stage="new",tag=f"{name}__{GROUP}__{sd}__V17",sensor=dict(j["sensor"],drift_deg=error))
            jobs+=add_pair(j,i)
    assert len({x["tag"] for x in jobs})==len(jobs)==570
    assert not set(SEEDS)&set(mp.CAL_SEEDS)
    write(SPEC/"draws.json",draws)
    write(SPEC/"plans.json",plans)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],method=j["method"],scene=j["scene"],seed=j["seed"],profile=j["profile"],
        assembly_error=j["sensor"]["drift_deg"],cal_session=j.get("cal_session"),input_mount=j["extrinsic"]["yaw"]) for j in jobs])
    write(SPEC/"lock.json",dict(identity=key,total=len(jobs),fresh=list(routes),first=FIRST,starts=SEEDS,
       allocation="30 additional routes x 5 unseen starts. 10 body, 10 mixed, 10 device. Alternate +/-3 deg physical mounting offsets by (route index + start index) parity. 75 per sign. Same independent physical calibration session per start and assembly reused across routes. The task device is separate and has a known angle.",
       fixed="Also pair the 135 earlier 9 route x 5 start x {-3, 0, +3} combined V17 references with Z17 under the identical physical sensor and dynamics.",
       criterion="Primary: V17 to Z17 success and release on fresh_service. Same frozen truth evaluator, complete denominator, 10000 route x shared-start paired bootstrap. Named controls separately by measured setting. All Z17 runs pay a separate prior calibration cost. Report any lost successes.",
       limits="Fitter sees only a separate completed calibration capture. No use of a target case pose, task yaw, sensor offset error, route or truth in estimation. No direction veto in either arm. Post hoc monitor replay is diagnostic. Simulated known lever arm, orthogonal static walls, synchronised feedback, no independent device-axis calibration.",
       entries={str(f.relative_to(SPEC)):sha(f) for f in SPEC.rglob("*") if f.is_file()}))

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    for k,h in info["entries"].items():assert sha(SPEC/k)==h
    return sha(SPEC/"lock.json")

def linked(j):return j["method"]=="V17" and j["profile"] in FIXED

def registered():return [j for j in load(SPEC/"jobs.json") if not linked(j)]

@lru_cache(maxsize=100)
def scene(name,planned=True):
    for folder in (("planned","scenes") if planned else ("scenes",)):
        p=SPEC/folder/(name+".json")
        if p.exists():return load(p)
    return q.scene(name,planned)

def path(j):return OUT/j["tag"]

def read(j,key,full=True):
    if linked(j):return ip.read(j,sha(ip.SPEC/"lock.json"),full)
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(work):
    j,key,only=work
    dest=path(j)
    if linked(j) or dest.with_suffix(".json").exists():meta=read(j,key,False)[0]
    elif only:raise FileNotFoundError(dest)
    else:
        with patch.object(store,"lookup",scene),patch.object(store,"simulate",mp.run):
            meta=store.record(dest,j,key)
    return j["profile"],j["method"],meta["initial_sha"],meta["stats"]["failure"],meta["stats"]["released"]

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    parser.add_argument("--workers",type=int,choices=range(1,9),default=7)
    a=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if a.freeze:freeze()
        key=verify()
        jobs=load(SPEC/"jobs.json")
        print(key,len(jobs))
        start=time.monotonic()
        stats=Counter()
        with ProcessPoolExecutor(a.workers) as pool:
            for i,(group,method,initial,outcome,release) in enumerate(pool.map(worker,[(j,key,a.verify) for j in jobs])):
                if i%2:assert initial==paired
                else:paired=initial
                stats[group,method,outcome,release]+=1
                if not (i+1)%30:print(i+1,len(jobs),group,round(time.monotonic()-start,1))
        assert key==verify()
        print(stats)
