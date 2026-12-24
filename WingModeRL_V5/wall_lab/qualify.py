"""Frozen prospective qualification of the integrated simulation, including user device axes.

Unknown route stream and initial conditions do not overlap earlier trials. No fitting or weight updates.
"""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,copy,fcntl,time
from common import objhash,load,sha,write,table
from v5_cases import random_task
from v5_plan import compile_task
from v5_prepare import disk_bound
from v5_task import Rejection
from anticipation import prepared,invariants
from registry import session_sign
from sweep_run import make
import auto_study as a
import study_wall as store
import progress_guard as guard
from soft_motion import ride

W=a.W
BASE=W/"qualification"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
METHODS={"V17":1.7,"V34":3.4,"L34":3.4}
FRESH=tuple(range(1046701,1046706))
FIXED=tuple(range(1046801,1046811))
GROUPS=("look_right","joint_drive","fresh_axis","late_sweep")

def identity():
    return dict(source=a.verify(),watch=guard.identity(),
        software={x:sha(W/x) for x in ("soft_motion.py","motion_shape.py","qualify.py")})

def example():
    raw=copy.deepcopy(a.s.scene("P1")["input"])
    assert raw["path"]==[[0.,0.],[10.,0.]]
    raw.update(id="DeviceRight",label="向右看 · 设备轴与车头相差 25°",device_yaw_deg=25.,family="P1")
    raw["heading_constraints"][0].update(axis="device")
    return raw

def bank():
    s=a.s
    used={objhash(load(p)["raw_xy"]) for root in (s.PROTOCOL,s.REG,s.supplement.P,s.h.SPEC,s.j.SPEC,s.k.SPEC,s.SPEC)
          for p in (root/"scenes").glob("*.json")}
    used.update(objhash(random_task(n)["path"]) for q in (range(910001,910011),range(881900,881930)) for n in q)
    rawlist=[]
    routes={}
    seed=1045600
    while len(routes)<30:
        task=random_task(seed)
        # The rigid observation axis is independent of the scanner used to estimate the vehicle pose.
        i=len(routes)
        axes=(("body","body"),("device","body"),("device","device"))[i%3]
        if "device" in axes:task["device_yaw_deg"]=25. if i%2==0 else -17.
        assert len(task["heading_constraints"])==2
        for arrow,axis in zip(task["heading_constraints"],axes):arrow["axis"]=axis
        bound=disk_bound(task)
        key=objhash(task["path"])
        reason="accept"
        if key in used:reason="duplicate"
        elif bound<.050:reason="insufficient_disk"
        else:
            try:sc=compile_task(task)
            except Rejection as err:reason=err.record["code"]
        rawlist.append(dict(seed=seed,raw=task,bound_m=bound,choice=reason))
        if reason=="accept":
            routes[sc["id"]]=sc
            used.add(key)
        seed+=1
    return routes,rawlist

def recipe(name,sd,method,profile,degree):
    if method not in METHODS or profile not in GROUPS:raise ValueError((method,profile))
    random=profile=="fresh_axis"
    lag=140 if profile=="late_sweep" else 100
    j=make(name,sd,method,profile,degree,stage="new" if random else "fixed",lag=lag,kind="rotated_map")
    if profile=="joint_drive":
        cfg,noise,_=a.s.h.STRESS["joint"]
        j["config"]={**j["config"],**cfg}
        j["sensor"].update(noise_mm=noise["noise_mm"],dropout=noise["dropout"])
    if METHODS[method]>1.7:j["sensor"]["range_m"]=METHODS[method]
    if method=="L34":j["shape"]="bounded"
    return j

def schedule(routes):
    for group in GROUPS:
        scenes={"look_right":["DeviceRight"],"fresh_axis":list(routes),"joint_drive":a.s.h.KNOWN,
                "late_sweep":["P1","P9"]}[group]
        for name in scenes:
            seeds=FRESH if group=="fresh_axis" else FIXED[:10 if group=="joint_drive" and name in a.s.h.HARD else 5]
            for i,sd in enumerate(seeds):
                for method in METHODS:
                    yield recipe(name,sd,method,group,3.*session_sign(i%5)*(1 if i<5 else -1))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    parent=identity()
    routes,draws=bank()
    jobs=list(schedule(routes))
    assert len(set(j["tag"] for j in jobs))==len(jobs)==720
    original={**routes,"DeviceRight":compile_task(example())}
    original.update({k:a.s.scene(k) for k in a.s.h.KNOWN})
    plans={}
    for name,sc in original.items():
        new,changes=prepared(sc)
        invariants(sc,new)
        if changes:
            plans[name]=changes
            write(SPEC/"planned"/(name+".json"),new)
        if name not in a.s.h.KNOWN:write(SPEC/"scenes"/(name+".json"),sc)
    write(SPEC/"plans.json",plans)
    write(SPEC/"draws.json",draws)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{k:j[k] for k in ("tag","profile","scene","seed","method","stage")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=parent,total=len(jobs),groups=dict(Counter(j["profile"] for j in jobs)),
        routes=list(routes),fixed_seeds=FIXED,fresh_seeds=FRESH,changed=list(plans),methods=METHODS,
        primary="Fresh axis: 30 independent P10 routes x 5 starts, 10 body, 10 mixed device/body, 10 device/device. Known +25 or -17 deg device angle. World or relative headings.",
        eligibility="Seed stream 1045600+, exclude prior path hashes, insufficient full disk margin (<50 mm), failed original compiler. No exclusion for wall visibility, actual start, monitor or motion.",
        exposure="Pose xy and heading rotated by +/-3 deg about drawing origin. Known 25 deg scan yaw and (105,-22) mm lever arm. 100 ms rotating observation. Same K planner and 15 s/12 mm watchdog in all arms.",
        comparison="V17 and V34 change only range. V34 and L34 use the same 3.4 m assumed range. L34 adds bounded 9-tap command shaping before the original shield. No history across a true stop.",
        supplementary="DeviceRight is P1 annotated on a +25 deg device. Joint drive repeats 75 named starts under steering, drive, friction, pose, wheel and range perturbations. Late sweep 140 ms is an expected failure, separately counted.",
        scoring="Original gated 1 ms truth exam repeated against the original compiled scene. Check actual device headings at all in-zone truth samples and interpolated boundaries. No exemptions for control or safety aborts.",
        inference="10,000 paired resamples. Route and session crossings on fresh_axis, common seed blocks elsewhere. Motion on mutual passes only.",
        preference="Keep V34 over L34 unless no lost success, no new safety or handover events, >=10 percent improvement in a primary quality metric and no clear loss in still time, jerk, steering or slip. V17 remains the conservative sensor assumption.",
        entries={p.relative_to(SPEC).as_posix():sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    f=load(SPEC/"lock.json")
    assert f["identity"]==identity()
    for p,h in f["entries"].items():assert sha(SPEC/p)==h
    assert list(schedule(f["routes"]))==load(SPEC/"jobs.json")
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=90)
def scene(name,planned=True):
    p=SPEC/"planned"/(name+".json")
    if planned and p.is_file():return load(p)
    p=SPEC/"scenes"/(name+".json")
    return load(p) if p.is_file() else a.s.scene(name)

def path(j):return OUT/j["profile"]/j["tag"]

def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def integrated(sc,j):
    assert j["method"] in METHODS and j["sensor"].get("range_m",1.7)==METHODS[j["method"]]
    return guard.monitored(sc,j,ride if j["method"]=="L34" else a.r.longer)

def worker(work):
    j,key,verify_only=work
    dest=path(j)
    if dest.with_suffix(".json").is_file():meta=read(j,key,False)[0]
    elif verify_only:raise FileNotFoundError(dest)
    else:
        with patch.object(store,"simulate",integrated),patch.object(store,"lookup",scene):
            meta=store.record(dest,j,key)
    return meta["initial_sha"],meta["stats"]["failure"],meta["stats"]["released"]

def main(args):
    if args.smoke:
        from study import array_sha,physical
        from sweep_audit import check_one
        for m,profile in (("V17","look_right"),("L34","joint_drive"),("L34","late_sweep")):
            sc=prepared(compile_task(example()))[0]
            j=recipe("DeviceRight",972820,m,profile,3.)
            row,z,t=integrated(sc,j)
            data=dict(job=j,row=row,stats=z,initial_sha=array_sha(t["initial"]),state_sha=physical(t),evidence=None)
            check_one(sc,dict(j,method="R"),t,data)
            print(m,profile,z["failure"],z["released"],z["max_constraint_deg"])
        return
    if args.freeze:freeze()
    key=verify()
    jobs=[j for j in load(SPEC/"jobs.json") if not args.group or j["profile"] in args.group]
    print(key,len(jobs),Counter(j["profile"] for j in jobs))
    if args.spec:return
    start=time.monotonic()
    counts=Counter()
    states={}
    with ProcessPoolExecutor(args.workers) as pool:
        for i,(j,(init,verdict,released)) in enumerate(zip(jobs,pool.map(worker,((j,key,args.verify) for j in jobs))),1):
            assert states.setdefault((j["scene"],j["profile"],j["seed"]),init)==init
            counts[j["profile"],j["method"],verdict,released]+=1
            if i%30==0:print(i,len(jobs),j["profile"],round(time.monotonic()-start,1))
    assert key==verify()
    print(dict(counts))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--group",nargs="+",choices=GROUPS)
    p.add_argument("--workers",type=int,default=5,choices=range(1,10))
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
