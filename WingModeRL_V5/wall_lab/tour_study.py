"""Independent longer inspection drawings. The annotation, plan selection and scored endpoints are disjoint."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl,time
from common import sha,objhash,load,write,table
import arrival_direct as ad
import arrival_study as a
import drawing_check as d
from arrival_study import W,store,jn,co
from corner_plan import invariants
from tour_cases import bank,SEEDS,KINDS
from station_check import restore,write_branch
from study import array_sha,physical

BASE=W/"tour_check"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
DE=BASE/"direct"
FRESH="fresh_tour"
WALL=("X17P","X17A","X34A")
DIRECT=(d.ORIG,ad.NAME)

def identity():
    return dict(parent=ad.verify(),files={k:sha(W/k) for k in ("tour_cases.py","tour_study.py")})

def job(name,k,i,method):
    seed=SEEDS[i]
    item=co.make(name,seed,co.FRESH,i,3. if (i+k)%2 else -3.)[2]
    sensor=dict(item["sensor"])
    if method=="X34A":sensor["range_m"]=3.4
    return dict(item,profile=FRESH,method=method,sensor=sensor,tag=f"{name}__{FRESH}__{seed}__{method}")

def plan(raw,item):
    base,merged,note=jn.program(raw,item)
    result,edits=a.protect(merged)
    invariants(base,result)
    assert result["raw_xy"]==raw["path"]
    assert result["input"]["heading_constraints"]==raw["heading_constraints"]
    assert result["input"]["spins"]==raw["spins"]
    return base,result,dict(note,arrival=edits,parent=objhash(merged))

def direct(raw):
    base=d.compile_task(raw)
    joint,advance,moves=d.compile_drawing(raw)
    result,edits=a.protect(joint)
    invariants(base,result)
    assert base["input"]==raw and result["input"]==raw
    return base,result,dict(prior=objhash(base),final=objhash(result),advance=advance,moves=moves,arrival=edits,
        witnesses=ad.conflicts(base,ad.fixture(base)))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    routes,selection=bank()
    jobs=[]
    plans={}
    fixed={}
    tasks=[]
    assert not set(SEEDS)&set(a.SEEDS+jn.SEEDS+jn.FIXED+a.c.SEEDS+jn.p.SEEDS+co.SEEDS+jn.mp.CAL_SEEDS)
    assert len(routes)==30
    saved={}
    # Finish building and checking every plan before exposing a runnable spec.
    for k,(name,(kind,raw)) in enumerate(routes.items()):
        one,two,note=direct(raw)
        fixed[name]=note
        for sc in (one,two):saved[objhash(sc)]=sc
        for i,sd in enumerate(SEEDS):
            tasks.append(dict(scene=name,seed=sd,kind=kind,stage=FRESH))
            v=job(name,k,i,WALL[0])
            source,final,meta=plan(raw,v)
            for m in WALL:
                j=job(name,k,i,m)
                assert j["extrinsic"]==v["extrinsic"] and j["stim"]==v["stim"] and j["config"]==v["config"]
                sc=source if m==WALL[0] else final
                saved[objhash(sc)]=sc
                plans[j["tag"]]=dict(meta,digest=objhash(sc),kind=kind)
                jobs.append(j)
        print(k+1,name,kind,round(two["length_m"],2),len(two["arrows"]),len(note["moves"]))
    assert len(jobs)==len({j["tag"] for j in jobs})==450 and len(tasks)==150
    for name,(kind,raw) in routes.items():write(SPEC/"tasks"/(name+".json"),raw)
    for codehash,sc in saved.items():write(SPEC/"scenes"/(codehash+".json"),sc)
    table(SPEC/"selection.csv",selection)
    write(SPEC/"plans.json",plans)
    write(SPEC/"direct.json",fixed)
    write(SPEC/"jobs.json",jobs)
    write(SPEC/"pairs.json",tasks)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],scene=j["scene"],kind=plans[j["tag"]]["kind"],method=j["method"],
            seed=j["seed"],range_m=j["sensor"].get("range_m",1.7),cal_session=j["cal_session"],
            mounting=j["sensor"]["drift_deg"],frame_error=j["stim"]["deg"],plan=plans[j["tag"]]["digest"]) for j in jobs])
    write(SPEC/"lock.json",dict(code=code,seeds=SEEDS,scenes=list(routes),classes=KINDS,total=len(jobs),direct_pairs=len(tasks),
       preselection="First 10 unseen feasible drawings of each geometric pattern, 5 common starts per drawing. No screening on controller, scan visibility, observed loss or elapsed time. Retain all outcomes. Separate return, crossing and inspection strata. 5 return paths use a user-specified signed 180 degree pivot. All have at least two device zones. This is a balanced constructed sample, not field prevalence.",
       primary="1.7 m X17A with calibration and joint errors, vs X17P at identical sensor settings. Same underlying commands, limits and protectors. A also has the additional station watchdog. Additional 3.4 m X34A varies range only. Exact pose D2 V5-OMNI vs V5-ENTRY strictly separate. Require 95% overall, zero collision and safety event, release, original interval and 1ms truth gates. 10000 paired resamples per original protocol, conditional motion quality only on common successes. Reuse prior calibration sessions, no robot or policy changes.",
       files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    stamp=load(SPEC/"lock.json")
    assert stamp["code"]==identity()
    for path,digest in stamp["files"].items():assert sha(SPEC/path)==digest
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")
def tasks():return load(SPEC/"pairs.json")
def raw(name):return load(SPEC/"tasks"/(name+".json"))
@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")
@lru_cache(maxsize=1)
def originals():return load(SPEC/"direct.json")
def by_hash(signature):
    sc=load(SPEC/"scenes"/(signature+".json"))
    assert objhash(sc)==signature
    return sc
def scene(j):return by_hash(plans()[j["tag"]]["digest"])
def path(j):return OUT/"scan"/j["tag"]
def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def simulate(sc,j):
    return jn.run_plan(sc,dict(j,method=a.VARIANTS.get(j["method"],j["method"])))

def wall_worker(j,key,check):
    if check or path(j).with_suffix(".json").exists():
        m=read(j,key,check)[0]
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",simulate):
            m=store.record(path(j),j,key)
    return [(j["method"],m["stats"]["failure"],m["stats"]["released"])]

def direct_pair(j,key,check):
    name,seed=j["scene"],j["seed"]
    doc=originals()[name]
    rows=[]
    before={}
    for method,signature in zip(DIRECT,(doc["prior"],doc["final"])):
        tag=f"{name}__D2__{seed}__{method}"
        sc=by_hash(signature)
        expected=dict(lock=key,tag=tag,plan=signature,prior=rows[0]["file_sha"] if rows else None)
        dest=OUT/"direct"/tag
        if not check and not dest.with_suffix(".json").exists():
            row,t=d.episode(sc,d.CONFIG,seed,method) if not rows else d.simulate(sc,d.CONFIG,seed)
            score=d.verify_score(sc,row,t)
            write_branch(dest,before,expected,row,score,t)
        h,t=restore(dest,before)
        assert h["expect"]==expected
        z=d.verify_score(sc,h["row"],t)
        assert objhash(z)==objhash(h["stats"])
        if not rows:before=t
        else:assert array_sha(before["initial"])==array_sha(t["initial"])
        x={k:v for k,v in z.items() if not isinstance(v,(dict,list,tuple))}
        x.update(j,profile="D2",tag=tag,method=method,fit=0,file_sha=h["evidence"],physical_sha=h["state_sha"],
           first_pose_sha=h["initial_sha"],planned=int(bool(rows) and doc["prior"]!=doc["final"]),
           extra_turns=len(doc["moves"]) if rows else 0,exact_guard_conflict=int(bool(doc["witnesses"])))
        rows.append(x)
    return rows

def work(item):
    j,key,check=item
    if j.get("profile")==FRESH:return wall_worker(j,key,check)
    return [(x["method"],x["failure"],x["released"]) for x in direct_pair(j,key,check)]

if __name__=="__main__":
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--workers",type=int,choices=range(1,10),default=5)
    for flag in ("freeze","spec","smoke","verify"):arg.add_argument("--"+flag,action="store_true")
    args=arg.parse_args()
    with open(__file__) as stream:
        fcntl.flock(stream.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        lock=verify()
        units=registered()
        controls=tasks()
        print(lock,len(units),len(controls))
        if args.spec:raise SystemExit
        if args.smoke:
            cohort={next(x["scene"] for x in controls if x["kind"]==z) for z in KINDS}
            units=[j for j in units if j["scene"] in cohort and j["seed"]==SEEDS[0]]
            controls=[j for j in controls if j["scene"] in cohort and j["seed"]==SEEDS[0]]
        jobs=[v for i,q1 in enumerate(controls) for v in [q1,*units[3*i:3*i+3]]]
        assert len(jobs)==len(units)+len(controls)
        start=time.monotonic()
        counts=Counter()
        with ProcessPoolExecutor(args.workers) as pool:
            for k,res in enumerate(pool.map(work,[(j,lock,args.verify) for j in jobs]),1):
                counts.update(res)
                if k%40==0 or k==len(jobs):print(k,len(jobs),round(time.monotonic()-start,2))
        assert lock==verify()
        print("Before rechecking the physical device axis",counts)
