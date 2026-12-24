"""Conformance to a pivot's *entry* pose. Same wheel allocation, scans and termination criteria as M."""
import argparse,fcntl,math,time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
from common import objhash,sha,table,load,write
import joined_study as jn
from joined_study import W,store,c,co,q,mp
from arrival_plan import EPS,protect,residual
from corner_plan import invariants

BASE=W/"arrival_check"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
FRESH="fresh_entry"
FIRST=1163100
SEEDS=tuple(range(1166601,1166606))
VARIANTS={"X17A":"X17M","X34A":"X34M"}

def identity():
    return dict(parent=jn.verify(),files={k:sha(W/k) for k in ("arrival_plan.py","arrival_study.py")})

def offset(k):return -3. if k%2==0 else 3.

def entry_errors(sc):
    return [(i,math.degrees(residual(sc["legs"][i-1])))
        for i,e in enumerate(sc["legs"]) if e.get("corner_pivot")]

def bank():
    # Structural challenge set. Select on the nominal M plan only. No simulated outcome or A plan here.
    old=q.a.s
    specs=(old.PROTOCOL,old.REG,old.supplement.P,old.h.SPEC,old.j.SPEC,old.k.SPEC,old.SPEC,q.SPEC,jn.f.SPEC)
    seen={objhash(load(r)["raw_xy"]) for spec in specs for r in (spec/"scenes").glob("*.json")}
    seen.update(objhash(load(r)["path"]) for s in (co.SPEC,jn.p.SPEC,c.SPEC,jn.SPEC) for r in (s/"tasks").glob("*.json"))
    seen.update(objhash(q.random_task(i)["path"]) for ix in (range(910001,910011),range(881900,881931)) for i in ix)
    routes={}
    audit=[]
    seed=FIRST
    while len(routes)<30:
        raw=jn.task(seed)
        raw["label"]=f"进点姿态 · {seed}"
        mount=25.+offset(len(routes))
        bound=q.disk_bound(raw)
        why="accepted"
        err=0.
        h=objhash(raw["path"])
        if h in seen:why="duplicate"
        elif bound<.05:why="disk_clearance"
        else:
            try:
                q.compile_task(raw)
                _,sc,_=jn.program(raw,dict(method="X17M",extrinsic=dict(yaw=mount)))
                err=max((abs(x[1]) for x in entry_errors(sc)),default=0.)
                if math.radians(err)<=EPS:why="no_motion_in_gate"
            except q.Rejection as ex:why=ex.record["code"]
        audit.append(dict(seed=seed,path_sha=h,nominal_fixture_deg=mount,bound_m=bound,
                          planned_motion_in_gate_deg=err,choice=why))
        if why=="accepted":
            seen.add(h)
            routes[raw["id"]]=raw
            print("eligible",len(routes),seed,round(err,3))
        seed+=1
    return routes,audit

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    assert not set(SEEDS)&set(jn.SEEDS+jn.FIXED+jn.mp.CAL_SEEDS+c.SEEDS+jn.p.SEEDS+co.SEEDS+jn.f.SEEDS)
    routes,ledger=bank()
    table(SPEC/"selection.csv",ledger)
    jobs=[]
    docs={}
    def add(j,sc,note):
        digest=objhash(sc)
        docs[j["tag"]]=dict(note,digest=digest)
        dest=SPEC/"scenes"/(digest+".json")
        if not j.get("identical") and not dest.exists():write(dest,sc)
        jobs.append(j)
    def pair(j,m,note,baseline):
        parent=objhash(m)
        sc,edits=protect(m)
        assert (parent!=objhash(sc))==bool(edits)
        if baseline:add(j,m,dict(note,arrival=[],parent=parent))
        a=dict(j,method=j["method"][:-1]+"A",tag=j["tag"][:-1]+"A")
        if not edits:a["identical"]=j["tag"]
        add(a,sc,dict(note,arrival=edits,parent=parent))
    for j in jn.registered():
        if j["profile"]!=jn.FRESH or j["method"] not in VARIANTS.values():continue
        pair(j,jn.scene(j),jn.plans()[j["tag"]],False)
    assert len(jobs)==600
    for k,(name,raw) in enumerate(routes.items()):
        write(SPEC/"tasks"/(name+".json"),raw)
        for i,sd in enumerate(SEEDS):
            cfg=co.make(name,sd,co.FRESH,i,offset(k))[2]
            j=dict(cfg,method="X17M",profile=FRESH,tag=f"{name}__{FRESH}__{sd}__X17M")
            parent,m,note=jn.program(raw,j)
            invariants(parent,m)
            pair(j,m,note,True)
    assert len(jobs)==len({j["tag"] for j in jobs})==900
    write(SPEC/"jobs.json",jobs)
    write(SPEC/"plans.json",docs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],profile=j["profile"],method=j["method"],seed=j["seed"],
        ref=j.get("identical"),cal_session=j["cal_session"],mount_error_deg=j["sensor"]["drift_deg"],
        frame_error_deg=j["stim"]["deg"],plan=docs[j["tag"]]["digest"]) for j in jobs])
    write(SPEC/"lock.json",dict(code=code,total=len(jobs),seeds=SEEDS,scenes=list(routes),first=FIRST,
       refs=sum("identical" in j for j in jobs),
       entry="Mechanism challenge, not a prevalence sample. First 30 unique feasible unseen polylines, constructed as in fresh_join. Alternate nominal hardware setups of 22 and 28 degrees per route. Include if M plans any yaw change inside the final position gate before an automatic pivot in the nominal setup. No selection on A eligibility, sign of benefit, simulated outcomes, visibility, stopping behavior or exact calibration estimate. Five paired initial conditions and independent prerecorded calibration sessions shared across routes. Same 1.7 m simulated returns for both. 10000 route x shared-start bootstrap.",
       regression="All 300 old X17M and all 300 old X34M pairs from fresh_join are regression only. Identical plans reuse exact archived data. No new observation, supervisor or execution changes. No aggregation across strata or effective ranges. Retain earlier failures.",
       files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["code"]==identity()
    for name,h in lock["files"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")

@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")
def path(j):return OUT/j["tag"]
def registry_key(j):return j["method"] in VARIANTS or j["profile"]==FRESH

def source(j):
    if j["method"]=="X17M":return j
    return dict({k:v for k,v in j.items() if k!="identical"},method=VARIANTS[j["method"]],tag=j["tag"][:-1]+"M")

def scene(j):
    sig=plans()[j["tag"]]["digest"]
    if j.get("identical") and j["profile"]==jn.FRESH:
        sc=jn.scene(source(j))
        assert objhash(sc)==sig
        return sc
    return load(SPEC/"scenes"/(sig+".json"))

def read(j,key,full=True):
    if j.get("identical"):
        ref=source(j)
        assert ref["tag"]==j["identical"] and plans()[j["tag"]]["digest"]==plans()[j["tag"]]["parent"]
        if ref["profile"]==jn.FRESH:return jn.read(ref,sha(jn.SPEC/"lock.json"),full)
        return read(ref,key,full)
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(item):
    j,key,check=item
    if j.get("identical") or path(j).with_suffix(".json").is_file():
        m=read(j,key,check)[0]
    elif check:raise FileNotFoundError(path(j))
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",lambda sc,_:jn.run_plan(sc,source(j))):
            m=store.record(path(j),j,key)
    return j["profile"],j["method"],m["stats"]["failure"],m["stats"]["released"]

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers",type=int,choices=range(1,9),default=6)
    for flag in ("freeze","spec","verify","smoke"):ap.add_argument("--"+flag,action="store_true")
    args=ap.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        key=verify()
        jobs=registered()
        print(key,len(jobs),Counter((j["profile"],j["method"]) for j in jobs if not j.get("identical")))
        if args.spec:raise SystemExit
        if args.smoke:
            jobs=[j for j in jobs if (j["profile"]==jn.FRESH and j["method"]=="X17A" and j["scene"] in
                  ("P10_1148300","P10_1148304","P10_1148306") and j["seed"]==jn.SEEDS[0])
                  or (j["profile"]==FRESH and j["scene"]==load(SPEC/"lock.json")["scenes"][0] and j["seed"]==SEEDS[0])]
        result=Counter()
        start=time.monotonic()
        with ProcessPoolExecutor(args.workers) as pool:
            for stage in ("real","identical"):
                runs=[(j,key,args.verify) for j in jobs if bool(j.get("identical"))==(stage=="identical")]
                for k,state in enumerate(pool.map(worker,runs),1):
                    result[state]+=1
                    if k%32==0:print(stage,k,len(runs),round(time.monotonic()-start,1))
        assert key==verify()
        print("Unadjudicated flags",result)
