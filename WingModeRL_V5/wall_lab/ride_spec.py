"""Registration of the command-filter experiment. The 30 fresh routes are fixed before first execution."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from collections import Counter
from unittest.mock import patch
import argparse,fcntl
import wheel_spec as w
from wheel_spec import W,t,a,bank,objhash,load,write,table,sha,Rejection
from steering_delay import CORE,HARD
from split_turn import prepare as share
from innovation import XY_CAP,ANGLE_CAP,TAU

HOME=W/"ride_check"
E=HOME/"evidence"
OUT=HOME/"runs"
SPEC=HOME/"spec"
PRIMARY="fresh_ride"
FIXED="core"
FIRST=1461001
SEEDS=tuple(range(1469701,1469706))
ARMS=("A","W","F","G","B")
REG=(t.FRESH,w.NEW,a.FRESH,t.jn.FRESH,FIXED)
PAIRS=(("F","A"),("G","W"),("B","G"),("W","A"),("G","A"),("B","A"))
# Same choice of acceptance measures as wheel_review. Compare improvements in full control against A.
QUALITY=("no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s")
EXTRA=("xy_still_s","elapsed_s","dense_rms_m")
DESCRIPTION={
 "A":"Public position control and arrival protection.",
 "W":"A with free yaw assigned to an existing stationary point by the steering cost.",
 "F":"A with bounded command innovation filtering only.",
 "G":"W with the same bounded command innovation filtering.",
 "B":"G with partial moving turns approved by the continuous steering screen."}

def identity():
    code={n:sha(W/n) for n in ("ride_spec.py","ride_study.py","split_turn.py","innovation.py",
           "servo_audit.py","wall_run.py","wheel_study.py","station_check.py","steering_delay.py")}
    return dict(wheel=w.verify(),code=code,wall_watch=sha(W/"station_guard.py"),
                base_control=sha(W.parent/"src"/"v5_control.py"),plan=sha(W.parent/"src"/"v5_plan.py"),
                filter=dict(xy=XY_CAP,yaw=ANGLE_CAP,tau=TAU),description=DESCRIPTION)

def new_cases():
    used={objhash(w.getnew(q["scene"])["path"]) for q in w.jobs() if q["stage"]==w.NEW}
    # Reuse the independent first-feasible generator. The prior wheel cohort is also excluded.
    orig=bank.existing
    with patch.object(w,"FIRST",FIRST),patch.object(bank,"existing",lambda:orig()|used):
        tasks,log=w.proposals()
    assert len(tasks)==30 and not used&{objhash(r["path"]) for k,r in tasks.values()}
    return tasks,log

def unit(job,kind,scope,source=None):
    return dict(job=job,scene=job["scene"],seed=job["seed"],stage=scope,kind=kind,prior=source,
             methods=list(ARMS) if scope in (PRIMARY,w.NEW,t.FRESH) else ["A","F"])

def roster(tasks):
    cases=[]
    for slot,(name,(kind,raw)) in enumerate(tasks.items()):
        for i,sd in enumerate(SEEDS):
            r=t.co.make(name,sd,t.co.FRESH,i,3. if (i+slot)%2 else -3.)[2]
            j=dict(r,profile=PRIMARY,method="X17A",tag=f"{name}__{PRIMARY}__{sd}__X17A")
            cases.append(unit(j,kind,PRIMARY))
    for q in w.jobs():
        if q["profile"]==w.SCAN:
            cases.append(unit(q["job"],q["kind"],q["stage"],q))
    for j in t.jn.registered():
        if j["scene"] in CORE and j["profile"] in (t.jn.SAME,t.jn.WALL) and j["method"] in ("Z17M","X17M"):
            cases.append(unit(j,j["scene"],FIXED))
    assert Counter(q["stage"] for q in cases)=={PRIMARY:150,t.FRESH:150,w.NEW:150,a.FRESH:150,t.jn.FRESH:300,FIXED:40}
    assert len({q["job"]["tag"] for q in cases})==len(cases)==940
    assert not set(SEEDS)&{q["seed"] for q in cases if q["stage"]!=PRIMARY}
    assert not set(SEEDS)&set(t.jn.mp.CAL_SEEDS)
    return cases

def name(q,m):return f'{q["scene"]}__{q["stage"]}__{q["seed"]}__{m}'
def family(q):return q["scene"]+"__"+q["job"]["cal_session"]

def compute(q,raw=None):
    j=q["job"]
    if q["stage"]==PRIMARY:
        ref=t.plan(raw if raw is not None else load(SPEC/"tasks"/(q["scene"]+".json")),j)[1]
    elif q["stage"]==FIXED:
        ref=t.jn.scene(j)
        assert not a.protect(ref)[1]
    else:ref=w.source(q["prior"])
    options=dict(A=ref,F=ref)
    extra=[]
    if "W" in q["methods"]:
        full,points=w.pivot.prepare(ref)
        split,extra=share(ref)
        w.pivot.invariant(ref,full)
        w.pivot.invariant(ref,split)
        if q["prior"]:
            original=w.plans()[w.family(q["prior"])]
            assert original["first"]==objhash(ref) and original["second"]==objhash(full)
        options.update(W=full,G=full,B=split)
        assert bool(points)==(full!=ref) and bool(extra)==(split!=full)
    return options,dict(sha={k:objhash(v) for k,v in options.items()},path=objhash(ref["raw_xy"]),
                     partial=extra,clearance={k:v["min_ref_m"] for k,v in options.items()})

def worker(arg):
    q,raw=arg
    return family(q),compute(q,raw)[1]

@lru_cache(maxsize=1)
def jobs():return load(SPEC/"jobs.json")
@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")

def verify():
    r=load(SPEC/"lock.json")
    assert r["identity"]==identity() and all(sha(SPEC/k)==v for k,v in r["files"].items())
    return sha(SPEC/"lock.json")

def register(workers,preview):
    if SPEC.exists() and not preview:raise FileExistsError(SPEC)
    factor=identity()
    tasks,audit=new_cases()
    items=roster(tasks)
    unique={family(q):q for q in items}
    print("starts",len(items),"families",len(unique))
    work=[(q,tasks[q["scene"]][1] if q["stage"]==PRIMARY else None) for q in unique.values()]
    if preview:
        work=[next(r for r in work if r[0]["stage"]==stage) for stage in (PRIMARY,*REG)]
    summaries={}
    with ProcessPoolExecutor(workers) as pool:
        for i,(key,f) in enumerate(pool.map(worker,work,chunksize=2),1):
            summaries[key]=f
            if i%75==0:print(i,len(work))
    if preview:return
    assert identity()==factor
    rows=[]
    for q in items:
        p=summaries[family(q)]
        digest=set()
        for m in q["methods"]:
            key=(p["sha"][m],m in ("F","G","B"))
            alias=key in digest
            rows.append(dict(tag=name(q,m),stage=q["stage"],scene=q["scene"],seed=q["seed"],method=m,
                plan=key[0],filtered=int(key[1]),path=p["path"],shared=int(alias),
                saved_parent=int(m=="A" and q["stage"]!=PRIMARY or m=="W" and q["prior"] is not None and not alias),
                session=q["job"]["cal_session"]))
            digest.add(key)
    assert len(rows)==3230 and len({r["tag"] for r in rows})==len(rows)
    for n,(kind,raw) in tasks.items():write(SPEC/"tasks"/(n+".json"),raw)
    table(SPEC/"selection.csv",audit)
    table(SPEC/"design.csv",rows)
    write(SPEC/"jobs.json",items)
    write(SPEC/"plans.json",summaries)
    manifest=dict(identity=factor,arms=DESCRIPTION,total=len(rows),new=PRIMARY,series=len(items),
        expected_runs=sum(1 for r in rows if not r["shared"] and not r["saved_parent"]),archives=sum(r["saved_parent"] for r in rows),
        aliases=sum(r["shared"] for r in rows),quality=QUALITY,extra=EXTRA,comparisons=PAIRS,
        method="Main comparison F vs A. Also G vs W and B vs G. Contrast every proposal against A. Shared nuisance draws, physical state, first scan and calibration; device-angle check and all original gates required. New blind cohort of 30 routes by five starts. Regressions separated. A/F also checked on the two earlier short-transition cohorts plus the three named core tasks and the right-looking device. Repeated names never pooled.",
        gate="At least 95 percent, no new lost starts or protection events in available strata, the 3 core tasks pass at all starts. At least 10 percent improvement in one quality metric with a negative upper bound and no positive lower bound for a quality, elapsed, XY stationary or RMS metric. Use 10000 paired draws, crossing shared starts with routes on the primary population. No change of defaults on insufficient evidence. Experimental multi-modal training remains disabled.",
        storage="Full suffix-compressed tapes for all new cohort runs and every new failure. Original runs and exact aliases are referenced. Retain hashed stats, public replay receipt, and per-run steering/stop diagnostics of other successes, with deterministic rerun option.",
        files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()})
    write(SPEC/"lock.json",manifest)
    print(sha(SPEC/"lock.json"),manifest["expected_runs"],manifest["archives"],manifest["aliases"])

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=4)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--freeze",action="store_true")
    args=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.preview or args.freeze:register(args.workers,args.preview)
        else:print(verify())
