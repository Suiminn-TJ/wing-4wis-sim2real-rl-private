"""Independent routes and paired motion allocation. No test outcomes enter the planner."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl
import ride_spec as r
from ride_spec import W,w,t,sha,objhash,load,write,table,bank,FIXED,HARD
from flow_plan import prepare
import wheel_pivot

BASE=W/"flow_check"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
FIRST=1581001
SEEDS=tuple(range(1589701,1589706))
NEW="fresh_flow"
FULL=(NEW,r.PRIMARY,w.NEW,t.FRESH)
STRATA=(NEW,r.PRIMARY,*r.REG)
ARMS=("A","F","G","L","P","J")
# G vs L vs P vs J is a 2 x 2 factorial design, conditional on the same sensor and command filter.
MATCH=(("J","A"),("J","F"),("J","G"),("J","L"),("J","P"),("P","G"),("L","G"),("F","A"),("G","F"))
DESCRIPTION={
    "A":"Existing station approach, public pose",
    "F":"A + bounded correction filter",
    "G":"F + wheel price at existing stops",
    "L":"G + monotone free yaw scheduling",
    "P":"G + automatic pivot braking and velocity allocation",
    "J":"L + automatic pivot braking and velocity allocation"}
def versions():
    return dict(reference=r.verify(),code={n:sha(W/n) for n in ("flow_plan.py","pivot_motion.py","flow_spec.py",
        "flow_study.py","wheel_pivot.py","wheel_yaw.py","arrival_plan.py","corner_plan.py","sweep_audit.py")})

def selected():
    used={p["path"] for p in r.plans().values()}
    original=bank.existing
    with patch.object(w,"FIRST",FIRST),patch.object(bank,"existing",lambda:original()|used):
        tasks,log=w.proposals()
    signatures={objhash(raw["path"]) for _,raw in tasks.values()}
    assert len(signatures)==len(tasks)==30 and not signatures&used
    assert not set(SEEDS)&{q["seed"] for q in r.jobs()}
    return tasks,log

def roster(tasks):
    cases=[]
    for n,(name,(kind,raw)) in enumerate(tasks.items()):
        for i,seed in enumerate(SEEDS):
            x=t.co.make(name,seed,t.co.FRESH,i,3. if (n+i)%2 else -3.)[2]
            j=dict(x,method="X17A",profile=NEW,tag=f"{name}__{NEW}__{seed}__X17A")
            cases.append(r.unit(j,kind,NEW))
    cases.extend(r.jobs())
    assert len(cases)==1090 and len({q["job"]["tag"] for q in cases})==1090
    return cases

def arms(q):return ARMS if q["stage"] in FULL else ("A","F","J")
def label(q,m):return r.name(q,m)
def family(q):return r.family(q)

def automatic(e):return e["spin"] and not e["hard"] and not e["directed"]

def original(q,raw=None):
    j=q["job"]
    if q["stage"] in (NEW,r.PRIMARY):
        folder=SPEC if q["stage"]==NEW else r.SPEC
        if raw is None:raw=load(folder/"tasks"/(q["scene"]+".json"))
        return t.plan(raw,j)[1]
    if q["stage"]==FIXED:return t.jn.scene(j)
    return w.source(q["prior"])

def compute(q,raw=None):
    ref=original(q,raw)
    before,pivots=wheel_pivot.prepare(ref)
    final,actions=prepare(ref)
    base,past,new=map(objhash,(ref,before,final))
    if q["stage"]!=NEW:
        parent=r.plans()[family(q)]["sha"]
        assert base==parent["A"] and past==parent.get("G",past)
    assert bool(actions)==(past!=new)
    wheel_pivot.invariant(ref,final)
    scenes=dict(A=ref,F=ref,G=before,L=final,P=before,J=final)
    units={}
    seen={}
    for m in arms(q):
        sc=scenes[m]
        # Two cases are identical only if the plan is the same and code paths are
        # guaranteed to coincide for any feedback (e.g., the task has no automatic pivot).
        pivot=sum(automatic(e) for e in sc["legs"])
        signature=(objhash(sc),m!="A",bool(m in ("P","J") and pivot))
        original_arm=seen.setdefault(signature,m)
        origin=("alias" if original_arm!=m else "previous" if q["stage"]!=NEW and m in ("A","F","G") else "new")
        units[m]=dict(plan=signature[0],filtered=signature[1],servo=signature[2],pivots=pivot,
                      clearance=sc["min_ref_m"],origin=origin,original=original_arm)
    return scenes,dict(path=objhash(ref["raw_xy"]),units=units,edits=actions,wheel=pivots)

@lru_cache(None)
def jobs():return load(SPEC/"jobs.json")
@lru_cache(None)
def plans():return load(SPEC/"plans.json")
def verify():
    book=load(SPEC/"lock.json")
    assert book["versions"]==versions()
    assert all(sha(SPEC/k)==v for k,v in book["files"].items())
    return sha(SPEC/"lock.json")

def worker(z):
    q,raw=z
    return family(q),compute(q,raw)[1]

def register(n,preview):
    if SPEC.exists() and not preview:raise FileExistsError(SPEC)
    version=versions()
    fresh,eligibility=selected()
    cases=roster(fresh)
    families={family(q):q for q in cases}
    tasks=[(q,fresh[q["scene"]][1] if q["stage"]==NEW else None) for q in families.values()]
    if preview:tasks=[next(k for k in tasks if k[0]["stage"]==a) for a in STRATA]
    print("families",len(tasks),flush=True)
    data={}
    with ProcessPoolExecutor(n) as pool:
        for ix,(k,p) in enumerate(pool.map(worker,tasks),1):
            data[k]=p
            if ix%50==0:print("planned",ix,flush=True)
    if preview:return
    assert version==versions()
    design=[]
    for q in cases:
        p=data[family(q)]
        for m,u in p["units"].items():
            design.append(dict(tag=label(q,m),scope=q["stage"],seed=q["seed"],scene=q["scene"],arm=m,
                session=q["job"]["cal_session"],path=p["path"],**u))
    assert len({v["tag"] for v in design})==len(design)==5070
    for n,(_,raw) in fresh.items():write(SPEC/"tasks"/(n+".json"),raw)
    write(SPEC/"jobs.json",cases)
    write(SPEC/"plans.json",data)
    table(SPEC/"selection.csv",eligibility)
    table(SPEC/"design.csv",design)
    counts=dict(Counter(x["origin"] for x in design))
    manifest=dict(versions=version,series=len(cases),rows=len(design),counts=counts,
        population=NEW,pairs=MATCH,arms=DESCRIPTION,quality=r.QUALITY,extra=r.EXTRA,seed=SEEDS,
        gate="J vs A, intention to execute. All core and at least 95% new pass. No lost starts, collisions, release or safety violations, immediate returns or measured accuracy breaches across cohorts. At least 10% improvement with upper bound below zero for at least one quality measure and no positive lower bound for any quality or extra measure, in paired passes on new routes. 10k crossed paired bootstrap, ties retained. Previously diagnosed hard task is regression only.",
        storage="Full arrays for new drawings, known timeout and all new failures. Old trials and identical arms by reference. Deterministic replay receipts on other successes.",
        files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()})
    write(SPEC/"lock.json",manifest)
    print(sha(SPEC/"lock.json"),counts)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    args=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        register(args.workers,args.preview)
