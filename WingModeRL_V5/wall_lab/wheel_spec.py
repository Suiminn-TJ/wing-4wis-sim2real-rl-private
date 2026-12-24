"""Pre-register a new independent steering cohort and unchanged regression memberships.
Every scene is compiled from the original clicks. Only free rotations may move.
"""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import argparse,fcntl
from common import load,write,sha,table,objhash
import tour_cases as bank
import tour_study as t
import wheel_pivot as pivot
from tour_study import W,ad,a,d
from wheel_pilot import FIRST as DEV_FIRST
from v5_task import Rejection

BASE=W/"wheel_check"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
NEW="fresh_wheel"
FIRST=1341001
SEEDS=tuple(range(1349701,1349706))
D2="D2"
SCAN="scan"
BEFORE={D2:"V5-ENTRY",SCAN:"X17A"}
AFTER={D2:"V5-WHEEL",SCAN:"X17W"}
POLICY="priced"

def identity():
    return dict(tour=t.verify(),direct=ad.verify(),arrival=a.verify(),
        inputs={str(p.relative_to(W)):sha(p) for p in [t.E/"summary.json",t.DE/"summary.json",a.E/"summary.json",ad.E/"summary.json"]},
        code={name:sha(W/name) for name in ("wheel_spec.py","wheel_study.py","wheel_diagnosis.py","wheel_pivot.py","wheel_yaw.py")})

def proposals():
    prior=bank.existing()
    prior.update(objhash(t.raw(x["scene"])["path"]) for x in t.tasks())
    prior.update(objhash(bank.task(DEV_FIRST+k,list(t.KINDS)[k%3],k//3)["path"]) for k in range(9))
    result={};records=[]
    for ix,kind in enumerate(t.KINDS):
        count=0
        for k in range(FIRST+ix*100,FIRST+(ix+1)*100):
            raw=bank.task(k,kind,count)
            signature=objhash(raw["path"])
            reason="included"
            margin=t.a.q.disk_bound(raw)
            if signature in prior:reason="duplicate"
            elif margin<.05:reason="disk"
            else:
                try:d.compile_task(raw)
                except Rejection as exc:reason=exc.record["code"]
            records.append(dict(scene=raw["id"],kind=kind,slot=count,seed=k,path_sha=signature,margin_m=margin,decision=reason))
            if reason=="included":
                result[raw["id"]]=(kind,raw)
                count+=1
                prior.add(signature)
            if count==10:break
        assert count==10
    return result,records

def unit(stage,profile,x,kind=""):
    name=x["scene"]
    sd=x["seed"]
    def tag(spec):return f"{name}__{profile if profile==D2 else stage}__{sd}__{spec}"
    return dict(stage=stage,profile=profile,scene=name,seed=sd,kind=kind,job=x,
                tag=tag(AFTER[profile]),prior_tag=tag(BEFORE[profile]))

def schedule(extra):
    out=[unit(j["stage"],D2,j) for j in ad.tasks()]
    out.extend(unit(j["profile"],SCAN,j) for j in a.registered() if j["method"]=="X17A")
    out.extend(unit(t.FRESH,D2,j,j["kind"]) for j in t.tasks())
    out.extend(unit(t.FRESH,SCAN,j,t.plans()[j["tag"]]["kind"]) for j in t.registered() if j["method"]=="X17A")
    earlier={x["seed"] for x in out}
    assert not earlier&set(SEEDS) and not set(SEEDS)&set(a.mp.CAL_SEEDS)
    for k,(name,(kind,raw)) in enumerate(extra.items()):
        for i,sd in enumerate(SEEDS):
            x=t.co.make(name,sd,t.co.FRESH,i,3. if (i+k)%2 else -3.)[2]
            j=dict(x,profile=NEW,method="X17A",tag=f"{name}__{NEW}__{sd}__X17A")
            out.append(unit(NEW,D2,dict(scene=name,seed=sd),kind))
            out.append(unit(NEW,SCAN,j,kind))
    assert len(out)==2030 and len({q["tag"] for q in out})==len(out)
    assert len({q["prior_tag"] for q in out})==len(out)
    return out

def family(q):
    return q["scene"]+"__"+(q["job"]["cal_session"] if q["profile"]==SCAN else D2)

@lru_cache(maxsize=16)
def getnew(name):return load(SPEC/"tasks"/(name+".json"))

def source(q,raw=None):
    name,stage,profile=q["scene"],q["stage"],q["profile"]
    if stage==NEW:
        task=raw or getnew(name)
        return t.plan(task,q["job"])[1] if profile==SCAN else t.direct(task)[1]
    if stage==t.FRESH:
        return t.scene(q["job"]) if profile==SCAN else t.by_hash(t.originals()[name]["final"])
    return a.scene(q["job"]) if profile==SCAN else ad.prepare(name)[1]

def compile_pair(arg):
    q,raw=arg
    first=source(q,raw)
    other,notes=pivot.prepare(first,POLICY)
    before,after=objhash(first),objhash(other)
    assert bool(notes)==(before!=after)
    if notes:pivot.invariant(first,other)
    return family(q),dict(first=before,second=after,edits=notes,guard_before=first["min_ref_m"],guard_after=other["min_ref_m"],
         original_spins=sum(e["spin"] for e in first["legs"]),path=objhash(other["raw_xy"]))

@lru_cache(maxsize=1)
def jobs():return load(SPEC/"jobs.json")
@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")

def freeze(workers):
    if SPEC.exists():raise FileExistsError(SPEC)
    key=identity()
    extra,selection=proposals()
    matrix=schedule(extra)
    unique={family(q):q for q in matrix}
    print(len(unique),"unique plans",len(matrix),"paired starts")
    work=[(q,extra[q["scene"]][1] if q["stage"]==NEW else None) for q in unique.values()]
    saved={}
    with ProcessPoolExecutor(workers) as pool:
        for i,(k,record) in enumerate(pool.map(compile_pair,work,chunksize=2),1):
            saved[k]=record
            if i%50==0:print("planned",i,len(work))
    assert key==identity()
    brief=[]
    for q in matrix:
        r=saved[family(q)]
        edit=r["edits"]
        brief.append({**{k:v for k,v in q.items() if k!="job"},**{k:r[k] for k in ("first","second","path")},
             "modified":int(bool(edit)),"extra_turns":len(edit),"departure":int(any(v["departure"] for v in edit)),
             "seed_calibration":q["job"].get("cal_session")})
    for name,(kind,raw) in extra.items():write(SPEC/"tasks"/(name+".json"),raw)
    write(SPEC/"jobs.json",matrix)
    write(SPEC/"plans.json",saved)
    table(SPEC/"design.csv",brief)
    table(SPEC/"selection.csv",selection)
    groups=Counter((x["stage"],x["profile"]) for x in brief)
    settings=dict(identity=key,total=len(matrix),fresh=len(extra),unique=len(unique),variants=AFTER,reference=BEFORE,rule=POLICY,
        method="Preserve original clicks, input headings, angle winding, initial and final pose, existing directed spins, cumulative requested angular travel, and all controls. Price steering branch changes before execution. A rotation is added only at a mandatory change of direction or the initial stationary position. Same sweep, braking, wheel, stale input and stopping guards. Only free yaw and associated speed profile can differ.",
        design="New primary cohort: first ten independent feasible drawings in each of three families: return, crossing, aisle. Five paired starts per path, no screening on sensor support or policy outcomes. D2 and 1.7 m rolling scan with shared mount calibration are separate. Reuse prior calibration captures. Older clusters for regression only, including every observed time-reserve failure. Exactly unchanged plans use the verified source trajectory and do not count as new runs.",
        criteria="Success and safety on all matched starts. Reuse V5 10000 paired resamples including route and start levels. Quality on common successes only. Report moving-center and angular standstill separately. No promotion with any lost safety, new failed start, rapid return, or clear degradation of duration, near stops, XY stationary time including on-site turns, jerk, steering travel, slip or tracking. Require at least 10% improvement of a primary motion-quality metric with 95% interval excluding no benefit. Pre-existing failures retain full weight. The reserve cutoff stays 125 s.",
        cells=[dict(stage=k[0],profile=k[1],n=n,modified=sum(x["modified"] for x in brief if (x["stage"],x["profile"])==k)) for k,n in groups.items()],
        files={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()})
    write(SPEC/"lock.json",settings)
    print(settings["cells"])

def verify():
    h=load(SPEC/"lock.json")
    assert h["identity"]==identity() and h["rule"]==POLICY and h["total"]==2030
    assert all(sha(SPEC/k)==z for k,z in h["files"].items())
    return sha(SPEC/"lock.json")

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,10),default=4)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--preview",action="store_true")
    args=parser.parse_args()
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.preview:
            extra,selection=proposals()
            q=schedule(extra)
            print(len(q),len({family(x) for x in q}),len(selection))
            for stage,profile in sorted({(x["stage"],x["profile"]) for x in q}):
                first=next(x for x in q if x["stage"]==stage and x["profile"]==profile)
                r=compile_pair((first,extra[first["scene"]][1] if first["stage"]==NEW else None))
                print(stage,profile,r[0],len(r[1]["edits"]))
        else:
            if args.freeze:freeze(args.workers)
            print(verify())
