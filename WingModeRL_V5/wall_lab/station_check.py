"""Shadow a route progress deadline. Re-run only trials that would request an additional stop."""
import argparse,fcntl
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import sha,write,load,table
from study import physical,array_sha
from v5_faults import details,digest
from v5_watchdog import STEP,STALL
from metrics import fields
from phase_review import evaluate
import corner_study as c
from corner_study import W,p
from station_guard import StationWatch,protection,fixture

ROOT=W/"station_check"
SPEC=ROOT/"spec"
OUT=ROOT/"branches"
E=ROOT/"evidence"

def identity():
    return dict(parent=c.verify(),modules={s:sha(W/s) for s in ("station_guard.py","station_check.py")})

def sources():
    yield from (("phase",j) for j in p.registered())
    yield from (("corner",j) for j in c.registered() if not j.get("identical"))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    jobs=[dict(family=s,tag=j["tag"]) for s,j in sources()]
    assert len(jobs)==len({j["tag"] for j in jobs})==1168
    write(SPEC/"jobs.json",jobs)
    write(SPEC/"lock.json",dict(code=identity(),jobs=sha(SPEC/"jobs.json"),n=len(jobs),
       hypothesis="Public ordered projection watchdog only. No steering change. Same 15 s silence and >12 mm increment as V5. No relaxation of the original 20 s native termination. Do not touch any previous trial. The existing guard wins ties. Re-run all new triggers through the native release, verify identical physical prefix and retain the complete braking tail.",
       scope="Every physical phase_check and corner_check record. Exclude 482 already identical plan aliases. Includes a known development timeout on P10_1114229. Count all triggered prior successes as lost. Failure remains failure with or without release. An earlier halt cannot convert a lost task into a pass.",
       step=STEP,stall=STALL))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["code"]==identity() and lock["jobs"]==sha(SPEC/"jobs.json")
    assert lock["step"]==STEP and lock["stall"]==STALL
    assert load(SPEC/"jobs.json")==[dict(family=s,tag=j["tag"]) for s,j in sources()]
    return sha(SPEC/"lock.json")

def screen(sc,t):
    watch=StationWatch(fixture(sc))
    f=fields(t)
    for i in range(len(t["trace"])):
        if i and f["exiting"][i-1]:break
        r=t["wall_log"][i]
        assert int(r[0])==i
        if r[8] and watch.observe(.02*i,r[9:12]):return .02*i,watch
    return None,watch

def write_branch(base,before,expected,row,z,t):
    # Store exact differing suffixes. Time profiling arrays can have length-N suffixes.
    tails={}
    split={}
    for name,x in t.items():
        v=np.asarray(x)
        old=before.get(name)
        n=0
        if (old is not None and old.dtype==v.dtype and old.ndim==v.ndim
             and v.ndim and v.shape[1:]==old.shape[1:] and v.size and old.size):
            n=min(len(v),len(old))
            first=np.ascontiguousarray(v[:n]).view(np.uint8).reshape(n,-1)
            other=np.ascontiguousarray(old[:n]).view(np.uint8).reshape(n,-1)
            delta=np.nonzero(np.any(first!=other,axis=1))[0]
            if len(delta):n=int(delta[0])
        split[name]=n
        tails[name]=v[n:] if n else v
    base.parent.mkdir(exist_ok=True,parents=True)
    dest=base.with_suffix(".npz")
    with base.with_suffix(".part").open("wb") as f:np.savez_compressed(f,**tails)
    base.with_suffix(".part").replace(dest)
    write(base.with_suffix(".json"),dict(expect=expected,row=row,stats=z,evidence=sha(dest),
        initial_sha=array_sha(t["initial"]),state_sha=physical(t),share=split,
        arrays={k:array_sha(np.asarray(x)) for k,x in t.items()}))

def restore(base,before):
    m=load(base.with_suffix(".json"))
    path=base.with_suffix(".npz")
    assert sha(path)==m["evidence"]
    with np.load(path,allow_pickle=False) as packed:
        t={k:(np.concatenate((before[k][:n],packed[k])) if n else packed[k]) for k,n in m["share"].items()}
    assert m["arrays"]=={k:array_sha(x) for k,x in t.items()}
    assert physical(t)==m["state_sha"]
    return m,t

def operate(spec):
    module,j,oldkey,key,only=spec
    source=p if module=="phase" else c
    job=c.reference(j)
    sc=source.scene(j)
    meta,t=source.read(j,oldkey)
    z=meta["stats"]
    before=z.get("abort_at_s")
    cut,watch=screen(sc,t)
    earlier=(before is not None and cut is not None and before<=cut+1.e-7)
    active=cut is not None and not earlier
    result=dict(tag=j["tag"],study=module,profile=j["profile"],scene=j["scene"],method=j["method"],seed=j["seed"],
        source_sha=meta["evidence"],prior=z["failure"],prior_pass=int(z["ok"]),prior_released=int(z["released"]),
        prior_abort_s=before,prior_elapsed_s=z["elapsed_s"],peak_s=watch.peak,would_stop_s=cut,
        prior_stop_wins=int(earlier),branch=int(active),new_released=int(z["released"]),would_lose=int(active and z["ok"]))
    if not active:return result,None
    base=OUT/j["tag"]
    want=dict(approval=key,source=meta["evidence"],source_state=meta["state_sha"],
              cut=cut,prefix=digest(t,cut),tag=j["tag"])
    if not base.with_suffix(".json").is_file():
        if only:raise FileNotFoundError(base)
        with protection() as markers:row,new,u=p.integrate(sc,job)
        assert len(markers)==1 and abs(markers[0]["t"]-cut)<1.e-7,(j["tag"],markers,cut)
        row["station_alert"]=markers[0]
        assert digest(u,cut)==want["prefix"]
        write_branch(base,t,want,row,new,u)
    m,tape=restore(base,t)
    assert m["expect"]==want and m["initial_sha"]==meta["initial_sha"]
    assert m["row"]["station_alert"]["leg"]==watch.leg
    np.testing.assert_array_equal(tape["wall_log"][:round(cut*50)+1],t["wall_log"][:round(cut*50)+1])
    det=details(m["stats"],tape,sc,cut,"station_stall")
    assert det["prefix_sha"]==want["prefix"] and abs(det["trigger_s"]-cut)<1.e-7
    assert det["reason"]=="station_stall" and not det["ok"]
    checked,_,_=evaluate(sc,job,m,tape)
    assert not checked["ok"] and (checked["released"]==det["confirmed_end"])
    result["new_released"]=int(det["confirmed_end"])
    return result,dict(tag=j["tag"],prior=z["failure"],prior_released=int(z["released"]),
       previous_length_s=z["elapsed_s"],public_leg=int(watch.leg),last_progress_s=watch.last,
       station_m=watch.high,tail_sha=m["evidence"],**det)

def summary(results,key):
    rows=[r[0] for r in results]
    events=[r[1] for r in results if r[1] is not None]
    assert len(rows)==1168 and len(events)==sum(v["branch"] for v in rows)
    table(E/"screen.csv",rows)
    table(E/"branches.csv",events)
    groups=[]
    for g,m in sorted({(e["profile"],e["method"]) for e in rows}):
        subset=[e for e in rows if e["profile"]==g and e["method"]==m]
        groups.append(dict(profile=g,method=m,physical=len(subset),before=sum(v["prior_released"] for v in subset),
            after=sum(v["new_released"] for v in subset),additional_stops=sum(v["branch"] for v in subset),
            originally_successful=sum(v["prior_pass"] for v in subset),lost=sum(v["would_lose"] for v in subset)))
    table(E/"groups.csv",groups)
    proof=dict(lock=key,physical_cases=len(rows),triggers=len(events),
        prior_success=sum(e["prior_pass"] for e in rows),lost=sum(e["would_lose"] for e in rows),
        prior_failures=dict(Counter(v["prior"] for v in events)),
        before_unreleased=sum(not e["prior_released"] for e in rows),
        after_unreleased=sum(not e["new_released"] for e in rows),
        branch_released=sum(e["confirmed_end"] for e in events),branch_unsafe=sum(not e["safe"] for e in events),
        branch_nonzero=sum(e["nonzero_after_abort"] for e in events),
        peak_release_s=max(e["release_s"] or 0 for e in events),
        peak_coast_mm=max(e["post_trigger_mm"] for e in events),
        files={v.name:sha(v) for v in E.glob("*.csv")})
    write(E/"summary.json",proof)
    print(proof)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    parser.add_argument("--workers",type=int,choices=range(1,9),default=5)
    parser.add_argument("--smoke",action="store_true")
    args=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        key=verify()
        jobs=[]
        done=[]
        keys=dict(phase=sha(p.SPEC/"lock.json"),corner=sha(c.SPEC/"lock.json"))
        for group,j in sources():
            if args.smoke and j["tag"] not in ("P10_1114229__fresh_phase__1116104__X17P",
                 "P10_1114229__fresh_phase__1116104__X17C","P10_1129311__fresh_corner__1129701__X17P"):continue
            jobs.append((group,j,keys[group],key,args.verify))
        with ProcessPoolExecutor(args.workers) as pool:
            for r in pool.map(operate,jobs):
                done.append(r)
                if args.smoke:print(r)
                if len(done)%100==0:print(len(done),len(jobs))
        assert verify()==key
        if not args.smoke:summary(done,key)
