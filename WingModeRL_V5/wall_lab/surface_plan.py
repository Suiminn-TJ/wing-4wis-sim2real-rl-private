"""Prospective surface continuity trial. The original H failure set stays separate from this test."""
from collections import Counter
from functools import lru_cache
from pathlib import Path
from common import load,write,table,sha,objhash
from v5_cases import random_task
from v5_prepare import disk_bound,PROTOCOL
from v5_task import Rejection
from v5_plan import compile_task
from registry import session_sign,REG
import supplement
import plan_wall as h

W=h.W
BASE=W/"surface_trial"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
SEEDS=tuple(range(1000801,1000806))
CODE=("surface_plan.py","surface.py","profile_wall.py","robustness.py")
NEW=("check_yaw","check_map","check_nominal")

def identity():
    return dict(control=h.verify(),code={k:sha(W/k) for k in CODE})

def unseen():
    paths={objhash(load(f)["raw_xy"]) for root in (PROTOCOL,REG,supplement.P,h.SPEC)
        for f in (root/"scenes").glob("*.json")}
    for lo,n in ((910001,10),(881900,30)):
        paths.update(objhash(random_task(i)["path"]) for i in range(lo,lo+n))
    cases={}
    log=[]
    i=998000
    while len(cases)<30:
        seed=i
        raw=random_task(i)
        i+=1
        bound=disk_bound(raw)
        status="accepted"
        if objhash(raw["path"]) in paths:status="duplicate"
        elif bound<.05:status="disk"
        else:
            try:sc=compile_task(raw)
            except Rejection as exc:status=exc.record["code"]
        log.append(dict(seed=seed,decision=status,bound_m=bound,raw=raw))
        if status=="accepted":
            paths.add(objhash(raw["path"]))
            cases[sc["id"]]=sc
    return cases,log

def jobs(cases):
    # Reuse exact comparator files by logical tag, with digest verification in the parent's registered reader.
    for old in load(h.SPEC/"jobs.json"):
        if old["stage"]=="heldout" or old["method"]!="H":continue
        yield dict(old,reference=True)
        yield dict(old,method="J",tag=old["tag"][:-1]+"J")
    for profile,kind in zip(NEW,("constant","rotated_map",None)):
        for name in cases:
            for i,sd in enumerate(SEEDS):
                stim={"kind":kind,"deg":3*session_sign(i)} if kind else None
                # S addresses incremental value of the external cue, H isolates the estimator change.
                for m in (("S","H","J") if kind=="constant" else ("S","J")):
                    j=h.new_job(profile,name,sd,m,stim,stage="confirm")
                    if m=="J":j.update(sensor=h.TYPICAL,extrinsic={})
                    yield j

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    digest=identity()
    bank,log=unseen()
    todo=list(jobs(bank))
    assert len({x["tag"] for x in todo})==len(todo)==2370
    key=dict(identity=digest,selection="30 first geometry-qualified independent draws, no acceptance using controller performance",
       criteria="Original 1 ms truth and native rules, monitor stop is a failed task. No thresholds or retries changed.",
       primary="check_yaw: J vs H and J vs S. check_nominal and check_map: J vs S. No prior bias estimate.",
       comparisons="Same H inputs. J rejects chords without evidence from both halves before calling the unchanged fit.",
       regression="All non-holdout H combinations. The 10 known tight starts include development cases.",
       bootstrap="10,000 crossed paired replicates by route and shared seed. For fixed tasks resample five-seed batches.",
       total=len(todo),linked=sum("reference" in x for x in todo),seeds=SEEDS,selected=list(bank),
       stages=dict(Counter(j["stage"] for j in todo)))
    SPEC.mkdir(parents=True)
    write(SPEC/"draws.json",log)
    for name,sc in bank.items():write(SPEC/"scenes"/(name+".json"),sc)
    write(SPEC/"jobs.json",todo)
    table(SPEC/"jobs.csv",[{k:j.get(k) for k in ("scene","profile","seed","method","tag","stage","reference")} for j in todo])
    key["entries"]={p.relative_to(SPEC).as_posix():sha(p) for p in SPEC.rglob("*") if p.is_file()}
    write(SPEC/"lock.json",key)

def verify():
    key=load(SPEC/"lock.json")
    assert key["identity"]==identity()
    for f,v in key["entries"].items():assert sha(SPEC/f)==v,f
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=72)
def lookup(name):
    q=SPEC/"scenes"/(name+".json")
    return load(q) if q.is_file() else h.lookup(name)

def path(j):
    return OUT/j["stage"]/j["tag"]
