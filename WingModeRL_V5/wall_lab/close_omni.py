"""Close only pre-existing A/F pairs on the two registered evaluation cohorts and core.

A is the same OMNI control with command smoothing disabled. No parameter search,
other controllers, other stages, training, new routes or resampling are allowed.
The frozen callers below validate the original experiment and plan hashes.
"""
import argparse,fcntl,time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from common import sha,load,objhash
import ride_spec as ride
import ride_study as ride_lab
import flow_spec as flow
import flow_study as flow_lab

LOCKS={ride.PRIMARY:"623ced8bead47e099c2b603b770df62473969fff9afef2dfee81f46fa2b34099",
       flow.NEW:"de689f34f0c1bdc16dba4b42b10c108439c1dc214c476b101a2321dfe69134d8"}
LOCKS[ride.FIXED]=LOCKS[ride.PRIMARY]
ARMS=("A","F")
OUT=ride.W/"frozen"

def versions():
    left,right=ride.verify(),flow.verify()
    assert LOCKS=={ride.PRIMARY:left,ride.FIXED:left,flow.NEW:right}
    assert ride.QUALITY==("no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s")
    return [left,right]

def cohorts():
    a=[q for q in ride.jobs() if q["stage"] in (ride.PRIMARY,ride.FIXED)]
    b=[q for q in flow.jobs() if q["stage"]==flow.NEW]
    assert Counter(q["stage"] for q in a+b)=={ride.PRIMARY:150,ride.FIXED:40,flow.NEW:150}
    sets=[]
    for module,group in ((ride,ride.PRIMARY),(flow,flow.NEW)):
        paths={module.plans()[module.family(q)]["path"] for q in a+b if q["stage"]==group}
        assert len(paths)==30
        sets.append(paths)
    assert not sets[0]&sets[1]
    return a+b

def modules(q):
    return (flow,flow_lab) if q["stage"]==flow.NEW else (ride,ride_lab)

def paths(q):
    _,lab=modules(q)
    return [lab.receipt(q,m) for m in ARMS]

def work(q):
    stage=q["stage"]
    key=LOCKS[stage]
    if stage==ride.FIXED:
        assert q["methods"]==list(ARMS)
        return ride_lab.process((q,key,False,False,False))
    if stage!=flow.NEW:raise AssertionError("sealed primary data missing")
    doc=flow.plans()[flow.family(q)]
    sc=flow.original(q)
    outcome=[]
    first=ref=None
    for m in ARMS:
        unit=doc["units"][m]
        assert unit["origin"]=="new" and unit["filtered"]==(m=="F") and not unit["servo"]
        assert objhash(sc)==unit["plan"]
        row,t=flow_lab.run_one(q,m,sc,unit,first,ref,key,False,False)
        if m=="A":first,ref=row,t
        assert row["initial_sha"]==first["initial_sha"] and row["first_scan"]==first["first_scan"]
        outcome.append((m,row["failure"],row["elapsed_s"]))
    return outcome

def close(workers):
    print("sealed",versions(),flush=True)
    cases=cohorts()
    missing=[q for q in cases if any(not p.exists() for p in paths(q))]
    assert all(q["stage"]!=ride.PRIMARY for q in missing)
    for q in missing:
        mod,lab=modules(q)
        for m,p in zip(ARMS,paths(q)):
            if p.exists():continue
            path=(lab.path if mod is flow else lab.file)(q,m)
            if path.with_suffix(".json").exists() or path.with_suffix(".npz").exists():
                raise FileExistsError("Orphaned recording requires inspection before running "+str(p))
    print(len(cases),"pairs, missing arms",Counter((q["stage"],m) for q in missing
          for m,p in zip(ARMS,paths(q)) if not p.exists()),flush=True)
    if not missing:return
    start=time.monotonic()
    with ProcessPoolExecutor(workers) as pool:
        for n,x in enumerate(pool.map(work,missing),1):
            if n%10==0 or n==len(missing):print(n,len(missing),round(time.monotonic()-start,1),flush=True)
    assert all(p.is_file() for q in cases for p in paths(q))
    assert versions()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=6)
    a=p.parse_args()
    with open(ride_lab.__file__) as f,open(flow_lab.__file__) as g:
        for target in (f,g):fcntl.flock(target,fcntl.LOCK_EX|fcntl.LOCK_NB)
        close(a.workers)
