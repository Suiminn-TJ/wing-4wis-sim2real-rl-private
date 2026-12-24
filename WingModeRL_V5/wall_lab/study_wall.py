"""Recoverable closed-loop simulation. Records immutable recipe, evidence hashes and the complete exam tape."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse
import fcntl
import time
import numpy as np
from common import load,write,sha
from v5_exam import assess
from v5_run import episode
from study import array_sha,physical
from stimulus import inject
from supplement import synchronized
from wall_run import run_wall
from plan_wall import (W,OUT,SPEC,LAB,verify,seal,lookup,scoring,METHODS,WITH_RAYS,
                       BASIC,TYPICAL,canonical,MOUNT,EXTRINSIC)

def path(j):
    return LAB/j["use"] if "use" in j else OUT/j["stage"]/j["tag"]

def read(j,key,full=True):
    p=path(j)
    h=p.with_suffix(".json")
    meta=load(h)
    if "use" in j:
        assert sha(h)==j["source_sha"] and not meta.get("ref")
        for k in ("scene","seed","config","stim","method"):assert j[k]==meta["job"][k]
    else:
        assert meta["job"]==j and meta["registration"]==key
    n=p.with_suffix(".npz")
    assert sha(n)==meta["evidence"]
    t={}
    if full:
        with np.load(n,allow_pickle=False) as a:t=dict(a)
        assert array_sha(t["initial"])==meta["initial_sha"] and physical(t)==meta["state_sha"]
    return meta,t

def simulate(sc,j):
    cfg,seed,m=j["config"],j["seed"],j["method"]
    if m in WITH_RAYS:
        row,tape=run_wall(sc,cfg,seed,METHODS[m],stim=j.get("stim"),
                          sensor=j["sensor"],extrinsic=j["extrinsic"])
    else:
        with inject(j.get("stim")):
            if m in ("F","S"):row,tape=synchronized(sc,cfg,seed,m)
            elif m=="N":row,tape=episode(scoring(sc,cfg),cfg,seed,"V5-OMNI")
            else:raise KeyError(m)
    metrics=assess(scoring(sc,cfg),row,tape)
    # The fixed executor does not consume the PPO vector. Keep it for failed attempts.
    if metrics["ok"]:tape.pop("obs",None)
    return row,metrics,tape

def record(p,j,key):
    sc=lookup(j["scene"])
    row,z,t=simulate(sc,j)
    p.parent.mkdir(parents=True,exist_ok=True)
    n=p.with_suffix(".npz")
    temp=p.with_suffix(".tmp")
    with temp.open("wb") as f:np.savez_compressed(f,**t)
    temp.replace(n)
    meta=dict(job=j,registration=key,stats=z,row=row,evidence=sha(n),state_sha=physical(t),initial_sha=array_sha(t["initial"]))
    write(p.with_suffix(".json"),meta)
    return meta

def worker(work):
    j,key,mode=work
    p=path(j)
    if mode=="smoke":
        p=W/"scratch"/("preflight_"+j["tag"])
        meta=record(p,j,key)
        with np.load(p.with_suffix(".npz")) as a:assert physical(dict(a))==meta["state_sha"]
        kind="dev"
    elif "use" in j or p.with_suffix(".json").exists():
        meta,_=read(j,key,False)
        kind="linked" if "use" in j else "verified"
    elif mode=="verify":raise FileNotFoundError(p)
    else:
        meta=record(p,j,key)
        kind="new"
    return kind,meta["stats"]["failure"],meta["initial_sha"]

def smoke():
    cases=[("P3","S"),("P3","H"),("P3","N"),("P7","H"),("P9","W"),("P8","Y"),
           ("P1","H"),("P10_936503","H"),("T7A","H"),("P9","H")]
    for k,(name,m) in enumerate(cases):
        j=canonical("dev",name,0,m,"smoke")
        j["seed"]=972613
        j["tag"]=j["tag"].replace("994101","972613")+"_"+str(k)
        if k in (2,3):
            j["config"]=dict(layer="D3")
            if m=="H":j["sensor"]={}
        if k==5:j["stim"]["kind"]="rotated_map"
        if k==6:j.update(sensor={**MOUNT,**TYPICAL},extrinsic=EXTRINSIC)
        if k==8:j.update(config={**BASIC,"pose_ms":140})
        yield j

def main(a):
    if a.freeze:seal()
    if a.action=="smoke":
        key="dev"
        tasks=list(smoke())
    else:
        key=verify()
        tasks=[j for j in load(SPEC/"jobs.json") if (not a.stage or j["stage"] in a.stage)
               and (not a.profile or j["profile"] in a.profile)]
    if not tasks:raise ValueError("unknown subset")
    if a.limit:tasks=tasks[:a.limit]
    print(key,len(tasks),Counter(j["profile"] for j in tasks))
    if a.action=="spec":return
    ini={}
    counts=Counter()
    results=Counter()
    since=time.monotonic()
    with ProcessPoolExecutor(a.workers) as pool:
        for i,(j,(kind,failure,digest)) in enumerate(zip(tasks,pool.map(worker,((j,key,a.action) for j in tasks))),1):
            match=j["tag"].rsplit("__",1)[0]
            assert ini.setdefault(match,digest)==digest,match
            counts[kind]+=1
            results[failure]+=1
            if a.action=="smoke":print(j["tag"],failure)
            if i%25==0 or i==len(tasks):
                print(i,"/",len(tasks),j["profile"],dict(counts),round(time.monotonic()-since,1))
    if a.action!="smoke":assert verify()==key
    print("Finished",dict(results))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--action",choices=("run","verify","spec","smoke"),default="run")
    p.add_argument("--stage",nargs="+")
    p.add_argument("--profile",nargs="+")
    p.add_argument("--limit",type=int)
    p.add_argument("--workers",type=int,choices=range(1,9),default=6)
    p.add_argument("--freeze",action="store_true")
    with open(__file__) as guard:
        fcntl.flock(guard.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
