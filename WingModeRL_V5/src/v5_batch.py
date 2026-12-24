"""A one-pass, resumable, hash-checked experiment. No read/write calls to hardware."""
from __future__ import annotations
from concurrent.futures import ProcessPoolExecutor,as_completed
from datetime import datetime,timezone
import argparse,csv,traceback,os,io,sys,time
from functools import lru_cache
import numpy as np
from common import write,load,table,sha,plain
from v5_task import Y
from v5_prepare import PROTOCOL,verify
from v5_run import episode
from v5_exam import assess
from pathlib import Path
import json

STAGES=("nominal","regression","stress","sensing")

def jobs(root=PROTOCOL):
    with (root/"jobs.csv").open(encoding="utf-8-sig") as f:
        return [dict(q,seed=int(q["seed"])) for q in csv.DictReader(f)]

@lru_cache(maxsize=40)
def read(p):return load(p)

def utc():return datetime.now(timezone.utc).isoformat(timespec="seconds")

def query(path,lock):
    jf=path.with_suffix(".json")
    raw=path.with_suffix(".npz")
    if jf.is_file():
        r=load(jf)
        if r["protocol"]!=lock or sha(raw)!=r["trace_sha"] or r["tag"]!=path.name:
            raise ValueError(f"Cannot reuse mismatched evidence {jf}")
        return r


def execute(arg):
    job,root,dest,lock=arg
    out=dest/job["stage"]/job["tag"]
    old=query(out,lock)
    if old:return old["metrics"]["failure"],0.,True
    try:
        start=utc()
        sc=read(root/job["source"])
        profile=read(root/"profiles.json")[job["profile"]]
        data,tape=episode(sc,profile,job["seed"],job["method"])
        m=assess(sc,data,tape)
        assert m["truth_period_ms"]==1 and m["controller_masked"]==0
        m.update(job)
        # Write once across the WSL mount. Json is the commit marker for a complete pair.
        out.parent.mkdir(exist_ok=True,parents=True)
        stream=io.BytesIO()
        np.savez_compressed(stream,**tape)
        f=out.with_suffix(".npz")
        tmp=out.with_suffix(".npz.tmp")
        if f.exists():
            # Interrupted attempt: preserve an orphan unless it matches the *entire* stream.
            if f.read_bytes()!=stream.getbuffer():
                spare=dest/"orphans"/(out.name+"-"+str(time.time_ns())+".npz")
                spare.parent.mkdir(exist_ok=True,parents=True)
                f.rename(spare)
        tmp.write_bytes(stream.getbuffer())
        tmp.replace(f)
        r=dict(**job,protocol=lock,started=start,completed=utc(),trace_sha=sha(f),
               outcome=data["outcome"],metrics=m,events=data["events"],selection=data.get("selection",[]),
               examiner_final_state=data["examiner_final_state"])
        write(out.with_suffix(".json"),r)
        return m["failure"],data["elapsed_wall_s"],False
    except Exception:
        error=dest/"errors"/(job["tag"]+"_"+str(time.time_ns())+".json")
        write(error,dict(job=job,utc=utc(),error=traceback.format_exc()))
        raise


def batch(root,dest,stages,workers,limit=None):
    lock=verify(root)
    dest.mkdir(parents=True,exist_ok=True)
    spec=dest/"protocol.sha256"
    if spec.exists() and spec.read_text().strip()!=lock:raise ValueError("Choose a fresh output folder")
    spec.write_text(lock+"\n")
    print("Protocol",lock,"destination",dest,"workers",workers,flush=True)
    ready=jobs(root)
    with (dest/"progress.log").open("a",encoding="utf-8") as f:
        def log(*args):
            msg=" ".join(str(v) for v in (utc(),*args))
            f.write(msg+"\n")
            f.flush()
            print(msg,flush=True)
        for stage in stages:
            tasks=[(q,root,dest,lock) for q in ready if q["stage"]==stage][:limit]
            tic=time.perf_counter()
            log(stage,"begin",len(tasks))
            count=skipped=0
            bad={}
            with ProcessPoolExecutor(max_workers=workers) as pool:
                futures={pool.submit(execute,it):it[0] for it in tasks}
                for future in as_completed(futures):
                    try:outcome,duration,reused=future.result()
                    except BaseException:
                        for ft in futures:ft.cancel()
                        log(stage,"runner_error",futures[future]["tag"])
                        raise
                    count+=1
                    skipped+=int(reused)
                    if outcome!="success":bad[outcome]=bad.get(outcome,0)+1
                    if count in (1,5,10,len(tasks)) or count%25==0:
                        sec=time.perf_counter()-tic
                        log(stage,f"{count}/{len(tasks)}","reused",skipped,"elapsed",round(sec,2),"nonpasses",bad)
            if verify(root)!=lock:raise ValueError("Changed experiment identity")
            log(stage,"complete",count,"reused",skipped,"wall",round(time.perf_counter()-tic,2))
    return 0


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--out",type=Path,default=Y/"results")
    p.add_argument("--workers",type=int,default=7)
    p.add_argument("--stage",choices=STAGES+("all",),default="all")
    p.add_argument("--limit",type=int)
    a=p.parse_args()
    if not 1<=a.workers<=12:raise ValueError("Use 1-12 processes")
    import fcntl
    a.out.mkdir(parents=True,exist_ok=True)
    with (a.out/"batch.lock").open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        batch(a.protocol,a.out,STAGES if a.stage=="all" else [a.stage],a.workers,a.limit)
