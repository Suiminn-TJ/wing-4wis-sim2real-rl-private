"""Registered, resumable yaw compensation experiment. Writes only to its own directory."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import fcntl
from hashlib import sha256
import time
import numpy as np
from common import load, write, sha
from metrics import fields
from registry import REG, LAB, OUT, STAGES, create, scene, validate
from stimulus import inject
from v5_batch import query
from v5_exam import assess
from v5_task import Y
from drive import run

def array_sha(*arrays):
    h=sha256()
    for a in arrays:
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()

def physical(t):
    # Ignore only host timing. Numerically identical physical/actuation prefixes should match.
    ix=[i for i,k in enumerate(t["trace_columns"]) if k not in ("guard_ms","control_ms")]
    return array_sha(t["initial"],t["exam_delta_1e7"],t["qpos_qvel"],t["wheels"],t["trace"][:,ix],t["phase"],
                     t["mask"],t["decision"][:,:12])


def path_of(job):
    return OUT/job["stage"]/job["tag"]


def prev(job):
    return Y/"results/stress"/job["parent"]


def read_data(job,lock,full=True):
    p=path_of(job)
    meta=load(p.with_suffix(".json"))
    assert meta["job"]==job and meta["registration"]==lock
    if job.get("cal"):
        ref=OUT/"calibration"/job["cal"]
        assert meta["calibration_sha"]==sha(ref.with_suffix(".json"))
    t={}
    if meta.get("ref"):
        orig=prev(job)
        assert sha(orig.with_suffix(".npz"))==meta["ref"]
        if full:
            with np.load(orig.with_suffix(".npz")) as f:t=dict(f)
    if meta.get("evidence"):
        assert meta["evidence"]==sha(p.with_suffix(".npz"))
        if full:
            with np.load(p.with_suffix(".npz")) as f:t.update(dict(f))
    if full:
        assert physical(t)==meta["state_sha"]
    return meta,t


def reference(job,parent):
    p=prev(job)
    m=query(p,parent)
    with np.load(p.with_suffix(".npz")) as f:t=dict(f)
    return m,t


def run_job(work):
    job,lock,parent,check=work
    dest=path_of(job)
    mf=dest.with_suffix(".json")
    if mf.is_file():
        old,_=read_data(job,lock,False)
        return old["stats"]["failure"],"verified"
    if check:raise FileNotFoundError(mf)
    sc=scene(job["scene"])
    variant=job["method"]
    baseline=None
    if "parent" in job:
        baseline,b=reference(job,parent)
        fingerprint=physical(b)
        start=bytearray(b["initial"].tobytes())
        assert job["profile"]==baseline["metrics"]["profile"]==baseline["profile"]
        assert job["config"]==load(Y/"protocol/profiles.json")[job["profile"]]
        if variant=="base" and job["stage"]!="replication":
            write(mf,dict(job=job,registration=lock,ref=baseline["trace_sha"],stats=baseline["metrics"],
                          state_sha=fingerprint,initial_sha=array_sha(b["initial"]),mode="archive"))
            return baseline["metrics"]["failure"],"archive"
        del b
    cal_hash=None
    prior=0.
    if job.get("cal"):
        src=OUT/"calibration"/job["cal"]
        rec=load(src.with_suffix(".json"))
        assert rec["registration"]==lock and rec["job"]["seed"]!=job["seed"]
        assert rec["evidence"]==sha(src.with_suffix(".npz"))
        assert rec["stats"]["ok"] and rec["row"]["observer"]["accepted"]>0
        prior=rec["row"]["observer"]["final_deg"]
        cal_hash=sha(src.with_suffix(".json"))
    with inject(job.get("stim")):
        row,t=run(sc,job["config"],job["seed"],variant,prior_deg=prior)
    z=assess(sc,row,t)
    sig=physical(t)
    if baseline is not None:
        assert start==t["initial"].tobytes()
        if variant=="base":
            assert sig==fingerprint and z["failure"]==baseline["metrics"]["failure"],job["tag"]
    ref=None
    if baseline is not None and sig==fingerprint:
        ref=baseline["trace_sha"]
        # Use the registered raw file for unchanged runs. Keep new diagnostic channels.
        keep={k:v for k,v in t.items() if k.startswith(("yaw_","ctrl_")) or k=="control_pose"}
        keep["decision"]=t["decision"]
        keep["trace"]=t["trace"]
    else:
        keep=dict(t)
        # The fixed-OMNI controller never consumes the 270-vector. All verdict inputs are retained.
        if z["ok"] and job["stage"]!="replication":
            keep.pop("obs",None)
    dest.parent.mkdir(parents=True,exist_ok=True)
    tmp=dest.with_suffix(".tmp")
    with tmp.open("wb") as f:np.savez_compressed(f,**keep)
    archive=dest.with_suffix(".npz")
    tmp.replace(archive)
    rec=dict(job=job,registration=lock,stats=z,row=row,evidence=sha(archive),ref=ref,calibration_sha=cal_hash,
             state_sha=sig,initial_sha=array_sha(t["initial"]),mode="fresh")
    write(mf,rec)
    return z["failure"],"fresh"


def main(args):
    if args.prepare:create()
    ident=validate()
    parent=load(REG/"lock.json")["parent"]
    jobs=load(REG/"schedule.json")
    print("Sealed",ident,dict(Counter(q["stage"] for q in jobs)))
    if args.prepare_only:return
    outputs=Counter()
    tic=time.monotonic()
    with ProcessPoolExecutor(args.workers) as pool:
        for stage in STAGES:
            todo=[j for j in jobs if j["stage"]==stage and (not args.stage or stage in args.stage)]
            if not todo:continue
            if args.limit:todo=todo[:args.limit]
            counts=Counter()
            for i,(reason,kind) in enumerate(pool.map(run_job,((j,ident,parent,args.check) for j in todo)),1):
                counts[reason]+=1
                outputs[kind]+=1
                if i%25==0 or i==len(todo):
                    print(stage,i,"/",len(todo),dict(counts),round(time.monotonic()-tic,1),flush=True)
            assert validate()==ident
    print(dict(outputs))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--prepare",action="store_true")
    p.add_argument("--prepare-only",action="store_true")
    p.add_argument("--workers",type=int,default=6,choices=range(1,9))
    p.add_argument("--stage",nargs="+",choices=STAGES)
    p.add_argument("--limit",type=int)
    p.add_argument("--check",action="store_true")
    # Lock the runner itself, no PID or temporary lock files.
    with open(__file__) as guard:
        fcntl.flock(guard.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
