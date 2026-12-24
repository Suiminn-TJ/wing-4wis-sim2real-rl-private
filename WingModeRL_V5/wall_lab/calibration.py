"""Isolated, offline rigid-mount exercise. Fit uses neither kinematic truth nor the injected mount."""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from dataclasses import asdict
from functools import lru_cache
from unittest.mock import patch
import numpy as np
from common import load,sha,write,table
from v5_exam import series
from metrics import fields
from scenes import fixture
from ranger import Scan,Laser
from walls import WallMap
from wall_run import local_map
from plan_wall import W,SPEC as PRIMARY,TYPICAL,lookup
from surface_plan import verify as parent
from registry import LAB,REG,CAL_SEEDS
import study
from registration import calibrate,Qualification
from profile_wall import surface_sim
from study_wall import record
from audit_wall import verify_one
from surface import SurfaceFusion

HOME=W/"mount_trial"
SPEC=HOME/"spec"
OUT=HOME/"runs"
E=HOME/"evidence"
SAMPLES=dict(nominal=0.,right=-3.,left=3.,right5=-5.,left5=5.,absent=0.,parallel=0.)

def source_job(seed):
    return next(j for j in load(REG/"schedule.json") if j["stage"]=="calibration" and j["seed"]==seed)

@lru_cache(maxsize=5)
def source(seed):
    j=source_job(seed)
    m,t=study.read_data(j,sha(REG/"lock.json"))
    assert m["stats"]["ok"] and m["stats"]["released"] and j["scene"]=="CalLine"
    f=fields(t)
    # Only the simulated laser is placed using the archived physical trajectory.
    q=series(t)[1]
    pose=np.vstack([q[0],np.column_stack([f["x"],f["y"],f["yaw"]])])
    obs=fields(t,"decision")
    y=t["yaw_log"]
    public=np.column_stack([np.r_[obs["public_x"][0],f["pub_x"]],np.r_[obs["public_y"][0],f["pub_y"]],
                           y[:,1],y[:,12:14]])
    assert len(public)==len(pose)
    return public,pose,m["stats"]["elapsed_s"],m["evidence"]

def dataset(seed,group):
    pub,pose,elapsed,origin=source(seed)
    sc=lookup("CalLine")
    edges=fixture(sc).segments
    grid=local_map(sc)
    if group=="parallel":
        # Sensor-only observability counterexample. Keep the side walls and remove both end faces.
        edges=np.asarray(edges)
        edges=edges[abs(edges[:,1,0]-edges[:,0,0])>abs(edges[:,1,1]-edges[:,0,1])]
        grid=WallMap(edges)
    opt=dict(TYPICAL,drift_deg=SAMPLES[group])
    if group=="absent":opt["dropout"]=1.
    device=Laser(Scan(**opt),seed)
    for i in range(0,len(pub),5):device.emit(i,pose[i],edges)
    ticks,units=zip(*device.tape)
    ticks=np.array(ticks,dtype=int)
    units=np.asarray(units)
    result=calibrate(grid,pub,ticks,units)
    # Evaluation only, after the estimate is finalized.
    result.update(seed=seed,condition=group,source_sha=origin,source_s=elapsed,injected_deg=opt["drift_deg"],
        residual_deg=(result["calibrated_mount_deg"]-opt["drift_deg"]) if result["qualified"] else None)
    return result,dict(public=pub,ticks=ticks,units=units)

def identity():
    return dict(parent=parent(),files={s:sha(W/s) for s in ("registration.py","calibration.py")},
                settings=asdict(Qualification()),suites=SAMPLES)

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    jobs=[]
    for j in load(PRIMARY/"jobs.json"):
        if j["profile"]!="unknown_mount":continue
        assert j["method"]=="H" and j["sensor"]==dict(TYPICAL,drift_deg=3.) and not j["extrinsic"]
        source_seed=CAL_SEEDS[j["seed"]-994101]
        assert source_seed!=j["seed"]
        jobs.append(dict(j,method="JC",tag=j["tag"][:-1]+"JC",cal_seed=source_seed,
            cal_session=f"left_{source_seed}",compare=j["tag"][:-1]+"J"))
    assert len(jobs)==25
    manifest=dict(identity=identity(),source_seeds=CAL_SEEDS,jobs=jobs,
        question="Unknown +3 deg scanner mount with simultaneous public +/-3 deg. JC vs J with same dynamics, raw sensor and initial state.",
        observe="One independent 2.4 m route per matched sensor session. Use source wheel velocity, pose prior and simulated scan only.",
        diagnostics="Five angle settings x 5 calibration recordings plus 2 negative controls. Angle is scored only after fit.",
        validity="Same mount in source and task. A moving mount or different wheel/slip model is not covered.")
    write(SPEC/"lock.json",manifest)

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    return sha(SPEC/"lock.json")

def fit_all(key):
    rows=[]
    for seed in CAL_SEEDS:
        for name in SAMPLES:
            r,x=dataset(seed,name)
            p=HOME/"sessions"/f"{name}_{seed}"
            p.parent.mkdir(parents=True,exist_ok=True)
            n=p.with_suffix(".npz")
            m=p.with_suffix(".json")
            if not m.exists():
                tmp=n.with_suffix(".tmp")
                with tmp.open("wb") as f:np.savez_compressed(f,**x)
                tmp.replace(n)
                write(m,dict(key=key,result=r,evidence=sha(n)))
            z=load(m)
            assert key==z["key"] and r==z["result"] and sha(n)==z["evidence"]
            with np.load(n) as a:
                for k,v in x.items():np.testing.assert_array_equal(a[k],v)
            rows.append(dict(r,session=p.name,digest=z["evidence"]))
    table(E/"sessions.csv",rows)
    for g in SAMPLES:
        group=[r for r in rows if r["condition"]==g]
        print(g,Counter(r["reason"] for r in group),max((abs(r["residual_deg"]) for r in group if r["qualified"]),default=None))

def run_one(args):
    j,key=args
    cal=HOME/"sessions"/j["cal_session"]
    record_path=cal.with_suffix(".json")
    z=load(record_path)
    assert z["key"]==key and z["evidence"]==sha(cal.with_suffix(".npz"))
    fitted=z["result"]
    assert fitted["seed"]==j["cal_seed"]!=j["seed"]
    if not fitted["qualified"]:
        return dict(**{k:j[k] for k in ("tag","scene","seed","method")},ok=0,failure="calibration_rejected")
    j=dict(j,extrinsic={"yaw":fitted["calibrated_mount_deg"]},calibration_sha=sha(record_path))
    p=OUT/j["tag"]
    if not p.with_suffix(".json").is_file():
        with patch("study_wall.simulate",surface_sim):record(p,j,key)
    meta=load(p.with_suffix(".json"))
    assert meta["job"]==j and meta["registration"]==key and meta["evidence"]==sha(p.with_suffix(".npz"))
    with np.load(p.with_suffix(".npz")) as a:t=dict(a)
    assert study.physical(t)==meta["state_sha"] and study.array_sha(t["initial"])==meta["initial_sha"]
    r=verify_one(lookup(j["scene"]),dict(j,method="H"),meta,t,SurfaceFusion)
    print(j["tag"],r["failure"],r["released"])
    return dict(r,method="JC",estimated_mount_deg=fitted["calibrated_mount_deg"],independent_seed=j["cal_seed"],extra_s=fitted["source_s"])

def main(a):
    if a.demo:
        for name in SAMPLES:print(name,dataset(CAL_SEEDS[0],name)[0])
        return
    if a.freeze:freeze()
    key=verify()
    fit_all(key)
    if a.fit_only:return
    jobs=load(SPEC/"lock.json")["jobs"]
    with ProcessPoolExecutor(a.workers) as pool:
        results=list(pool.map(run_one,[(j,key) for j in jobs]))
    table(E/"trials.csv",results)
    print(Counter(r["failure"] for r in results))
    assert key==verify()
    write(E/"verification.json",dict(lock=key,n=len(results),sha=sha(E/"trials.csv"),
          sessions_sha=sha(E/"sessions.csv"),calibrations=len(SAMPLES)*5))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--workers",type=int,default=2,choices=range(1,7))
    p.add_argument("--fit-only",action="store_true")
    p.add_argument("--demo",action="store_true")
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
