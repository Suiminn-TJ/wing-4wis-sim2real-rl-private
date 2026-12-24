"""One simulated rotating sensor, one isolated process. Forecast, control, physics and release are locked."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from collections import Counter
import argparse
import numpy as np
from common import sha,table
import wall_run
import profile_wall
from plan_wall import new_job,TYPICAL,MOUNT,EXTRINSIC,E,lookup
from sweep import TimedFusion
from sweep_sensor import SweepingLaser

def make(name,sd,method,group="rolling",deg=-3.,*,stage="development",lag=100,direction=1,kind="constant",nuisance=None):
    stim=dict(kind=kind,deg=deg) if kind else None
    job=new_job(group,name,sd,method,stim,stage=stage)
    # Cadence=1 requests all physical poses for the simulator, not 50 Hz sweeps.
    job.update(sensor={**TYPICAL,**MOUNT,"cadence":1,"lag_ms":lag,**(nuisance or {})},
               extrinsic=EXTRINSIC,direction=direction)
    return job

def simulate(sc,j):
    assert j["method"] in ("G","U","R")
    inst=j["method"]=="G"
    correct=j["method"]=="R"
    f=[]
    def sensor(*a):
        return SweepingLaser(*a,direction=j["direction"],instant=inst)
    def receiver(*args,**kwargs):
        fit=TimedFusion(*args,direction=j["direction"],deskew=correct,**kwargs)
        f.append(fit)
        return fit
    # Patch the isolated adapters in memory, never the original robot or physical scene.
    with patch.object(wall_run,"Laser",sensor),patch.object(profile_wall,"SurfaceFusion",receiver):
        row,m,t=profile_wall.surface_sim(sc,j)
    unit,=f
    t["sweep_coverage"]=np.array(unit.coverage,dtype=np.int32).reshape((-1,4))
    w=t["wall_log"]
    assert np.all((w[w[:,29]==1,0]-w[w[:,29]==1,13])<=10)
    row["alignment"].update(sweep="instant" if inst else "compensated" if correct else "raw",
                            ray_ms_p95=float(np.percentile(t["wall_clock_ns"][5::5,0]*1.e-6,95)))
    return row,m,t

def pilot(j):
    import sweep_audit
    from study import physical,array_sha
    sc=lookup(j["scene"])
    r,z,t=simulate(sc,j)
    meta=dict(job=j,stats=z,row=r,initial_sha=array_sha(t["initial"]),state_sha=physical(t),evidence=None)
    v=sweep_audit.check_one(sc,j,t,meta)
    print(j["tag"],v["failure"],z["released"],round(v["yaw_rms_used_deg"],3),round(v["used_xy_rms_mm"],2),
          v["valid_scan_age_max_ms"],round(v["motion_during_scan_deg"],2))
    return v

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=3,choices=range(1,7))
    p.add_argument("--quick",action="store_true")
    a=p.parse_args()
    tasks=[]
    for name in (("P1",) if a.quick else ("P1","P4","P7","P8","P9","T7A","P10_978119")):
        tasks.extend(make(name,972677,m) for m in ("G","U","R"))
    for lag in (120,140):tasks.append(make("P3",972678,"R","lag"+str(lag),deg=3.,lag=lag))
    with ProcessPoolExecutor(a.workers) as pool:trials=list(pool.map(pilot,tasks))
    if not a.quick:table(E/"dev_sweep.csv",trials)
    print(Counter(v["failure"] for v in trials))
