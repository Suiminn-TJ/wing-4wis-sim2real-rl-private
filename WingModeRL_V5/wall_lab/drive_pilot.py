"""Exploratory ride-quality comparisons. Never used as independent confirmation."""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from common import table
import numpy as np
from metrics import fields
from sweep_run import make,lookup,E
from motion_shape import simulate
from study import array_sha

def contributions(t,z):
    f=fields(t)
    dt=f["dt"]
    v=t["qpos_qvel"][:,15:17]
    a=np.diff(np.vstack([t["initial"][15:17],v]),axis=0)/dt[:,None]
    j=np.r_[0.,np.linalg.norm(np.diff(a,axis=0),axis=1)/dt[1:]]
    weight=j*j*dt
    assert abs(np.sqrt(weight.sum()/dt[1:].sum())-z["jerk_rms_m_s3"])<1e-8
    times=f["time"]
    changes=np.flatnonzero(np.r_[False,np.diff(f["public_leg"])!=0])
    gap=np.min(np.abs(times[:,None]-times[changes]),axis=1) if len(changes) else np.full(len(dt),np.inf)
    near=gap<=1.+1e-9
    return dict(energy=weight.sum(),near=weight[near].sum(),near_fraction=weight[near].sum()/max(weight.sum(),1e-8),
                near_time_s=dt[near].sum(),peak_m_s3=j.max(),peak_s=times[j.argmax()],
                low_fraction=weight[np.linalg.norm(v,axis=1)<.07].sum()/max(weight.sum(),1.e-8))

def worker(work):
    name,seed,shape=work
    sc=lookup(name)
    j=make(name,seed,"R")
    row,z,t=simulate(sc,dict(j,shape=shape))
    if "shaping" in t:
        m=t["shaping"]
        assert np.isfinite(m).all() and np.max(np.hypot(m[:,7],m[:,8]))<=.3300001
        if np.any(m[:,0]==0):np.testing.assert_array_equal(m[m[:,0]==0,4:7],m[m[:,0]==0,7:10])
    keys=("ok","failure","released","elapsed_s","jerk_rms_m_s3","no_motion_s","min_clearance_m","slip_mean_m_s",
          "steering_total_deg","waypoint_max_m","dense_rms_m","max_constraint_deg","safe","collision","rapid_return_pairs")
    data=dict(scene=name,seed=seed,shape=shape,**{k:z[k] for k in keys},**contributions(t,z),init=array_sha(t["initial"]))
    print(name,shape,z["failure"],np.round([z["jerk_rms_m_s3"],z["no_motion_s"],z["elapsed_s"],*(1000*z[k] if z[k] is not None else np.nan for k in ("slip_mean_m_s","dense_rms_m"))],3))
    return data

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,7),default=3)
    p.add_argument("--quick",action="store_true")
    p.add_argument("--seed",type=int,default=972771)
    p.add_argument("--methods",nargs="+",choices=("original","fir","shaped","long","joint"),default=["original","fir","shaped"])
    a=p.parse_args()
    scenes=("P3",) if a.quick else ("P1","P2","P3","P4","P5","P6","P7","P8","P9","T7A","P10_978119","P10_881908")
    with ProcessPoolExecutor(a.workers) as pool:
        res=list(pool.map(worker,[(s,a.seed,k) for s in scenes for k in a.methods]))
    assert all(len(set(x["init"] for x in res if x["scene"]==s))==1 for s in scenes)
    if not a.quick:
        label="" if a.methods==["original","fir","shaped"] else "_"+"_".join(a.methods)
        table(E/("dev_ride_"+str(a.seed)+label+".csv"),res)
