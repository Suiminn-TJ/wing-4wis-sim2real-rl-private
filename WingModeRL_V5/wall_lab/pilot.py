"""Exploration only. Development seeds are not used for locked trials."""
import argparse
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,write,table
from v5_prepare import sensed_scene
from v5_exam import assess
from registry import scene
from wall_run import run_wall
from metrics import fields
from walls import DEG

W=Path(__file__).resolve().parent
PLANS={"yaw":({},{}),"map":({},{}),"step":({},{}),"noise":({},dict(noise_mm=5.,dropout=.2)),
 "late":(dict(pose_ms=80),dict(lag_ms=60)), "out":({},dict(blackout_s=4.)),
 "blind":({},dict(blind_deg=140,noise_mm=3.)), "age":(dict(pose_ms=140),{}),"d3":(dict(layer="D3"),{}),
 "base":({},{}),"yaw5":({},{}),"mount":({},dict(drift_deg=3.)),
 "clutter":({},dict(noise_mm=9,dropout=.15,blind_deg=80)),"none":({},dict(dropout=1.))}
DEV=("P1","P3","P4","P7","P8","T7A","P10_881908","P10_881907","P9")
def trial(job):
    plan,name,method,seed=job
    cfg,scan=PLANS[plan]
    cfg={"layer":"D2p",**cfg}
    sc=scene(name)
    kind={"map":"rotated_map","step":"jump"}.get(plan,"constant")
    deg=(5 if plan=="yaw5" else 3)*(1 if seed%2 else -1)
    stim=None if plan=="base" else dict(kind=kind,deg=deg)
    r,t=run_wall(sc,cfg,seed,method,stim=stim,sensor=scan)
    if cfg["layer"]=="D3":sc=sensed_scene(sc["input"],sc)
    m=assess(sc,r,t)
    log=t["wall_log"]
    a=log[log[:,12]>=0]
    from collections import Counter
    events=Counter(r["alignment"]["signals"][int(x)] for x in a[:,14])
    f=fields(t)
    true=np.degrees(np.angle(np.exp(1j*(f["pub_yaw"]-f["yaw"]))))
    x=dict(plan=plan,name=name,method=method,seed=seed,failure=m["failure"],ok=m["ok"],time=m["elapsed_s"],
         yaw=m["max_constraint_deg"],goal=m["goal_yaw_deg"],lat=m["dense_rms_m"],release=m["released"],
         stopped=m["protect_stop"],safe=m["safe"],abort=m["abort_reason"],gap=1000*m["min_clearance_m"],
         sensed_yaw_peak=max(abs(true)),sensed_yaw_rms=np.sqrt(np.mean(true**2)),
         xyerr=np.hypot(f["pub_x"]-f["x"],f["pub_y"]-f["y"]).max()*1000,
         overlap=events["overlap"],dropped=len(a)-events["valid"]-events["overlap"],wall_ms=r["alignment"]["wall_ms_p95"],ray_ms=r["alignment"]["ray_ms_p95"],
         frame=r["alignment"]["map_rotation_deg"],wall_s=r["elapsed_wall_s"])
    d=W/"scratch"/(f"{plan}_{name}_{seed}_{method}")
    d.parent.mkdir(exist_ok=True,parents=True)
    np.savez_compressed(d.with_suffix(".npz"),wall_log=log,trace=t["trace"],trace_columns=t["trace_columns"],
                 ray_tick=t["ray_tick"],ray_units=t["ray_units"],wheels=t["wheels"],qpos_qvel=t["qpos_qvel"])
    return x

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("--plans",nargs="+",choices=PLANS,default=["yaw"])
    p.add_argument("--routes",nargs="+",choices=DEV,default=DEV)
    p.add_argument("--methods",nargs="+",choices=("fused","bearing","hybrid"),default=("fused",))
    p.add_argument("--seeds",type=int,nargs="+",default=[972601])
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    assert a.label.isalnum()
    with ProcessPoolExecutor(a.workers) as pool:
        jobs=[(k,n,m,s) for k in a.plans for n in a.routes for m in a.methods for s in a.seeds]
        rows=[]
        for x in pool.map(trial,jobs):
            rows.append(x)
            print(x["name"],x["plan"],x["method"],x["failure"],np.round([x[k] for k in ("time","yaw","goal","gap","xyerr","sensed_yaw_peak","frame","wall_s")],3),x["release"],x["dropped"])
        table(W/"evidence"/("dev_"+a.label+".csv"),rows)
