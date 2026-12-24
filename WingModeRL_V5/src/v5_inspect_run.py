"""Development-only smoke suite; uses different initial conditions than the locked evaluation."""
import argparse, os, numpy as np
from concurrent.futures import ProcessPoolExecutor,as_completed
from common import write, load, ROOT
from v5_run import episode,task
from run_case import save
from v5_plan import compile_task
from v5_task import Y
from metrics import fields,evaluate

def run(args):
    n,m,sd,where,profile=args
    sc=compile_task(task(n))
    out=where/f"{n}_{m}_{sd}"
    if not out.with_suffix(".json").exists():
        row,d=episode(sc,load(ROOT/"protocol/profiles.json")[profile],sd,m)
        save(out,row,d)
        write(out.with_suffix(".scene.json"),sc)
    else:
        row=load(out.with_suffix(".json"))
        sc=load(out.with_suffix(".scene.json"))
        with np.load(out.with_suffix(".npz")) as t:d=dict(t)
    f=fields(d)
    z,legs=evaluate(row,d,sc)
    message=f"{n} {m} {sd} {z['failure']} t={z['elapsed_s']:.2f} leg={int(f['public_leg'][-1])}/{len(sc['legs'])} RMS={1000*z['order_cte_rms_m']:.1f}mm min={1000*z['min_clearance_m']:.1f}mm still={z['no_motion_s']:.2f} J={z['jerk_rms_m_s3']:.1f} flips={z['switches']} yaw={np.degrees(f['yaw'][-1]):.2f}"
    if (Y/"src/v5_exam.py").is_file():
        from v5_exam import assess
        z=assess(sc,row,d)
        message+=f" V5={z['failure']} err={z.get('max_constraint_deg',-1):.2f}°"
    return message

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("cases",nargs="+")
    p.add_argument("--workers",type=int,default=6)
    p.add_argument("--out",required=True)
    p.add_argument("--profile",default="D2")
    p.add_argument("--methods",default="V5-OMNI")
    p.add_argument("--start",default=900011,type=int)
    p.add_argument("--count",default=1,type=int)
    a=p.parse_args()
    where=Y/"work"/a.out
    where.mkdir(parents=True,exist_ok=True)
    jobs=[(s,m,sd,where,a.profile) for s in a.cases for m in a.methods.split(",") for sd in range(a.start,a.start+a.count)]
    with ProcessPoolExecutor(a.workers) as pool:
        for f in as_completed([pool.submit(run,x) for x in jobs]):
            print(f.result(),flush=True)
