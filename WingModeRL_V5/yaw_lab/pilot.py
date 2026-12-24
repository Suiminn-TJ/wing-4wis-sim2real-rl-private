"""Development data only. Disjoint seeds, no contact with the registered output directory."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from common import load, table
from run_case import save
from v5_task import Y
from v5_run import episode
from v5_exam import assess
from v5_prepare import verify,PROTOCOL

LAB=Path(__file__).resolve().parent
DEV=("P1","P4","P7","P8","P3","P10_881908","T7A")
def trial(job):
    variant, scene, seed, yaw, name=job
    sc=load(PROTOCOL/"scenes"/(scene+".json"))
    profile=dict(layer="D2p",yaw_deg=yaw)
    deg=("%g"%yaw).replace(".","p")
    p=LAB/"scratch"/name/f"{scene}_{seed}_Y{deg}_{variant}"
    if p.with_suffix(".json").exists():
        return load(p.with_suffix(".json"))["metrics"]
    if variant=="base":
        row,tape=episode(sc,profile,seed,"V5-OMNI")
    else:
        from drive import run
        row,tape=run(sc,profile,seed,variant)
    z=assess(sc,row,tape)
    m=dict(scene=scene,seed=seed,deg=yaw,variant=variant,reason=z["failure"],time=z["elapsed_s"],
        theta=z["max_constraint_deg"],goal=z["endpoint_error_deg"],
        rms=1000*z["dense_rms_m"] if z["dense_rms_m"] is not None else None,
        gap=z["min_clearance_m"]*1000,jerk=z["jerk_rms_m_s3"],released=z["released"])
    if "yaw_log" in tape:
        m.update(beta=tape["yaw_log"][-1,3],first=row["observer"]["first_s"])
    row.update(metrics=m)
    save(p,row,tape)
    return m

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("variants",nargs="+")
    p.add_argument("--scenes",nargs="+",default=DEV)
    p.add_argument("--degrees",type=float,nargs="+",default=[3.])
    p.add_argument("--seeds",type=int,nargs="+",default=[960101,960102])
    p.add_argument("--workers",type=int,default=6)
    a=p.parse_args()
    if not a.name.replace("_","").isalnum():raise ValueError("Development folder name")
    print("Base",verify())
    if set(a.scenes)-set(DEV) or not all(v in ("base","A","B","C","Ccmd","Cdir","warm","F","Fwarm","smooth") for v in a.variants):
        raise ValueError("Unknown pilot scene or variant")
    jobs=[(variant,scene,seed,b,a.name) for seed in a.seeds for scene in a.scenes for b in a.degrees for variant in a.variants]
    if len(set(jobs))!=len(jobs):raise ValueError("duplicate pilot")
    with ProcessPoolExecutor(a.workers) as pool:
        rows=[]
        for m in pool.map(trial,jobs):
            rows.append(m)
            print(*[round(v,4) if isinstance(v,float) else v for v in m.values()])
    table(LAB/"evidence"/("dev_"+a.name+".csv"),rows)
