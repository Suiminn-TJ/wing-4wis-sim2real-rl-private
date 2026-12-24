"""Validate, compile and run any V5 JSON, legacy CSV or named task."""
from pathlib import Path
from datetime import datetime
from time import perf_counter
import argparse,json
from v5_prepare import identity
from common import ROOT,load,write,table,sha,objhash
from run_case import save
from v5_task import Y, METHODS, Rejection
from v5_plan import compile_task
from v5_run import task,episode
from v5_exam import assess


def profiles():
    return {**load(ROOT/"protocol/profiles.json"),**load(Y/"protocol/profiles.json")}


def relative(value):
    p=Path(value)
    return p if p.is_absolute() else Y/p


def run(raw, profile, method, seed, out, *, check=False, movie=False):
    engine=identity()
    lock=engine['v4_matrix']
    out=Path(out)
    out.mkdir(parents=True,exist_ok=False)
    write(out/"input.json",raw)
    try:
        start=perf_counter()
        scene=compile_task(raw)
        planning_ms=1000*(perf_counter()-start)
    except Rejection as r:
        from v5_advice import explain
        r.record=explain(raw,r.record)
        write(out/"rejected.json",r.record)
        raise
    write(out/"scene.json",scene)
    print("geometry",scene["id"],round(scene["min_ref_m"]*1000,2),"mm /",len(scene["legs"]),"legs")
    from v5_advice import guard_warning
    notice=guard_warning(scene)
    if notice:
        write(out/"braking_warning.json",notice)
        print("警告",notice["worst"]["message"])
    if check:return scene,None
    config=profiles()[profile]
    if config["layer"]=="D3":
        from v5_prepare import sensed_scene
        scene=sensed_scene(raw,scene)
        write(out/"scene.json",scene)
    row,tape=episode(scene,config,seed,method)
    row.update(profile_id=profile,plan_ms=planning_ms,base_lock=lock,engine_sha=objhash(engine),tag=out.name)
    save(out/"run",row,tape)
    stats=assess(scene,row,tape)
    write(out/"metrics.json",stats)
    table(out/"intervals.csv",stats["angles"])
    table(out/"turns.csv",stats["turns"])
    print(json.dumps({k:stats[k] for k in ("method","outcome","failure","ok","elapsed_s","min_clearance_m",
          "switches","max_constraint_deg","dense_rms_m","no_motion_s","jerk_rms_m_s3")},ensure_ascii=False))
    if movie:
        from v5_video import movie_of
        movie_of(scene,out/"run",out/"replay.mp4")
    return scene,stats


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("input",nargs="?",default="P1",help="P1 ... P9, P10_910001, T3B, path.csv, path.json")
    p.add_argument("--policy",choices=METHODS,default="V5-OMNI")
    p.add_argument("--map",default="T2A",help="CSV only, map from V4 or V5 (e.g. T4C or P1)")
    p.add_argument("--start-yaw",type=float,default=0.)
    p.add_argument("--profile",choices=list(profiles()),default="D2")
    p.add_argument("--out",type=relative,help="Default under V5/personal. Relative to V5 root.")
    p.add_argument("--seed",type=int,default=810001)
    p.add_argument("--check-only",action="store_true")
    p.add_argument("--movie",action="store_true")
    args=p.parse_args()
    name=datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out=args.out or Y/"personal"/(name+"_"+args.policy)
    print("output",out)
    try:
        if not 0<=args.seed<2**31:raise ValueError("Seed outside [0,2^31)")
        path=relative(args.input) if Path(args.input).suffix.lower() in (".csv",".json") else args.input
        building=args.map
        if args.map.startswith("P"):
            from v5_cases import case
            building=case(args.map)["map"]
        raw=task(str(path),building,args.start_yaw)
        scene,z=run(raw,args.profile,args.policy,args.seed,out,check=args.check_only,movie=args.movie)
        if z and not z["ok"]:raise SystemExit(1)
    except Rejection as ex:
        print("REJECT",ex.record)
        raise SystemExit(2)
