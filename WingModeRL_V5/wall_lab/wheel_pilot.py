"""Development-only motion cohorts. Reuse identical planned scenes inside each pair.
This pilot never selects routes for the later evaluation.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,write,table,sha,objhash
from station_check import write_branch
from tour_cases import task
from common_axis import score
from wheel_diagnosis import accounting
from study import array_sha,physical
import wheel_yaw as policy
import tour_study as s

DEV=s.W/"wheel_check"/"development"
FIRST=1271501
INITIAL=1275601

def case(index):
    kind=list(s.KINDS)[index%3]
    raw=task(FIRST+index,kind,index//3)
    assert s.a.q.disk_bound(raw)>=.05
    seed=INITIAL+index
    name=raw["id"]
    x=s.co.make(name,seed,s.co.FRESH,index%5,-3. if index%2==0 else 3.)[2]
    profile="wheel_dev"
    return raw,kind,dict(x,profile=profile,method="X17A",tag=f"{name}__{profile}__{seed}__X17A")

def checked(scene,j,profile,seed):
    with policy.law():
        if profile=="D2":
            row,t=s.d.simulate(scene,s.d.CONFIG,seed)
            z=s.d.verify_score(scene,row,t)
        else:
            row,_,t=s.simulate(scene,j)
            z=s.d.verify_score(scene,row,t)
            z,_=score(scene,t,z,j["sensor"],j["tag"])
    return row,z,t

def work(data):
    index,profile,folder,variants,proof=data
    raw,kind,j=case(index)
    seed=j["seed"]
    original=s.direct(raw)[1] if profile=="D2" else s.plan(raw,j)[1]
    records=[];seen={}
    initial=None
    for name in variants:
        scene,changes=(original,[]) if name=="base" else policy.prepare(original,name)
        signature=objhash(scene)
        tag=f'{raw["id"]}__{profile}__{seed}__{name}'
        key=dict(lock=proof,job=j,profile=profile,variant=name,plan=signature)
        dest=folder/"trials"/tag
        if signature not in seen:
            if not dest.with_suffix(".json").exists():
                row,z,t=checked(scene,j,profile,seed)
                summary,events=accounting(scene,t,z,tag)
                state=dict(key=key,physical=physical(t),initial=array_sha(t["initial"]),changes=changes,stats=z,stops=summary)
                if not z["ok"]:write_branch(folder/"failures"/tag,{},key,row,z,t)
                write(dest.with_suffix(".json"),state)
            state=load(dest.with_suffix(".json"))
            assert state["key"]==key
            seen[signature]=(state,name)
        v,source=seen[signature]
        if initial is None:initial=v["initial"]
        assert initial==v["initial"]
        z=v["stats"]
        x=dict(v["stops"],tag=tag,scene=raw["id"],seed=seed,kind=kind,profile=profile,method=name,
              plan_sha=signature,source=source,physical=v["physical"],moves=len(changes),
              predictor_gain_s=sum(b["before"]["score"]-b["after"]["score"] for b in changes),
              predicted_reduction=sum(b["before"]["turns"]-b["after"]["turns"] for b in changes))
        for k in ("ok","failure","released","safe","collision","elapsed_s","no_motion_s","max_constraint_deg",
                  "waypoint_max_m","dense_rms_m","min_clearance_m","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg",
                  "switches","stale_nonzero","rapid_return_pairs","strict_capped_s"):x[k]=z[k]
        records.append(x)
    return records

def pilot(args):
    directory=DEV/args.label
    trials=[(k,p) for k in range(args.count) for p in ("D2","scan")]
    variants=("base",*args.arms)
    identity=dict(code={n:sha(s.W/n) for n in ("wheel_diagnosis.py","wheel_yaw.py","wheel_pilot.py")},
                  parent=sha(s.SPEC/"lock.json"),arms=list(variants),n=args.count,first=FIRST,first_seed=INITIAL)
    file=directory/"design.json"
    if not file.exists():write(file,identity)
    assert load(file)==identity
    key=sha(file)
    if args.smoke:trials=trials[:2]
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for group in pool.map(work,[(i,p,directory,variants,key) for i,p in trials]):
            rows+=group
            print(group[0]["scene"],group[0]["profile"],[(x["method"],x["failure"],round(x["idle_s"],1),round(x["elapsed_s"],1)) for x in group])
    if args.smoke:return
    table(directory/"scores.csv",rows)
    for profile in ("D2","scan"):
        for name in variants:
            arm=[x for x in rows if x["profile"]==profile and x["method"]==name]
            print(profile,name,len(arm),sum(x["ok"] for x in arm),*[round(float(np.mean([x[k] for x in arm])),4) for k in ("idle_s","xy_still_s","elapsed_s","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg","dense_rms_m")])

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--label",choices=("first","second","third","confirm"),default="first")
    cli.add_argument("--count",type=int,choices=range(1,20),default=9)
    cli.add_argument("--workers",type=int,choices=range(1,10),default=3)
    cli.add_argument("--smoke",action="store_true")
    cli.add_argument("--arms",nargs="+",choices=policy.KINDS,default=policy.KINDS)
    pilot(cli.parse_args())
