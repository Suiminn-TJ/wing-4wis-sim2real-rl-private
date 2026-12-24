"""Second development ablation. Compare natural turn locations on the first pilot pairings."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import load,write,sha,objhash,table
from station_check import write_branch
from study import array_sha,physical
import wheel_pilot as p
import wheel_pivot as candidate
from wheel_diagnosis import accounting
from wheel_pilot import s,DEV

HERE=DEV/"points"

def sample(arg):
    index,profile,key=arg
    raw,kind,j=p.case(index)
    seed=j["seed"]
    base=s.direct(raw)[1] if profile=="D2" else s.plan(raw,j)[1]
    stem=f'{raw["id"]}__{profile}__{seed}__'
    saved=DEV/"first/trials"/(stem+"base.json")
    before=load(saved)
    assert before["key"]["lock"]==sha(DEV/"first/design.json")
    assert before["key"]["job"]==j and before["key"]["plan"]==objhash(base)
    store={objhash(base):(before,"base")}
    records=[]
    for method in ("base",*candidate.KINDS):
        scene,changes=(base,[]) if method=="base" else candidate.prepare(base,method)
        signature=objhash(scene)
        tag=stem+method
        want=dict(design=key,parent=sha(saved),plan=signature)
        dst=HERE/"trials"/(tag+".json")
        if signature not in store:
            if not dst.is_file():
                row,stats,t=p.checked(scene,j,profile,seed)
                diag,_=accounting(scene,t,stats,tag)
                state=dict(key=want,initial=array_sha(t["initial"]),physical=physical(t),stats=stats,stops=diag,changes=changes)
                if not stats["ok"]:write_branch(HERE/"failures"/tag,{},want,row,stats,t)
                write(dst,state)
            state=load(dst)
            assert state["key"]==want
            store[signature]=(state,method)
        item,ref=store[signature]
        assert item["initial"]==before["initial"]
        z=item["stats"]
        result=dict(item["stops"],tag=tag,scene=raw["id"],seed=seed,kind=kind,profile=profile,method=method,
               plan_sha=signature,source=ref,physical=item["physical"],moves=len(changes),
               departure=any(x["departure"] for x in changes),predicted_s=sum(v["planned_gain_s"] for v in changes))
        for k in ("ok","failure","released","safe","collision","elapsed_s","max_constraint_deg",
                  "waypoint_max_m","dense_rms_m","min_clearance_m","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg",
                  "switches","stale_nonzero","rapid_return_pairs","strict_capped_s"):result[k]=z[k]
        records.append(result)
    return records

def evaluate(args):
    design=load(DEV/"first/design.json")
    assert all(sha(s.W/k)==v for k,v in design["code"].items())
    lock=dict(parent=sha(DEV/"first/design.json"),code={k:sha(s.W/k) for k in ("pivot_pilot.py","wheel_pivot.py")})
    spec=HERE/"design.json"
    if not spec.exists():write(spec,lock)
    assert load(spec)==lock
    key=sha(spec)
    jobs=[(k,z,key) for k in range(design["n"]) for z in ("D2","scan")]
    if args.smoke:jobs=jobs[:2]
    data=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for g in pool.map(sample,jobs):
            data+=g
            print(g[0]["scene"],g[0]["profile"],[(v["method"],v["moves"],v["ok"],round(v["idle_s"],1),round(v["xy_still_s"],1),round(v["elapsed_s"],1)) for v in g])
    if args.smoke:return
    table(HERE/"scores.csv",data)
    for profile in ("D2","scan"):
        for name in ("base",*candidate.KINDS):
            arm=[x for x in data if x["profile"]==profile and x["method"]==name]
            print(profile,name,len(arm),sum(x["ok"] for x in arm),*[round(float(np.mean([x[k] for x in arm])),4) for k in ("idle_s","xy_still_s","elapsed_s","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg","dense_rms_m")])

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers",type=int,choices=range(1,10),default=3)
    cli.add_argument("--smoke",action="store_true")
    evaluate(cli.parse_args())
