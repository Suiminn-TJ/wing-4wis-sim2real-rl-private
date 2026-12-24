"""Audit and analyze the confirmatory surface trial. No changed acceptance logic."""
import argparse
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,sha,write,table
from v5_watchdog import screen
from plan_wall import scoring,STRESS
from surface_plan import SPEC,E,NEW,verify,lookup
from robustness import read
from surface import SurfaceFusion
from wall_filter import Fusion
from audit_wall import verify_one,save
from review import subgroup,pairs
from compare import read as csv_read

def audit(work):
    j,key=work
    meta,t=read(j,key)
    sc=scoring(lookup(j["scene"]),j["config"])
    is_j=j["method"]=="J"
    # Same field layout as H. Replay the modified estimator explicitly.
    x=verify_one(sc,dict(j,method="H") if is_j else j,meta,t,SurfaceFusion if is_j else Fusion)
    x.update(method=j["method"],source=j["tag"] if "reference" in j else "fresh")
    if is_j:
        a=meta["row"]["alignment"]
        before,after=t["continuity"].sum(axis=0).astype(int)
        assert before==a["surface_checked"] and before-after==a["surface_rejected"] and after<=before
        x.update(surface_checked=int(before),surface_removed=int(before-after))
    reason,at,peak=screen(sc,t)
    return dict(x,watch_reason=reason,watch_at_s=at,stall_s=peak)

def compare_all(rows):
    groups=defaultdict(lambda:defaultdict(list))
    routes=defaultdict(list)
    for r in rows:
        g=r["profile"]
        groups[g][r["method"]].append(r)
        routes[g,r["scene"],r["method"]].append(r)
    stats=[]
    differences=[]
    for k,group in groups.items():
        for m,v in group.items():
            z=subgroup(k,m,v)
            stats.append(z)
            print(k,m,z["passed"],"/",z["n"],"unreleased",z["no_handover"],z["failures"])
            if m!="J":
                label="fresh_"+k if k in NEW else k
                differences.extend(dict(d,group=k) for d in pairs(label,v,group["J"],m,"J"))
        if k in STRESS and k!="joint":
            differences.extend(pairs(k,groups["typical"]["J"],group["J"],"J-typical","J"))
    table(E/"groups.csv",stats)
    table(E/"by_route.csv",[dict(subgroup(g,m,v),scene=scene) for (g,scene,m),v in routes.items()])
    table(E/"paired.csv",differences)
    write(E/"summary.json",dict(trials_sha=sha(E/"trials.csv"),episodes=len(rows),groups=stats,
               comparisons=[x for x in differences if x["metric"]=="success_pp"]))

def main(args):
    key=verify()
    if args.review:
        meta=load(E/"verification.json")
        assert key==meta["lock"] and sha(E/"trials.csv")==meta["sha"]
        return compare_all(csv_read(E/"trials.csv"))
    jobs=load(SPEC/"jobs.json")
    subset=[j for j in jobs if (not args.stage or j["stage"] in args.stage) and (not args.profile or j["profile"] in args.profile)]
    if args.limit:subset=subset[:args.limit]
    assert subset
    res=[]
    starts={}
    with ProcessPoolExecutor(args.workers) as pool:
        for r in pool.map(audit,((j,key) for j in subset)):
            assert starts.setdefault(r["match_key"],r["initial_sha"])==r["initial_sha"]
            res.append(r)
            if len(res)%100==0:print(len(res),"/",len(subset))
    assert key==verify()
    print("Verified",len(res),Counter((x["method"],x["failure"]) for x in res))
    if len(res)==len(jobs):
        save(res,key,E)
        compare_all(csv_read(E/"trials.csv"))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",nargs="+")
    p.add_argument("--profile",nargs="+")
    p.add_argument("--workers",type=int,default=5,choices=range(1,9))
    p.add_argument("--review",action="store_true")
    p.add_argument("--limit",type=int)
    main(p.parse_args())
