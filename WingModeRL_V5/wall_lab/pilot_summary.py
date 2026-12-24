"""Read the two frozen development pilots. Do not take an average of missing failure metrics."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from common import sha,load,table
import numpy as np
import wheel_pilot as motion
import pivot_pilot as points

def batch(arg):
    kind,i,profile,key,design=arg
    if kind=="pivot_pilot":return points.sample((i,profile,key))
    return motion.work((i,profile,motion.DEV/"first",design["arms"],key))

def main(args):
    base=motion.DEV/"first"
    design=load(base/"design.json")
    assert all(sha(motion.s.W/n)==v for n,v in design["code"].items())
    target=base
    if args.kind=="pivot_pilot":
        target=points.HERE
        opts=load(target/"design.json")
        assert opts["parent"]==sha(base/"design.json")
        assert all(sha(motion.s.W/n)==v for n,v in opts["code"].items())
    key=sha(target/"design.json")
    work=[(args.kind,i,p,key,design) for i in range(design["n"]) for p in ("D2","scan")]
    with ProcessPoolExecutor(args.workers) as pool:
        groups=list(pool.map(batch,work[:2] if args.smoke else work))
    records=[row for g in groups for row in g]
    stats=[]
    for profile in ("D2","scan"):
        sub=[g for g in groups if g[0]["profile"]==profile]
        for i in range(len(sub[0])):
            arm=[g[i] for g in sub]
            paired=[g for g in sub if g[0]["ok"] and g[i]["ok"]]
            m=dict(profile=profile,method=arm[0]["method"],n=len(arm),
                 ok=sum(x["ok"] for x in arm),modified=sum(bool(x["moves"]) for x in arm),
                 both=len(paired),failures=" ".join(f"{k}={v}" for k,v in Counter(x["failure"] for x in arm if not x["ok"]).items()))
            for k in ("idle_s","xy_still_s","elapsed_s","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg","dense_rms_m"):
                values=[g[i][k]-g[0][k] for g in paired if g[0][k] is not None and g[i][k] is not None]
                m[k+"_pairs"]=len(values)
                m[k+"_delta"]=float(np.mean(values)) if values else None
            stats.append(m)
            print(profile,m["method"],m["ok"],m["both"],m["modified"],*[round(m[k+"_delta"],4) if m[k+"_delta"] is not None else "-" for k in ("idle_s","xy_still_s","elapsed_s","jerk_rms_m_s3","steering_total_deg")])
    if not args.smoke:
        table(target/"scores.csv",records)
        table(target/"paired_means.csv",stats)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=("wheel_pilot","pivot_pilot"))
    p.add_argument("--workers",type=int,choices=range(1,10),default=3)
    p.add_argument("--smoke",action="store_true")
    main(p.parse_args())
