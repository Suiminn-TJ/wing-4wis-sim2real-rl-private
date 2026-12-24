"""Target center stability in the same development drawings and difficult path. No fresh tasks."""
from concurrent.futures import ProcessPoolExecutor
from statistics import mean
import argparse,fcntl
from common import load,write,sha,objhash,table
from station_check import restore,write_branch
from error_components import sample,unit,profile,s,DEV
from landing_pilot import E as PRIOR,METRICS
import stop_motion
from v5_watchdog import BUDGET

OUT=DEV/"turn_center"
ORDER=(0,1,2,3,4,5,6,7,8,9,10)
def compute(i):
    if i<9:return sample(i)
    q,=[v for v in s.jobs() if v["scene"]==s.HARD and v["seed"]==1219701+i-9]
    return q,s.compute(q)[0]

def collect(bundle):
    i,key,smoke=bundle
    q,plans=compute(i)
    sc=plans["J"]
    u=unit("J",sc)
    tag="_".join([q["scene"],str(q["seed"]),"J","landing"])
    prior=load(PRIOR/"results"/(tag+".json"))
    assert objhash(prior["data"])==prior["sha"] and prior["stamp"]["plan"]==u["plan"]
    old=prior["data"]["scores"]
    has_manual=any(e["spin"] and not s.automatic(e) for e in sc["legs"])
    previous={}
    record=[]
    for mode in ("base","auto","all"):
        name=tag+"__"+mode
        mark=dict(key=key,tag=name,plan=u["plan"],prior=prior["sha"],case=objhash(q))
        p=OUT/"results"/(name+".json")
        dst=OUT/"failures"/name
        alias=mode=="all" and not has_manual or mode=="auto" and not u["servo"]
        if mode=="base":scores=old
        elif alias:scores=previous["auto" if mode=="all" else "base"]
        elif p.exists():
            meta=load(p)
            assert meta["sha"]==objhash(meta["data"]) and meta["stamp"]==mark
            scores=meta["data"]["scores"]
            if not scores["ok"]:
                h,t=restore(dst,{})
                z=stop_motion.examine(q,sc,u,h,t,"landing",mode)[0]
                assert z["physical_sha"]==scores["physical_sha"] and z["failure"]==scores["failure"]
        else:
            h,t=stop_motion.run(q,sc,u,"landing",mode)
            scores,_,_=stop_motion.examine(q,sc,u,h,t,"landing",mode)
            phases,pivots=profile(sc,name,scores,t)
            data=dict(scores=scores,parts=phases,turns=pivots)
            if not smoke:
                if not scores["ok"]:write_branch(dst,{},mark,h["row"],h["stats"],t)
                write(p,dict(stamp=mark,sha=objhash(data),data=data))
        previous[mode]=scores
        assert scores["initial_sha"]==old["initial_sha"] and scores["first_scan"]==old["first_scan"]
        record.append(dict(ix=i,tag=name,mode=mode,alias=alias,center_ticks=scores.get("center_ticks",0),
            reserve_s=BUDGET-scores["active_s"],**{k:scores[k] for k in ("ok","failure","safe","collision","stale_nonzero",
            "released","rapid_return_pairs","physical_sha",*METRICS)}))
    return record

def run(args):
    key=dict(flow=s.verify(),controller={p:sha(s.W/p) for p in ("landing.py","pivot_motion.py","turn_center.py","stop_motion.py","turn_pilot.py")})
    indices=[0,1] if args.smoke else ORDER
    if not args.smoke:
        p=OUT/"design.json"
        if not p.exists():write(p,key)
        assert load(p)==key
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for result in pool.map(collect,[(k,key,args.smoke) for k in indices]):
            rows.extend(result)
            print(result[0]["ix"],[(r["failure"],round(r["elapsed_s"],2),round((r["dense_rms_m"] or 0)*1000,3),
                  round(r["no_motion_s"],2),round(r["steering_total_deg"])) for r in result])
    if args.smoke:return
    shared=set(range(9))-{r["ix"] for r in rows if not r["ok"]}
    effects=[]
    for m in ("base","auto","all"):
        b=[r for r in rows if r["mode"]==m and r["ix"]<9]
        ok=[r for r in b if r["ix"] in shared]
        effects.append(dict(mode=m,n=len(b),matched=len(ok),passed=sum(r["ok"] for r in b),aliases=sum(r["alias"] for r in b),
                 **{k:mean(x[k] for x in ok if x[k]!=None) if any(x[k]!=None for x in ok) else None for k in METRICS}))
        print(effects[-1])
    table(OUT/"trials.csv",rows)
    table(OUT/"groups.csv",effects)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,8),default=2)
    p.add_argument("--smoke",action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
