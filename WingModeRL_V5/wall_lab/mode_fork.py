"""Replay each choice to leave a still-eligible mode on the same planned tour.
One intervention per replay. These forks are diagnostics nested in an episode, not new trials.
"""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from common import sha,load,write,table,objhash
from v5_recovery import Fork,KEYS,fingerprint
from station_check import write_branch,restore
from entry_modes import simulate
from study import physical
import mode_study as m
from mode_study import d,E,BASE

RECORDS=BASE/"interventions"
FAIL=BASE/"counterfail"
code=lru_cache(maxsize=1)(lambda:sha(__file__))

def prefix(t,r):
    n=np.count_nonzero(t["trace"][:,0]<=r["t"]+1e-7)
    k=r["decision"]
    past=t["decision"][:k]
    # Cols 12:15 log wall times, not control. Include current inputs through the branch.
    return fingerprint(t["initial"],t["exam_delta_1e7"][:round(r["t"]*1000)],
        t["qpos_qvel"][:n],t["wheels"][:n],t["obs"][:k+1],t["mask"][:k+1],t["menu"][:k+1],
        past[:,:12],past[:,15:])

def name(r):return r["tag"]+"__d"+str(r["decision"])

def branch(j,r,key,replay=False,only=False):
    assert r["voluntary"] and j["tag"]==r["tag"]
    stem=name(r)
    out=RECORDS/(stem+".json")
    failure=FAIL/stem
    h,t=m.result(j,key,True)
    assert r in m.requests(j,h)
    sc=m.original(j["scene"],j["seed"])[2]
    original_prefix=prefix(t,r)
    stamp=dict(parent=h["evidence"],code=code(),lock=key,plan=objhash(sc),match=original_prefix)
    saved=load(out) if out.exists() else None
    if saved:
        assert saved["key"]==stamp and all(saved["summary"][k]==v for k,v in r.items())
        assert saved["summary"]["prefix_sha"]==original_prefix
        assert saved["checksum"]==objhash(saved["summary"])
        if not saved["summary"]["keep_ok"]:
            meta,u=restore(failure,t)
            assert meta["expect"]==stamp and prefix(u,r)==original_prefix
            assert meta["state_sha"]==saved["summary"]["keep_state_sha"]
            assert objhash(d.verify_score(sc,meta["row"],u))==objhash(meta["stats"])
            assert all(meta["stats"][k]==saved["summary"]["keep_"+k] for k in KEYS)
        if not replay:return saved["summary"]
    elif only:raise FileNotFoundError(out)
    f=Fork(r)
    row,u=simulate(sc,d.CONFIG,j["seed"],j["selector"],f)
    z=d.verify_score(sc,row,u)
    assert f.visits>0 and prefix(u,r)==original_prefix
    assert u["menu"][r["decision"],:4].sum()>=2
    assert u["decision"][r["decision"],4]!=t["decision"][r["decision"],4]
    both=bool(z["ok"] and r["opt_ok"])
    record=dict(**r,method=j["method"],fit=j["fit"],kind=j["kind"],kept_decisions=f.visits,
          keep_last_s=f.last,keep_end=f.reason,prefix_sha=original_prefix,
          keep_state_sha=physical(u),keep_truth_sha=fingerprint(u["exam_delta_1e7"]),
          both_pass=int(both),realized_gain_s=z["elapsed_s"]-r["opt_elapsed_s"] if both else None,
          capped_gain_s=z["strict_capped_s"]-r["opt_strict_capped_s"],
          **{"keep_"+k:z[k] for k in KEYS})
    if saved:
        assert saved["summary"]==record
    else:
        if not z["ok"]:
            write_branch(failure,t,stamp,row,z,u)
            meta,restored=restore(failure,t)
            assert meta["state_sha"]==record["keep_state_sha"] and prefix(restored,r)==original_prefix
        write(out,dict(key=stamp,summary=record,checksum=objhash(record)))
    return record

def worker(arg):return branch(*arg)

def audit(data):
    both=[x for x in data if x["both_pass"]]
    def avg(k,items=both):return float(np.mean([x[k] for x in items])) if items else None
    def diff(k):return float(np.mean([x["keep_"+k]-x["opt_"+k] for x in both])) if both else None
    return dict(requests=len(data),episodes=len({x["tag"] for x in data}),
        starts=len({(x["scene"],x["seed"]) for x in data}),routes=len({x["scene"] for x in data}),
        confirmed=sum(x["confirmed"] for x in data),both_pass=len(both),
        gained=sum(x["opt_ok"] and not x["keep_ok"] for x in data),
        lost=sum(x["keep_ok"] and not x["opt_ok"] for x in data),
        neither=sum(not x["keep_ok"] and not x["opt_ok"] for x in data),
        unreleased_keep=sum(not x["keep_released"] for x in data),
        faster=sum(x["realized_gain_s"]>1e-6 for x in both),
        slower=sum(x["realized_gain_s"]< -1e-6 for x in both),
        predicted_gain_s=avg("predicted_gain_s"),realized_gain_s=avg("realized_gain_s"),
        capped_gain_s=avg("capped_gain_s",data),motionless_saved_s=diff("no_motion_s"),
        switches_saved=diff("switches"),jerk_saved=diff("jerk_rms_m_s3"),
        steering_saved_deg=diff("steering_total_deg"),slip_saved=diff("slip_mean_m_s"))

def run(args):
    key=m.verify()
    items=m.jobs()
    if args.smoke:
        items=[j for j in items if j["seed"]==m.s.SEEDS[0] and j["scene"] in {m.s.tasks()[i]["scene"] for i in (0,50,100)}]
    if args.ready:items=[j for j in items if m.path(j).with_suffix(".json").exists()]
    data=[]
    for j in items:
        meta=load(m.path(j).with_suffix(".json"))
        assert meta["expect"]["lock"]==key and meta["expect"]["job"]==j
        data+=[(j,r,key,bool(args.repeat),args.verify) for r in m.requests(j,meta)
               if r["voluntary"] and (not args.repeat or name(r)==args.repeat)]
    assert not args.repeat or len(data)==1
    assert len({name(x[1]) for x in data})==len(data)
    print("interventions",len(data),"parent trials",len(items))
    allrows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for k,row in enumerate(pool.map(worker,data),1):
            allrows.append(row)
            if k%25==0:print(k,len(data))
    if args.repeat:
        print(allrows[0]);return
    summaries=[]
    for method in (m.OPT,m.EQUAL,m.RL):
        subset=[x for x in allrows if (m.RL if x["fit"] else x["method"])==method]
        res=dict(method=method,**audit(subset))
        summaries.append(res)
        print(method,res["requests"],res["both_pass"],res["gained"],res["lost"],res["realized_gain_s"])
    if args.smoke or args.ready:return
    assert key==m.verify() and len(items)==750
    summary=load(E/"summary.json")
    assert summary["lock"]==key and summary["files"]["requests.csv"]==sha(E/"requests.csv")
    assert sum(x["voluntary"] or 0 for x in summary["groups"])==len(allrows)
    assert {k.stem for k in RECORDS.glob("*.json")}=={name(x) for x in allrows}
    assert {k.stem for k in FAIL.glob("*.json")}=={name(x) for x in allrows if not x["keep_ok"]}
    by_event=[dict(method=method,before=i,requested=j,**audit([z for z in allrows
        if (z["method"],z["before"],z["requested"])==(method,i,j)]))
        for method,i,j in sorted({(x["method"],x["before"],x["requested"]) for x in allrows})]
    table(E/"forks.csv",allrows)
    table(E/"fork_groups.csv",summaries)
    table(E/"fork_modes.csv",by_event)
    write(E/"forks.json",dict(lock=key,source=sha(E/"summary.json"),code=code(),n=len(allrows),groups=summaries,
        description="Hold the previous eligible mode during this leg until eligibility ends. All later selectors, watchdogs and controllers stay active. Positive time gain favors the original request. Predicted times cover a local horizon, observed gains run to termination. opt_ identifies the original treatment, also for PPO. Multiple events on the same trial are dependent and effects must not be added.",
        files={k:sha(E/k) for k in ("forks.csv","fork_groups.csv","fork_modes.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    for flag in ("verify","ready","smoke"):p.add_argument("--"+flag,action="store_true")
    p.add_argument("--repeat",help="exact TAG__dINDEX for one deterministic replay")
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
