"""Replay independent sensor/physics evidence, compare the first alarm prefix and stop outcomes."""
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import load,write,sha,table
from review import pairs,subgroup,session_weights
from audit_wall import save
from sweep_audit import check_one
from quality import axis_check
from auto_audit import examiner
from integrity_run import REASON,examine
from v5_faults import digest,details
from v5_exam import series
from anticipation import invariants
from study import physical
import integrity_study as trial

E=trial.E

def summary(check):
    event=check.first_alarm or {}
    return dict(alarm=int(bool(event)),credible=check.credible,alarm_s=event.get("time_s"),estimate_deg=event.get("degree"),
          peak_deg=max((abs(e["degree"]) for e in check.history),default=None),
          earliest_s=next((e["time_s"] for e in check.history),None),
          span_m=event.get("span_m"),normal=event.get("axis"),rms_mm=event.get("rmse_mm"))

def passive(work):
    j,key,which=work
    mod=trial.old if which=="mount" else trial.q
    m,t=mod.read(j,key)
    sc=trial.q.scene(j["scene"])
    check=examine(sc,j,t)
    return dict(tag=j["tag"],method=j["method"],profile=j["profile"],seed=j["seed"],scene=j["scene"],
        prior=m["stats"]["failure"],source=m["evidence"],eligible=j["sensor"]["lag_ms"]==100,
        **summary(check))

def inspect_one(j,meta,sc,original,t):
    q=check_one(sc,dict(j,method="R"),t,meta)
    a=axis_check(original,t,j["tag"])
    if meta["stats"]["ok"]:assert all(v["axis_ok"] for v in a)
    return dict(q,tag=j["tag"],method=j["method"],original_verdict=examiner(original,meta,t),
        assumed_mount_deg=j["extrinsic"]["yaw"],drift_deg=j["sensor"]["drift_deg"])

def cursor(t,j,z,sc):
    # Only for explaining the frozen native adjudicator, never for command or alert generation.
    from wing_mj.v4.native import POSITION_TOLERANCE,YAW_TOLERANCE
    p=t["trace"]
    leg=int(p[-1,6])
    h=ti=0.
    for r in p:
        if r[7]>h+.012:h,ti=r[7],r[0]
    item=dict(tag=j["tag"],failure=z["failure"],public_leg=int(p[-1,12]),truth_leg=leg,
         high_water_s=ti,idle_s=p[-1,0]-ti,speed_m_s=z["final_speed_mps"],released=z["released"])
    gate=sc["legs"][leg]
    if gate["spin"]:
        active=p[:,6]==leg
        inside=np.linalg.norm(p[:,2:4]-gate["x1"],axis=1)<=POSITION_TOLERANCE
        err=abs(np.angle(np.exp(1j*(p[:,4]-gate["theta1"]))))
        k=np.flatnonzero(active&inside)
        item.update(nearby=len(k),tolerance_deg=np.rad2deg(YAW_TOLERANCE),
            best_in_radius_deg=float(np.rad2deg(min(err[k]))) if len(k) else None)
    return item

def audit(work):
    source,candidate,key,travel=work
    if travel:
        import travel_study as module
    else:module=trial
    assert source==module.source(candidate)
    sc=trial.q.scene(source["scene"])
    original=trial.q.scene(source["scene"],False)
    invariants(original,sc)
    m,t=module.read(source,key)
    n,u=module.read(candidate,key)
    watch=module.examine(sc,source,t)
    check=module.examine(sc,candidate,u)
    extra={}
    if travel:
        peak=max(float(np.linalg.norm(a["trace"][:,33:35],axis=1).max()) for a in (t,u))
        assert peak<=module.CAP+1.e-9
        old=examine(sc,source,t)
        extra=dict(request_peak_mps=peak,short_alarm=int(bool(old.first_alarm)),short_observable=int(old.credible>0),
                   short_time_s=(old.first_alarm or {}).get("time_s"))
    assert summary(watch)==summary(check)
    assert m["initial_sha"]==n["initial_sha"]
    alias="ref" in load(module.path(candidate).with_suffix(".json"))
    a=inspect_one(source,m,sc,original,t)
    if source.get("prior"):a["source"]="rolling_mount"
    if alias:
        assert watch.first_alarm is None and m["evidence"]==n["evidence"]
        b=dict(a,tag=candidate["tag"],method=candidate["method"],source=source["tag"])
    else:
        b=inspect_one(candidate,n,sc,original,u)
        assert n["row"]["direction_check"]["first_alarm"]==watch.first_alarm
        assert n["row"]["direction_check"]["credible"]==watch.credible
    if not watch.first_alarm:
        assert physical(t)==physical(u)
        assert m["stats"]["failure"]==n["stats"]["failure"]
    stop={}
    if watch.first_alarm:
        k=watch.first_alarm["tick"]
        cut=k*.02
        # Exact inputs, physics and estimator before any control intervention.
        np.testing.assert_array_equal(t["wall_log"][:k+1],u["wall_log"][:k+1])
        for f in ("qpos_qvel","wheels","phase","tracking"):
            np.testing.assert_array_equal(t[f][:k],u[f][:k])
        assert digest(t,cut)==digest(u,cut)
        assert n["stats"]["abort_reason"]==REASON and not n["stats"]["ok"]
        stop=details(n["stats"],u,sc,cut,REASON)
        assert not stop["nonzero_after_abort"] and not stop["stale_nonzero"]
        assert abs(stop["trigger_s"]-cut)<1.e-7
        t0,coords=series(u)
        loc=np.searchsorted(t0,cut-1.e-9)
        stop["travel_until_alarm_m"]=float(np.linalg.norm(np.diff(coords[:loc+1,:2],axis=0),axis=1).sum())
    result=dict(tag=candidate["tag"],scene=source["scene"],seed=source["seed"],profile=source["profile"],
        mount_error_deg=source["sensor"]["drift_deg"],source=source["tag"],reused=int(alias),
        base=a["failure"],after=b["failure"],before_release=int(a["released"]),after_release=int(b["released"]),
        **summary(watch),**extra,**stop)
    timeout=cursor(t,source,m["stats"],sc) if a["failure"]=="timeout" else None
    return a,b,result,timeout

def report(data,key,module):
    E=module.E
    base,candidate,checks,timeouts=zip(*data)
    save(list(base)+list(candidate),key,E)
    table(E/"alarm.csv",list(checks))
    table(E/"timeout.csv",[x for x in timeouts if x])
    by=defaultdict(list)
    for row in checks:by[row["profile"]].append(row)
    groups=[]
    contrasts=[]
    stats=[]
    for group,rows in by.items():
        aa=[r for r in base if r["profile"]==group]
        bb=[r for r in candidate if r["profile"]==group]
        assert len(aa)==len(bb)==len(rows)
        groups.extend((subgroup(group,"V17",aa),subgroup(group,"I17",bb)))
        contrasts.extend(pairs(group,aa,bb,"V17","I17"))
        change=100.*np.array([r["after_release"]-r["before_release"] for r in rows])
        ci=np.percentile(session_weights(group,rows)@change/len(rows),[2.5,97.5])
        active=[r for r in rows if r["alarm"]]
        item=dict(profile=group,n=len(rows),alarms=len(active),ever_observable=sum(r["credible"]>0 for r in rows),
            effective_runs=sum(not r["reused"] for r in rows),
            passed_before=sum(x["ok"] for x in aa),passed_after=sum(x["ok"] for x in bb),
            released_before=sum(r["before_release"] for r in rows),released_after=sum(r["after_release"] for r in rows),
            release_change_pp=float(change.mean()),low=ci[0],high=ci[1],lost_passes=sum(r["base"]=="success" for r in active),
            abort_released=sum(r["after_release"] for r in active),unsafe_issue=sum(r["nonzero_after_abort"] for r in active),
            collision=sum(r["collision"] for r in bb))
        if "short_alarm" in rows[0]:
            item.update(short_alarms=sum(r["short_alarm"] for r in rows),short_observable=sum(r["short_observable"] for r in rows))
        for f in ("alarm_s","travel_until_alarm_m","post_trigger_mm","stable_ms","release_s","peak_deg"):
            vals=[r[f] for r in active if r[f] is not None]
            item["max_"+f]=max(vals,default=None)
        stats.append(item)
        print(group,len(rows),"alarms",len(active),"pass",item["passed_before"],item["passed_after"],
            "release",item["released_before"],item["released_after"],"max_alarm_s",item["max_alarm_s"])
    table(E/"groups.csv",groups)
    table(E/"paired.csv",contrasts)
    table(E/"safety.csv",stats)
    write(E/"summary.json",dict(lock=key,pairs=len(checks),alarms=sum(r["alarm"] for r in checks),
        reused=sum(r["reused"] for r in checks),scenarios=stats,
        evidence={x:sha(E/x) for x in ("trials.csv","alarm.csv","timeout.csv","groups.csv","paired.csv","safety.csv")}))

def run(args):
    if args.travel:
        import travel_study as module
    else:module=trial
    key=module.verify()
    with ProcessPoolExecutor(args.workers) as pool:
        if args.passive:
            work=[]
            for mod,which in ((trial.old,"mount"),(trial.q,"main")):
                token=mod.verify()
                work.extend((j,token,which) for j in load(mod.SPEC/"jobs.json"))
            rows=list(pool.map(passive,work))
            table(E/"passive.csv",rows)
            print(Counter((q["profile"],q["method"],q["alarm"]) for q in rows))
            return
        jobs=load(module.SPEC/"jobs.json")
        if args.first:jobs=jobs[:2]
        work=[(a,b,key,args.travel) for a,b in zip(jobs[::2],jobs[1::2])]
        out=[]
        for n,res in enumerate(pool.map(audit,work),1):
            out.append(res)
            if n%30==0:print(n,len(work))
    if args.first:print(out[0][2]);return
    assert len(out)==(125 if args.travel else 255) and key==module.verify()
    report(out,key,module)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=5)
    p.add_argument("--first",action="store_true")
    p.add_argument("--passive",action="store_true")
    p.add_argument("--travel",action="store_true")
    run(p.parse_args())
