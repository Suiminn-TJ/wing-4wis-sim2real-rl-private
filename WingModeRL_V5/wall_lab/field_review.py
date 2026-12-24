"""Audit the calibrated versus uncalibrated matched simulation with the frozen examiner."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,write,sha,table,objhash
from review import pairs,subgroup,weights
from audit_wall import save
from sweep_audit import check_one
from auto_audit import examiner
from quality import axis_check
from anticipation import invariants
from travel_run import examine
from integrity_review import cursor
from wall_filter import WHY
from mount_fit import fit
import field_study as f

def inspect_pair(work):
    a,b,key=work
    assert a["method"]=="V17" and b["method"]=="Z17"
    assert all(a[k]==b[k] for k in ("scene","seed","profile","config","stim","sensor","direction"))
    assert a["extrinsic"]==f.mp.EXTRINSIC
    original=f.scene(a["scene"],False)
    sc=f.scene(a["scene"])
    invariants(original,sc)
    session=f.mp.fit_for(b["cal_session"])
    assert session["seed"]!=a["seed"]
    assert session["injected_deg"]==a["sensor"]["drift_deg"]
    assert b["extrinsic"]==dict(a["extrinsic"],yaw=session["calibrated_mount_deg"])
    # Independently confirm the fit from a stripped recording with no label/mission metadata.
    with np.load(f.mp.SESSIONS/(b["cal_session"]+".npz"),allow_pickle=False) as npz:
        result=fit(dict(npz))
    assert result["qualified"] and result["calibrated_mount_deg"]==b["extrinsic"]["yaw"]
    rows=[]
    axes=[]
    stops=[]
    for j in (a,b):
        m,t=f.read(j,key)
        if not rows:
            capture=t["ray_units"][0].copy()
            raw=t["wall_log"][:6,:9].copy()
        else:
            assert rows[0]["initial_sha"]==m["initial_sha"]
            np.testing.assert_array_equal(capture,t["ray_units"][0])
            np.testing.assert_array_equal(raw,t["wall_log"][:6,:9])
        x=check_one(sc,dict(j,method="R"),t,m)
        expected=examiner(original,m,t)
        checked=axis_check(original,t,j["tag"])
        if x["ok"]:assert all(k["axis_ok"] for k in checked)
        if not x["released"]:stops.append(cursor(t,j,m["stats"],sc))
        detector=examine(sc,j,t)
        event=detector.first_alarm or {}
        lost=None
        if x["abort_reason"]=="wall_lost":
            w=t["wall_log"]
            k=int(round(m["stats"]["abort_at_s"]/.02))
            i=np.nonzero(w[:k+1,12]>=0)[0][-1]
            lost=WHY[int(w[i,14])]
        x.update(tag=j["tag"],method=j["method"],original_verdict=expected,
            source="integrity_trial" if f.linked(j) else "fresh",
            drift_deg=j["sensor"]["drift_deg"],mount_input=j["extrinsic"]["yaw"],
            mount_residual_deg=j["extrinsic"]["yaw"]-j["sensor"]["mount_deg"]-j["sensor"]["drift_deg"],
            calibration=j.get("cal_session"),extra_cal_s=session["duration_s"] if j["method"]=="Z17" else None,
            first_receipts_equal=True,matched_device_zones=sum(r["axis"]=="device" and r["axis_ok"] for r in checked),
            device_zones=sum(r["axis"]=="device" for r in checked),lost_packet=lost,
            passive_count=detector.credible,passive_would_veto=int(bool(event)),passive_time_s=event.get("time_s"))
        rows.append(x)
        axes.extend(dict(r,profile=j["profile"],method=j["method"],passed=x["ok"]) for r in checked)
    return rows,axes,stops

def review(data,key):
    data_rows=[r for v,_,__ in data for r in v]
    axes=[r for _,v,__ in data for r in v]
    exits=[r for _,__,v in data for r in v]
    save(data_rows,key,f.E)
    table(f.E/"axes.csv",axes)
    table(f.E/"unfinished.csv",exits)
    contrasts=[]
    stats=[]
    effects=[]
    for group in (*f.FIXED,f.GROUP):
        arms=[]
        for method in ("V17","Z17"):
            rr=[r for r in data_rows if r["profile"]==group and r["method"]==method]
            arms.append(rr)
            assert len(rr)==(150 if group==f.GROUP else 45)
            v=subgroup(group,method,rr)
            passed=[z for z in axes if z["axis"]=="device" and z["method"]==method and z["profile"]==group and z["passed"]]
            v.update(under_negative=sum(r["drift_deg"]<0 for r in rr),
                successes_negative=sum(r["ok"] for r in rr if r["drift_deg"]<0),
                device_intervals=sum(r["device_zones"] for r in rr),
                device_met=sum(r["matched_device_zones"] for r in rr),
                device_peak_if_pass=max((r["max_error_deg"] for r in passed),default=None),
                veto_replay=sum(r["passive_would_veto"] for r in rr),
                would_veto_pass=sum(r["passive_would_veto"] and r["ok"] for r in rr),
                unobservable=sum(not r["passive_count"] for r in rr))
            stats.append(v)
            print(group,method,v["passed"],len(rr),v["failures"],"unreleased",v["no_handover"],"would veto",v["veto_replay"])
        before,after=arms
        comparison=pairs(group,before,after,"V17","Z17")
        contrasts.extend(comparison)
        diff=100.*np.array([int(b["released"])-int(a["released"]) for a,b in zip(*arms)])
        ci=np.percentile(weights(group,before)@diff/len(before),[2.5,97.5])
        effects.append(dict(comparison[0],handover_pp=diff.mean(),handover_low=ci[0],handover_high=ci[1]))
    table(f.E/"groups.csv",stats)
    table(f.E/"paired.csv",contrasts)
    table(f.E/"effects.csv",effects)
    write(f.E/"summary.json",dict(lock=key,groups=stats,primary=effects[-1],
       registered_pairs=len(data),unique_sessions=len(set(r["calibration"] for r in data_rows if r["calibration"])),
       note="Direction checking is a passive diagnostic. It does not cause a stop here. Full raw denominators retained.",
       sha={n:sha(f.E/n) for n in ("trials.csv","axes.csv","groups.csv","paired.csv","effects.csv","unfinished.csv")}))
    print(effects[-1])

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--first",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,9),default=5)
    a=p.parse_args()
    key=f.verify()
    jobs=load(f.SPEC/"jobs.json")
    if a.first:jobs=jobs[:2]
    else:
        routes,draws=f.bank()
        assert len(routes)==30 and objhash(load(f.SPEC/"draws.json"))==objhash(draws)
        for name,sc in routes.items():
            assert objhash(sc)==objhash(f.scene(name,False))
            assert objhash(f.q.prepared(sc)[0])==objhash(f.scene(name))
    out=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for n,x in enumerate(pool.map(inspect_pair,[(j,k,key) for j,k in zip(jobs[::2],jobs[1::2])]),1):
            out.append(x)
            if not n%20:print(n,len(jobs)//2)
    if a.first:print([(r["tag"],r["failure"]) for r in out[0][0]])
    else:
        assert len(out)==285 and f.verify()==key
        review(out,key)
