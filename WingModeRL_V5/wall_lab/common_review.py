"""Verify the physical scanner's angle after the sealed run. Do not turn an original failure into a pass."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from common import load,write,table,sha,objhash
from review import subgroup,pairs,weights
from auto_audit import examiner
from sweep_audit import check_one
from audit_wall import save
from mount_fit import fit
import common_study as s

@lru_cache(maxsize=15)
def mount(name):
    record=s.mp.fit_for(name)
    with np.load(s.mp.SESSIONS/(name+".npz"),allow_pickle=False) as z:
        fit2=fit(dict(z))
    assert fit2["qualified"] and record["calibrated_mount_deg"]==fit2["calibrated_mount_deg"]
    return record

def verify_triplet(work):
    jobs,key=work
    assert tuple(j["method"] for j in jobs)==s.METHODS
    a,b,c=jobs
    assert a["extrinsic"]==s.mp.EXTRINSIC
    assert b["cal_session"]==c["cal_session"]
    calc=mount(c["cal_session"])
    assert calc["seed"]!=a["seed"] and calc["injected_deg"]==a["sensor"]["drift_deg"]
    assert b["extrinsic"]==c["extrinsic"]==dict(a["extrinsic"],yaw=calc["calibrated_mount_deg"])
    raw=load(s.SPEC/"tasks"/(a["scene"]+".json"))
    axes=[]
    rows=[]
    for j in jobs:
        assert all(a[k]==j[k] for k in ("scene","profile","config","seed","stim","sensor","direction"))
        m,t=s.read(j,key)
        sc=s.scene(j)
        assert sc["input"]==s.task(raw,j["method"],j["extrinsic"]["yaw"])
        if not rows:
            first=m["initial_sha"]
            scan=t["ray_units"][0].copy()
            early=t["wall_log"][:6,:9].copy()
        assert first==m["initial_sha"]
        np.testing.assert_array_equal(scan,t["ray_units"][0])
        np.testing.assert_array_equal(early,t["wall_log"][:6,:9])
        x=check_one(sc,dict(j,method="R"),t,m)
        examiner(s.q.compile_task(sc["input"]),m,t)
        final,arrows=s.score(sc,t,m["stats"],j["sensor"],j["tag"])
        assert x["ok"]==final["before_axis_ok"] and x["failure"]==final["before_axis_failure"]
        raw_checks=m["stats"]["angles"]
        peaks=[v["peak_deg"] for v in final["angles"] if "peak_deg" in v]
        for prop in ("ok","failure","max_constraint_deg","arrows_passed","intervals_ok","entry_error_deg","strict_capped_s",
                    "physical_device_deg","planning_device_deg","before_axis_ok","before_axis_peak_deg","before_axis_failure",
                    "device_peak_deg","physical_device_met","device_zones"):
            x[prop]=final[prop]
        x.update(method=j["method"],raw_task_sha=objhash(raw),same_initial_input=True,
           observed_max_deg=max(peaks,default=None),
           violation_any=any(a.get("peak_deg",0.)>a.get("tolerance_deg",3.)+1.e-10 for a in final["angles"]),
           new_rejection=int(final["before_axis_ok"] and not final["ok"]),calibration=j.get("cal_session"),
           pose_mount_deg=j["extrinsic"]["yaw"],actual_offset_deg=j["sensor"]["drift_deg"],
           setup_s=calc["duration_s"] if j.get("cal_session") else 0.,
           all_device_ok=int(final["physical_device_met"]==final["device_zones"]))
        rows.append(x)
        for v in arrows:
            r=next(z for z in raw_checks if z["index"]==v["index"])
            axes.append(dict(v,scene=j["scene"],seed=j["seed"],profile=j["profile"],method=j["method"],
                command_passed=r["ok"],command_peak_deg=r.get("peak_deg"),passed=x["ok"]))
    return rows,axes

def collect(data,key):
    rows=[r for group,_ in data for r in group]
    axes=[a for _,AA in data for a in AA]
    save(rows,key,s.E)
    table(s.E/"axes.csv",axes)
    summaries=[]
    comparisons=[]
    outcomes=[]
    for profile in s.PROFILES:
        arms={}
        for m in s.METHODS:
            a=[v for v in rows if v["method"]==m and v["profile"]==profile]
            assert len(a)==(150 if profile==s.FRESH else 5)
            arms[m]=a
            z=subgroup(profile,m,a)
            z.update(prior_pass=sum(v["before_axis_ok"] for v in a),
                additional_rejected=sum(v["new_rejection"] for v in a),
                device_tasks_met=sum(v["all_device_ok"] for v in a),
                device_zones=sum(v["device_zones"] for v in a),
                met_zones=sum(v["physical_device_met"] for v in a),
                physical_peak_deg=max((v["device_peak_deg"] for v in a if v["device_peak_deg"] is not None),default=None),
                raw_peak_deg=max(v["before_axis_peak_deg"] for v in a),under_positive=sum(v["actual_offset_deg"]>0 for v in a),
                successes_positive=sum(v["ok"] for v in a if v["actual_offset_deg"]>0))
            summaries.append(z)
            print(profile,m,z["prior_pass"],"->",z["passed"],"device",z["device_tasks_met"],"zones",z["met_zones"],"/",z["device_zones"],z["failures"])
        for ref,alt in (("Z17","X17"),("V17","X17"),("V17","Z17")):
            left,right=arms[ref],arms[alt]
            stats=pairs(profile,left,right,ref,alt)
            comparisons.extend(stats)
            d=100.*np.array([v["all_device_ok"]-u["all_device_ok"] for u,v in zip(left,right)])
            ci=np.percentile(weights(profile,left)@d/len(left),[2.5,97.5])
            outcomes.append(dict(stats[0],axis_difference_pp=d.mean(),axis_low=ci[0],axis_high=ci[1]))
    table(s.E/"groups.csv",summaries)
    table(s.E/"paired.csv",comparisons)
    table(s.E/"effects.csv",outcomes)
    primary=outcomes[-3]
    assert primary["source"]=="Z17" and primary["variant"]=="X17" and primary["matched"]==150
    write(s.E/"summary.json",dict(lock=key,groups=summaries,primary=primary,
       n_starts=len(data),calibration_sessions=len(set(v["calibration"] for v in rows if v["calibration"])),
       note="Original controller and body exam retained. A new rejection means the actual device axis violated the drawing despite internal success. Compare actual device alone separately; it does not grant task success.",
       sha={k:sha(s.E/k) for k in ("trials.csv","axes.csv","groups.csv","paired.csv","effects.csv","failures.csv")}))
    print(primary)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=6)
    p.add_argument("--first",action="store_true")
    args=p.parse_args()
    key=s.verify()
    jobs=s.registered()
    if args.first:jobs=jobs[:3]
    else:
        routes,draws=s.bank()
        assert objhash(draws)==objhash(load(s.SPEC/"draws.json"))
        assert jobs==list(s.schedule(list(routes)[1:]))
        plans=load(s.SPEC/"plans.json")
        seen=set()
        for j in jobs:
            k=s.key_for(j)
            if k in seen:continue
            raw=routes[j["scene"]]
            assert raw==load(s.SPEC/"tasks"/(j["scene"]+".json"))
            old,new,changes=s.prepare(raw,j["method"],j["extrinsic"]["yaw"])
            assert objhash(new)==plans[k]["digest"]==objhash(s.scene(j))
            assert objhash(changes)==objhash(plans[k]["changes"])
            seen.add(k)
        assert seen==set(plans)
    data=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for i,out in enumerate(pool.map(verify_triplet,[(jobs[k:k+3],key) for k in range(0,len(jobs),3)]),1):
            data.append(out)
            if not i%15:print(i,len(jobs)//3)
    if args.first:print([(r["method"],r["failure"]) for r in data[0][0]])
    else:
        assert len(data)==165 and key==s.verify()
        collect(data,key)
