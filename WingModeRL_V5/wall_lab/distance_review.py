"""Audit range as the sole simulated sensor change, including unmodified reference starts."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import write,load,table,sha,objhash
from audit_wall import save
from sweep_audit import check_one
from review import pairs,subgroup
from guidance import check,loss
from signal_preview import preview
from visibility_check import at_stop
from distance_trial import co,f
import distance_trial as r

def baseline(j):
    return co if j["profile"]==co.FRESH else f

def audit(job):
    a,b,key=job
    assert r.extend(a)==b
    parent=baseline(a)
    reference=co.scene(a) if parent is co else f.scene(a["scene"])
    sc=r.scene(b)
    assert objhash(reference)==objhash(sc)
    inputs={}
    rows=[]
    alarms=[]
    changes=[]
    for j in (a,b):
        m,t=(parent.read(j,sha(parent.SPEC/"lock.json")) if j is a else r.read(j,key))
        x=check_one(sc,dict(j,method="R"),t,m)
        if j is a:
            inputs["scan"]=t["ray_units"][0].copy()
            inputs["start"]=m["initial_sha"]
            inputs["pose"]=t["wall_log"][:6,:9].copy()
        else:
            assert inputs["start"]==m["initial_sha"]
            keep=inputs["scan"]!=0
            np.testing.assert_array_equal(t["ray_units"][0][keep],inputs["scan"][keep])
            np.testing.assert_array_equal(t["wall_log"][:6,:9],inputs["pose"])
        z=m["stats"]
        hardware=None
        if parent is co:
            z,axes=co.score(sc,t,z,j["sensor"],j["tag"])
            hardware=z["physical_device_deg"]
            for k in ("ok","failure","max_constraint_deg","arrows_passed","intervals_ok","entry_error_deg","strict_capped_s"):
                x[k]=z[k]
            x["violation_any"]=any(v.get("peak_deg",0.)>v.get("tolerance_deg",3.)+1.e-10 for v in z["angles"])
            x["observed_max_deg"]=max((v["peak_deg"] for v in z["angles"] if "peak_deg" in v),default=None)
        else:
            from quality import axis_check
            axes=axis_check(sc,t,j["tag"])
        devices=[v for v in axes if v["axis"]=="device"]
        if z["ok"]:assert all(v["axis_ok"] for v in axes)
        x.update(method=j["method"],matched_profile=j["profile"],range_m=j["sensor"].get("range_m",1.7),
           plan=objhash(sc),prior_verdict=m["stats"]["failure"],prior_ok=m["stats"]["ok"],
           actual_device=hardware if hardware is not None else sc["input"].get("device_yaw_deg"),
           device_peak_deg=max((v["max_error_deg"] for v in devices if v["samples"]),default=None),
           device_zones=len(devices),device_met=sum(v["axis_ok"] for v in devices),cal_session=j["cal_session"])
        # This advisory uses no execution trajectory, label or ground-truth offset.
        alert=check(sc,j["extrinsic"],x["range_m"])
        noisy=preview(sc,j["extrinsic"],j["sensor"])
        assert alert["complete"] and noisy["complete"]
        lost=loss(sc,z,t)
        assert bool(lost)==(z["failure"]=="wall_lost")
        hard=bool(alert["alerts"])
        weak=hard or bool(alert["thin"])
        danger=bool(noisy["alerts"])
        local=[v for v in noisy["alerts"] if lost and v["segment"]==lost["segment"]]
        alarms.append(dict(tag=j["tag"],profile=j["profile"],method=j["method"],scene=j["scene"],seed=j["seed"],
            range_m=x["range_m"],samples=noisy["samples"],draws=noisy["trials_per_pose"],probes_failed=noisy["failed"],
            worst=noisy["peak"],hard=int(hard),weak=int(weak),noise=int(danger),joint=int(weak or danger),
            lost=int(bool(lost)),outcome=z["failure"],same_segment=int(bool(local)),
            alert_segment=noisy["alerts"][0]["segment"] if danger else None,
            actual_segment=lost["segment"] if lost else None,at_s=lost["time_s"] if lost else None,
            distance_to_closest_marker_m=min((np.linalg.norm(np.subtract(v["weak_xy"],lost["xy"])) for v in local),default=None)))
        if lost:
            k=int(round(lost["arrival_s"]/.02))
            x.update(failed_chords=int(t["continuity"][k,1]),failure_stamp_s=lost["stamp_s"])
            for v in at_stop(j):
                changes.append(dict(v,method=j["method"],profile=j["profile"],range_m=x["range_m"],
                   original_surviving_chords=t["continuity"][k,1],original_candidates=t["continuity"][k,0]))
        else:x.update(failed_chords=None,failure_stamp_s=None)
        rows.append(x)
    return rows,alarms,changes

def summarize(data,key):
    rows=[x for pair,_,_ in data for x in pair]
    alarm=[x for _,a,_ in data for x in a]
    frames=[v for _,_,ch in data for v in ch]
    assert len(rows)==len(alarm)==600
    save(rows[1::2],key,r.E)
    table(r.E/"matched.csv",rows)
    table(r.E/"alerts.csv",alarm)
    table(r.E/"frame_replay.csv",frames)
    stats=[]
    comparisons=[]
    scores=[]
    for name,method in r.PROFILES.items():
        groups=[]
        for m in (method,method[0]+"34"):
            arm=[x for x in rows if x["method"]==m]
            assert len(arm)==150
            groups.append(arm)
            z=subgroup(name,m,arm)
            z.update(device_zones=sum(q["device_zones"] for q in arm),device_met=sum(q["device_met"] for q in arm),
               passed_device_peak_deg=max((q["device_peak_deg"] for q in arm if q["ok"] and q["device_peak_deg"] is not None),default=None))
            stats.append(z)
            print(name,m,z["passed"],z["failures"],"released",z["released"])
            for criterion in ("hard","weak","noise","joint"):
                for by_route in (False,True):
                    tests={}
                    for q in alarm:
                        if q["method"]!=m:continue
                        k=q["scene"] if by_route else q["tag"]
                        a,b=tests.get(k,(0,0))
                        tests[k]=(max(a,q[criterion]),max(b,q["lost"]))
                    c=Counter(tests.values())
                    scores.append(dict(profile=name,method=m,criterion=criterion,
                        unit="route" if by_route else "episode",n=len(tests),
                        warned_and_lost=c[1,1],warned_no_loss=c[1,0],missed=c[0,1],clear_no_loss=c[0,0]))
        diff=pairs(name,*groups,method,method[0]+"34")
        print(diff[0])
        comparisons+=diff
    table(r.E/"groups.csv",stats)
    table(r.E/"paired.csv",comparisons)
    table(r.E/"alerts_audit.csv",scores)
    write(r.E/"summary.json",dict(lock=key,groups=stats,contrasts=[v for v in comparisons if v["metric"]=="success_pp"],
         events=[dict(method=m,change=a,n=n) for (m,a),n in Counter((x["method"],x["change"]) for x in frames if x["valid"]).items()],
         note="One changed final packet at a fixed state is not a completed run. Pair counts use full dynamic simulation. Static warnings do not affect control.",
         sha={k:sha(r.E/k) for k in ("matched.csv","alerts.csv","alerts_audit.csv","paired.csv","groups.csv","frame_replay.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=6,choices=range(1,9))
    p.add_argument("--first",action="store_true")
    p.add_argument("--sample",nargs="+")
    a=p.parse_args()
    key=r.verify()
    jobs=list(zip(r.registry(),r.registered()))
    assert len(jobs)==300 and all(r.extend(x)==y for x,y in jobs)
    if a.first:jobs=jobs[:1]
    if a.sample:jobs=[(x,y) for x,y in jobs if x["scene"] in a.sample and x["seed"]%100==1]
    assert jobs
    data=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for n,out in enumerate(pool.map(audit,[(x,y,key) for x,y in jobs]),1):
            data.append(out)
            if not n%15:print(n,len(jobs))
    if a.first or a.sample:
        for rows,alarm,edits in data:
            print([(v["method"],v["failure"]) for v in rows],[(v["noise"],v["worst"]) for v in alarm])
            print([(v["change"],v["signal"],v["valid"]) for v in edits])
    else:
        assert len(data)==300 and r.verify()==key
        summarize(data,key)
