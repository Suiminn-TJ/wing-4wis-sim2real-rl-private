"""Audit paired blackouts from the actual beam-loss instant, not just the later veto."""
from concurrent.futures import ProcessPoolExecutor
import argparse
from functools import lru_cache
import numpy as np
from common import load,table,write,sha
from v5_faults import details,digest
from sweep import phases
from sweep_audit import check_one
from auto_audit import examiner
from audit_wall import save
from brake_geometry import envelope
from wall_filter import WHY
from review import subgroup
import interruption as g

@lru_cache(maxsize=1)
def baselines():
    return {j["tag"]:j for j in load(g.p.SPEC/"jobs.json") if j["profile"]=="check_zero" and j["method"]=="V17"}

def one(work):
    j,key,parent=work
    scene=j["scene"]
    control=baselines()[j["prior_tag"]]
    assert all(j[k]==control[k] for k in ("scene","method","config","seed","extrinsic","stim","direction"))
    assert dict(control["sensor"],blackout_s=j["sensor"]["blackout_s"])==j["sensor"]
    orig,old=g.p.read(control,parent)
    assert orig["evidence"]==j["prior_sha"] and orig["stats"]["ok"]
    m,t=g.read(j,key)
    z=m["stats"]
    sc=g.q.scene(scene)
    assert m["initial_sha"]==orig["initial_sha"]
    status=examiner(g.q.scene(scene,False),m,t)
    x=check_one(sc,dict(j,method="R"),t,m)
    trial=dict(x,tag=j["tag"],method=j["method"],original_verdict=status)
    onset=j["sensor"]["blackout_s"]
    stamp=g.ONSET[scene]
    received=round(stamp+.1,3)
    # First possible controller effect is delivery of the first affected complete sweep.
    assert digest(old,received)==digest(t,received)
    k=round(received/.02)
    np.testing.assert_array_equal(old["wall_log"][:k],t["wall_log"][:k])
    e=round(stamp/.1)
    np.testing.assert_array_equal(old["ray_units"][:e],t["ray_units"][:e])
    keep=(stamp+phases(j["direction"])*.02)<onset-1.e-8
    scan=t["ray_units"][e]
    assert np.array_equal(scan,np.where(keep,old["ray_units"][e],0)) and not t["ray_units"][e+1:].any()
    info=t["wall_log"][k]
    assert abs(info[12]*.02-stamp)<1.e-8
    assert z["abort_at_s"] is not None and z["abort_at_s"]>=received-1.e-8
    d=details(z,t,sc,onset,z["abort_reason"])
    assert not z["ok"] and not d["nonzero_after_abort"] and not d["stale_nonzero"]
    a=envelope(sc,t,z["abort_at_s"],onset)
    assert abs(a["max_displacement_mm"]-d["drift_mm"])<1.e-8
    assert abs(a["max_post_displacement_mm"]-d["post_trigger_mm"])<1.e-8
    report=dict(tag=j["tag"],prior=j["prior_tag"],seed=j["seed"],scene=scene,
                phase_ms=g.PHASE[j["profile"]],received_s=received,arrival_delay_ms=round((received-onset)*1000),
                partial_echoes=np.count_nonzero(scan),complete_echoes=np.count_nonzero(old["ray_units"][e]),
                packet=WHY[int(info[14])],last_valid_stamp_s=round(t["wall_log"][round(z["abort_at_s"]/.02),13]*.02,4),
                stable_after_trigger_ms=d["stable_ms"]-d["detection_ms"] if d["stable_ms"] is not None else None,
                handover_from_onset_s=z["elapsed_s"]-onset if z["released"] else None,
                exact_past=digest(t,received),**a,**d)
    return trial,report

def summarize(rows,axis,value):
    armed=[x for x in rows if x["scene"]=="P8"]
    item=dict(group=axis,value=value,n=len(rows),spins=len(armed),moving=sum(r["moving"] for r in rows),
       released=sum(r["confirmed_end"] for r in rows),unsafe=sum(r["nonzero_after_abort"] for r in rows),
       collisions=sum(r["collisions"] for r in rows),age_violations=sum(r["stale_nonzero"] for r in rows),
       first_survives=sum(r["packet"] in ("valid","overlap") for r in rows),min_post_onset_mm=min(r["min_post_onset_mm"] for r in rows))
    for field in ("detection_ms","stable_ms","stable_after_trigger_ms","handover_from_onset_s","speed_mps",
             "max_displacement_mm","max_post_displacement_mm","max_heading_excursion_deg","total_arc_mm","post_arc_mm",
             "distance_to_trigger_mm","clearance_loss_mm","loss_after_trigger_mm"):
        values=[r[field] for r in rows if r[field] is not None]
        for name,fn in (("min",min),("median",np.median),("max",max)):
            item[name+"_"+field.removeprefix("max_")]=fn(values) if values else None
    print(axis,value,len(rows),item["released"],item["max_detection_ms"],item["max_stable_ms"],item["max_displacement_mm"],item["max_clearance_loss_mm"])
    return item

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=4)
    p.add_argument("--first",action="store_true")
    args=p.parse_args()
    key=g.verify()
    jobs=load(g.SPEC/"jobs.json")
    token=g.p.verify()
    if args.first:jobs=jobs[:3]
    with ProcessPoolExecutor(args.workers) as pool:out=list(pool.map(one,[(j,key,token) for j in jobs]))
    trials,reports=map(list,zip(*out))
    stats=[summarize(reports,"all","all")]
    for field in ("scene","phase_ms"):
        for k in sorted(set(r[field] for r in reports)):
            stats.append(summarize([r for r in reports if r[field]==k],field,k))
    if not args.first:
        assert len(trials)==75 and g.verify()==key
        save(trials,key,g.E)
        table(g.E/"groups.csv",[subgroup(name,"V17",[x for x in trials if x["profile"]==name]) for name in g.PHASE])
        table(g.E/"braking.csv",reports)
        table(g.E/"intervals.csv",stats)
        write(g.E/"summary.json",dict(key=key,report=stats[0],records=sha(g.E/"braking.csv"),intervals=sha(g.E/"intervals.csv")))
