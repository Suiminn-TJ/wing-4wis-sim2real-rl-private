"""Audit every sweep using independent truth reconstruction and public-only receiver replay."""
import argparse
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from common import write,load,table,sha
from scenes import fixture
from v5_exam import series
import audit_wall
from wall_filter import DETAIL
from wall_run import local_map
from ranger import Scan
from sweep import TimedFusion,STEPS
from sweep_sensor import SweepingLaser
from walls import DEG,DT

def replay(sc,j,t,unused):
    """This half of the check never asks for a true pose or the desired trajectory."""
    r=t["wall_log"]
    assert list(t["wall_columns"])==list(DETAIL) and np.isfinite(r).all()
    assert np.array_equal(r[:,0],np.arange(len(r)))
    ex=j["extrinsic"]
    f=TimedFusion(local_map(sc),"hybrid",mount_rad=ex["yaw"]*DEG,offset=complex(ex["x"],ex["y"]),
                  deskew=j["method"]=="R",direction=j["direction"])
    delay=j["sensor"]["lag_ms"]//20
    assert delay>=STEPS and np.array_equal(t["ray_tick"],np.arange(0,len(r)-STEPS,STEPS))
    assert t["ray_units"].shape==(len(t["ray_tick"]),720) and t["ray_units"].dtype==np.uint16
    packets={int(s)+delay:(int(s),u) for s,u in zip(t["ray_tick"],t["ray_units"])}
    for i,row in enumerate(r):
        f.step(i,int(row[1]),complex(*row[2:4]),row[4],complex(*row[5:7]),row[7],bool(row[8]),packets.get(i))
    np.testing.assert_allclose(f.log,r,rtol=0,atol=1.e-9)
    np.testing.assert_array_equal(f.coverage,t["sweep_coverage"])
    np.testing.assert_array_equal(f.map.counts,t["continuity"])
    return f

def regen(sc,j,t,poses):
    """Sensor generation only, after the independent verdict and public replay."""
    spec=Scan(**j["sensor"])
    laser=SweepingLaser(spec,j["seed"],instant=j["method"]=="G",direction=j["direction"])
    edges=fixture(sc).segments
    for tick in range(len(t["wall_log"])):laser.emit(tick,poses[tick],edges)
    np.testing.assert_array_equal(np.asarray([r for _,r in laser.tape]),t["ray_units"])
    return t["ray_units"].size

def check_one(sc,j,t,meta):
    def receipts(sc,mask,t,cls):return replay(sc,j,t,cls)
    def cast(sc,mask,t,poses):return regen(sc,j,t,poses)
    with patch.object(audit_wall,"receipts",receipts),patch.object(audit_wall,"rays",cast):
        x=audit_wall.verify_one(sc,dict(j,method="H"),meta,t)
    tt,q=series(t)
    # Bound interpolation at every available physical millisecond. All intervals are 20 ms.
    n=(len(q)-1)//20
    assert len(q)==n*20+1
    approx=np.column_stack([np.interp(tt,tt[::20],z[::20]) for z in q.T])
    discrepancy=approx-q
    td=np.arange(0,len(q)-100,100)
    assert len(td)>0
    yaw=np.abs(q[td+100,2]-q[td,2])/DEG
    move=1000*np.linalg.norm(q[td+100,:2]-q[td,:2],axis=1)
    mask=t["wall_log"][:,29]>0
    idx=np.nonzero(mask)[0]
    idx=idx[idx*20<len(q)]
    pose=t["wall_log"][idx,9:12]
    used=pose-q[idx*20]
    error=np.angle(np.exp(1j*used[:,2]))/DEG
    covering=t["sweep_coverage"]
    assert len(covering)>0 and np.all(covering[:,3]<=covering[:,2])
    assert np.all((covering[:,0]-covering[:,1])*20==j["sensor"]["lag_ms"])
    assert not x["unready_nonzero"] and not x["stale_nonzero"]
    assert not x["first_fit_s"] or x["first_fit_s"]>=.100-1.e-9
    return dict(x,method=j["method"],phase_sign=j["direction"],first_return_age_ms=j["sensor"]["lag_ms"],
        translation_during_scan_mm=move.max(),motion_during_scan_deg=yaw.max(),
        physical_interpolation_peak_mm=np.max(np.linalg.norm(discrepancy[:,:2],axis=1))*1.e3,
        angular_interpolation_peak_deg=np.max(abs(discrepancy[:,2]))/DEG,
        ready_yaw_rms_deg=np.sqrt(np.mean(error**2)) if len(error) else None,
        ready_yaw_peak_deg=np.max(abs(error)) if len(error) else None,
        ready_xy_rms_mm=1.e3*np.sqrt((used[:,:2]**2).sum(axis=1).mean()) if len(used) else None,
        beams_input=covering[:,2].sum(),beams_used=covering[:,3].sum())

def audit_job(info):
    from sweep_study import read,scene
    j,key=info
    meta,t=read(j,key)
    return check_one(scene(j["scene"]),j,t,meta)

def analyze(data,directory):
    from compare import avg
    from review import subgroup,pairs
    import compare as base
    pool=defaultdict(lambda:defaultdict(list))
    for r in data:pool[r["profile"]][r["method"]].append(r)
    metrics=("ready_yaw_rms_deg","ready_xy_rms_mm","ready_yaw_peak_deg","used_xy_rms_mm","yaw_rms_used_deg")
    summary=[]
    deltas=[]
    isolated=[]
    for name,methods in pool.items():
        for m,rows in methods.items():
            q=subgroup(name,m,rows)
            q.update({key:avg(rows,key) for key in metrics})
            for key in ("physical_interpolation_peak_mm","angular_interpolation_peak_deg","motion_during_scan_deg",
                        "translation_during_scan_mm","valid_scan_age_max_ms"):
                q[key]=max(x[key] for x in rows if x[key] is not None)
            summary.append(q)
            print(name,m,q["passed"],"/",len(rows),"unreleased",q["no_handover"],q["failures"],
                  "mean ready xy mm",round(q["ready_xy_rms_mm"],3),"mean yaw deg",round(q["ready_yaw_rms_deg"],3))
        for left,right in (("G","U"),("G","R"),("U","R")):
            if left not in methods or right not in methods:continue
            label="fresh_"+name if name=="sweep_unknown" else name
            with patch.object(base,"QUALITY",base.QUALITY+metrics):
                deltas.extend(dict(r,group=name) for r in pairs(label,methods[left],methods[right],left,right))
        if name not in ("sweep_reverse","sweep_120","sweep_140","sweep_map"):continue
        # Distinct conditions share an identical, byte-verified start.
        for m,rows in methods.items():
            original=pool["rolling"][m]
            tags={(r["scene"],r["seed"]) for r in rows}
            matched=[r for r in original if (r["scene"],r["seed"]) in tags]
            assert len(matched)==len(rows)==25
            for variant,rr in (("baseline",matched),(name,rows)):
                z=subgroup(name,m,rr)
                isolated.append(dict(z,condition=variant,first_age_ms=rr[0]["first_return_age_ms"],
                    observed_age_max_ms=max(v["valid_scan_age_max_ms"] for v in rr),
                    worst_handoff_s=max((x["abort_release_s"] for x in rr if x["abort_release_s"] is not None),default=None)))
            with patch.object(base,"QUALITY",base.QUALITY+metrics):
                deltas.extend(pairs(name,matched,rows,m+"-baseline",m))
    table(directory/"groups.csv",summary)
    table(directory/"paired.csv",deltas)
    table(directory/"exposures.csv",isolated)
    write(directory/"summary.json",dict(episodes=len(data),sha=sha(directory/"trials.csv"),groups=summary,
         differences=[r for r in deltas if r["metric"]=="success_pp"]))

def main(a):
    import sweep_study as p
    from compare import read
    key=p.verify()
    if a.review:
        manifest=load(p.E/"verification.json")
        assert manifest["lock"]==key and manifest["sha"]==sha(p.E/"trials.csv")
        return analyze(read(p.E/"trials.csv"),p.E)
    jobs=[v for v in load(p.SPEC/"jobs.json") if not a.profile or v["profile"] in a.profile]
    if a.limit:jobs=jobs[:a.limit]
    assert jobs
    arms=Counter()
    starts={}
    rows=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for z in pool.map(audit_job,[(job,key) for job in jobs]):
            assert starts.setdefault((z["scene"],z["seed"]),z["initial_sha"])==z["initial_sha"]
            rows.append(z)
            arms[z["method"],z["failure"]]+=1
            if len(rows)%100==0:print(len(rows),"/",len(jobs))
    print("Verified",len(rows),arms)
    assert p.verify()==key
    if len(rows)==load(p.SPEC/"lock.json")["total"]:
        audit_wall.save(rows,key,p.E)
        analyze(read(p.E/"trials.csv"),p.E)

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers",type=int,default=4,choices=range(1,9))
    cli.add_argument("--profile",nargs="+")
    cli.add_argument("--review",action="store_true")
    cli.add_argument("--limit",type=int)
    main(cli.parse_args())
