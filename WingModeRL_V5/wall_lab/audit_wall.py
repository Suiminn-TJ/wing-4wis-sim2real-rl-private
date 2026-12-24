"""Independent transcript, ray generation, paired-state and frozen 1 ms exam checks. No motion issuance."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import math
import numpy as np
from common import load,write,table,sha
from v5_exam import assess,series
from audit import xy_only
from metrics import fields
from wing_mj.v3.route import wrap
from scenes import fixture
from ranger import Scan,Laser
from wall_run import local_map
from wall_filter import Fusion,DETAIL,WHY,ABORT
from walls import DT,DEG
from plan_wall import SPEC,W,E,lookup,scoring,verify,METHODS,WITH_RAYS
from study_wall import read
from sync_heading import Synchronized
import check

KEYS=("ok","failure","native_success","safe","progress","released","timeout","collision","protect_stop",
      "stale_nonzero","abort_reason","abort_release_s","elapsed_s","strict_capped_s","no_motion_s","switches",
      "rapid_return_pairs","slip_mean_m_s","steering_total_deg","jerk_rms_m_s3","clearance_lt69_s","guard_scaled_s",
      "guard_block_s","gate_peak_m","waypoint_max_m","final_speed_mps","dense_rms_m","dense_peak_m","goal_yaw_deg",
      "goal_radius_m","spin_ok","directed_ok","intervals_ok","gates_verified","arrow_count","arrows_passed",
      "entry_error_deg","truth_period_ms","examiner_steps","age_max_ms","max_stale_motion_mps","pivot_radius_m",
      "pivot_drift_m","owner_end","max_constraint_deg","ordered","spin_worst_deg","v4_engineering_ok")

def first(mask,values):
    valid=np.flatnonzero(mask)
    if len(valid):return float(values[valid[0]])

def with_tail(a,n):
    if len(a)==n:return np.concatenate([a[1:],a[-1:]])
    assert len(a)==n+1
    return a[1:]

def receipts(sc,j,t,cls=Fusion):
    """Replay using ONLY public measurements, prior walls, wheel/gyro signals, and received integer packets."""
    r=t["wall_log"]
    assert list(t["wall_columns"])==list(DETAIL) and np.isfinite(r).all()
    assert np.array_equal(r[:,0],np.arange(len(r)))
    s=Scan(**j["sensor"])
    ex=j["extrinsic"]
    fit=cls(local_map(sc),METHODS[j["method"]],mount_rad=ex.get("yaw",0.)*DEG,
            offset=complex(ex.get("x",0),ex.get("y",0)))
    ticks=t["ray_tick"]
    assert np.array_equal(ticks,np.arange(0,len(r),s.cadence))
    assert t["ray_units"].dtype==np.uint16 and t["ray_units"].shape==(len(ticks),720)
    packets={int(tick+s.lag_ms//20):(int(tick),values) for tick,values in zip(ticks,t["ray_units"])}
    for i,row in enumerate(r):
        xy=complex(*row[2:4])
        v=complex(*row[5:7])
        fit.step(i,int(row[1]),xy,row[4],v,row[7],bool(row[8]),packets.get(i))
    np.testing.assert_allclose(fit.log,r,atol=1.e-9,rtol=0.)
    if "continuity" in t:np.testing.assert_array_equal(fit.map.counts,t["continuity"])
    return fit

def rays(sc,j,t,poses):
    """Independent sensor-side reconstruction after scoring. No truth enters receipts()."""
    edges=fixture(sc).segments
    device=Laser(Scan(**j["sensor"]),j["seed"])
    for tick in t["ray_tick"]:
        device.emit(int(tick),poses[tick],edges)
    generated=np.array([q for tick,q in device.tape])
    np.testing.assert_array_equal(generated,t["ray_units"])
    if j["config"]["layer"]=="D3":
        stock=t["scan_range"]
        np.testing.assert_array_equal(np.rint(500*np.where(np.isfinite(stock),stock,0)).astype(np.uint16),generated)
    return generated.size

def diagnostics(sc,j,t,meta,f,q,cls=Fusion):
    n=len(f["time"])
    pos=np.column_stack([f["x"],f["y"],f["yaw"]])
    pose=np.column_stack([f["pub_x"],f["pub_y"],f["pub_yaw"]])
    raw=pose.copy()
    before=0
    off=np.zeros(n)
    extras={}
    if j["method"] in WITH_RAYS:
        fit=receipts(sc,j,t,cls)
        r=t["wall_log"]
        rays_checked=rays(sc,j,t,np.vstack([q[0],pos]))
        np.testing.assert_allclose(with_tail(r[:,9:12],n),pose,atol=1.e-9,rtol=0)
        np.testing.assert_allclose(with_tail(r[:,5:8],n),np.column_stack([f["pub_vx"],f["pub_vy"],f["pub_w"]]),atol=1.e-9,rtol=0)
        np.testing.assert_allclose(with_tail((r[:,0]-r[:,1])*20.,n),f["age_ms"],atol=1.e-5,rtol=0)
        raw=with_tail(r[:,2:5],n)
        off=with_tail(r[:,26],n)
        signals=r[:,14].astype(int)
        obs=r[:,12]>=0
        anchor=signals==WHY.index("valid")
        overlap=signals==WHY.index("overlap")
        use=obs&(r[:,29]>0)
        assert not np.any((r[:,29]>0)&((r[:,13]<0)|(r[:,0]-r[:,13]>10)))
        assert not np.any(overlap&((r[:,33]<0)|(r[:,0]-r[:,33]>10/DT+10)))
        guard=t["trace"][:,30:33]
        before=np.count_nonzero(np.linalg.norm(guard[r[:n,29]==0],axis=1)>1.e-7)
        assert not before,(j["tag"],before)
        a=meta["row"]["alignment"]
        assert fit.count==a["count"]
        age=(r[:,0]-r[:,13])*.020
        arc=r[overlap,34]
        extras.update(first_fit_s=a["first_ready_s"],fit_count=a["count"],sensor_replay_cells=rays_checked,
           frames=len(t["ray_tick"]),received=int(obs.sum()),anchor_scans=int(anchor.sum()),relative_scans=int(overlap.sum()),
           relative_arc_max_m=max(arc,default=0.),relative_age_max_s=max((r[overlap,0]-r[overlap,33])*DT,default=0.),
           unusable_scans=int(np.sum(obs&~(anchor|overlap))),empty_scans=int((t["ray_units"].sum(axis=1)==0).sum()),
           valid_echo_pct=100*np.count_nonzero(t["ray_units"])/rays_checked,valid_scan_age_max_ms=1000*max(age[r[:,29]>0],default=0.),
           first_abort_s=first(r[:,30]>0,r[:,0]*DT),first_no_wall_s=first(signals==WHY.index("no_wall"),r[:,0]*DT),
           first_overlap_s=first(overlap,r[:,0]*DT),scan_fit_ms_p95=a["wall_ms_p95"],wall_tick_ms=a["wall_tick_ms"],
           ray_ms_p95=a["ray_ms_p95"],map_angle_deg=a["map_rotation_deg"],map_raw_conflict_peak_mm=a["max_map_error_mm"],
           wall_signal_end=WHY[int(r[obs,14][-1])] if obs.any() else "waiting",wall_abort=fit.abort,
           block_votes=int(np.max(t["gate_votes"][:,2])),unready_nonzero=before,
           startup_used_deg=float(wrap(r[0,11]-q[0,2])/DEG),startup_raw_deg=float(wrap(r[0,4]-q[0,2])/DEG))
    elif j["method"] in ("F","S"):
        with patch.object(check,"Alignment",Synchronized if j["method"]=="S" else check.Alignment):
            check.replay_fit(meta["row"],t,j["method"])
        raw[:,2]=t["yaw_log"][1:,1]
        off=t["yaw_log"][1:,3]
        a=meta["row"]["observer"]
        extras.update(first_fit_s=a["first_s"],fit_count=a["accepted"])
    else:extras.update(first_fit_s=None,fit_count=0)
    e0=wrap(raw[:,2]-pos[:,2])/DEG
    e=wrap(pose[:,2]-pos[:,2])/DEG
    xy=np.linalg.norm(pose[:,:2]-pos[:,:2],axis=1)*1.e3
    rawxy=np.linalg.norm(raw[:,:2]-pos[:,:2],axis=1)*1.e3
    stable=np.logical_and.accumulate((abs(e)<=1.)[::-1])[::-1]
    extras.update(yaw_rms_before_deg=np.sqrt(np.mean(e0**2)),yaw_rms_used_deg=np.sqrt(np.mean(e**2)),
        bias_median_deg=np.median(e0),post_median_deg=np.median(e),estimate_abs_max_deg=max(abs(off)),
        used_xy_peak_mm=max(xy),raw_xy_peak_mm=max(rawxy),used_xy_rms_mm=np.sqrt(np.mean(xy**2)),
        used_yaw_peak_deg=max(abs(e)),used_xy_p95_mm=np.percentile(xy,95),raw_xy_rms_mm=np.sqrt(np.mean(rawxy**2)),
        stable_under1_s=first(stable,f["time"]),yaw_at_end_deg=e[-1],raw_yaw_end_deg=e0[-1],
        first_under69_s=first(f["clearance"]<.069,f["time"]),abort_at_s=meta["row"].get("abort_at_s"),
        control_ms_p95=np.percentile(f["control_ms"],95),host_elapsed_s=meta["row"]["elapsed_wall_s"])
    return extras

def verify_one(sc,j,meta,t,cls=Fusion):
    key=j["tag"]
    row=meta["row"]
    assert row["method"]=="V5-OMNI" and row["seed"]==j["seed"]
    assert np.isfinite(t["qpos_qvel"]).all() and np.isfinite(t["wheels"]).all()
    assert np.all(t["mask"][np.arange(len(t["mask"])),t["decision"][:,5].astype(int)])
    z=assess(sc,row,t)
    m=meta["stats"]
    for k in (*KEYS,"angles","turns","min_clearance_m","segment_windows","gate_distances"):
        assert m[k]==z[k] or (isinstance(z[k],float) and math.isclose(m[k],z[k],abs_tol=1.e-9)),(key,k,m[k],z[k])
    tt,q=series(t)
    f=fields(t)
    ix=np.rint(1000*f["time"]).astype(int)
    assert round(tt[-1]*1000)==row["examiner_steps"] and z["truth_period_ms"]==1
    assert np.max(abs(q[ix,:2]-np.column_stack([f["x"],f["y"]])))<=5.01e-8
    dx,ordered=xy_only(sc,q)
    out={k:j[k] for k in ("tag","method","scene","seed","profile","stage")}
    out.update({k:z[k] for k in KEYS})
    peaks=[a["peak_deg"] for a in z["angles"] if "peak_deg" in a]
    out.update(match_key=key.rsplit("__",1)[0],initial_sha=meta["initial_sha"],state_sha=meta["state_sha"],
       raw_sha=meta["evidence"],source=j.get("use","fresh"),signed_injection_deg=(j.get("stim") or {}).get("deg"),
       stimulus=(j.get("stim") or {}).get("kind"),clearance_mm=1000*z["min_clearance_m"],
       xy_visited=ordered,xy_rms_mm=1000*np.sqrt(np.mean(dx**2)) if ordered else None,
       xy_max_mm=1000*max(abs(dx)) if ordered else None,observed_max_deg=max(peaks,default=None),
       first_arrow_s=min((a["start_s"] for a in z["angles"] if "start_s" in a),default=None),
       violation_any=any(a.get("peak_deg",0)>a.get("tolerance_deg",3.)+1.e-10 for a in z["angles"]),
       **diagnostics(sc,j,t,meta,f,q,cls))
    return out

def audit(work):
    j,key=work
    meta,t=read(j,key)
    return verify_one(scoring(lookup(j["scene"]),j["config"]),j,meta,t)

def main(a):
    key=verify()
    alljobs=load(SPEC/"jobs.json")
    tasks=[j for j in alljobs if (not a.stage or j["stage"] in a.stage) and (not a.profile or j["profile"] in a.profile)]
    if a.limit:tasks=tasks[:a.limit]
    assert tasks
    starts={}
    results=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for x in pool.map(audit,((j,key) for j in tasks)):
            assert starts.setdefault(x["match_key"],x["initial_sha"])==x["initial_sha"]
            results.append(x)
            if len(results)%100==0:print(len(results),"/",len(tasks))
    assert key==verify()
    print(len(results),"Verified",sum(r.get("sensor_replay_cells",0) for r in results),Counter(r["failure"] for r in results))
    if len(results)!=len(alljobs):return
    save(results,key)

def save(results,key,dest=E):
    f=dest/"trials.csv"
    table(f,results)
    table(dest/"failures.csv",[r for r in results if not r["ok"]])
    write(dest/"verification.json",dict(lock=key,sha=sha(f),n=len(results),
       linked=sum(r["source"]!="fresh" for r in results),truth_steps=sum(r["examiner_steps"] for r in results),
       ray_cells=sum(r.get("sensor_replay_cells",0) for r in results),
       methods=dict(Counter(r["method"] for r in results)),verdicts=dict(Counter(r["failure"] for r in results))))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",nargs="+")
    p.add_argument("--profile",nargs="+")
    p.add_argument("--limit",type=int)
    p.add_argument("--workers",type=int,default=5,choices=range(1,9))
    main(p.parse_args())
