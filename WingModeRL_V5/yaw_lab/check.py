"""Re-read raw trajectory files, re-examine the trajectory and check the causal filter transcript."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from pathlib import Path
from hashlib import sha256
import math
import numpy as np
from common import load,table,sha,write
from metrics import fields
from registry import REG,LAB,OUT,STAGES,validate,scene
from heading import DEG,Alignment
from drive import REASONS
from study import read_data,array_sha,physical,reference
from v5_exam import assess,series
from audit import xy_only
from wing_mj.v3.route import wrap

OUTDIR=LAB/"evidence"

def replay_fit(row,tape,variant):
    """Feed recorded raw receipts, not ground truth, back through the estimator."""
    x=tape["yaw_log"]
    f=fields(tape)
    n=len(f["time"])
    assert n+1==len(x) and n==len(tape["ctrl_log"]) and np.isfinite(x).all()
    assert np.allclose(f["pub_yaw"],x[1:,2],atol=1.e-9,rtol=0)
    effect=0. if variant in ("A","B","smooth","Cdir","base") else x[1:,3]
    assert np.max(np.abs(wrap(x[1:,1]-x[1:,2]-effect*DEG)))<1.e-9
    if variant in ("A","B","smooth","base"):
        assert np.max(abs(x[:,3]))<1.e-12
        return
    q=Alignment(prior=row["observer"]["prior_deg"]*DEG)
    observations=fields(tape,"decision")
    xy=np.r_[complex(observations["public_x"][0], observations["public_y"][0]),f["pub_x"]+1j*f["pub_y"]]
    omega=np.r_[0., f["pub_w"]]
    if variant!="Ccmd":
        assert np.allclose(x[1:,12],f["pub_vx"]) and np.allclose(x[1:,13],f["pub_vy"])
    for k,v in enumerate(x):
        if k==n and v[0]==x[k-1,0]:break
        b=q.sample(v[0],v[0]-.001*v[9],xy[k],v[1],complex(v[12],v[13]),omega[k])
        if abs(b/DEG-v[3])>1.e-8 or q.accepted!=int(v[10]):
            raise AssertionError(("causal replay",variant,k,q.accepted,v[10],b/DEG,v[3]))
    assert abs(q.bias/DEG-row["observer"]["final_deg"])<1.e-8
    assert np.max(abs(np.diff(x[:,3])))<=.100001


def verify_trial(work):
    job,lock,parent=work
    r,t=read_data(job,lock)
    sc=scene(job["scene"])
    key=job["tag"]
    m=r["stats"]
    assert array_sha(t["initial"])==r["initial_sha"]
    assert np.isfinite(t["qpos_qvel"]).all() and np.isfinite(t["wheels"]).all()
    assert np.all(t["mask"][np.arange(len(t["mask"])),t["decision"][:,5].astype(int)])
    if r["mode"]=="archive":
        old,data=reference(job,parent)
        row=dict(old["metrics"],events=old["events"])
        assert job["method"]=="base" and physical(data)==r["state_sha"]
    else:
        row=r["row"]
        assert row["method"]=="V5-OMNI" and row["seed"]==job["seed"]
        replay_fit(row,t,job["method"])
        if job["stage"]=="replication" and job["method"]=="base":
            old,data=reference(job,parent)
            assert physical(data)==r["state_sha"] and old["metrics"]["failure"]==m["failure"]
    z=assess(sc,row,t)
    for k in ("failure","ok","truth_period_ms","released","stale_nonzero","gates_verified","directed_ok",
              "ordered","intervals_ok","arrows_passed","safe","angles","turns","abort_reason"):
        assert m[k]==z[k],(key,k,m[k],z[k])
    for k in ("elapsed_s","min_clearance_m","dense_rms_m","no_motion_s","jerk_rms_m_s3","slip_mean_m_s",
              "max_constraint_deg","waypoint_max_m","steering_total_deg","goal_yaw_deg","strict_capped_s"):
        assert m[k]==z[k] or math.isclose(m[k],z[k],abs_tol=1e-9),(key,k)
    tt,q=series(t)
    f=fields(t)
    ix=np.rint(1000*f["time"]).astype(int)
    assert round(tt[-1]*1000)==row["examiner_steps"] and z["truth_period_ms"]==1
    assert np.max(abs(q[ix,:2]-np.column_stack([f["x"],f["y"]])))<=5.01e-8
    e,xy=xy_only(sc,q)
    sample=t.get("yaw_log")
    raw=sample[1:,1] if sample is not None else f["pub_yaw"]
    offset=sample[1:,3] if sample is not None else np.zeros(len(f["time"]))
    bias=np.degrees(wrap(raw-f["yaw"]))
    corrected=np.degrees(wrap(f["pub_yaw"]-f["yaw"]))
    estimator=row.get("observer",{})
    first=estimator.get("first_s")
    stable=np.flatnonzero(np.logical_and.accumulate((abs(corrected)<=1.)[::-1])[::-1])
    peaks=[a["peak_deg"] for a in z["angles"] if "peak_deg" in a]
    start=min((a["start_s"] for a in z["angles"] if "start_s" in a),default=None)
    start_m=min((sum(np.linalg.norm(np.diff(sc["raw_xy"],axis=0),axis=1)[:a["segment"]])+a["start"] for a in sc["arrows"]),default=None)
    rec={k:job[k] for k in ("stage","scene","profile","seed","method","tag")}
    for k in ("ok","failure","native_success","safe","progress","released","timeout","collision","protect_stop",
              "stale_nonzero","abort_reason","elapsed_s","strict_capped_s","no_motion_s","switches","rapid_return_pairs",
              "slip_mean_m_s","steering_total_deg","jerk_rms_m_s3","clearance_lt69_s","guard_scaled_s","guard_block_s",
              "gate_peak_m","waypoint_max_m","final_speed_mps","dense_rms_m","dense_peak_m","goal_yaw_deg","goal_radius_m",
              "spin_ok","directed_ok","intervals_ok","gates_verified","arrow_count","arrows_passed","entry_error_deg",
              "truth_period_ms","examiner_steps","age_max_ms","max_stale_motion_mps","pivot_radius_m","pivot_drift_m"):
        rec[k]=z[k]
    rec.update(first_arrow_m=start_m,first_arrow_s=start,observed_max_deg=max(peaks,default=None),
           violation_any=any(a.get("peak_deg",0.)>a.get("tolerance_deg",3.)+1.e-9 for a in z["angles"]),
           xy_visited=xy,xy_rms_mm=1000*float(np.sqrt(np.mean(e**2))) if xy else None,
           xy_max_mm=1000*float(max(abs(e))) if xy else None,clearance_mm=1000*z["min_clearance_m"],
           prior_deg=estimator.get("prior_deg",0),first_fit_s=first,fit_count=estimator.get("accepted",0),
           bias_median_deg=np.median(bias),bias_end_deg=bias[-1],estimate_deg=offset[-1],estimate_abs_max_deg=max(abs(offset)),
           signed_injection_deg=job.get("stim",{}).get("deg"),post_median_deg=np.median(corrected),
           yaw_rms_before_deg=np.sqrt(np.mean(bias**2)),yaw_rms_used_deg=np.sqrt(np.mean(corrected**2)),
           stable_under1_s=f["time"][stable[0]] if len(stable) else None,
           correction_before_arrow=bool(first is not None and start is not None and first<=start),
           mode=r["mode"],initial_sha=r["initial_sha"],state_sha=r["state_sha"],reference=r.get("ref"),raw_sha=r.get("evidence"),
           session_calibration=job.get("cal"),cal_file_sha=r.get("calibration_sha"),match_key=job["tag"].rsplit("__",1)[0])
    return rec


def main(args):
    lock=validate()
    parent=load(REG/"lock.json")["parent"]
    schedule=load(REG/"schedule.json")
    with ProcessPoolExecutor(args.workers) as pool:
        for phase in (args.stage or STAGES):
            work=[(j,lock,parent) for j in schedule if j["stage"]==phase]
            if args.limit:work=work[:args.limit]
            rows=[]
            initials={}
            for r in pool.map(verify_trial,work,chunksize=2):
                assert initials.setdefault(r["match_key"],r["initial_sha"])==r["initial_sha"]
                rows.append(r)
                if len(rows)%100==0:print(phase,len(rows))
            print(phase,len(rows),dict(Counter((r["method"],r["failure"]) for r in rows)))
            if args.limit:continue
            csv=OUTDIR/(phase+".csv")
            table(csv,rows)
            write(csv.with_suffix(".json"),dict(lock=lock,hash=sha(csv),n=len(rows),pairs=len(initials),truth_samples=sum(r["examiner_steps"] for r in rows)))
    assert validate()==lock

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--stage",choices=STAGES,nargs="+")
    p.add_argument("--limit",type=int)
    p.add_argument("--workers",type=int,choices=range(1,9),default=3)
    main(p.parse_args())
