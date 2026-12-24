"""Supplementary, moving interruption tests. The 5710 registered trials are kept separate.
Block the publication of new pose (keep encoder, steering and gyro readings) or all 10 Hz range returns
starting at an absolute simulation time. No reference feedback is injected into closed-loop decisions.
"""
import argparse,hashlib,math,time,itertools
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from common import load,write,table,sha
from run_case import save
from sensing import Reports,Public,LocalScan
from metrics import fields
from v5_exam import assess,series
from v5_prepare import PROTOCOL,verify
from v5_task import Y
from v5_run import episode
from v5_view import result_file

CASES={"P1":15.,"P4":3.,"P8":21.}
FAULTS=("freeze_pose","blank_scan")
CONDITIONS=("V5-OMNI","V5-OPT")
SEEDS=list(range(810001,810006))

def digest(t,cut):
    n=round(cut*1000)
    mask=t["trace"][:,0]<cut-1.e-8
    h=hashlib.sha256()
    assert len(t["exam_delta_1e7"])>=n
    for d in (t["initial"],t["exam_delta_1e7"][:n],t["qpos_qvel"][mask],t["wheels"][mask],t["trace"][mask,11:26]):
        h.update(d.tobytes())
    return h.hexdigest()


def intervention(sc,profile,seed,policy,kind,cut):
    observe=Reports.measurement
    refresh=LocalScan.update
    last=None
    def feed(sensor,env,row,original):
        nonlocal last
        f=observe(sensor,env,row,original)
        if kind=="freeze_pose":
            if row.t-env.clock_origin<cut-1.e-8:
                last=(f.pose.copy(),env.pose_stamp)
            else:
                env.pose_stamp=last[1]
                f=Public(last[0].copy(),f.twist,f.angles,f.rpm,f.mode)
        return f
    def scan(sensor,truth,edges,pose,t):
        if kind=="blank_scan" and t>=cut-1.e-8:sensor.drop=True
        refresh(sensor,truth,edges,pose,t)
    with patch.object(Reports,"measurement",feed),patch.object(LocalScan,"update",scan):
        return episode(sc,profile,seed,policy)


def details(m,t,sc,entry,kind):
    f=fields(t)
    q=t["qpos_qvel"]
    speed=np.hypot(*q[:,15:17].T)
    rates=np.abs(q[:,20])
    clock=f["time"]
    times,xyz=series(t)
    # The abort flag is evaluated at the beginning of a 20ms command tick.
    i=np.searchsorted(clock,entry-1e-8)
    trigger=m.get("abort_at_s")
    after=np.flatnonzero(clock>(trigger if trigger is not None else entry)+1.e-8)
    issued=np.abs(f["guard_vx"])+np.abs(f["guard_vy"])+np.abs(f["guard_w"])
    stationary=(speed<.018)&(rates<.035)
    settling=np.flatnonzero(np.logical_and.accumulate(stationary[::-1])[::-1]&(clock>=entry))
    def movement(t0):
        if t0 is None:return (None,None)
        v=xyz[round(t0*1000):]
        if len(v)==0:return None,None
        return 1000*np.linalg.norm(v[:,:2]-v[0,:2],axis=1).max(),np.degrees(np.abs(v[:,2]-v[0,2])).max()
    peak,theta=movement(entry)
    coast,yaw=movement(trigger)
    return dict(fault_time_s=entry,speed_mps=speed[i],yaw_rate_rad_s=q[i,20],age_ms=f["age_ms"][i],
      moving=int(not stationary[i]),trigger_s=trigger,detection_ms=None if trigger is None else 1000*(trigger-entry),
      stable_ms=1000*(clock[settling[0]]-entry) if len(settling) else None,
      drift_mm=peak,rotation_deg=theta,post_trigger_mm=coast,post_trigger_deg=yaw,
      nonzero_after_abort=int(np.sum(issued[after]>1e-7)) if trigger is not None else None,
      stale_nonzero=m["stale_nonzero"],elapsed_s=m["elapsed_s"],release_s=m["abort_release_s"],
      confirmed_end=m["released"],owner=m["owner_end"],safe=m["safe"],collisions=m["collision"],floor_m=m["min_clearance_m"],
      reason=m["abort_reason"],native_exit=m["native_exit_flag"],ok=m["ok"],final_speed_mps=m["final_speed_mps"],
      final_yaw_rate_rad_s=rates[-1],prefix_sha=digest(t,entry))


def run(data):
    spec,proto,folder,base,lock,script,check=data
    k,kind,method,seed=spec
    tag=f"{k}__{kind}__{seed}__{method}"
    p=folder/"records"/tag
    layer="D2p" if kind=="freeze_pose" else "D3"
    sc=load(proto/("scenes" if layer=="D2p" else "sensed")/(k+".json"))
    cut=CASES[k]
    key=dict(tag=tag,scene=k,fault=kind,baseline=layer,method=method,seed=seed,protocol=lock,script=script)
    if not p.with_suffix(".json").exists():
        if check:raise FileNotFoundError(p)
        params=load(proto/"profiles.json")[layer]
        row,t=intervention(sc,params,seed,method,kind,cut)
        m=assess(sc,row,t)
        row.update(probe=key,details=details(m,t,sc,cut,kind))
        p.parent.mkdir(exist_ok=True,parents=True)
        save(p,row,t)
    row=load(p.with_suffix(".json"))
    assert key==row["probe"] and sha(p.with_suffix(".npz"))==row["trace_sha"]
    with np.load(p.with_suffix(".npz")) as fp:
        t=dict(fp)
    m=assess(sc,row,t)
    q=details(m,t,sc,cut,kind)
    assert q==row["details"]
    before=result_file(k,method,seed,layer,"stress" if kind=="freeze_pose" else "sensing",base)
    matched=False
    if before.with_suffix(".json").exists():
        previous=load(before.with_suffix(".json"))
        assert previous["protocol"]==lock and sha(before.with_suffix(".npz"))==previous["trace_sha"]
        with np.load(before.with_suffix(".npz")) as original:
            assert digest(original,cut)==q["prefix_sha"],"Different pre-fault history "+tag
        matched=True
    if check:assert matched
    return dict(**key,**q,prefix_matched=matched,trace_sha=row["trace_sha"],base_tag=before.name)


def main(a):
    lock=verify(a.protocol)
    source=sha(Path(__file__))
    items=list(itertools.product(CASES,FAULTS,CONDITIONS,SEEDS))
    if a.limit:items=items[:a.limit]
    work=[(i,a.protocol,a.out,a.results,lock,source,a.check) for i in items]
    with ProcessPoolExecutor(a.workers) as pool:
        rows=[]
        for n,r in enumerate(pool.map(run,work),1):
            rows.append(r)
            if n%10==0 or n==len(work):print(n,"of",len(work),r["tag"],r["reason"])
    if not a.limit:table(a.out/"moving_loss.csv",rows)
    print("moving",sum(r["moving"] for r in rows),"matched",sum(r["prefix_matched"] for r in rows),
          "safe",sum(r["safe"] for r in rows),"released",sum(r["confirmed_end"] for r in rows),
          "no residual command",sum(r["nonzero_after_abort"]==0 for r in rows))
    assert lock==verify(a.protocol)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=Y/"diagnostic")
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--workers",type=int,choices=range(1,9),default=2)
    p.add_argument("--limit",type=int)
    p.add_argument("--check",action="store_true",help="Match half-open histories to the complete reference trials")
    main(p.parse_args())
