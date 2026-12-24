"""Re-score the 30 original yaw trials and extract pre-exit histories. Forensics only."""
import math
from pathlib import Path
from types import SimpleNamespace
from collections import Counter
import numpy as np
from common import load,table,sha,write
from metrics import fields
from sensing import SurveyDistance,route_view
from scenes import fixture
from v5_batch import jobs,query
from v5_exam import assess,series,paths
from v5_task import Y,target
from v5_prepare import PROTOCOL,verify
from wing_mj.v3.route import wrap
from wing_mj.v4.native import SETTLE_TICKS
from wing_mj.v4.shield import GAP

LAB=Path(__file__).resolve().parent
OUT=LAB/"evidence"
def original():
    return [j for j in jobs() if j["method"]=="V5-OMNI" and j["stage"]=="stress" and j["profile"]=="yaw_deg_3"]


def coverage(sc,tape):
    """Independent ordered 1 ms trace, including adverse observations before a failed gate."""
    t,q=series(tape)
    spans,pivots,stops,cross=paths(sc,t,q)
    z=np.full(len(t),np.nan)
    for a in sc["arrows"]:
        j=a["segment"]
        p,r=np.array(sc["raw_xy"][j:j+2])
        d=(r-p)/np.linalg.norm(r-p)
        for seg,lo,hi in spans:
            if seg!=j:continue
            u=(q[lo:hi+1,:2]-p)@d
            if a["start"]<=1e-8 and np.linalg.norm(q[lo,:2]-p)<=.05:u[0]=0.
            if a["end"]>=np.linalg.norm(r-p)-1e-8:
                dist=np.linalg.norm(q[lo:hi+1,:2]-r,axis=1)
                if dist.min()<=.05:u[dist.argmin()]=np.linalg.norm(r-p)
            ix=np.flatnonzero((u>=a["start"]-1.e-10)&(u<=a["end"]+1e-10))
            diff=np.degrees(wrap(q[ix+lo,2]-target(a,u[ix])))
            win=~np.isfinite(z[ix+lo])|(np.abs(z[ix+lo])<np.abs(diff))
            z[lo+ix[win]]=diff[win]
    fail=np.flatnonzero(np.abs(z)>3+1e-9)
    first=t[fail[0]] if len(fail) else None
    return t,q,z,first


def xy_only(sc,q):
    """Diagnostic lateral error on the ordered polyline. Do not change the scored turn/gate checks."""
    points=np.array(sc["raw_xy"],float)
    e=np.full(len(q),np.nan)
    begin=0
    for i,(p,r) in enumerate(zip(points,points[1:])):
        d=np.linalg.norm(q[begin:,:2]-r,axis=1)
        ok=np.flatnonzero(d<=.05)
        if not len(ok):return e,False
        h=ok[0]
        leave=np.flatnonzero(d[h:]>.075)
        last=h+leave[0] if len(leave) else len(d)
        end=begin+h+int(np.argmin(d[h:last]))
        if i==len(points)-2:end=len(q)-1
        a=(r-p)/np.linalg.norm(r-p)
        e[begin:end+1]=(q[begin:end+1,:2]-p)@np.array([-a[1],a[0]])
        begin=end
    return e,True


def examine(sc,meta,tape):
    f=fields(tape)
    times=f["time"]
    v=np.linalg.norm(tape["qpos_qvel"][:,15:17],axis=1)
    w=np.abs(tape["qpos_qvel"][:,20])
    t,q,z,first=coverage(sc,tape)
    e,visited=xy_only(sc,q)
    indices=np.rint(times*1000).astype(int)
    goal=np.array(sc["knots"][-1])
    dist=np.linalg.norm(q[indices,:2]-goal[:2],axis=1)
    yaw=np.degrees(wrap(q[indices,2]-goal[2]))
    public=np.column_stack([f["pub_x"],f["pub_y"],f["pub_yaw"]])
    raw_yaw=tape["yaw_log"][1:len(times)+1,1] if "yaw_log" in tape else f["pub_yaw"]
    bias=np.degrees(wrap(raw_yaw-f["yaw"]))
    sensor_error=np.degrees(wrap(f["pub_yaw"]-f["yaw"]))
    gap=SurveyDistance(SimpleNamespace(route=route_view(fixture(sc))))
    predicted=1000*np.array([gap(p) for p in public])
    actual=1000*np.array([gap(p) for p in q[indices]])
    immobile=(v<.018)&(w<.035)
    settled=np.flatnonzero(np.logical_and.accumulate(immobile[::-1])[::-1])
    exiting=np.flatnonzero(f["exiting"])
    exit_i=int(exiting[0]) if len(exiting) else len(times)-1
    end=times[exit_i]
    final=slice(-SETTLE_TICKS,None)
    stopped=np.max(abs(tape["wheels"][:,1]),axis=1)<=.5
    delta=np.degrees(wrap(f["pub_yaw"]-goal[2]))
    internal=meta["metrics"]
    phases=tape["phase"]
    minside=np.max(abs(e[np.isfinite(e)])) if np.any(np.isfinite(e)) else np.nan
    r=dict(scene=meta["scene"],seed=meta["seed"],method=meta["method"],failure=internal["failure"],
       native=meta["outcome"],ok=internal["ok"],released=internal["released"],min_gap_mm=1000*internal["min_clearance_m"],
       xy_only_visited=visited,xy_only_rms_mm=1000*np.sqrt(np.nanmean(e**2)) if visited else None,
       xy_only_peak_mm=1000*minside if visited else None,
       ordered_rms_mm=None if internal["dense_rms_m"] is None else 1000*internal["dense_rms_m"],
       min_public_gap_mm=predicted.min(),max_pose_gap_error_mm=max(abs(actual-predicted)),
       true_sub69_s=sum(f["dt"][f["clearance"]<GAP]),public_sub69_s=sum(f["dt"][predicted<1000*GAP]),
       actual_pose_sub69_s=sum(f["dt"][actual<1000*GAP]),
       guard_block_s=internal["guard_block_s"],guard_scaled_s=internal["guard_scaled_s"],
       contact=internal["collision"],stop=internal["protect_stop"],timeout=internal["timeout"],
       max_free_hold_s=internal["longest_discretionary_hold_s"],
       n_spins=internal["spin_count"],spin_ok=internal["spin_ok"],directed_ok=internal["directed_ok"],
       passed=internal["arrows_passed"],arrows=internal["arrow_count"],
       has_angle_excess=any(a.get("peak_deg",0.)>a.get("tolerance_deg",3)+1.e-9 for a in internal["angles"]),
       peak_deg=internal["max_constraint_deg"] if internal["arrow_count"] else None,
       first_excess_sample_s=first,bias_deg=np.median(bias),post_error_deg=np.median(sensor_error),
       first_exit_s=end,at_rest_s=times[settled[0]] if len(settled) else None,terminal_s=times[-1],
       final_true_yaw_deg=yaw[-1],final_public_yaw_deg=delta[-1],
       final_distance_mm=1000*dist[-1],dwell_ticks=int(f["truth_dwell"][-1]),
       required_standstill_ticks=SETTLE_TICKS,final_stopped=bool(np.all(stopped[final])),
       final_position_pass=bool(np.all(dist[final]<=.05)),final_yaw_pass=bool(np.all(np.abs(yaw[final])<=3)),
       min_last_gate_mm=1000*dist[final].min(),last_true_yaw_max_deg=np.abs(yaw[final]).max(),
       final_speed_mps=v[-1],phase_end=str(phases[-1]),owner_end=int(f["owner"][-1]),trace_sha=meta["trace_sha"])
    # Windows are labelled by *end* of a 20 ms physics tick. Commands are those applied/requested during that tick.
    win=[]
    points=[("exit",float(end)),("terminal",times[-1])]
    if first is not None:points.append(("first_angle",first))
    for label,at in points:
        ii=np.where((times>at-1.-1e-9)&(times<=at+(0.4 if label=="first_angle" else 0.)+1e-9))[0]
        for k in ii:
            win.append(dict(scene=meta["scene"],seed=meta["seed"],window=label,anchor_s=at,t_s=times[k],offset_s=times[k]-at,
             phase=phases[k],mode=int(f["mode"][k]),action=int(f["action"][k]),owner=int(f["owner"][k]),
             travel_mps=v[k],w_radps=tape["qpos_qvel"][k,20],age_ms=f["age_ms"][k],truth_leg=int(f["leg"][k]),
             public_leg=int(f["public_leg"][k]),true_yaw_deg=np.degrees(f["yaw"][k]),measured_minus_true_deg=bias[k],
             used_minus_true_deg=sensor_error[k],goal_error_deg=yaw[k],goal_distance_mm=dist[k]*1000,
             zone_error_deg=z[indices[k]] if np.isfinite(z[indices[k]]) else None,xy_only_cross_mm=e[indices[k]]*1000,
             true_window_min_mm=f["clearance"][k]*1000,public_pose_gap_mm=predicted[k],true_pose_gap_mm=actual[k],
             guard_vx=f["guard_vx"][k],guard_vy=f["guard_vy"][k],guard_w=f["guard_w"][k],
             want_vx=f["want_vx"][k],want_vy=f["want_vy"][k],want_w=f["want_w"][k],
             dwell=int(f["dwell"][k]),truth_dwell=int(f["truth_dwell"][k])))
    return r,win


def main():
    lock=verify()
    rows,windows=[],[]
    for j in original():
        path=Y/"results"/j["stage"]/j["tag"]
        record=query(path,lock)
        sc=load(PROTOCOL/j["source"])
        with np.load(path.with_suffix(".npz")) as f:t=dict(f)
        score=assess(sc,dict(record["metrics"],events=record["events"]),t)
        for k in ("failure","released","intervals_ok","directed_ok","native_success","ok"):
            assert score[k]==record["metrics"][k],(k,j)
        r,w=examine(sc,record,t)
        rows.append(r);windows.extend(w)
    assert len(rows)==30 and all(r["phase_end"]=="idle" and not r["owner_end"] for r in rows)
    table(OUT/"yaw3_original.csv",rows)
    table(OUT/"windows.csv",windows)
    counts=Counter(r["failure"] for r in rows)
    checks={k:sum(r[k] for r in rows) for k in ("released","stop","timeout","contact","guard_scaled_s",
            "guard_block_s","has_angle_excess","xy_only_visited","final_stopped","final_position_pass","final_yaw_pass")}
    checks.update(avg_xy_mm=np.mean([r["xy_only_rms_mm"] for r in rows]),max_xy_mm=max(r["xy_only_peak_mm"] for r in rows),
        max_gap_error_mm=max(r["max_pose_gap_error_mm"] for r in rows),under69_s=sum(r["true_sub69_s"] for r in rows))
    print(counts,checks)
    write(OUT/"baseline.json",dict(protocol=lock,counts=counts,checks=checks))
if __name__=="__main__":main()
