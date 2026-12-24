"""Truth-only verdict, never imported by the controller. No global nearest-point scoring."""
from __future__ import annotations
import math
import numpy as np
from metrics import fields,evaluate
from wing_mj.v3.route import wrap
from v5_task import target

P=.050
YL=math.radians(3)


def series(tape):
    f=fields(tape)
    initial=tape["initial"]
    a=math.atan2(2*(initial[3]*initial[6]+initial[4]*initial[5]),1-2*(initial[5]**2+initial[6]**2))
    if "exam_delta_1e7" in tape:
        z=np.cumsum(tape["exam_delta_1e7"],axis=0,dtype=np.int64)/1.e7
        times=np.arange(len(z)+1)*.001
    else: # Pre-instrumentation pilot only.
        z=np.column_stack([f["x"],f["y"],f["yaw"]])
        times=np.r_[0.,f["time"]]
    track=np.vstack([[initial[0],initial[1],a],z])
    track[:,2]=np.unwrap(track[:,2])
    return times,track


def paths(scene,tt,q):
    """Close each directed leg in order within its first local gate visit; include every spin."""
    spans=[]
    pivots=[]
    first=0
    cte=np.zeros(len(q))
    stops=[]
    y=q[:,2]
    for k,e in enumerate(scene["legs"]):
        if first>=len(q):break
        point=e["x1"]
        dr=np.hypot(q[first:,0]-point[0],q[first:,1]-point[1])
        hit=np.flatnonzero(dr<=P)
        if len(hit)==0:break
        if e["spin"]:
            expected=e["theta1"]-e["theta0"]
            start_error=abs(wrap(y[first]-e["theta0"]))
            sign=math.copysign(1,expected)
            excursion=(y[first:]-y[first])*sign
            matches=np.flatnonzero((dr<=P)&(np.abs(wrap(y[first:]-e["theta1"]))<=YL)&
                                   (excursion>=abs(expected)-2*YL))
            if not len(matches):break
            end=first+int(matches[0])
            radius=float(np.max(dr[:end-first+1]))
            drift=float(np.hypot(*(q[first:end+1,:2]-q[first,:2]).T).max())
            back=float(-min(0.,excursion[:end-first+1].min()))
            ok=radius<=P and drift<=P and start_error<=YL and back<=YL
            pivots.append(dict(leg=k,start_s=tt[first],end_s=tt[end],expected_deg=math.degrees(expected),
                         actual_deg=math.degrees(y[end]-y[first]),radius_m=radius,drift_m=drift,
                         reverse_deg=math.degrees(back),ok=bool(ok)))
            cte[first:end+1]=dr[:end-first+1]
        else:
            h=int(hit[0])
            # Stay in this visit, even when a later route repeats the exact same XY.
            leaving=np.flatnonzero(dr[h:]>.075)
            last=h+int(leaving[0]) if len(leaving) else len(dr)
            if k+1<len(scene["legs"]) and scene["legs"][k+1]["spin"]:
                rotation=np.flatnonzero(np.abs(y[first+h:first+last]-y[first+h])>math.radians(1.))
                if len(rotation):last=h+max(1,int(rotation[0]))
            end=first+h+int(np.argmin(dr[h:last]))
            if end<=first and first+1<len(q) and dr[1]<=P:end=first+1
            if end<=first:break
            dx,dy=(q[first:end+1,:2]-e["x0"]).T
            cte[first:end+1]=dy*math.cos(e["tangent"])-dx*math.sin(e["tangent"])
            # Group adjacent guidance pieces of a single original edge.
            if spans and spans[-1][0]==e["segment"] and spans[-1][2]==first:
                spans[-1][2]=end
            else:spans.append([e["segment"],first,end])
        stops.append(float(dr[end-first]))
        first=end
    if len(stops)==len(scene["legs"]) and not scene["legs"][-1]["spin"]:
        spans[-1][2]=len(q)-1
        e=scene["legs"][-1]
        dx,dy=(q[first:,:2]-e["x0"]).T
        cte[first:]=dy*math.cos(e["tangent"])-dx*math.sin(e["tangent"])
    return spans,pivots,stops,cte


def intervals(scene,t,q,spans):
    """Check all in-zone poses and interpolated crossings, without consulting commanded leg or pose."""
    xy=np.asarray(scene["raw_xy"])
    output=[]
    for a in scene["arrows"]:
        j=a["segment"]
        vec=xy[j+1]-xy[j]
        length=np.linalg.norm(vec)
        axis=vec/length
        start,end=a["start"],a["end"]
        checked=[]
        for seg,lo,hi in spans:
            if seg!=j:continue
            v=q[lo:hi+1]
            s=(v[:,:2]-xy[j])@axis
            # At a required vertex the 50 mm gate is scored separately, with heading at that vertex.
            if start<=1e-8 and np.linalg.norm(v[0,:2]-xy[j])<=P:s[0]=0.
            if end>=length-1e-8:
                near=np.hypot(*(v[:,:2]-xy[j+1]).T)
                if near.min()<=P:s[near.argmin()]=length
            mask=(s>=start-1e-10)&(s<=end+1e-10)
            times=t[lo:hi+1]
            if np.any(mask):
                checked.append(np.column_stack([times[mask],s[mask],v[mask,2]]))
            for b in (start,end):
                crosses=np.flatnonzero((s[:-1]-b)*(s[1:]-b)<0)
                if len(crosses):
                    frac=(b-s[crosses])/(s[crosses+1]-s[crosses])
                    checked.append(np.column_stack([times[crosses]+np.diff(times)[crosses]*frac,
                        np.full(len(frac),b),v[crosses,2]+np.diff(v[:,2])[crosses]*frac]))
        if not checked:
            output.append(dict(index=a["index"],segment=j,ok=False,reason="not_reached"))
            continue
        samples=np.vstack(checked)
        samples=samples[np.argsort(samples[:,0])]
        u=samples[:,1]
        error=np.abs(np.degrees(wrap(samples[:,2]-target(a,u))))
        entered=np.flatnonzero(u<=start+1.e-7)
        exited=np.flatnonzero(u>=end-1.e-7)
        # At reset a small positive start displacement can already be in the entry gate.
        reached=bool(len(entered) and len(exited) and exited[-1]>=entered[0])
        peak=int(error.argmax())
        output.append(dict(index=a["index"],segment=j,start_s=float(samples[0,0]),end_s=float(samples[-1,0]),
            peak_s=float(samples[peak,0]),peak_deg=float(error[peak]),entry_deg=float(error[0]),
            exit_deg=float(error[-1]),tolerance_deg=a["tol"],samples=len(samples),reached=reached,
            ok=bool(reached and error[peak]<=a["tol"]+1.e-10),
            reason=("not_crossed" if not reached else "angle" if error[peak]>a["tol"] else "ok")))
    return output


def inspect(scene,t,q):
    spans,pivots,stops,cross=paths(scene,t,q)
    checks=intervals(scene,t,q,spans)
    complete=len(stops)==len(scene["legs"])
    okturn=len(pivots)==sum(e["spin"] for e in scene["legs"]) and all(r["ok"] for r in pivots)
    okangle=all(r["ok"] for r in checks)
    keys=dict(segment_windows=[[j,float(t[lo]),float(t[hi])] for j,lo,hi in spans],
        angles=checks,turns=pivots,gate_distances=stops,gates_verified=complete,directed_ok=okturn,
        intervals_ok=okangle,max_constraint_deg=max((a.get("peak_deg",0.) for a in checks),default=0.),
        entry_error_deg=max((a.get("entry_deg",0.) for a in checks),default=0.),
        arrow_count=len(checks),arrows_passed=sum(a["ok"] for a in checks),
        gate_peak_m=max(stops,default=None),pivot_drift_m=max((r["drift_m"] for r in pivots),default=None),
        pivot_radius_m=max((r["radius_m"] for r in pivots),default=None),
        dense_rms_m=float(np.sqrt(np.mean(cross**2))) if complete else None,
        dense_peak_m=float(np.max(np.abs(cross))) if complete else None)
    return keys


def assess(scene,row,tape):
    z,segments=evaluate(row,tape,scene)
    z.pop("selection",None)
    tt,q=series(tape)
    if abs(tt[-1]-row["elapsed_s"])>1e-7:raise ValueError("truth clock differs")
    z["v4_engineering_ok"]=z["ok"]
    z.update(inspect(scene,tt,q))
    z["truth_period_ms"]=1 if "exam_delta_1e7" in tape else 20
    f=fields(tape)
    speed=np.hypot(*tape["qpos_qvel"][:,15:17].T)
    z["max_stale_motion_mps"]=float(np.max(np.where(f["age_ms"]>200.00001,speed,0.)))
    z["stale_nonzero"]=int(np.count_nonzero((f["age_ms"][:-1]>200.00001)&
            (np.abs(f["guard_vx"][1:])+np.abs(f["guard_vy"][1:])+np.abs(f["guard_w"][1:])>1e-7)))
    z["final_speed_mps"]=float(speed[-1])
    z["owner_end"]=int(f["owner"][-1])
    z["released"]=bool(not z["owner_end"] and tape["phase"][-1]=="idle")
    z["abort_reason"]=row.get("abort_reason","")
    z["abort_release_s"]=row["elapsed_s"]-row["abort_at_s"] if row.get("abort_at_s") is not None else None
    z["menu_multi"]=int((tape["menu"][:,:4].sum(axis=1)>=2).sum()) if "menu" in tape else 0
    z["active_switches"]=sum(a["feasible_keep"] and a["requested"]!=a["before"] for a in row.get("selection",[]))
    z["controller_masked"]=int(np.sum(~tape["menu"][np.arange(len(tape["menu"])),tape["decision"][:,4].astype(int)])) if "menu" in tape else 0
    z["steering_total_deg"]=float(np.degrees(abs(np.diff(tape["wheels"][:,0],axis=0)).sum()/4))
    z["spin_worst_deg"]=max([0.,*[abs(v["actual_deg"]-v["expected_deg"]) for v in z["turns"]]])
    z["segments"]=segments
    if z["ok"]:
        if not z["gates_verified"]:z["failure"]="ordered_gates"
        elif not z["directed_ok"]:z["failure"]="signed_spin"
        elif not z["intervals_ok"]:z["failure"]="interval_yaw"
        elif not z["released"]:z["failure"]="release"
        elif z["stale_nonzero"]:z["failure"]="stale_command"
    if z["abort_reason"] and z["failure"] in ("dock_miss","success","early_release"):
        z["failure"]=z["abort_reason"]
    if z["failure"]=="ordered_gates" and not z["directed_ok"] and z["spin_ok"] and z["ordered"]:
        z["failure"]="signed_spin"
    z["ok"]=int(z["failure"]=="success")
    z["strict_capped_s"]=z["elapsed_s"] if z["ok"] else 135.
    return z
