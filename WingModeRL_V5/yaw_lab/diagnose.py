"""Extra measurements after scoring. Do not feed these quantities back to the controller."""
from common import load,table,write,sha
from registry import REG,LAB,validate,scene
from study import read_data
from v5_exam import series
from audit import coverage
from metrics import fields
from wing_mj.v3.route import wrap
import numpy as np

E=LAB/"evidence"

def extra_evidence():
    key=validate()
    turns=[]
    early=[]
    timers=[]
    for j in load(REG/"schedule.json"):
        pivot=(j["scene"]=="P8" and j["stage"] in ("replication","constant") and j["method"] in ("C","F","base"))
        start=(j["stage"]=="early" and j["scene"] in ("P3","P5","P6"))
        wait=j["tag"]=="T7A__yaw_deg_3__731002__Ccmd"
        if not (pivot or start or wait):continue
        rec,tape=read_data(j,key)
        m=rec["stats"]
        sc=scene(j["scene"])
        common=dict(tag=j["tag"],scene=j["scene"],profile=j["profile"],method=j["method"],seed=j["seed"],failure=m["failure"])
        if pivot:
            if not m["turns"] or "start_s" not in m["angles"][-1]:
                turns.append(dict(**common,crossed=False))
                continue
            angle=m["angles"][-1]
            t,q=series(tape)
            t0=m["turns"][-1]["end_s"]
            j2=sc["arrows"][-1]["segment"]
            a=np.array(sc["raw_xy"][j2])
            b=np.array(sc["raw_xy"][j2+1])
            prog=(q[:,:2]-a)@((b-a)/np.linalg.norm(b-a))
            out=np.flatnonzero((t>=t0)&(t<=angle["end_s"])&(prog>=.05))
            e=abs(np.degrees(wrap(q[:,2]-sc["arrows"][-1]["yaw1"])))
            turns.append(dict(**common,crossed=True,turn_match_s=t0,arrow_begin_s=angle["start_s"],
                    match_is_entry=abs(t0-angle["start_s"])<1e-7,entry_deg=angle["entry_deg"],
                    peak_deg=angle["peak_deg"],max_after_50mm_deg=float(e[out].max()) if len(out) else None))
        if start:
            t,q,z,first=coverage(sc,tape)
            obs=rec["row"]["observer"]
            early.append(dict(**common,initial_deg=z[0] if np.isfinite(z[0]) else None,first_over_s=first,
                peak_deg=m["max_constraint_deg"],prior_deg=obs["prior_deg"],first_fit_s=obs["first_s"],
                before_fit=bool(first is not None and obs["first_s"] is not None and first<obs["first_s"]),
                goal_yaw_deg=m["goal_yaw_deg"]))
        if wait:
            f=fields(tape)
            for ix in np.flatnonzero(f["time"]>=f["time"][-1]-5):
                a=np.array(sc["knots"][-1])[:2]
                timers.append(dict(t_s=f["time"][ix],truth_dist_mm=1000*np.linalg.norm(a-[f["x"][ix],f["y"][ix]]),
                      sensed_dist_mm=1000*np.linalg.norm(a-[f["pub_x"][ix],f["pub_y"][ix]]),
                      speed_mps=np.linalg.norm(tape["qpos_qvel"][ix,15:17]),
                      speed_requested_mps=np.hypot(f["want_vx"][ix],f["want_vy"][ix]),
                      speed_guarded_mps=np.hypot(f["guard_vx"][ix],f["guard_vy"][ix]),
                      sensed_yaw_deg=np.degrees(f["pub_yaw"][ix]),dwell=int(f["dwell"][ix]),exit=int(f["exiting"][ix])))
    for name,rows in (("pivot_entry",turns),("from_start",early),("cmd_timeout",timers)):
        table(E/(name+".csv"),rows)
    assert len(early)==45 and len(turns)==60
    s=[x for x in early if x["method"]=="F" and x["failure"]!="success"]
    q=[x for x in turns if x["method"]=="F" and x["crossed"]]
    write(E/"diagnose.json",dict(fail_start=len(s),over_before_fit=sum(r["before_fit"] for r in s),
        p8=len(q),entry_equal_match=sum(r["match_is_entry"] for r in q),
        peak_after_50mm_deg=max(r["max_after_50mm_deg"] for r in q),
        delayed_timeout_max_speed_mm_s=1000*max(r["speed_mps"] for r in timers)))
    print(load(E/"diagnose.json"))

if __name__=="__main__":extra_evidence()
