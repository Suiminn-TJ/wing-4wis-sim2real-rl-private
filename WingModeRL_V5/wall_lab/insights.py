"""Consolidate the independent locked cohorts with a single row per trial tag.

A tag for K with exactly the same scene, start, inputs and closed-loop trace as J
is retained for the denominator. It is flagged and never counted as another run.
"""
from collections import Counter,defaultdict
import argparse
import numpy as np
from common import table,sha,load,write
from v5_exam import series
from v5_task import target
from wing_mj.v3.route import wrap
from review import pairs,subgroup
from compare import read
import plan_wall as h
import surface_plan as j
import confirm as k
import calibration as c
import sweep_study as sw
import reach_study as reach
import auto_study as auto
import qualify as final_set
import mount_roll as calibrated
import integrity_study as watchdog
import travel_study as travel
import interruption as interrupted
import field_study as fleet
import common_study as co
import distance_trial as wide
import phase_study as phase
import corner_study as corner
import joined_study as joined
import arrival_study as arrival
import tour_study as tour
from replay_wall import registered,unpack,VIRTUAL
from inspect_start import describe

DEST=h.E/"library"

def checked(directory,lock):
    info=load(directory/"verification.json")
    src=directory/"trials.csv"
    assert info["sha"]==sha(src) and info["lock"]==lock
    rows=read(src)
    assert len(rows)==info["n"]
    return rows

def collect():
    rows={}
    index=registered()
    for base in (h,j,c,k,sw,reach,auto,final_set,calibrated,watchdog,travel,interrupted,fleet,co,wide,phase,corner,joined,arrival,tour):
        for r in checked(base.E,base.verify()):
            tag=r["tag"]
            job=index[tag]
            assert all(job[key]==r[key] for key in ("scene","seed","profile","method"))
            if tag in rows:
                # These are read-only references to the same source in an additional contrast.
                a=rows[tag]
                assert all(a[key]==r[key] for key in ("initial_sha","state_sha","raw_sha","ok","failure","released","elapsed_s"))
                continue
            storage="earlier" if job.get("use") else "same_plan" if job.get("identical") else "new"
            rows[tag]=dict(r,storage=storage,study=base.BASE.name if hasattr(base,"BASE") else ("mount_trial" if base is c else "initial"))
    assert rows.keys()==index.keys()
    for tag,job in index.items():
        if not job.get("identical"):continue
        source=rows[job["identical"]]
        assert all(rows[tag][key]==source[key] for key in ("raw_sha","initial_sha","state_sha","failure","elapsed_s"))
    return list(rows.values())

def contrast(rows,folder=DEST):
    from overview import KEYS
    groups=defaultdict(lambda:defaultdict(list))
    for r in rows:
        groups[r["profile"]][r["method"]].append(r)
        if r["scene"]=="P9" and r["profile"]=="typical":groups["p9"][r["method"]].append(r)
    columns=(*KEYS,"storage","study","native_success","safe","collision","protect_stop","stale_nonzero",
             "arrow_count","arrows_passed","guard_block_s","no_motion_s","dense_rms_m","waypoint_max_m","pivot_drift_m",
             "jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","switches","rapid_return_pairs",
             "used_xy_rms_mm","yaw_rms_used_deg","signed_injection_deg","initial_sha","raw_sha")
    table(folder/"library.csv",[{key:r.get(key) for key in columns} for r in rows])
    comparisons=[]
    counts=[]
    for group,methods in groups.items():
        for m,items in methods.items():counts.append(subgroup(group,m,items))
        # Avoid comparing unrelated partial grids. P9 has a separate comparison to W.
        matches=[(m,"H") for m in ("F","S","Y","N") if group!="p9"]
        matches+=[(m,"J") for m in ("S","H","N","Y","F","W") if group!="p9" or m=="W"]
        matches+=[("J","JC"),("J","K")] if group!="p9" else [("W","H")]
        matches.extend([("X17P","X17A"),("X17M","X17A"),("X34M","X34A"),("X17A","X34A"),("X17P","X17M"),("X17C","X17M"),("Z17C","Z17M"),("X17M","X34M"),("Z17M","Z34M"),("X17P","X17C"),("Z17P","Z17C"),("X17","X17P"),("Z17","Z17P"),("X17","X34"),("Z17","Z34"),("Z17","X17"),("V17","X17"),("V17","I17"),("V17","D17"),("V17","Z17"),("V17","V34"),("V34","L34"),("R","K17"),("R34","K34"),("K17","K34"),("R","K34"),("R","R34"),("U","R"),("G","R"),("G","U")])
        for a,b in matches:
            if a not in methods or b not in methods or len(methods[a])!=len(methods[b]):continue
            label="fresh_"+group if group in (*j.NEW,"ahead","sweep_unknown") else group
            tests=[dict(x,group=group) for x in pairs(label,methods[a],methods[b],a,b)]
            comparisons.extend(tests)
            t=tests[0]
            assert t["metric"]=="success_pp"
            if b in ("K","JC") or group in (*j.NEW,"p9"):
                print(group,a,b,t["matched"],t["delta"],t["low"],t["high"])
    table(folder/"groups.csv",counts)
    table(folder/"paired.csv",comparisons)
    storage=Counter(x["storage"] for x in rows)
    out=dict(entries=len(rows),storage=storage,images_not_counted_as_runs=True,comparisons=sum(q["metric"]=="success_pp" for q in comparisons),
             new_truth_steps=sum(x["examiner_steps"] for x in rows if x["storage"]=="new"),
             sha={f:sha(folder/f) for f in ("library.csv","groups.csv","paired.csv")})
    write(folder/"verification.json",out)
    print(out)

def pivot(tag):
    sc,_,m,t=unpack(VIRTUAL/tag)
    tt,q=series(t)
    checks=[]
    for turn in m["turns"]:
        adjacent=[z for z in m["angles"] if z.get("start_s")==turn["end_s"]]
        for a in adjacent:
            ref=next(b for b in sc["arrows"] if b["index"]==a["index"])
            first=int(round(a["start_s"]*1.e3))
            last=min(int(a["end_s"]*1.e3),len(tt)-1)
            end=np.asarray(sc["legs"][turn["leg"]]["x1"])
            t0=tt[first]
            point=q[first:last+1]
            # 20 ms causal displacement estimate. Diagnostic only, never used in acceptance.
            speed=np.r_[np.zeros(20),np.linalg.norm(point[20:,:2]-point[:-20,:2],axis=1)/.020]
            moved=np.linalg.norm(point[:,:2]-end,axis=1)
            when=np.flatnonzero((speed>.05)&(moved>.010))
            u=np.array(sc["raw_xy"])
            i=ref["segment"]
            d=u[i+1]-u[i]
            s=(point[:,:2]-u[i])@(d/np.linalg.norm(d))
            deg=np.abs(np.rad2deg(wrap(point[:,2]-target(ref,np.clip(s,ref["start"],ref["end"])))))
            assert abs(deg[0]-a["entry_deg"])<1e-7
            loc=int(when[0]) if len(when) else None
            checks.append(dict(tag=tag,leg=turn["leg"],formal_peak_deg=a["peak_deg"],formal_enter_deg=a["entry_deg"],
                first_in_tolerance_s=t0,formal_peak_s=a["peak_s"],delay_to_motion_s=loc*.001 if loc is not None else None,
                at_motion_deg=deg[loc] if loc is not None else None,after_motion_max_deg=deg[loc:].max() if loc is not None else None,
                target_tolerance_deg=a["tolerance_deg"],ok=m["ok"]))
    return checks

def check_pivots(methods):
    tags=[key for key,d in registered().items() if d["method"] in methods and d["scene"]=="P9" and d["profile"]=="typical"]
    entries=[x for t in tags for x in pivot(t)]
    assert len(entries)==10*len(methods)
    for m in methods:
        rs=[x for x in entries if x["tag"].endswith("__"+m)]
        print(m,"pivot",len(rs),"peak",max(x["formal_peak_deg"] for x in rs),
              "time to movement s",np.mean([x["delay_to_motion_s"] for x in rs]),
              "peak after moving",max(x["after_motion_max_deg"] for x in rs))
    if len(methods)>1:table(DEST/"pivot_margin.csv",entries)

def run():
    data=collect()
    contrast(data)
    starts={r["tag"] for r in data if r["failure"]=="blocked_start" or r["profile"]=="ahead" and r["scene"]=="P10_1009128"}
    table(DEST/"placement.csv",[describe(t) for t in sorted(starts)])
    check_pivots(("H","J"))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--pivot-only",action="store_true")
    a=p.parse_args()
    if a.pivot_only:check_pivots(("H",))
    else:run()
