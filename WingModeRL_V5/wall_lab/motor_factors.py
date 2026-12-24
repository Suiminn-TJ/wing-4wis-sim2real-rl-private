"""Development-only paired ablations. Same nine plans and starts, one nuisance removed at a time.
The public feedback channels are separate from the native motor feedback path.
"""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import run_case
from collections import Counter
from statistics import mean
import numpy as np
from common import load,sha,table,write,objhash
from station_check import write_branch,restore
from study import array_sha,physical
from wheel_diagnosis import accounting
from wheel_pilot import case,DEV,s,checked

ROOT=DEV/"post_claim"
BASE=DEV/"first"
OLD=dict(pose_ms=60,position_mm=15,mu=.45,steering_ms=60,drive_ms=80,steer_sd_deg=1.,rpm_sd=1.)
CHANGES={"full":{},"steer_now":{"steering_ms":0},"drive_now":{"drive_ms":0},
         "both_now":{"drive_ms":0,"steering_ms":0},"pose_now":{"pose_ms":0},
         "position_clean":{"position_mm":0},"angle_clean":{"steer_sd_deg":0.},
         "rpm_clean":{"rpm_sd":0.},"friction":{"mu":1.}}
FIELDS=("ok","failure","released","safe","stale_nonzero","collision","switches","steering_total_deg","slip_mean_m_s",
        "jerk_rms_m_s3","elapsed_s","no_motion_s","strict_capped_s","min_clearance_m","waypoint_max_m","max_constraint_deg","dense_rms_m")
TIME=("elapsed_s","no_motion_s","xy_still_s","rotating_s","swing_120_s","swing_120_n",
      "guard_active_motor_low_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","dense_rms_m")

def spec():
    key=sha(s.SPEC/"lock.json")
    assert load(BASE/"design.json")["parent"]==key
    assert load(BASE/"design.json")["n"]==9
    return dict(script=sha(__file__),baseline=sha(BASE/"design.json"),parent=key,profiles=CHANGES,
        population="Nine development drawings and fixed starts. Same X17A, physical installation, independent calibration, localization and scan seed in every pair. Parameter values zeroed, not dropped, to preserve public-noise random draws. Use the same motor FIFO and friction for reset and claim, change these only at the start of the episode. Friction reset to nominal 1.0. Both delays removed is a separate interaction. No fitting on held-out outcomes.",
        scores="Full counts, paired deltas on both successes only, all old failures retained. Store physical hashes for exact repeat, raw failure trajectories and per-pause diagnostics.")

def apply_after_claim(scene,job,seed):
    """Reset includes a few physical motor ticks. Perturb motor inputs only after that point."""
    target=job["config"]
    original=run_case.Run
    def build(sc,cfg,sd,meter):
        assert cfg==target and sd==seed
        boot=dict(cfg,drive_ms=OLD["drive_ms"],steering_ms=OLD["steering_ms"],mu=OLD["mu"])
        env=original(sc,boot,sd,meter)
        plant=env.physics
        if not cfg["steering_ms"]:
            plant.angle_fifo.clear()
            plant.angle_ticks=0
        if not cfg["drive_ms"]:
            plant.rpm_fifo.clear()
            plant.rpm_ticks=0
        if cfg["mu"]!=boot["mu"]:
            plant.set_domain(cfg["mu"],plant.steer_rpm)
            env.domain=(cfg["mu"],*env.domain[1:])
        env.profile=env.reports.profile=cfg
        assert len(plant.rpm_fifo)==cfg["drive_ms"]//20 and len(plant.angle_fifo)==cfg["steering_ms"]//20
        assert plant.mu==cfg["mu"]
        return env
    with patch.object(run_case,"Run",build):
        return checked(scene,job,"scan",seed)

def run(arg):
    ix,variant,key,repeat=arg
    raw,kind,j=case(ix)
    seed=j["seed"]
    name=raw["id"]
    oldtag=f"{name}__scan__{seed}__base"
    old=load(BASE/"trials"/(oldtag+".json"))
    assert old["key"]["lock"]==sha(BASE/"design.json") and old["key"]["job"]==j
    assert all(j["config"][k]==v for k,v in OLD.items())
    original=s.plan(raw,j)[1]
    assert old["key"]["plan"]==objhash(original)
    cfg=dict(j["config"],**CHANGES[variant])
    new=dict(j,config=cfg)
    tag=f"{name}__scan__{seed}__{variant}"
    target=ROOT/"trials"/(tag+".json")
    stamp=dict(lock=key,tag=tag,profile=cfg,source=oldtag,plan=old["key"]["plan"],scene=name,seed=seed,kind=kind,variant=variant)
    if variant=="full":
        document=old
    elif not target.exists() or repeat:
        row,stats,t=apply_after_claim(original,new,seed)
        assert array_sha(t["initial"])==old["initial"]
        summary,events=accounting(original,t,stats,tag)
        document=dict(key=stamp,initial=old["initial"],physical=physical(t),stops=summary,stats=stats,events=events)
        if target.exists():
            saved=load(target)
            assert saved["physical"]==document["physical"] and saved["stops"]==summary
            for k in FIELDS:assert saved["stats"][k]==stats[k]
        else:
            if not stats["ok"]:write_branch(ROOT/"failures"/tag,{},stamp,row,stats,t)
            write(target,document)
    else:document=load(target)
    if variant!="full":
        assert document["key"]==stamp and document["initial"]==old["initial"]
        if not document["stats"]["ok"]:
            h,t=restore(ROOT/"failures"/tag,{})
            assert h["state_sha"]==document["physical"] and h["expect"]==stamp
    return dict(document["stops"],**stamp,initial=old["initial"],physical=document["physical"],**{k:document["stats"][k] for k in FIELDS})

def summarize(rows):
    by={(r["scene"],r["variant"]):r for r in rows}
    needed=9*len(CHANGES)
    assert len(by)==len(rows)==needed
    out=[]
    for label in CHANGES:
        block=[v for v in rows if v["variant"]==label]
        pairs=[(by[v["scene"],"full"],v) for v in block]
        assert len(pairs)==9 and all(u["initial"]==v["initial"] and u["plan"]==v["plan"] for u,v in pairs)
        match=[p for p in pairs if p[0]["ok"] and p[1]["ok"]]
        group=dict(method=label,n=len(block),passed=sum(v["ok"] for v in block),both=len(match),
              gained=sum(not u["ok"] and v["ok"] for u,v in pairs),lost=sum(u["ok"] and not v["ok"] for u,v in pairs),
              released=sum(v["released"] for v in block),collisions=sum(v["collision"] for v in block),
              same_state=sum(u["physical"]==v["physical"] for u,v in pairs),
              failures=" ".join(f"{k}={n}" for k,n in Counter(v["failure"] for v in block if not v["ok"]).items()))
        for field in TIME:
            if match:
                group["full_"+field]=mean(u[field] for u,v in match)
                group["delta_"+field]=mean(v[field]-u[field] for u,v in match)
        print(label,group["passed"],len(match),group["same_state"],*[round(group["delta_"+k],4) for k in TIME[:4]])
        out.append(group)
    cross=[]
    for name in sorted({r["scene"] for r in rows}):
        seq=[by[name,k] for k in ("full","steer_now","drive_now","both_now")]
        if all(x["ok"] for x in seq):
            cross.append(dict(scene=name,**{k:seq[0][k]-seq[1][k]-seq[2][k]+seq[3][k] for k in TIME}))
    for name,values in (("groups",out),("trials",rows),("interaction",cross),("failures",[v for v in rows if not v["ok"]])):
        table(ROOT/(name+".csv"),values)
    write(ROOT/"summary.json",dict(key=sha(ROOT/"design.json"),n=needed,previous=9,additional=needed-9,groups=out,
                                 files={f.name:sha(f) for f in ROOT.glob("*.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--repeat",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,9),default=4)
    a=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        cfg=spec()
        dest=ROOT/"design.json"
        if not dest.exists():write(dest,cfg)
        assert load(dest)==cfg
        jobs=[(i,k,sha(dest),a.repeat) for k in CHANGES for i in range(9)]
        if a.smoke:jobs=[jobs[i] for i in (0,9,18)]
        with ProcessPoolExecutor(a.workers) as pool:
            rows=[]
            for i,z in enumerate(pool.map(run,jobs),1):
                rows.append(z)
                if a.smoke or i%9==0:print(i,z["scene"],z["variant"],z["failure"],round(z["idle_s"],3))
        assert spec()==cfg
        if not a.smoke:summarize(rows)
