"""Construct the supplementary test set once. Never rewrite the V5 evaluation."""
from dataclasses import asdict
from functools import lru_cache
from pathlib import Path
from collections import Counter
from common import load,write,sha,table,objhash
from v5_prepare import PROTOCOL,verify,disk_bound
from v5_task import Y,Rejection
from v5_cases import random_task
from v5_plan import compile_task
from v5_batch import jobs
from heading import Settings
from drive import CAP,KI,DOB_TAU,LAG

LAB=Path(__file__).resolve().parent
REG=LAB/"spec"
OUT=LAB/"runs"
FILES=("registry.py","heading.py","drive.py","stimulus.py","run.sh","study.py")
MODES=("base","A","B","Cdir","Ccmd","smooth","C","F")
STAGES=("replication","constant","calibration","early","unseen","challenge")
SESSION_SEEDS=tuple(range(986101,986106))
CAL_SEEDS=tuple(range(981901,981906))
HOLDOUT_START=936500

def files():
    return {f:sha(LAB/f) for f in FILES}

def session_sign(i):
    return (-1,1,-1,1,1)[i]

def encode(stage,scene,seed,profile,method,**extra):
    k=f"{scene}__{profile}__{seed}__{method}"
    return dict(stage=stage,scene=scene,seed=seed,profile=profile,method=method,tag=k,**extra)


def create():
    if REG.exists():raise FileExistsError(REG)
    parent=verify()
    cfg=load(PROTOCOL/"profiles.json")
    bank={}
    schedule=[]
    archive={}
    # Same six scenarios and initial conditions as the registered 3 degree series.
    for row in jobs():
        name=row["profile"]
        if row["stage"]!="stress" or row["method"]!="V5-OMNI" or name not in ("D2p","yaw_deg_1p5","yaw_deg_3","yaw_deg_5"):continue
        stage="replication" if name=="yaw_deg_3" else "constant"
        methods=MODES if name=="yaw_deg_3" else (("base","A","B","C","F") if name=="D2p" else ("base","C","F"))
        for v in methods:
            record=encode(stage,row["scene"],row["seed"],name,v,config=cfg[name],parent=row["tag"])
            schedule.append(record)
        jf=Y/"results/stress"/(row["tag"]+".json")
        archive[row["tag"]]=sha(jf)
    assert len(archive)==120
    # Constant signed mount offsets belong to a simulated sensor session. Neither
    # the session sign nor the calibration label is sent to the online estimator.
    base=dict(layer="D2p")
    cal=dict(id="CalLine",path=[[0.,0.],[2.4,0.]],heading_constraints=[],start_yaw_deg=0.,
             map=dict(free_rects=[[-.9,-.95,3.3,.95]]))
    bank["CalLine"]=compile_task(cal)
    for i,seed in enumerate(CAL_SEEDS):
        stim=dict(kind="constant",deg=3*session_sign(i))
        schedule.append(encode("calibration","CalLine",seed,"session3","C",config=base,stim=stim))
    # Fresh, disjoint 30-route set, filtered only by the unmodified geometry checks.
    prior_hashes={objhash(load(f)["raw_xy"]) for f in (PROTOCOL/"scenes").glob("*.json")}
    prior_hashes.update(objhash(random_task(i)["path"]) for i in range(910001,910011))
    selected=[]
    attempts=[]
    k=HOLDOUT_START
    while len(selected)<30:
        raw=random_task(k)
        k+=1
        reason="accepted"
        if objhash(raw["path"]) in prior_hashes:reason="duplicate"
        bound=disk_bound(raw)
        if reason=="accepted" and bound<.050:reason="disk"
        if reason=="accepted":
            try:sc=compile_task(raw)
            except Rejection as e:reason=e.record["code"]
        attempts.append(dict(seed=k-1,decision=reason,raw=raw,disk_bound_m=bound))
        if reason!="accepted":continue
        prior_hashes.add(objhash(raw["path"]))
        bank[sc["id"]]=sc
        selected.append(sc["id"])
    for phase,names in (("early",["P2","P3","P5","P6","P9"]),("unseen",selected)):
        for scene in names:
            for i,seed in enumerate(SESSION_SEEDS):
                stim=dict(kind="constant",deg=3*session_sign(i))
                for v in ("base","F","Fwarm"):
                    calref=schedule_cal(i) if v=="Fwarm" else None
                    schedule.append(encode(phase,scene,seed,"session3",v,config=base,stim=stim,cal=calref))
    # Four physically distinct routes. Test a held fixed offset, varying errors, and
    # a correlated pose-frame rotation. No real-world probability is assigned here.
    scenarios={"low_mu":dict(mu=.3),"steer_noise":dict(steer_sd_deg=2.),"steer_lag":dict(steering_ms=60),
        "asymmetry":cfg["asym"],"drive_lag":dict(drive_ms=120),"late_fix":dict(pose_ms=80),
        "over_age":dict(pose_ms=140),"jump":{},"decay":{},"rotated_map":{}}
    for name,extra in scenarios.items():
        for scene in ("P1","P4","P8","T7A"):
            for i,seed in enumerate(SESSION_SEEDS):
                kind=name if name in ("decay","jump","rotated_map") else "constant"
                stim=dict(kind=kind,deg=3*session_sign(i))
                variants=("base","F","Ccmd","C") if name in ("low_mu","steer_lag","drive_lag") else ("base","F")
                for v in variants:
                    schedule.append(encode("challenge",scene,seed,name,v,config={**base,**extra},stim=stim))
    tags=[j["tag"] for j in schedule]
    assert len(set(tags))==len(schedule)
    counts=dict(Counter(j["stage"] for j in schedule))
    manifest=dict(parent=parent,code=files(),previous=archive,settings=asdict(Settings()),normal_i=KI,cap=CAP,
        dob_tau_s=DOB_TAU,lag_ticks=LAG,counts=counts,selected=selected,
        primary="C and F versus V5-OMNI on 30 replayed bias cases; F versus base and Fwarm on 30 new routes",
        fairness="same start, route, map, perturbation and evaluator, no retries after physical failure",
        acceptance="V5 frozen 1 ms check + native V4 exactly. Successful stopping alone gives no goal credit.",
        bootstrap="10000 paired replicates. Reuse seed across routes as a common block; resample new route IDs as clusters.",
        stages=list(STAGES),init_seeds=list(SESSION_SEEDS),calibration_seeds=list(CAL_SEEDS))
    REG.mkdir()
    for key,sc in bank.items():write(REG/"scenes"/(key+".json"),sc)
    write(REG/"draws.json",attempts)
    write(REG/"schedule.json",schedule)
    table(REG/"jobs.csv",[dict(stage=j["stage"],tag=j["tag"],method=j["method"],seed=j["seed"],scene=j["scene"],
                               profile=j["profile"],signed_deg=(j.get("stim") or {}).get("deg"),calibration=j.get("cal")) for j in schedule])
    manifest["entries"]={p.relative_to(REG).as_posix():sha(p) for p in REG.rglob("*") if p.is_file()}
    write(REG/"lock.json",manifest)
    print("Frozen",counts,"draws",len(attempts),"independent tasks",len(selected),flush=True)


def schedule_cal(i):
    return encode("calibration","CalLine",CAL_SEEDS[i],"session3","C")["tag"]


def validate():
    lock=load(REG/"lock.json")
    assert lock["parent"]==verify() and lock["code"]==files()
    for name,h in lock["entries"].items():assert sha(REG/name)==h,name
    for key,h in lock["previous"].items():assert sha(Y/"results/stress"/(key+".json"))==h,key
    return sha(REG/"lock.json")


@lru_cache(maxsize=48)
def scene(key):
    p=REG/"scenes"/(key+".json")
    return load(p if p.is_file() else PROTOCOL/"scenes"/(key+".json"))
