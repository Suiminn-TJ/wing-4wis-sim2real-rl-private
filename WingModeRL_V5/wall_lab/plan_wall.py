"""Register a disjoint study before closed-loop simulation. No tuning on the locked routes."""
from collections import Counter
from dataclasses import asdict
from functools import lru_cache
from pathlib import Path

from common import load,write,sha,objhash,table
from v5_prepare import PROTOCOL,disk_bound,sensed_scene
from v5_task import Rejection
from v5_cases import random_task
from v5_plan import compile_task
from registry import LAB,REG,encode,session_sign
import supplement
from ranger import Scan
from walls import Parameters

W=Path(__file__).resolve().parent
SPEC=W/"spec"
OUT=W/"runs"
E=W/"evidence"
CORE=("walls.py","ranger.py","wall_filter.py","wall_run.py","plan_wall.py","study_wall.py","run.sh")
METHODS=dict(S="synchronized wheel fit",F="earlier wheel fit",N="V5-OMNI",
             H="hybrid",Y="bearing",W="fused")
WITH_RAYS=("H","Y","W")
BASIC=dict(layer="D2p")
TYPICAL=dict(noise_mm=3.,dropout=.10)
SHARED=tuple(range(994101,994106))
KNOWN=tuple("P"+str(i) for i in range(1,10))+("T7A",)
HARD={"P4","P7","P8","P9","T7A"}
ADDED=("P1","P3","P7","P9","T7A")
MOUNT=dict(mount_deg=25.,ox=.105,oy=-.022)
EXTRINSIC=dict(yaw=25.,x=.105,y=-.022)
STRESS={
 "perfect_scan":({},dict(noise_mm=0.,dropout=0.),{}),
 "range_5mm":({},dict(noise_mm=5.),{}),
 "drop_25":({},dict(dropout=.25),{}),
 "blind_140":({},dict(blind_deg=140.),{}),
 "scan_80":({},dict(lag_ms=80),{}),
 "blackout":({},dict(blackout_s=4.),{}),
 "no_echo":({},dict(dropout=1.),{}),
 "unknown_mount":({},dict(drift_deg=3.),{}),
 "known_mount":({},MOUNT,EXTRINSIC),
 "two_lags":(dict(pose_ms=80),dict(lag_ms=60),{}),
 "position_30":(dict(position_mm=30),{},{}),
 "wheel_2":(dict(rpm_sd=2.),{},{}),
 "joint":(dict(pose_ms=60,position_mm=15,mu=.45,steering_ms=60,drive_ms=80,steer_sd_deg=1.,rpm_sd=1.),
          dict(lag_ms=40,dropout=.2,noise_mm=5.),{})
}

@lru_cache(maxsize=64)
def lookup(name):
    f=SPEC/"scenes"/(name+".json")
    return load(f) if f.is_file() else supplement.lookup(name)

def scoring(sc,config):
    return sensed_scene(sc["input"],sc) if config["layer"]=="D3" else sc

def identity():
    return dict(upstream=supplement.verify(),code={k:sha(W/k) for k in CORE})

def routes():
    seen={objhash(load(f)["raw_xy"]) for loc in (PROTOCOL,REG,supplement.P)
          for f in (loc/"scenes").glob("*.json")}
    for pool in (range(910001,910011),range(881900,881930)):
        seen.update(objhash(random_task(seed)["path"]) for seed in pool)
    draws=[]
    bank={}
    k=978100
    while len(bank)<30:
        r=random_task(k)
        bound=disk_bound(r)
        reason="accepted"
        if objhash(r["path"]) in seen:reason="duplicate"
        elif bound<.050:reason="disk"
        else:
            try:sc=compile_task(r)
            except Rejection as exc:reason=exc.record["code"]
        draws.append(dict(seed=k,raw=r,decision=reason,bound_m=bound))
        k+=1
        if reason!="accepted":continue
        seen.add(objhash(r["path"]))
        bank[sc["id"]]=sc
    return draws,bank

def new_job(group,scene,seed,method,stim,*,stage,config=BASIC,sensor=TYPICAL,extrinsic=None):
    j=encode(stage,scene,seed,group,method,config=config,stim=stim)
    if method in WITH_RAYS:
        j.update(sensor=sensor,extrinsic=extrinsic or {})
    return j

def canonical(group,key,i,method,stage,kind="constant",**kw):
    stim=dict(kind=kind,deg=session_sign(i%5)*3*(1 if i<5 else -1)) if kind else None
    return new_job(group,key,SHARED[0]+i,method,stim,stage=stage,**kw)

def schedule(bank):
    jobs=[]
    # Replicate fixed challenges with unchanged inputs. F and S are pre-existing raw comparators.
    refs={}
    for loc,path in ((LAB,REG/"schedule.json"),(supplement.BASE,supplement.P/"jobs.json")):
        for a in load(path):
            m=a["method"]
            if m not in ("F","S") or (m=="F" and loc!=LAB):continue
            if a["stage"]=="challenge":
                name=a["profile"]
                stage="recheck"
            elif m=="S" and ((a["stage"]=="revisit" and a["scene"]=="P10_936503") or
                             (a["stage"]=="new" and a["scene"]=="P10_957409")):
                name="blocked"
                stage="tight"
            else:continue
            x=loc/"runs"/a["stage"]/a["tag"]
            meta=load(x.with_suffix(".json"))
            assert meta["job"]==a and not meta.get("ref") and meta["evidence"]
            j=new_job(name,a["scene"],a["seed"],m,a["stim"],stage=stage,config=a["config"])
            j["use"]=x.relative_to(LAB).as_posix()
            j["source_sha"]=sha(x.with_suffix(".json"))
            refs.setdefault((name,a["scene"],a["seed"]),[]).append(j)
    assert len(refs)==210 and sum(map(len,refs.values()))==310
    for (name,scene,seed),group in refs.items():
        template=group[0]
        assert all(j["stim"]==template["stim"] and j["config"]==template["config"] for j in group)
        jobs.extend(group)
        for m in (("H","Y") if name=="rotated_map" else ("H",)):
            jobs.append(new_job(name,scene,seed,m,template["stim"],stage=template["stage"],config=template["config"]))
    for name in KNOWN:
        for i in range(10 if name in HARD else 5):
            for m in (("S","H","W") if name=="P9" else ("S","H")):
                jobs.append(canonical("typical",name,i,m,"named"))
        for i in range(5):
            for m in ("N","H"):
                jobs.append(canonical("d3",name,i,m,"visibility",config=dict(layer="D3"),sensor={}))
    for name,kind in [("fresh_yaw","constant"),("fresh_map","rotated_map"),("fresh_nominal",None)]:
        for route in bank:
            for i in range(5):
                for m in ("S","H"):jobs.append(canonical(name,route,i,m,"heldout",kind))
    for name,(cfg,scan,params) in STRESS.items():
        for scene in ADDED:
            for i in range(5):
                jobs.append(canonical(name,scene,i,"H","stress",config={**BASIC,**cfg},
                                      sensor={**TYPICAL,**scan},extrinsic=params))
    assert len(jobs)==2025 and len({j["tag"] for j in jobs})==len(jobs)
    return jobs

def seal():
    if SPEC.exists():raise FileExistsError(SPEC)
    ident=identity()
    draws,bank=routes()
    jobs=schedule(bank)
    manifest=dict(identity=ident,fit=asdict(Parameters()),scan=asdict(Scan()),sensor_override=TYPICAL,methods=METHODS,
       held_out=list(bank),seeds=list(SHARED),total=len(jobs),linked=sum("use" in j for j in jobs),
       stage_counts=dict(Counter(j["stage"] for j in jobs)),
       primary="H vs S on 30 new polylines x 5 common initial states per condition, cold start. No external calibration.",
       conditions=["fresh_yaw","fresh_map","fresh_nominal"],
       secondary="P1-P9,T7A, D3 unknown objects, challenge and initial guard regressions, observation faults.",
       select="First 30 disjoint feasible draws. No route modification or failure exclusion.",
       score="Frozen 1ms adjudication including native goal, constraints and handover. Stops alone are failures.",
       statistical="10,000 paired crossed bootstrap replicates of routes and common seeds; fixed named routes resample shared seeds.",
       scope="The added sensor uses 2D orthogonal walls. Heading near a known quadrant and calibrated rigid transform required. Hypothetical disturbances.")
    SPEC.mkdir()
    for name,sc in bank.items():write(SPEC/"scenes"/(name+".json"),sc)
    write(SPEC/"draws.json",draws)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(**{k:j[k] for k in ("scene","seed","stage","profile","method","tag")},
        stimulus=(j["stim"] or {}).get("kind"),deg=(j["stim"] or {}).get("deg"),linked=j.get("use")) for j in jobs])
    manifest["entries"]={f.relative_to(SPEC).as_posix():sha(f) for f in SPEC.rglob("*") if f.is_file()}
    write(SPEC/"lock.json",manifest)
    print("Locked",len(draws),len(bank),manifest["stage_counts"])

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    for name,digest in info["entries"].items():assert sha(SPEC/name)==digest,name
    return sha(SPEC/"lock.json")
