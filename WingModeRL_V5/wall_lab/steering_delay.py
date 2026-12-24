"""A controlled post-claim sweep of the simulated steering command queue.
Matched gate, route, perturbations, first scan, calibration, initial pose and native physical state.
"""
from concurrent.futures import ProcessPoolExecutor
from collections import deque
from unittest.mock import patch
import argparse,fcntl
import numpy as np
import run_case
from common import load,write,sha,table,objhash
from study import array_sha,physical
from station_check import screen,restore,write_branch
from wheel_diagnosis import accounting
from servo_audit import measure
import wheel_spec as s
import wheel_study as study
from tour_study import jn,d,co
from motor_factors import OLD,FIELDS

BASE=s.BASE/"delay"
OUT=BASE/"trials"
DURATIONS=(0,20,40,60,80,100,120)
CORE=("P1","P3","P5","DeviceRight")
BACK="P10_1213001"
HARD="P10_1213209"
NOM=60

def extend(fifo,ticks):
    """Adjust delay at the sample boundary. Extend with the oldest pending sample."""
    if ticks<0 or not fifo:raise ValueError("Missing or invalid queue history")
    old=list(fifo)
    if ticks>len(old):return deque([old[0]]*(ticks-len(old))+old)
    return deque(old[len(old)-ticks:])

def design():
    key=s.verify()
    jkey=jn.verify()
    pairs=[]
    for j in jn.registered():
        if j["scene"] in CORE and j["profile"] in (jn.SAME,jn.WALL) and j["method"] in ("Z17M","X17M"):
            pairs.append(dict(job=j,stage="fixed",label=j["method"],tag=j["tag"],lock=jkey))
    assert len(pairs)==40
    for q in s.jobs():
        if q["profile"]!=s.SCAN or q["stage"]!=s.t.FRESH or q["scene"] not in (HARD,BACK):continue
        for w in ([0,1] if q["scene"]==HARD else [0]):
            if w:assert study.path(q,w).with_suffix(".json").exists()
            pairs.append(dict(job=q["job"],stage="tour",label="X17W" if w else "X17A",
                        tag=q["tag"] if w else q["prior_tag"],lock=key,which=w,source=q))
    assert len(pairs)==len({v["tag"] for v in pairs})==55
    for q in pairs:assert all(q["job"]["config"][k]==v for k,v in OLD.items())
    return dict(work=sorted(pairs,key=lambda v:v["tag"]),ms=list(DURATIONS),ref=NOM,
        code={name:sha(s.W/name) for name in ("steering_delay.py","servo_audit.py","motor_factors.py")},
        method="Single-axis factor is post-claim transport of all four steering commands only. Keep 80 ms drive FIFO, 60 ms localization delay, shared session and installation, scan range 1.7 m, missing echoes and nominal 60 ms boot steering pipeline. Larger queues extend oldest pending command, shorter retain newest. No command-limit changes. Independent arrival and physical device axis checks. Reuse the matched original trial at 60 ms. Evidence = all trial hashes plus full raw failure tapes for non-reference trials. Fixed tasks have ten starts. The backtrack and aisle inspection are selected diagnostics with five starts, never pooled or treated as blind tests.")

def baseline(q):
    j=q["job"]
    if q["stage"]=="fixed":
        sc=jn.scene(j)
        assert not s.a.protect(sc)[1]
        h,u=jn.read(j,q["lock"])
    else:
        x=q["source"]
        sc,alt,_=study.plans(x)
        h,u=study.acquire(x,0,sc,q["lock"],True)
        if q["which"]:
            h,u=study.acquire(x,1,alt,q["lock"],True,h,u)
            sc=alt
    assert physical(u)==h["state_sha"] and array_sha(u["initial"])==h["initial_sha"]
    return sc,h,u

def perturb(sc,j,ms):
    target=dict(j["config"],steering_ms=ms)
    original=run_case.Run
    def build(scene,cfg,seed,meter):
        assert cfg==target and seed==j["seed"] and np.isfinite(ms) and ms%20==0
        env=original(scene,dict(cfg,steering_ms=NOM),seed,meter)
        plant=env.physics
        assert len(plant.angle_fifo)==NOM//20 and len(plant.rpm_fifo)==4
        plant.angle_ticks=ms//20
        plant.angle_fifo=extend(plant.angle_fifo,plant.angle_ticks)
        env.profile=env.reports.profile=cfg
        return env
    with patch.object(run_case,"Run",build):
        row,_,tape=s.t.simulate(sc,dict(j,config=target))
    return row,tape

def assess(sc,q,tag,t,row,ms):
    z=d.verify_score(sc,row,t)
    j=q["job"]
    if q["label"].startswith("X"):
        z,axes=co.score(sc,t,z,j["sensor"],tag)
        assert all(b["axis_ok"] for b in axes) or not z["ok"]
    cut,_=screen(sc,t)
    if row.get("station_alert"):assert abs(cut-row["station_alert"]["t"])<1.e-7
    elif cut is not None:assert z["abort_at_s"] is not None and z["abort_at_s"]<=cut+1.e-7
    w=t["wheels"]
    for count,out,expected in ((ms//20,5,3),(4,6,4)):
        # Confirm that the recorded angle and drive inputs really reach each actuator after the intended delay.
        np.testing.assert_array_equal(w[count:,out],w[:len(w)-count,expected])
    counts=measure(tag,t)
    assert not counts["bad"]
    summary,pauses=accounting(sc,t,z,tag)
    return z,dict(initial=array_sha(t["initial"]),physical=physical(t),first_scan=array_sha(t["ray_units"][0]),
          counts=counts,stops=summary,events=pauses,stats=z,queue_verified=len(w))

def evaluate(item):
    q,key,periods,check,repeat=item
    j=q["job"]
    sc,h,u=baseline(q)
    rows=[]
    for ms in periods:
        tag=q["tag"]+"__steer"+str(ms)
        stamp=dict(study=key,tag=tag,prior=q["tag"],ms=ms,plan=objhash(sc),base_evidence=h["evidence"],
                   scene=j["scene"],seed=j["seed"],method=q["label"],session=j["cal_session"])
        path=OUT/(tag+".json")
        if ms==NOM:
            z,record=assess(sc,q,tag,u,h["row"],ms)
            for k in ("elapsed_s","released","safe","no_motion_s"):assert z[k]==h["stats"][k]
        elif path.exists() and not repeat:
            saved=load(path)
            assert saved["key"]==stamp
            record=saved["result"]
            if not record["stats"]["ok"]:
                m,t=restore(BASE/"failures"/tag,{})
                assert m["expect"]==stamp and m["state_sha"]==record["physical"]
                z,replay=assess(sc,q,tag,t,m["row"],ms)
                assert objhash(replay)==objhash(record)
        else:
            if check:raise FileNotFoundError(path)
            row,t=perturb(sc,j,ms)
            z,record=assess(sc,q,tag,t,row,ms)
            assert record["initial"]==h["initial_sha"] and record["first_scan"]==array_sha(u["ray_units"][0])
            if path.exists():
                saved=load(path)
                assert saved["key"]==stamp and saved["result"]["physical"]==record["physical"]
                for k in FIELDS:assert saved["result"]["stats"][k]==z[k],(tag,k)
            else:
                if not z["ok"]:write_branch(BASE/"failures"/tag,{},stamp,row,z,t)
                write(path,dict(key=stamp,result=record))
        assert record["initial"]==h["initial_sha"] and record["first_scan"]==array_sha(u["ray_units"][0])
        rows.append(dict(record["stops"],**stamp,**{k:record["stats"][k] for k in FIELDS},
              **{k:record[k] for k in ("initial","first_scan","physical","queue_verified")},
              **{"servo_"+k:v for k,v in record["counts"].items() if k!="tag"}))
    return rows

def main(opt):
    path=BASE/"design.json"
    study=design()
    if not path.exists() and not opt.verify:write(path,study)
    assert load(path)==study
    cases=study["work"]
    ms=list(DURATIONS)
    if opt.smoke:
        cases=[q for q in cases if (q["job"]["scene"] in ("P1","DeviceRight") and q["job"]["seed"]==jn.FIXED[0])
                         or (q["job"]["scene"]==HARD and q["job"]["seed"]==s.t.SEEDS[0])]
        assert len(cases)==4
        ms=[60,0,120]
    if opt.repeat:
        cases=[q for q in cases if q["tag"]==opt.repeat]
        assert len(cases)==1
    work=[(q,sha(path),ms,opt.verify,bool(opt.repeat)) for q in cases]
    rows=[]
    with ProcessPoolExecutor(opt.workers) as pool:
        for k,v in enumerate(pool.map(evaluate,work),1):
            rows.extend(v)
            if opt.smoke or k%5==0 or opt.repeat:
                print(k,len(rows),v[0]["prior"],[(r["ms"],r["failure"],round(r["elapsed_s"],2)) for r in v])
    if opt.smoke or opt.repeat:return
    assert len(rows)==len(work)*len(ms)==385
    E=BASE/"evidence"
    table(E/"trials.csv",rows)
    table(E/"failures.csv",[r for r in rows if not r["ok"]])
    write(E/"source.json",dict(design=sha(path),trials=sha(E/"trials.csv"),failures=sha(E/"failures.csv"),rows=len(rows)))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--repeat")
    p.add_argument("--workers",type=int,default=3,choices=range(1,10))
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
