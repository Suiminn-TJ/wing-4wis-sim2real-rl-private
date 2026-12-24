"""Joint controller on the same known difficult path. One FIFO factor and crossed error signs.
The seeds under 'cross' are new starts on a diagnosed drawing, not unseen geometry.
"""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from contextlib import nullcontext
import argparse,fcntl,time
import numpy as np
from common import sha,objhash,load,write
from study import physical,array_sha
from station_check import write_branch,restore
import pivot_motion as servo
import flow_plan,wheel_pivot,innovation
import steering_delay as delay
import flow_spec as s
import flow_study as flow
import ride_study as ride

BASE=s.BASE/"delay"
PLAN=BASE/"design.json"
OUT=BASE/"cases"
E=BASE/"evidence"
SEEDS=tuple(range(1649701,1649711))
SIGNS=(-3.,3.)
TASKS=("P1","DeviceRight",s.HARD)
NOM=delay.NOM
DURATIONS=delay.DURATIONS
ARMS=("A","W","G","J")

def crossed(seed,mount,offset):
    i=SEEDS.index(seed)%5
    j=s.t.co.make(s.HARD,seed,s.t.co.FRESH,i,mount)[2]
    j=dict(j,stim=dict(j["stim"],deg=offset),method="X17A",profile="cross")
    assert j["stim"]["kind"]=="rotated_map" and j["config"]["steering_ms"]==NOM
    assert j["sensor"]["drift_deg"]==mount
    return s.r.unit(j,"aisle","cross")

def label(q,m,ms):
    j=q["job"]
    suffix=""
    if q["stage"]=="cross":
        suffix=f'__mount{j["sensor"]["drift_deg"]:+.0f}__map{j["stim"]["deg"]:+.0f}'
    return s.label(q,m)+suffix+"__steer"+str(ms)

def design():
    lock=s.verify()
    work=[]
    for q in s.jobs():
        if q["scene"] in TASKS:
            assert q["job"]["config"]["steering_ms"]==NOM
            work.append(dict(cohort="queue",case=q,arms=["J"],times=list(DURATIONS)))
    assert len(work)==25 and not set(SEEDS)&{q["seed"] for q in s.jobs()}
    for seed in SEEDS:
        for mount in SIGNS:
            for offset in SIGNS:
                work.append(dict(cohort="cross",case=crossed(seed,mount,offset),arms=list(ARMS),times=[NOM]))
    keys={label(v["case"],m,ms) for v in work for m in v["arms"] for ms in v["times"]}
    assert len(keys)==335
    return dict(work=work,n=len(keys),flow=lock,old=sha(delay.BASE/"design.json"),
                code={p:sha(s.W/p) for p in ("pivot_delay.py","steering_delay.py","innovation.py","pivot_motion.py")},
                queue="Same five difficult starts and ten starts each of body P1 and DeviceRight. Compare joint control under 0:20:120 ms post-claim steering FIFO, fixed 80 ms drive. Repeat 25 reference starts at 60 ms and demand exact motion equality to flow. Keep the pre-claim queue intact.",
                cross="Same hard route, ten additional paired seeds and five calibration sessions for each mounting sign. Vary simulated localization frame rotation and physical installation independently across +/-3 degrees. Same fiducial, path clicks and thresholds. Within each sign cell compare A W G J at 60 ms. No interpretation as unseen tasks or new independent calibration sessions.")

def registration(save):
    book=design()
    if save and not PLAN.exists():write(PLAN,book)
    assert book==load(PLAN)
    return sha(PLAN),book["work"]

@lru_cache(None)
def cross_plans(mount,slot):
    example=crossed(SEEDS[slot],mount,-3.)
    scene=s.t.plan(s.t.raw(s.HARD),example["job"])[1]
    prior=wheel_pivot.prepare(scene)[0]
    joint=flow_plan.prepare(scene)[0]
    for item in (prior,joint):
        wheel_pivot.invariant(scene,item)
        assert item["raw_xy"]==scene["raw_xy"]
    return dict(A=scene,W=prior,G=prior,J=joint)

def make_plans(q):
    if q["stage"]=="cross":
        return cross_plans(q["job"]["sensor"]["drift_deg"],SEEDS.index(q["seed"])%5)
    scenes,spec=s.compute(q)
    assert objhash(spec)==objhash(s.plans()[s.family(q)])
    return scenes

def point(q,m,ms):
    sc=make_plans(q)[m]
    n=sum(s.automatic(e) for e in sc["legs"])
    unit=dict(plan=objhash(sc),pivots=n,servo=bool(m=="J" and n),filtered=m in ("G","J"))
    return sc,unit

def source(q):
    x=s.plans()[s.family(q)]["units"]["J"]["original"]
    path=flow.receipt(q,x) if x=="J" else ride.receipt(q,x)
    row=load(path)["row"]
    return path,row

def desired(key,q,m,ms,unit):
    return dict(study=key,tag=label(q,m,ms),ms=ms,scene=q["scene"],seed=q["seed"],method=m,
                cohort="cross" if q["stage"]=="cross" else "queue",pose=q["job"]["stim"]["deg"],
                mount=q["job"]["sensor"]["drift_deg"],session=q["job"]["cal_session"],
                plan=unit["plan"],job=objhash(q["job"]))

def execute(sc,q,unit,ms):
    filt=innovation.apply("combined") if unit["filtered"] else nullcontext(None)
    ctrl=servo.apply() if unit["servo"] else nullcontext(None)
    with ctrl as changes,filt as track:
        row,u=delay.perturb(sc,q["job"],ms)
    if changes is not None:u["pivot_motion"]=np.asarray(changes,dtype=float).reshape(-1,11)
    if track is not None:u["adjust_clock"]=np.asarray(track.timeline)
    h=dict(row=row,stats=s.t.d.verify_score(sc,row,u),initial_sha=array_sha(u["initial"]),state_sha=physical(u))
    return h,u

def check(sc,q,m,ms,unit,h,u):
    job=q["job"]
    arg=dict(q,job=dict(job,config=dict(job["config"],steering_ms=ms)))
    z,axes,events=flow.examine(arg,m if unit["filtered"] else "A",sc,unit,h,u,True)
    assert z["plan_sha"]==objhash(sc)
    w=u["wheels"]
    for n,a,b in ((ms//20,5,3),(4,6,4)):
        np.testing.assert_array_equal(w[n:,a],w[:len(w)-n,b])
    assert len(w)==z["sdk_ticks"]
    assert abs(sum(x["span_s"] for x in events)-z["no_motion_s"])<1.e-7
    return z,axes,events

def run_trial(key,q,m,ms,strict,repeat,smoke):
    sc,unit=point(q,m,ms)
    stamp=desired(key,q,m,ms,unit)
    tag=stamp["tag"]
    p=OUT/(tag+".json")
    loc=BASE/"failures"/tag
    old=load(p) if p.exists() else None
    if old:
        assert stamp==old["spec"] and old["checksum"]==objhash(old["row"])
        if not repeat:
            if old["row"]["ok"] or not strict:return old["row"]
            h,u=restore(loc,{})
            assert h["expect"]==stamp
    if not old or repeat:
        if strict or repeat and not old:raise FileNotFoundError(p)
        h,u=execute(sc,q,unit,ms)
    z,axes,events=check(sc,q,m,ms,unit,h,u)
    row=dict(z,**stamp,queue_verified=z["sdk_ticks"],origin="receipt" if z["ok"] else "stored")
    if old:
        for k in ("ok","failure","initial_sha","physical_sha","public_sha","request_sha","elapsed_s","safe","released","sdk_changes","pivot_changed","queue_verified"):
            assert row[k]==old["row"][k],(tag,k)
    elif not smoke:
        if not z["ok"]:
            write_branch(loc,{},stamp,h["row"],h["stats"],u)
            row["file_sha"]=sha(loc.with_suffix(".npz"))
        write(p,dict(row=row,spec=stamp,axes=axes,events=events,checksum=objhash(row)))
    return row

def batch(arg):
    key,work,opt=arg
    q=work["case"]
    result=[]
    for m in work["arms"]:
        for ms in work["times"]:
            if opt.repeat and opt.repeat!=label(q,m,ms):continue
            if opt.smoke and (ms not in (0,120) if work["cohort"]=="queue" else m not in ("W","J")):continue
            row=run_trial(key,q,m,ms,opt.verify,bool(opt.repeat),opt.smoke)
            if result:
                for k in ("first_scan","initial_sha"):assert row[k]==result[0][k]
            result.append(row)
    return [(r["tag"],r["failure"],round(r["active_s"],2)) for r in result]

def run(a):
    if a.smoke:key,choices="pilot",design()["work"]
    else:key,choices=registration(not a.verify and not a.repeat)
    if a.register:print(key,len(choices));return
    jobs=[u for u in choices if u["cohort"] in a.cohort]
    if a.repeat:
        jobs=[v for v in jobs if any(label(v["case"],m,ms)==a.repeat for m in v["arms"] for ms in v["times"])]
        assert len(jobs)==1
    if a.smoke:
        jobs=[next(v for v in jobs if v["cohort"]==k and v["case"]["scene"]==name)
            for k,name in (("queue","P1"),("queue",s.HARD),("cross",s.HARD)) if k in a.cohort]
    s.plans()
    now=time.monotonic()
    with ProcessPoolExecutor(a.workers) as p:
        for i,v in enumerate(p.map(batch,[(key,q,a) for q in jobs]),1):
            if i%5==0 or len(jobs)<6:print(i,len(jobs),round(time.monotonic()-now),v,flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=3,choices=range(1,10))
    p.add_argument("--cohort",choices=("queue","cross"),nargs="+",default=("queue","cross"))
    g=p.add_mutually_exclusive_group()
    for a in ("smoke","verify","register"):g.add_argument("--"+a,action="store_true")
    g.add_argument("--repeat")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
