"""One held-out comparison of the integrated controller. Historical starts are regression only."""
import argparse,fcntl,time,math
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import numpy as np
from common import load,write,sha,objhash,table
from compare import read as csvread
from joined_turn import consolidate,prepare as joined
from station_guard import protection
import station_check as st
import corner_study as c
from corner_study import W,store,co,p,q,f
from phase_study import mp,d

BASE=W/"joined_check"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
FRESH="fresh_join"
WALL="fixed_body"
SAME="fixed_shared"
FIRST=1148300
SEEDS=tuple(range(1149701,1149711))
FIXED=tuple(range(1149801,1149811))
NAMES=tuple("P"+str(x) for x in range(1,10))+("T7A","DeviceRight")
VARIANTS={"X17M":"X17","Z17M":"Z17","X34M":"X17","Z34M":"Z17"}
FAMILIES=(FRESH,WALL,SAME)
GROUPS=(*p.GROUPS,c.FRESH)
BASE_TASK=c.task

def identity():
    return dict(parent=st.verify(),module={k:sha(W/k) for k in ("joined_turn.py","joined_study.py")})

def task(seed):
    # The prior task generator fixes XY and gives the first arrow to the body, second to the device.
    raw=BASE_TASK(seed)
    raw["label"]=f"短区间双朝向 · {seed}"
    a,b=raw["heading_constraints"]
    xy=raw["path"]
    g=np.random.default_rng([seed,714])
    length=math.dist(xy[1],xy[2])
    a["end_m"]=round(length-g.uniform(.08,.21),6)
    b["start_m"]=round(g.uniform(.08,.21),6)
    angle=a["angle_deg"]+25.+g.choice([-1,1])*g.uniform(110.,168.)
    # Mix true map arrows and offsets relative to the outgoing direction.
    if seed%2:
        tangent=math.degrees(math.atan2(xy[3][1]-xy[2][1],xy[3][0]-xy[2][0]))
        b["type"]="relative_to_path"
        angle-=tangent
    b["angle_deg"]=round((angle+180.)%360.-180.,6)
    return raw

def bank():
    with patch.object(c,"FIRST",FIRST),patch.object(c,"task",task):
        routes,draws=c.bank()
    used={objhash(load(r)["path"]) for r in (c.SPEC/"tasks").glob("*.json")}
    assert len(routes)==30 and not any(objhash(r["path"]) in used for r in routes.values())
    return routes,draws

def create(name,profile,index,k,method):
    seq=SEEDS if profile==FRESH else FIXED
    sd=seq[index]
    i=index%5
    error=3. if (k+index)%2 else -3.
    cfg=co.make(name,sd,co.FRESH,i,error)[2]
    if index>=5:cfg["stim"]["deg"]*=-1
    sensor=cfg["sensor"].copy()
    if "34" in method:sensor["range_m"]=3.4
    return dict(cfg,profile=profile,stage="new" if profile==FRESH else "fixed",sensor=sensor,
                tag=f"{name}__{profile}__{sd}__{method}",method=method)

def program(raw,j):
    if j["method"][0]=="X":
        _,sc,moves=co.prepare(raw,"X17",j["extrinsic"]["yaw"])
    else:sc,moves=q.prepared(q.compile_task(raw))
    pivot,added=c.revise(sc)
    integrated,more=consolidate(sc,pivot)
    note=dict(advance=moves,pivots=added,merged=more,pre=objhash(sc),single=objhash(pivot),
              post=objhash(integrated))
    return sc,integrated,note

def registry_key(job):
    return job["profile"] in FAMILIES or job["method"] in VARIANTS

def run_plan(scene,j):
    """Run a fully public stop monitor for M. Unaltered P is the baseline at 1.7 m."""
    method=j["method"]
    if method in p.VARIANTS:return p.integrate(scene,j)
    if method not in VARIANTS:raise ValueError(method)
    role=VARIANTS[method]
    broad=method[1:3]=="34"
    assert j["sensor"].get("range_m",1.7)==(3.4 if broad else 1.7)
    with protection() as markers:
        if broad:
            x=dict(j,method=role[0]+"34")
            with p.receiver() as units:row,z,t=d.simulate(scene,x)
            unit,=units
            t["phase_checks"]=p.ph.tape(unit)
        else:
            x=dict(j,method=role+"P",tag=j["tag"][:-1]+"P")
            row,z,t=p.integrate(scene,x)
    row["station_alert"]=markers[0] if markers else None
    if markers:
        assert len(markers)==1 and not z["ok"] and z["abort_reason"]=="station_stall"
    return row,z,t

def earlier():
    return {j["tag"]:j for j in c.registered() if j["method"] in c.VARIANTS}

def oldtag(j):
    return j["tag"][:-1]+"C"

def updated(j):
    base={k:v for k,v in j.items() if k!="identical"}
    return dict(base,tag=j["tag"][:-1]+"M",method=j["method"][:-1]+"M")

def screens():
    result=load(st.E/"summary.json")
    assert result["lock"]==sha(st.SPEC/"lock.json") and result["files"]["screen.csv"]==sha(st.E/"screen.csv")
    return {r["tag"]:r for r in csvread(st.E/"screen.csv")}

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    index=screens()
    routes,draws=bank()
    assert len(set(SEEDS+FIXED+mp.CAL_SEEDS+c.SEEDS+p.SEEDS+co.SEEDS+f.SEEDS))==50
    jobs=[]
    plans={}
    # Keep immutable plans once per content hash. No duplicated measurement bytes on a proven identity.
    def add(job,sc,note,store_scene=True):
        sig=objhash(sc)
        plans[job["tag"]]=dict(note,digest=sig)
        path=SPEC/"scenes"/(sig+".json")
        if store_scene and not path.is_file():write(path,sc)
        jobs.append(job)
    older=load(c.SPEC/"plans.json")
    for j in earlier().values():
        a=c.reference(j)
        old=p.scene(a) if j["profile"]!=c.FRESH else c.scene(a)
        b=c.scene(j)
        new,merges=consolidate(old,b)
        original=older[j["tag"]]
        u=updated(j)
        audit=index[j.get("identical",j["tag"])]
        if not merges and not audit["branch"]:
            assert b==new
            u["identical"]=j["tag"]
        note=dict(advance=original["advance"],pivots=original["changes"],merged=merges,
           pre=objhash(old),single=objhash(b),post=objhash(new),screen_tag=audit["tag"])
        add(u,new,note,"identical" not in u)
    assert len(jobs)==750
    for scene in NAMES:
        routes[scene]=q.example() if scene=="DeviceRight" else q.a.s.scene(scene)["input"]
    for k,(name,raw) in enumerate(routes.items()):
        write(SPEC/"tasks"/(name+".json"),raw)
        g=(SAME if name=="DeviceRight" else WALL) if name in NAMES else FRESH
        variants={FRESH:("X17P","X17M","X34M"),WALL:("Z17M","Z34M"),SAME:("X17M","X34M")}[g]
        for i in range(10):
            recipe=[create(name,g,i,k,m) for m in variants]
            sc,moved,note=program(raw,recipe[0])
            for j in recipe:add(j,sc if j["method"]=="X17P" else moved,note)
    assert len(jobs)==len({j["tag"] for j in jobs})==1870
    write(SPEC/"jobs.json",jobs)
    write(SPEC/"plans.json",plans)
    write(SPEC/"draws.json",draws)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],method=j["method"],group=j["profile"],scene=j["scene"],seed=j["seed"],
         session=j["cal_session"],drift_deg=j["sensor"]["drift_deg"],frame_deg=j["stim"]["deg"],
         plan=plans[j["tag"]]["digest"],identical=j.get("identical"),range_m=j["sensor"].get("range_m",1.7)) for j in jobs])
    write(SPEC/"lock.json",dict(code=code,total=len(jobs),seeds=SEEDS,fixed=FIXED,scenes=list(routes),
       scope="No changes to prior registrations. Freeze planning and feedback before any fresh_join trials. Original 1 ms path, turn and body exams plus independent physical sensor-axis checks. Every new and prescribed turn must pass. No stop counts as a success.",
       primary="30 unseen routes x 10 starts. X17P vs X17M on identical 1.7 m simulated aperture, station and tracker watchdogs on M. Sparse-beam sampling and mount estimation in both. 110-168 deg nominal change with 8 to 21 cm each side, first arrow body, second device, mixed relative and absolute. No filtering by merge, planner cost or outcome. 10000 paired route/start bootstraps.",
       secondary="X17M vs X34M on those same routes, a 3.4 m effective-range assumption only. Named tasks P1-P9 and T7A with independent device model and DeviceRight with same simulated scanner, 10 paired starts, no pooled inference across named and random. All share the existing five separate calibration sessions per installation. No new learned policy.",
       exploratory="750 older starts for M vs C regression. Includes two P10_1129319 development pilots. Identical plan references require prior stop screen without intervention. New records for every change. No counting duplicate traces as independent.",
       references=sum("identical" in j for j in jobs),screen=sha(st.E/"screen.csv"),
       files={str(t.relative_to(SPEC)):sha(t) for t in SPEC.rglob("*") if t.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["code"]==identity() and lock["screen"]==sha(st.E/"screen.csv")
    for name,digest in lock["files"].items():assert sha(SPEC/name)==digest
    return sha(SPEC/"lock.json")

@lru_cache(maxsize=1)
def ancestors():return earlier()

@lru_cache(maxsize=1)
def plans():return load(SPEC/"plans.json")

def registered():return load(SPEC/"jobs.json")
def path(j):return OUT/j["tag"]

def scene(j):
    sig=plans()[j["tag"]]["digest"]
    if j.get("identical"):
        sc=c.scene(ancestors()[j["identical"]])
        assert objhash(sc)==sig
        return sc
    return load(SPEC/"scenes"/(sig+".json"))

def read(j,key,full=True):
    if j.get("identical"):
        older=ancestors()[j["identical"]]
        assert dict(updated(older),identical=older["tag"])==j
        return c.read(older,sha(c.SPEC/"lock.json"),full)
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(arg):
    j,key,check=arg
    if j.get("identical") or path(j).with_suffix(".json").is_file():
        meta=read(j,key,check)[0]
    elif check:raise FileNotFoundError(path(j))
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",run_plan):
            meta=store.record(path(j),j,key)
    z=meta["stats"]
    return j["profile"],j["method"],z["failure"],z["released"]

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    parser.add_argument("--spec",action="store_true")
    parser.add_argument("--smoke",action="store_true")
    args=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        key=verify()
        jobs=registered()
        print(key,len(jobs),Counter((j["profile"],j["method"]) for j in jobs if not j.get("identical")))
        if args.spec:raise SystemExit
        if args.smoke:
            jobs=[j for j in jobs if (j["seed"]==FIXED[0] and j["scene"] in ("P1","P8","DeviceRight"))
                 or (j["scene"]=="P10_1129319" and j["seed"] in c.SEEDS[:2])
                 or (j["scene"]=="P10_1114229" and j["seed"]==1116104)]
        counts=Counter()
        start=time.monotonic()
        with ProcessPoolExecutor(args.workers) as pool:
            for stage in ("fixed","regress","primary","broad","reuse"):
                def group(j):
                    if j.get("identical"):return "reuse"
                    if j["profile"] in GROUPS:return "regress"
                    if j["profile"]==FRESH:return "primary" if j["method"]!="X34M" else "broad"
                    return "fixed"
                order=[(j,key,args.verify) for j in jobs if group(j)==stage]
                for k,result in enumerate(pool.map(worker,order)):
                    counts[result]+=1
                    if k%50==49:print(stage,k+1,len(order),round(time.monotonic()-start,1))
        assert key==verify()
        print("Preliminary flags before device scoring",counts)
