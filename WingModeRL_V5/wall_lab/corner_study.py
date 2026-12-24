"""Freeze an independent difficult family. Retain all earlier general drawings as regression."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import argparse,fcntl,math,time
import numpy as np
from common import sha,load,write,table,objhash
from corner_plan import revise
import phase_study as p
from phase_study import W,co,q,f,store

BASE=W/"corner_check"
OUT=BASE/"runs"
SPEC=BASE/"spec"
E=BASE/"evidence"
FRESH="fresh_corner"
FIRST=1129300
SEEDS=tuple(range(1129701,1129711))
VARIANTS={"X17C":"X17P","Z17C":"Z17P"}
PRIMARY="X17P"

def identity():
    return dict(parent=p.verify(),files={k:sha(W/k) for k in ("corner_plan.py","corner_study.py")})

def task(seed):
    """Keep all XY, obstacles and corridor widths. Only specify two user arrows surrounding one bend."""
    raw=q.random_task(seed)
    g=np.random.default_rng([seed,71240])
    xy=raw["path"]
    x,y=raw["heading_constraints"]
    yaw=float(raw["start_yaw_deg"])
    raw["device_yaw_deg"]=25.
    length=math.dist(xy[1],xy[2])
    following=math.dist(xy[2],xy[3])
    x.update(axis="body",type="world",segment=1,angle_deg=yaw,start_m=round(.20*length,6),
             end_m=round(length-g.uniform(.08,.28),6))
    delta=g.choice([-1,1])*g.uniform(90.,165.)
    y.update(axis="device",type="world",segment=2,angle_deg=round((yaw+25.+delta+180.)%360.-180.,6),
             start_m=round(g.uniform(.08,.28),6),end_m=round(.85*following,6))
    raw["label"]=f"短间距姿态约束 · {seed}"
    return raw

def bank():
    s=q.a.s
    specs=(s.PROTOCOL,s.REG,s.supplement.P,s.h.SPEC,s.j.SPEC,s.k.SPEC,s.SPEC,q.SPEC,f.SPEC)
    used={objhash(load(r)["raw_xy"]) for spec in specs for r in (spec/"scenes").glob("*.json")}
    used.update(objhash(load(r)["path"]) for spec in (co.SPEC,p.SPEC) for r in (spec/"tasks").glob("*.json"))
    used.update(objhash(q.random_task(i)["path"]) for ix in (range(910001,910011),range(881900,881931)) for i in ix)
    seed=FIRST
    routes={}
    audit=[]
    while len(routes)<30:
        raw=task(seed)
        digest=objhash(raw["path"])
        bound=q.disk_bound(raw)
        why="accepted"
        if digest in used:why="duplicate"
        elif bound<.05:why="disk_clearance"
        else:
            try:q.compile_task(raw)
            except q.Rejection as exc:why=exc.record["code"]
        audit.append(dict(seed=seed,raw=raw,choice=why,bound_m=bound))
        if why=="accepted":
            used.add(digest)
            routes[raw["id"]]=raw
        seed+=1
    return routes,audit

def reference(j):
    if j["method"] not in VARIANTS:return j
    return dict({k:v for k,v in j.items() if k!="identical"},tag=j["tag"][:-1]+"P",method=VARIANTS[j["method"]])

def propose(j,sc):
    new,log=revise(sc)
    out=dict(j,method=j["method"][:-1]+"C",tag=j["tag"][:-1]+"C")
    if not log:
        assert new==sc
        out["identical"]=j["tag"]
    assert reference(out)==j
    return out,new,log

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    routes,records=bank()
    jobs=[]
    plans={}
    assert not set(SEEDS)&set(co.SEEDS+f.SEEDS+p.SEEDS+p.mp.CAL_SEEDS)
    def add(j,sc,moves):
        b,new,changes=propose(j,sc)
        jobs.append(b)
        if changes:write(SPEC/"scenes"/(b["tag"]+".json"),new)
        plans[b["tag"]]=dict(original=objhash(sc),planned=objhash(new),changes=changes,advance=moves)
    for j in p.registered():
        if j["method"] not in p.VARIANTS:continue
        base=p.source(j)
        if j["profile"]==f.GROUP:moves=load(f.SPEC/"plans.json").get(j["scene"],[])
        else:
            spec=p.SPEC if j["profile"]==p.FRESH else co.SPEC
            moves=load(spec/"plans.json")[co.key_for(base)]["changes"]
        add(j,p.scene(j),moves)
    assert len(jobs)==450
    for k,(name,raw) in enumerate(routes.items()):
        write(SPEC/"tasks"/(name+".json"),raw)
        for i,sd in enumerate(SEEDS):
            a=co.make(name,sd,co.FRESH,i%5,3. if (i+k)%2 else -3.)[2]
            j=dict(a,method=PRIMARY,tag=f"{name}__{FRESH}__{sd}__{PRIMARY}",profile=FRESH)
            if i>=5:j["stim"]["deg"]*=-1
            _,sc,moves=co.prepare(raw,"X17",j["extrinsic"]["yaw"])
            write(SPEC/"scenes"/(j["tag"]+".json"),sc)
            jobs.append(j)
            add(j,sc,moves)
    assert len({x["tag"] for x in jobs})==len(jobs)==1050
    write(SPEC/"plans.json",plans)
    write(SPEC/"draws.json",records)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],group=j["profile"],source=reference(j)["tag"],repeat=j.get("identical"),
        scene=j["scene"],seed=j["seed"],method=j["method"],session=j["cal_session"],drift=j["sensor"]["drift_deg"]) for j in jobs])
    write(SPEC/"lock.json",dict(identity=code,total=len(jobs),routes=list(routes),starts=SEEDS,
        question="At the same 1.7 m measured range and with whole-triple sampling, can an existing stop support an automatic rotation in a free interval next to the corner? User path, all original hard headings and all original spins are immutable. Extra pivot acceptance required; same feedback checks and deadline.",
        primary="30 unseen random drawings, 10 starts each, deliberately short unannotated lengths (0.08 to 0.28 m on each side of the corner), 90 to 165 deg change under nominal device yaw. No screening by speed, pivot activation, visibility or outcome. Include every feasible task. One known body interval, one common-sensor interval. Not representative of uniformly random routes.",
        contrast="X17P vs X17C. Paired over routes and starts. 10000 crossed resamples. Negative and positive mounting errors alternate, second batch reverses position-frame sign as well, with 5 independent prior records per fixture reused. Report calibration reuse separately.",
        regression="The 450 older starts are development/regression only. Six of these starts also ran in the pilot. Reuse a prior trace only for identical compiled plan and physical inputs. Otherwise run MuJoCo in both arms. No extra denominator for identical-plan references.",
        counts=dict(Counter(j["profile"] for j in jobs if j["method"] in VARIANTS and not j.get("identical"))),
        files={str(t.relative_to(SPEC)):sha(t) for t in SPEC.rglob("*") if t.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["identity"]==identity()
    for k,h in lock["files"].items():assert sha(SPEC/k)==h
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")
def path(j):return OUT/j["tag"]

def scene(j):
    a=reference(j) if j.get("identical") else j
    if a["profile"]==FRESH or a["method"] in VARIANTS:
        return load(SPEC/"scenes"/(a["tag"]+".json"))
    return p.scene(a)

def read(j,key,full=True):
    if j.get("identical"):
        a=reference(j)
        assert a["tag"]==j["identical"] and objhash(scene(j))==objhash(scene(a))
        if a["profile"]==FRESH:return read(a,key,full)
        return p.read(a,sha(p.SPEC/"lock.json"),full)
    with patch.object(store,"path",path):return store.read(j,key,full)

def worker(job):
    j,key,only=job
    if j.get("identical") or path(j).with_suffix(".json").is_file():
        m=read(j,key,only)[0]
    elif only:raise FileNotFoundError(j["tag"])
    else:
        with patch.object(store,"lookup",lambda name:scene(j)),patch.object(store,"simulate",lambda sc,x:p.integrate(sc,reference(x))):
            m=store.record(path(j),j,key)
    return j["profile"],j["method"],m["stats"]["failure"],m["stats"]["released"]

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    parser.add_argument("--spec",action="store_true")
    a=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if a.freeze:freeze()
        key=verify()
        jobs=registered()
        print(key,len(jobs),load(SPEC/"lock.json")["counts"])
        if a.spec:raise SystemExit
        counters=Counter()
        start=time.monotonic()
        with ProcessPoolExecutor(a.workers) as pool:
            for stage in ("reference","move","reuse"):
                def group(j):
                    if j.get("identical"):return "reuse"
                    return "move" if j["method"] in VARIANTS else "reference"
                order=[(j,key,a.verify) for j in jobs if group(j)==stage]
                for z in pool.map(worker,order):
                    counters[z]+=1
                    if not sum(counters.values())%30:print(sum(counters.values()),round(time.monotonic()-start,2))
        assert key==verify()
        print("Native verdicts before axis check",counters)
