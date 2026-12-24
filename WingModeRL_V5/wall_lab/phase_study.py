"""An unchanged 1.7 m sensor. Test whole-triple resampling under the same validity gates."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from unittest.mock import patch
import argparse,fcntl,time
import numpy as np
from common import sha,load,write,objhash,table
from study import physical,array_sha
from field_study import W,store,mp,q
import distance_trial as d
from distance_trial import co,f
import phase_scan as ph
import surface

BASE=W/"phase_check"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
FRESH="fresh_phase"
SEEDS=tuple(range(1116101,1116106))
FIRST=1114200
VARIANTS={"X17P":"X17","Z17P":"Z17"}
GROUPS={**d.PROFILES,FRESH:"X17"}

def identity():
    return dict(parent=d.verify(),files={k:sha(W/k) for k in ("phase_study.py","phase_scan.py")})

def extend(j):
    assert GROUPS[j["profile"]]==j["method"] and j["sensor"].get("range_m",1.7)==1.7
    return dict(j,tag=j["tag"]+"P",method=j["method"]+"P")

def source(j):
    if j["method"] not in VARIANTS:return j
    return dict(j,tag=j["tag"][:-1],method=VARIANTS[j["method"]])

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    # Reuse the independent task generator before any trial on this seed stream.
    with patch.object(co,"FIRST",FIRST):routes,draws=co.bank()
    routes.pop("DeviceRight")
    past={objhash(load(p)["path"]) for p in (co.SPEC/"tasks").glob("*.json")}
    assert len(routes)==30 and not any(objhash(x["path"]) in past for x in routes.values())
    assert not (set(SEEDS)&set(mp.CAL_SEEDS+co.SEEDS+f.SEEDS))
    jobs=[extend(a) for a in d.registry()]
    assert len(jobs)==300
    plans={}
    for k,(name,raw) in enumerate(routes.items()):
        write(SPEC/"tasks"/(name+".json"),raw)
        for i,sd in enumerate(SEEDS):
            base=co.make(name,sd,co.FRESH,i,3. if (i+k)%2 else -3.)[2]
            a=dict(base,profile=FRESH,tag=f"{name}__{FRESH}__{sd}__X17")
            _,sc,changes=co.prepare(raw,"X17",a["extrinsic"]["yaw"])
            key=co.key_for(a)
            plans[key]=dict(changes=changes,digest=objhash(sc))
            write(SPEC/"scenes"/(key+".json"),sc)
            jobs.extend([a,extend(a)])
    assert len(jobs)==len({j["tag"] for j in jobs})==600
    write(SPEC/"plans.json",plans)
    write(SPEC/"draws.json",draws)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[dict(tag=j["tag"],paired_base=source(j)["tag"],scene=j["scene"],seed=j["seed"],
       profile=j["profile"],method=j["method"],calibration=j["cal_session"],offset=j["sensor"]["drift_deg"]) for j in jobs])
    write(SPEC/"lock.json",dict(identity=code,total=len(jobs),new_routes=list(routes),seeds=SEEDS,first=FIRST,
       primary="X17P vs X17 on 30 new routes x 5 paired starts. Same scanner for pose and heading. Count the physical axes independently. Joint disturbances and shared calibration records as in fresh_common. 10000 crossed route/start bootstrap. Zero new safety events required; no use of an old cohort to prove generalization.",
       diagnostic="Re-run Z17P and X17P on all 300 earlier cases at 1.7 m. Four earlier losses were used for development and one additional success for storage checks. Report both regressions separately. Offline negative controls on the 75 earlier range blackouts; do not count them again as runs.",
       intervention="Only scarce evidence. Fixed priority 0, +1, -1 beam. Replace a missing triple as a whole within its original centre sector. One per slot. No synthetic range, no new span or duplicate vote. All original gates, acceptance, 200 ms time stamp, timing and control unchanged. Require direct surveyed-wall match on replacement.",
       storage="Each registered job runs in MuJoCo. Where the simulated trace is identical, arrays matching the paired source byte for byte are referenced. Differing arrays, including host timing, are kept. The full original records remain immutable.",
       entries={str(p.relative_to(SPEC)):sha(p) for p in SPEC.rglob("*") if p.is_file()}))

def verify():
    lock=load(SPEC/"lock.json")
    assert lock["identity"]==identity()
    for name,h in lock["entries"].items():assert sha(SPEC/name)==h
    return sha(SPEC/"lock.json")

def registered():return load(SPEC/"jobs.json")
def path(j):return OUT/j["tag"]

def scene(j):
    a=source(j)
    if j["profile"]==FRESH:return load(SPEC/"scenes"/(co.key_for(a)+".json"))
    if j["profile"]==co.FRESH:return co.scene(a)
    return f.scene(j["scene"])

@contextmanager
def receiver():
    # Same process isolation as SurfaceFusion. No shared service worker may run two simulations at once.
    units=[]
    def create(grid):
        units.append(ph.PhaseMap(grid))
        return units[-1]
    with patch.object(surface,"SurfaceMap",create):
        yield units

def integrate(sc,j):
    a=source(j)
    if j["method"] not in VARIANTS:return co.simulate(sc,a)
    with receiver() as units:
        row,z,t=co.simulate(sc,a) if a["method"]=="X17" else mp.run(sc,a)
    grid,=units
    t["phase_checks"]=ph.tape(grid)
    return row,z,t

def previous(j,key,full=True):
    a=source(j)
    if a["profile"]==FRESH:return read(a,key,full)
    root=co if a["profile"]==co.FRESH else f
    return root.read(a,sha(root.SPEC/"lock.json"),full)

def read(j,key,full=True):
    dest=path(j)
    m=load(dest.with_suffix(".json"))
    assert m["job"]==j and m["registration"]==key
    assert sha(dest.with_suffix(".npz"))==m["evidence"]
    t={}
    if m.get("shared"):
        prior,original=previous(j,key,full)
        assert prior["evidence"]==m["paired_sha"] and prior["state_sha"]==m["state_sha"]
        if full:t={name:original[name] for name in m["shared"]}
    if full:
        with np.load(dest.with_suffix(".npz"),allow_pickle=False) as packed:
            assert not (set(packed.files)&t.keys())
            t.update(packed)
        assert array_sha(t["initial"])==m["initial_sha"] and physical(t)==m["state_sha"]
        assert m["arrays"]=={k:array_sha(t[k]) for k in t}
    return m,t

def record(j,key):
    row,z,t=integrate(scene(j),j)
    dest=path(j)
    dest.parent.mkdir(exist_ok=True,parents=True)
    state=physical(t)
    use=[]
    paired_sha=None
    arrays={k:array_sha(np.asarray(v)) for k,v in t.items()}
    if j["method"] in VARIANTS:
        prior,old=previous(j,key)
        assert prior["initial_sha"]==array_sha(t["initial"])
        paired_sha=prior["evidence"]
        if prior["state_sha"]==state:
            use=[k for k,x in old.items() if k in t and x.dtype==np.asarray(t[k]).dtype and
                 x.shape==np.shape(t[k]) and x.tobytes()==np.asarray(t[k]).tobytes()]
    tmp=dest.with_suffix(".part")
    with tmp.open("wb") as fp:np.savez_compressed(fp,**{k:v for k,v in t.items() if k not in use})
    out=dest.with_suffix(".npz")
    tmp.replace(out)
    meta=dict(job=j,registration=key,row=row,stats=z,initial_sha=arrays["initial"],arrays=arrays,
              state_sha=state,shared=use,paired_sha=paired_sha,evidence=sha(out))
    write(dest.with_suffix(".json"),meta)
    return meta

def worker(work):
    j,key,check=work
    if path(j).with_suffix(".json").is_file():m=read(j,key,check)[0]
    elif check:raise FileNotFoundError(j["tag"])
    else:m=record(j,key)
    return j["profile"],j["method"],m["stats"]["failure"],m["stats"]["released"],bool(m["shared"])

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze",action="store_true")
    parser.add_argument("--verify",action="store_true")
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    args=parser.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.freeze:freeze()
        lock=verify()
        jobs=registered()
        print(lock,len(jobs))
        started=time.monotonic()
        results=Counter()
        # Fresh reference arm first, so new differential records never depend on an unfinished file.
        with ProcessPoolExecutor(args.workers) as pool:
            for alt in (False,True):
                batch=[(j,lock,args.verify) for j in jobs if (j["method"] in VARIANTS)==alt]
                for info in pool.map(worker,batch):
                    results[info]+=1
                    if not sum(results.values())%30:print(sum(results.values()),round(time.monotonic()-started,2))
        print("Native verdict before additional device-axis check",results)
        assert lock==verify()
