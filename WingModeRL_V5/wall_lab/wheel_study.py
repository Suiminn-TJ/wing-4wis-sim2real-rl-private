"""Paired wheel-aware yaw study, using immutable source runs where the plan is unchanged."""
import argparse,fcntl,time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from common import sha,objhash,load
from study import physical,array_sha
from station_check import write_branch,restore,screen
from compare import read
from wheel_diagnosis import accounting
import wheel_spec as s
from wheel_spec import t,a,ad,d,BEFORE,AFTER,D2,SCAN,OUT,NEW

@lru_cache(maxsize=1)
def parents():
    expected={}
    for folder in (ad.E,t.DE,a.E,t.E):
        doc=load(folder/"summary.json")
        assert doc["files"]["trials.csv"]==sha(folder/"trials.csv")
        for row in read(folder/"trials.csv"):
            if row["method"] not in BEFORE.values():continue
            expected[row["tag"]]=(row.get("file_sha",row.get("raw_sha")),
                row.get("physical_sha",row.get("state_sha")),row["ok"],row["failure"],row["released"])
    assert len(expected)==1730
    return expected

def earlier(q,sc):
    """Read the original V5-ENTRY trajectory behind an arrival-direct row, including aliases."""
    j=q["job"]
    name,sd=q["scene"],q["seed"]
    before,_,doc=ad.prepare(name)
    assert objhash(doc)==objhash(ad.plans()[name]) and objhash(sc)==doc["after"]
    plus=f"{name}__D2__{sd}__{ad.PLUS}"
    tag=q["prior_tag"]
    base=ad.OUT/q["stage"]
    earlier_key=sha(d.SPEC/"lock.json")
    entry_key=sha(ad.SPEC/"lock.json")
    if q["stage"]==a.FRESH:
        pp=base/plus
        first={}
        want=dict(lock=entry_key,tag=plus,plan=doc["before"])
    else:
        _,first,ref=d.previous(j,d.prepared(name)[0],earlier_key,True)
        pp=d.OUT/q["stage"]/plus
        want=dict(lock=earlier_key,job=j,parent=ref,plan=doc["before"])
    h,u=restore(pp,first)
    assert h["expect"]==want
    if doc["edits"]:
        want=dict(lock=entry_key,tag=tag,plan=doc["after"],parent=h["evidence"])
        h,u=restore(base/tag,u)
        assert h["expect"]==want
    return h,u

def stored(q,sc):
    if q["profile"]==SCAN:
        module=t if q["stage"]==t.FRESH else a
        return module.read(q["job"],sha(module.SPEC/"lock.json"))
    if q["stage"]==t.FRESH:
        h,u,ref=t_original(q["scene"],q["seed"])
        assert objhash(ref)==objhash(sc)
        return h,u
    return earlier(q,sc)

def t_original(scene,seed):
    from mode_study import original
    return original(scene,seed)

def execute(q,sc):
    if q["profile"]==D2:
        row,u=d.simulate(sc,d.CONFIG,q["seed"])
    else:
        row,_,u=t.simulate(sc,q["job"])
    return row,u

def path(q,which):
    return OUT/q["stage"]/(q["prior_tag"] if which==0 else q["tag"])

def acquire(q,which,sc,lock,only,h=None,u=None):
    if not which and q["stage"]!=NEW:return stored(q,sc)
    tag=q["tag"] if which else q["prior_tag"]
    key=dict(tag=tag,lock=lock,plan=objhash(sc),reference=h["evidence"] if h else None)
    dest=path(q,which)
    if not dest.with_suffix(".json").is_file():
        if only:raise FileNotFoundError(dest)
        row,v=execute(q,sc)
        if h is not None:assert h["initial_sha"]==array_sha(v["initial"])
        z=d.verify_score(sc,row,v)
        write_branch(dest,u or {},key,row,z,v)
    meta,tape=restore(dest,u or {})
    assert meta["expect"]==key
    return meta,tape

def d2_screen(sc,t):
    """At tick i in D2 the observation is the preceding physics tick's precise pose."""
    from station_guard import StationWatch,fixture
    from metrics import fields
    watch=StationWatch(fixture(sc))
    f=fields(t)
    for k in range(len(t["trace"])-1):
        if f["exiting"][k]:break
        now=float(f["time"][k])
        if watch.observe(now,np.array([f["x"][k],f["y"][k],f["yaw"][k]])):return now,watch
    return None,watch

def measure(q,which,scene,h,u,*,audit=False):
    scan=q["profile"]==SCAN
    method=(AFTER if which else BEFORE)[q["profile"]]
    tag=q["tag"] if which else q["prior_tag"]
    z=d.verify_score(scene,h["row"],u)
    old=not which and q["stage"]!=NEW
    for k in ("ok","failure","elapsed_s","released","dense_rms_m","ordered","switches","no_motion_s","min_clearance_m"):
        assert z[k]==h["stats"][k],(tag,k,z[k],h["stats"][k])
    if not old:assert objhash(z)==objhash(h["stats"])
    assert array_sha(u["initial"])==h["initial_sha"] and physical(u)==h["state_sha"]
    if scan:
        j=q["job"]
        z,axes=t.co.score(scene,u,z,j["sensor"],tag)
        if audit and not old:
            from phase_review import evaluate
            replay,checked,_=evaluate(scene,dict(j,method="X17P",tag=tag),h,u)
            for k in ("ok","failure","released","max_constraint_deg"):
                assert z[k]==replay[k],(tag,k)
            assert all(v["axis_ok"] for v in checked) or not z["ok"]
        if z["ok"]:assert all(v["axis_ok"] for v in axes)
    if old:
        expected=parents()[tag]
        assert (h["evidence"],h["state_sha"],z["ok"],z["failure"],z["released"])==expected,(tag,expected,h["evidence"],h["state_sha"],z["ok"],z["failure"],z["released"])
    if audit:
        cut,_=(screen if scan else d2_screen)(scene,u)
        flag=h["row"].get("station_alert")
        if flag:assert cut is not None and abs(cut-flag["t"])<1e-7
        elif cut is not None:assert z["abort_at_s"] is not None and z["abort_at_s"]<=cut+1e-7
    item={k:v for k,v in z.items() if not isinstance(v,(dict,list,tuple))}
    summary,events=accounting(scene,u,z,tag)
    item.update(summary)
    item.update(profile=q["profile"],stage=q["stage"],seed=q["seed"],scene=q["scene"],kind=q["kind"],method=method,fit=0,
         tag=tag,initial_sha=h["initial_sha"],file_sha=h["evidence"],physical_sha=h["state_sha"],plan_sha=objhash(scene),
         planned=int(bool(which)),extra_turns=sum(e.get("wheel_pivot",False) for e in scene["legs"]),
         origin="input" if old else "run",match_tag=q["prior_tag"],first_scan=(
            array_sha(u["ray_units"][0]) if scan else None),device_axes=len(axes) if scan else None)
    return item,events

def plans(q,trial=False):
    base=s.source(q)
    alt,edits=s.pivot.prepare(base,s.POLICY)
    if not trial:
        spec=s.plans()[s.family(q)]
        assert spec["first"]==objhash(base) and spec["second"]==objhash(alt)
        assert objhash(spec["edits"])==objhash(edits)
    return base,alt,edits

def paired(q,lock,only=False,audit=False,trial=False):
    sc,new,edits=plans(q,trial)
    h,u=acquire(q,0,sc,lock,only)
    origin,ev=measure(q,0,sc,h,u,audit=audit)
    if edits:
        m,v=acquire(q,1,new,lock,only,h,u)
        proposed,ee=measure(q,1,new,m,v,audit=audit)
        assert proposed["initial_sha"]==origin["initial_sha"] and proposed["first_scan"]==origin["first_scan"]
        assert proposed["extra_turns"]==len(edits)
        if q["profile"]==SCAN:
            np.testing.assert_array_equal(u["wall_log"][:6,:9],v["wall_log"][:6,:9])
    else:
        assert sc==new
        proposed=dict(origin,tag=q["tag"],method=AFTER[q["profile"]],origin="identical")
        ee=[]
    return origin,proposed,ev+ee

def work(arg):
    q,lock,only=arg
    first,last,_=paired(q,lock,only)
    return q["profile"],q["stage"],first["failure"],last["failure"],last["planned"]

def run(opt):
    lock=s.verify()
    parents()
    jobs=s.jobs()
    if opt.smoke:
        keys=list(dict.fromkeys((r["stage"],r["profile"]) for r in jobs))
        jobs=[next(v for v in jobs if (v["stage"],v["profile"])==pair) for pair in keys]
    if opt.stage:jobs=[x for x in jobs if x["stage"] in opt.stage]
    if opt.scene:jobs=[x for x in jobs if x["scene"] in opt.scene]
    if opt.seed:jobs=[x for x in jobs if x["seed"] in opt.seed]
    if opt.changed:jobs=[x for x in jobs if s.plans()[s.family(x)]["edits"] or x["stage"]==NEW]
    assert jobs
    print(lock,len(jobs))
    count=Counter()
    start=time.monotonic()
    with ProcessPoolExecutor(opt.workers) as pool:
        for i,(profile,stage,before,after,changed) in enumerate(pool.map(work,[(q,lock,opt.verify) for q in jobs]),1):
            count[profile,stage,before,after]+=1
            if i%50==0 or i==len(jobs):print(i,len(jobs),round(time.monotonic()-start,2))
    assert s.verify()==lock
    print(count)

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    for k in ("verify","smoke","changed"):cli.add_argument("--"+k,action="store_true")
    cli.add_argument("--workers",type=int,choices=range(1,10),default=5)
    cli.add_argument("--stage",nargs="+")
    cli.add_argument("--scene",nargs="+")
    cli.add_argument("--seed",nargs="+",type=int)
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(cli.parse_args())
