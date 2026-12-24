"""Post-hoc rescue experiments on all 15 X17A losses, no generalization claim. Only simulated return range changes."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,fcntl
import numpy as np
from common import load,write,table,sha,objhash
from compare import read
from phase_review import evaluate
from study import array_sha,physical
from arrival_study import W,jn,store,q,mp
from station_guard import protection
import phase_study as p
import arrival_study as a
from loss_audit import E as SOURCE

BASE=W/"support_range"
SPEC=BASE/"spec"
OUT=BASE/"runs"
E=BASE/"evidence"
RADII=(17,20,24,34)

def identity():
    info=load(SOURCE/"verification.json")
    assert info["lock"]==a.verify()
    assert info["files"]["alerts.csv"]==sha(SOURCE/"alerts.csv")
    assert info["source"]==sha(a.E/"trials.csv")
    return dict(earlier=info["lock"],selection=sha(SOURCE/"alerts.csv"),code=sha(W/"support_range.py"))

def jobs():
    pool={r["tag"]:r for r in a.registered()}
    data=[]
    for x in read(SOURCE/"alerts.csv"):
        if not x["lost"]:continue
        assert x["failure"]=="wall_lost" and x["tag"].endswith("__X17A")
        ref=pool[x["tag"]]
        group=[]
        for limit in RADII:
            tag=ref["tag"][:-3]+str(limit)+"A"
            if tag in pool:
                item=pool[tag]
                assert objhash(a.scene(ref))==objhash(a.scene(item))
                group.append(dict(key=limit,saved=True,job=item))
            else:
                j={k:v for k,v in ref.items() if k!="identical"}
                item=dict(j,method=f"X{limit}A",tag=tag,sensor=dict(ref["sensor"],range_m=limit/10))
                group.append(dict(key=limit,saved=False,job=item))
        data.append(group)
    assert len(data)==15 and sum(not x["saved"] for group in data for x in group)==35
    return data

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    code=identity()
    data=jobs()
    write(SPEC/"jobs.json",data)
    write(SPEC/"lock.json",dict(code=code,n=15,new=35,radii_dm=RADII,archive=sha(SPEC/"jobs.json"),
      scope="All X17A trials which lost observation in fresh_join or fresh_entry. Test only these affected routes. Identical sensor origin, timing, motion, hardware errors, plan, calibration, safety and scoring. Simulated radius replaces 1.7 m for the entire closed loop. One extra physical endpoint parity run per original profile, with no duplicate trajectory saved. Other profiles excluded. These four grid values are not guarantees, and episodes sharing a route are correlated."))

def verify():
    info=load(SPEC/"lock.json")
    assert info["code"]==identity() and info["archive"]==sha(SPEC/"jobs.json")
    assert jobs()==load(SPEC/"jobs.json")
    return sha(SPEC/"lock.json")

def simulate(sc,j):
    record=mp.fit_for(j["cal_session"])
    assert record["seed"]!=j["seed"] and record["calibrated_mount_deg"]==j["extrinsic"]["yaw"]==sc["input"]["device_yaw_deg"]
    assert j["sensor"].get("range_m",1.7) in [k/10 for k in RADII]
    # Identical public wrapper as joined_study.run_plan; use the underlying rolling sensor
    # with the stated radius even when no preset is exposed in the user interface.
    with protection() as markers,p.receiver() as units:
        row,z,t=q.guard.monitored(sc,j,q.a.r.longer)
    unit,=units
    t["phase_checks"]=p.ph.tape(unit)
    row["station_alert"]=markers[0] if markers else None
    if markers:assert len(markers)==1 and not z["ok"] and z["abort_reason"]=="station_stall"
    return row,z,t

def trial(data):
    group,key,parent,only,parity=data
    anchor=group[0]["job"]
    sc=a.scene(anchor)
    out=[]
    for definition in group:
        j=definition["job"]
        radius=definition["key"]/10
        assert j["sensor"].get("range_m",1.7)==radius
        assert all(j[k]==anchor[k] for k in ("seed","scene","profile","cal_session","extrinsic","config","direction","stim"))
        if definition["saved"]:
            m,t=a.read(j,parent)
            if parity and not only and radius==1.7:
                r,z,other=simulate(sc,j)
                assert physical(other)==m["state_sha"]
                for name in ("initial","wall_log","phase_checks","ray_units","exam_delta_1e7"):
                    np.testing.assert_array_equal(other[name],t[name])
        else:
            f=OUT/j["tag"]
            if not f.with_suffix(".json").exists():
                if only:raise FileNotFoundError(f)
                with patch.object(store,"lookup",lambda _:sc),patch.object(store,"simulate",simulate):
                    store.record(f,j,key)
            with patch.object(store,"path",lambda _:f):m,t=store.read(j,key)
        v,axes,_=evaluate(sc,dict(j,method="X17P"),m,t)
        assert not v["ok"] or (v["released"] and all(y["axis_ok"] for y in axes) and v["safe"] and not v["collision"])
        if radius==1.7:
            assert v["failure"]=="wall_lost"
            pose=t["wall_log"][:6,:9].copy()
            initial=m["initial_sha"]
            echo=t["ray_units"][0].copy()
        else:
            assert initial==m["initial_sha"]
            np.testing.assert_array_equal(t["wall_log"][:6,:9],pose)
            np.testing.assert_array_equal(t["ray_units"][0][echo>0],echo[echo>0])
        v.update(range_m=radius,method=j["method"],registered_ref=definition["saved"],
                 anchor=anchor["tag"],plan_sha=objhash(sc),first_scan_sha=array_sha(t["ray_units"][0]))
        out.append(v)
    return out

def summarize(rows,key):
    assert len(rows)==60 and len({v["tag"] for v in rows})==60
    stats=[]
    for name in sorted({v["scene"] for v in rows}):
        for limit in RADII:
            group=[v for v in rows if v["scene"]==name and v["range_m"]==limit/10]
            stats.append(dict(scene=name,range_m=limit/10,n=len(group),passed=sum(r["ok"] for r in group),
                 lost=sum(r["failure"]=="wall_lost" for r in group),released=sum(r["released"] for r in group),
                 incidents=sum(bool(not r["safe"] or r["collision"] or r["stale_nonzero"]) for r in group),
                 outcomes=" ".join(k+"="+str(n) for k,n in sorted(Counter(r["failure"] for r in group).items()))))
    for row in stats:print(row)
    table(E/"trials.csv",rows)
    table(E/"groups.csv",stats)
    write(E/"verification.json",dict(lock=key,n=len(rows),physical=sum(not r["registered_ref"] for r in rows),
       files={x.name:sha(x) for x in E.glob("*.csv")}))

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers",type=int,choices=range(1,7),default=3)
    for flag in ("freeze","spec","smoke","verify"):cli.add_argument("--"+flag,action="store_true")
    opt=cli.parse_args()
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if opt.freeze:freeze()
        key=verify()
        print(key)
        if opt.spec:raise SystemExit
        work=[]
        seen=set()
        for group in load(SPEC/"jobs.json"):
            name=group[0]["job"]["scene"]
            first=name not in seen
            seen.add(name)
            if first or not opt.smoke:work.append((group,key,sha(a.SPEC/"lock.json"),opt.verify,first))
        with ProcessPoolExecutor(opt.workers) as pool:
            rows=[v for group in pool.map(trial,work) for v in group]
        if opt.smoke:print([(r["scene"],r["range_m"],r["failure"]) for r in rows])
        else:summarize(rows,key)
