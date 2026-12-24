"""Test command corrections only on the nine development drawings, with and without the planning candidate."""
from concurrent.futures import ProcessPoolExecutor
import argparse,fcntl
from statistics import mean
from collections import Counter
from common import sha,load,table,write,objhash
from motor_factors import BASE,DEV,case,s,checked,FIELDS,TIME
from station_check import write_branch,restore
from wheel_diagnosis import accounting
from study import array_sha,physical
import wheel_pivot as pivot
import innovation as adapter
import numpy as np

E=DEV/"corrections"
MODES=("base",*adapter.OPTIONS)

def keys():
    files=["innovation.py","correction_pilot.py","wheel_pivot.py","wheel_pilot.py","wheel_diagnosis.py"]
    return dict(files={n:sha(s.W/n) for n in files},prior=sha(BASE/"design.json"),reference="base",
        variants=list(MODES),inputs=list(range(9)),plans=["entry","wheels"],
        definition="Comparison with unchanged execution, same ordered path, public pose, sensor seeds, and initial state in each pair. Reobserve axis intervals using device calibration. Filter can only affect the command, not pose validity, estimated geometry, progress or braking. Corpus = development only. Save failed trajectories, hashes of other traces and public-only replay check.")

def execute(item):
    i,mode,kind,lock=item
    raw,route,j=case(i)
    seed=j["seed"]
    n=raw["id"]
    original=s.plan(raw,j)[1]
    scene=original if kind=="entry" else pivot.prepare(original)[0]
    prefix=f"{n}__scan__{seed}__"
    orig=load(BASE/"trials"/(prefix+"base.json"))
    if kind=="wheels":
        # The development pilot deliberately shares one run across identical plans.
        files=(DEV/"points/trials").glob(prefix+"*.json")
        matches=[h for h in [orig,*map(load,files)] if h["key"]["plan"]==objhash(scene)]
        orig,=matches
    assert orig["key"]["plan"]==objhash(scene)
    name=prefix+kind+"_"+mode
    meta=dict(study=lock,tag=name,scene=n,seed=seed,kind=kind,route=route,profile=mode,plan=objhash(scene),prior=orig["physical"])
    dest=E/"trials"/(name+".json")
    if mode=="base":data=orig
    elif dest.is_file():
        data=load(dest)
        assert data["key"]==meta
        if not data["stats"]["ok"]:
            h,u=restore(E/"failures"/name,{})
            assert h["state_sha"]==data["physical"] and h["expect"]==meta
            assert adapter.check(u,mode)==data["check"]
    else:
        with adapter.apply(mode) as unit:
            row,z,t=checked(scene,j,"scan",seed)
        t["adjust_clock"]=np.asarray(unit.timeline)
        verified=adapter.check(t,mode)
        assert array_sha(t["initial"])==orig["initial"]
        summary,episodes=accounting(scene,t,z,name)
        data=dict(key=meta,initial=orig["initial"],physical=physical(t),stats=z,stops=summary,check=verified,pauses=episodes)
        if not z["ok"]:write_branch(E/"failures"/name,{},meta,row,z,t)
        write(dest,data)
    assert data["initial"]==orig["initial"]
    return dict(data["stops"],**meta,initial=data["initial"],physical=data["physical"],**data.get("check",{}),
                **{k:data["stats"][k] for k in FIELDS})

def summarize(rows):
    by={(r["scene"],r["profile"],r["kind"]):r for r in rows}
    assert len(by)==len(rows)==72
    out=[]
    for a in ("entry","wheels"):
        for mode in MODES:
            batch=[r for r in rows if r["kind"]==a and r["profile"]==mode]
            for source in sorted({"entry",a}):
                pairs=[(by[r["scene"],"base",source],r) for r in batch]
                assert len(pairs)==9 and all(x["initial"]==y["initial"] for x,y in pairs)
                if a==source:assert all(x["plan"]==y["plan"] for x,y in pairs)
                joint=[p for p in pairs if p[0]["ok"] and p[1]["ok"]]
                result=dict(source=source,plan=a,method=mode,n=len(pairs),passed=sum(v["ok"] for v in batch),
                    both=len(joint),lost=sum(x["ok"] and not y["ok"] for x,y in pairs),
                    gains=sum(y["ok"] and not x["ok"] for x,y in pairs),unsafe=sum(not v["safe"] for v in batch),
                    collisions=sum(v["collision"] for v in batch),unreleased=sum(not v["released"] for v in batch),
                    failures=" ".join(f"{k}={n}" for k,n in Counter(v["failure"] for v in batch if not v["ok"]).items()))
                for key in TIME:
                    if joint:result["delta_"+key]=mean(y[key]-x[key] for x,y in joint)
                out.append(result)
                print(source,a,mode,result["passed"],len(joint),result["lost"],*[round(result["delta_"+k],4) for k in TIME[:4]])
    for k,v in (("groups",out),("trials",rows),("failed",[v for v in rows if not v["ok"]])):
        table(E/(k+".csv"),v)
    write(E/"verification.json",dict(key=sha(E/"design.json"),n=len(rows),groups=out,
          files={f.name:sha(f) for f in E.glob("*.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",choices=range(1,9),default=3,type=int)
    p.add_argument("--smoke",action="store_true")
    a=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        dest=E/"design.json"
        design=keys()
        if not a.smoke:
            if not dest.exists():write(dest,design)
            assert load(dest)==design
        jobs=[(i,m,k,sha(dest) if dest.exists() else "smoke") for k in design["plans"] for m in MODES for i in range(9)
              if not a.smoke or m=="base"]
        with ProcessPoolExecutor(a.workers) as pool:
            rows=[]
            for i,x in enumerate(pool.map(execute,jobs),1):
                if i%9==0:print(i,x["kind"],x["profile"])
                rows.append(x)
        if not a.smoke:summarize(rows)
