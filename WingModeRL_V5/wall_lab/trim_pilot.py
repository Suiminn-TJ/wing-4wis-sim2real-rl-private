"""Paired development-only verification of low-speed control with the two frozen plans."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from statistics import mean
import argparse,fcntl
import numpy as np
from common import load,write,table,objhash,sha
from study import physical,array_sha
from motor_factors import DEV,BASE,case,checked,s,FIELDS,TIME
from wheel_pivot import prepare
from station_check import restore,write_branch
from wheel_diagnosis import accounting
from servo_audit import measure
from trim_control import MODES,apply,check

E=DEV/"trim"
PLANS=("entry","wheels")

def plans(i,variant):
    raw,route,j=case(i)
    scene=s.plan(raw,j)[1]
    if variant=="wheels":scene=prepare(scene)[0]
    prefix=f'{raw["id"]}__scan__{j["seed"]}__'
    options=[BASE/"trials"/(prefix+"base.json"),*(DEV/"points/trials").glob(prefix+"*.json")]
    old,=[h for h in map(load,options) if h["key"]["plan"]==objhash(scene)]
    return j,scene,prefix+variant,route,old

def trial(arg):
    i,variant,mode,key=arg
    j,sc,tag,kind,origin=plans(i,variant)
    name=tag+"_"+mode
    state=dict(key=key,scene=j["scene"],seed=j["seed"],kind=kind,tag=name,method=mode,plan=variant,
               reference=origin["physical"],plan_sha=objhash(sc))
    dest=E/"trials"/(name+".json")
    if mode=="base":h=origin
    elif dest.exists():
        h=load(dest)
        assert h["key"]==state
        if not h["stats"]["ok"]:
            meta,t=restore(E/"failures"/name,{})
            assert meta["state_sha"]==h["physical"] and meta["expect"]==state
            assert check(sc,t,mode)==h["audit"] and measure(name,t)==h["servo"]
    else:
        with apply(mode) as log:row,z,t=checked(sc,j,"scan",j["seed"])
        t["trim_commands"]=np.asarray(log)
        a=check(sc,t,mode)
        v=measure(name,t)
        assert v["bad"]==0
        q,episodes=accounting(sc,t,z,name)
        assert array_sha(t["initial"])==origin["initial"]
        h=dict(key=state,stats=z,stops=q,pauses=episodes,servo=v,audit=a,physical=physical(t),initial=origin["initial"])
        if not z["ok"]:write_branch(E/"failures"/name,{},state,row,z,t)
        write(dest,h)
    assert origin["initial"]==h["initial"]
    return dict(h["stops"],**state,initial=h["initial"],physical=h["physical"],**h.get("audit",{}),
        **{"servo_"+k:v for k,v in h.get("servo",{}).items() if k!="tag"},
        **{k:h["stats"][k] for k in FIELDS})

def evaluate(workers,smoke):
    spec=dict(code={p:sha(s.W/p) for p in ("trim_control.py","trim_pilot.py","servo_audit.py","wheel_pivot.py")},
          reference=sha(BASE/"design.json"),runs=9,plans=list(PLANS),changes=list(MODES),
          description="Development drawings only, same calibration, path, environment and initial state. Hold all arms fixed except upstream low-speed tracking gain in free changing-yaw intervals. Record failed tapes, individual command replay and physical hash.")
    key=objhash(spec)
    todo=[(i,p,v,key) for v in ("base",*MODES) for p in PLANS for i in range(1 if smoke else 9)]
    if not smoke:
        path=E/"design.json"
        if not path.exists():write(path,spec)
        assert load(path)==spec
    with ProcessPoolExecutor(workers) as pool:rows=list(pool.map(trial,todo))
    assert len(rows)==len(todo)
    index={(r["plan"],r["scene"],r["method"]):r for r in rows}
    result=[]
    for p in PLANS:
        for v in ("base",*MODES):
            selected=[r for r in rows if r["plan"]==p and r["method"]==v]
            pairs=[(index[p,y["scene"],"base"],y) for y in selected]
            assert all(x["initial"]==y["initial"] and x["plan_sha"]==y["plan_sha"] for x,y in pairs)
            both=[(x,y) for x,y in pairs if x["ok"] and y["ok"]]
            g=dict(plan=p,method=v,n=len(pairs),passed=sum(r["ok"] for r in selected),both=len(both),
                 gained=sum(not x["ok"] and y["ok"] for x,y in pairs),lost=sum(x["ok"] and not y["ok"] for x,y in pairs),
                 unsafe=sum(not r["safe"] or not r["released"] or r["collision"] for r in selected),
                 failures=str(dict(Counter(r["failure"] for r in selected if not r["ok"]))))
            if both:
                for k in TIME:
                    g[k]=mean(y[k] for x,y in both)
                    g["delta_"+k]=mean(y[k]-x[k] for x,y in both)
            result.append(g)
            print(p,v,g["passed"],g["both"],g["unsafe"],*[round(g.get("delta_"+k,0.),5) for k in TIME[:3]+TIME[-4:]])
    if smoke:return
    for k,data in (("groups",result),("trials",rows),("failures",[r for r in rows if not r["ok"]])):table(E/(k+".csv"),data)
    write(E/"summary.json",dict(key=key,files={p.name:sha(p) for p in E.glob("*.csv")},groups=result))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=3,choices=range(1,9))
    parser.add_argument("--smoke",action="store_true")
    a=parser.parse_args()
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        evaluate(a.workers,a.smoke)
