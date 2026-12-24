"""Replay all changed branches. References are byte-checked against their physical parent."""
import argparse
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
from common import sha,load,write,table,objhash
from compare import read
from review import pairs,subgroup
from audit_wall import save
from study import array_sha
from phase_review import evaluate
from station_check import screen
from corner_plan import invariants
from arrival_plan import protect
import arrival_study as a
from arrival_study import E,jn,FRESH

@lru_cache(maxsize=1)
def earlier():
    r=load(jn.E/"verification.json")
    assert r["lock"]==sha(jn.SPEC/"lock.json") and r["sha"]==sha(jn.E/"trials.csv")
    return {z["tag"]:z for z in read(jn.E/"trials.csv") if z["profile"]==jn.FRESH and z["method"] in a.VARIANTS.values()}

def before(j):
    parent=a.source(j)
    if j["profile"]==FRESH:
        raw=load(a.SPEC/"tasks"/(j["scene"]+".json"))
        source,m,note=jn.program(raw,j)
        assert objhash(m)==objhash(a.scene(parent))
        for k,v in note.items():assert objhash(v)==objhash(a.plans()[parent["tag"]][k])
    else:
        raw=load(jn.SPEC/"tasks"/(j["scene"]+".json"))
        m=jn.scene(parent)
        source=jn.scene(dict(tag=parent["tag"][:-4]+"X17P"))
    assert a.plans()[j["tag"]]["parent"]==objhash(m)
    return source,m

def entry_events(j,m,sc):
    travel={e["leg"]:e for e in m["stats"]["segments"] if e["rotation"]}
    return [dict(tag=j["tag"],leg=i,planned_deg=d,observed_deg=travel.get(i,{}).get("start_error_deg"),
            t_s=travel.get(i,{}).get("start_s"),pass_turn=travel.get(i,{}).get("satisfies_turn"))
        for i,d in a.entry_errors(sc)]

def physical(j,key):
    m,t=a.read(j,key)
    sc=a.scene(j)
    audit=dict(j,method="X17P")
    x,axes,_=evaluate(sc,audit,m,t)
    cut,_=screen(sc,t)
    mark=m["row"]["station_alert"]
    if mark is not None:
        assert cut is not None and abs(mark["t"]-cut)<1.e-7 and not x["ok"] and x["abort_reason"]=="station_stall"
    elif cut is not None:assert x["abort_at_s"] is not None and x["abort_at_s"]<=cut+1.e-7
    x.update(method=j["method"],identical_to=None,plan_sha=objhash(sc),sensor_sha=objhash(j["sensor"]),
             first_scan_sha=array_sha(t["ray_units"][0]))
    if x["ok"]:
        assert x["released"] and not x["collision"] and not x["stale_nonzero"] and x["safe"]
        assert x["max_constraint_deg"]<=3.000001 and x["waypoint_max_m"]<=.05
        assert all(t["ok"] and max(t["radius_m"],t["drift_m"])<=.05 for t in m["stats"]["turns"])
        assert {t["leg"] for t in m["stats"]["turns"]}=={i for i,l in enumerate(sc["legs"]) if l["spin"]}
    return x,axes,entry_events(j,m,sc)

def pair(item):
    j,key=item
    src=a.source(j)
    old,base=before(j)
    sc,edits=protect(base)
    assert objhash(edits)==objhash(a.plans()[j["tag"]]["arrival"])
    assert objhash(sc)==objhash(a.scene(j)) and bool(edits)==("identical" not in j)
    invariants(old,sc)
    if j["profile"]==FRESH:
        x,axes,events=physical(src,key)
        x.update(changed=0)
        rows=[x]
    else:
        x=earlier()[src["tag"]]
        r,_=jn.read(src,sha(jn.SPEC/"lock.json"),False)
        assert x["raw_sha"]==r["evidence"] and x["state_sha"]==r["state_sha"]
        events=entry_events(src,r,base)
        axes=[]
        rows=[]
    if edits:
        y,g,e=physical(j,key)
        axes.extend(g)
        events.extend(e)
    else:
        assert objhash(base)==objhash(sc)
        y=dict(x,method=j["method"],tag=j["tag"],identical_to=src["tag"],source="same_plan")
        events.extend([dict(e,tag=j["tag"]) for e in events])
    for k in ("initial_sha","first_scan_sha","sensor_sha","signed_injection_deg","cal_session"):
        assert x[k]==y[k],k
    y.update(changed=int(bool(edits)))
    rows.append(y)
    effect=dict(group=j["profile"],scene=j["scene"],seed=j["seed"],source=x["tag"],variant=y["tag"],
       changed=y["changed"],before=x["failure"],after=y["failure"],delta=int(y["ok"])-int(x["ok"]),
       released_before=x["released"],released_after=y["released"],elapsed_before=x["elapsed_s"],elapsed_after=y["elapsed_s"])
    return rows,axes,events,effect

def summarize(data,key):
    rows=[z for item in data for z in item[0]]
    assert len(rows)==len({x["tag"] for x in rows})==900
    assert set(r["tag"] for r in rows)=={j["tag"] for j in a.registered()}
    assert sum(bool(x["identical_to"]) for x in rows)==load(a.SPEC/"lock.json")["refs"]
    allrows=rows+list(earlier().values())
    effects=[x[3] for x in data]
    evidence=[e for r in data for e in r[2]]
    groups=[]
    contrasts=[]
    routes=[]
    for group,n in ((FRESH,150),(jn.FRESH,300)):
        arms={}
        for m in (["X17M","X17A"] if group==FRESH else ["X17M","X17A","X34M","X34A"]):
            arm=arms[m]=[x for x in allrows if (x["profile"],x["method"])==(group,m)]
            assert len(arm)==n
            g=subgroup(group,m,arm)
            g.update(edited=sum(x.get("changed",0) for x in arm),referenced=sum(bool(x["identical_to"]) for x in arm))
            groups.append(g)
            print(group,m,n,g["passed"],g["failures"],g["edited"],g["released"])
            for name in sorted({x["scene"] for x in arm}):
                v=[x for x in arm if x["scene"]==name]
                assert len(v)==n//30
                routes.append(dict(subgroup(group,m,v),scene=name))
        for left,right in [("X17M","X17A"),("X34M","X34A"),("X17A","X34A")]:
            if right not in arms:continue
            if left.endswith("A"):
                lookup={(v["scene"],v["seed"]):v for v in arms[left]}
                assert all(lookup[v["scene"],v["seed"]]["plan_sha"]==v["plan_sha"] for v in arms[right])
            contrasts.extend(pairs(group,arms[left],arms[right],left,right))
    save(rows,key,E)
    for name,arr in (("entries",evidence),("effects",effects),("groups",groups),("paired",contrasts),("by_route",routes),
                     ("angles",[e for r in data for e in r[1]])):
        table(E/(name+".csv"),arr)
    proof=dict(lock=key,primary=FRESH,registered=len(rows),new=sum(not x["identical_to"] for x in rows),groups=groups,
        contrasts=[v for v in contrasts if v["metric"]=="success_pp"],files={p.name:sha(p) for p in E.glob("*.csv")})
    write(E/"summary.json",proof)
    print(proof["new"],proof["contrasts"][0])

if __name__=="__main__":
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--workers",type=int,choices=range(1,9),default=5)
    arg.add_argument("--smoke",action="store_true")
    opts=arg.parse_args()
    key=a.verify()
    todo=[j for j in a.registered() if j["method"] in a.VARIANTS]
    if opts.smoke:
        todo=[j for j in todo if (j["profile"]==FRESH and j["scene"]==load(a.SPEC/"lock.json")["scenes"][0] and j["seed"]==a.SEEDS[0])
               or (j["method"]=="X17A" and j["scene"] in ("P10_1148300","P10_1148304","P10_1148306") and j["seed"]==jn.SEEDS[0])]
    data=[]
    with ProcessPoolExecutor(opts.workers) as pool:
        for z in pool.map(pair,[(j,key) for j in todo]):
            data.append(z)
            if opts.smoke:print(z[3])
            if len(data)%100==0:print(len(data),len(todo))
    if not opts.smoke:summarize(data,key)
