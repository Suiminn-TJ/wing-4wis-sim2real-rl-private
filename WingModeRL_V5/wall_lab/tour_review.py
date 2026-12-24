"""Independent raw-sensor, 1 ms body/device and matched trial review for the compound inspections."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
import pandas as pd
from common import sha,load,write,table,objhash
from review import pairs,subgroup
from unittest.mock import patch
import review,zlib
from audit_wall import save
from study import array_sha
from phase_review import evaluate
from station_check import screen
from drawing_review import by_group
from v5_stats import paired
import tour_study as s
from tour_study import E,DE,FRESH,WALL,DIRECT,KINDS,SEEDS

def audit(item):
    jobs,ctrl,key=item
    anchor,selected,broad=jobs
    name,seed=ctrl["scene"],ctrl["seed"]
    assert all(x["scene"]==name and x["seed"]==seed for x in jobs)
    assert [x["method"] for x in jobs]==list(WALL)
    assert all(x["profile"]==FRESH for x in jobs)
    assert all(all(x[f]==anchor[f] for f in ("config","extrinsic","direction","cal_session","stim")) for x in jobs)
    assert anchor["sensor"]==selected["sensor"] and dict(anchor["sensor"],range_m=3.4)==broad["sensor"]
    raw=s.raw(name)
    src,final,note=s.plan(raw,anchor)
    out=[]
    angles=[]
    events=[]
    for j in jobs:
        sc=s.scene(j)
        assert objhash(sc)==objhash(src if j is anchor else final)
        assert objhash(s.plans()[j["tag"]])==objhash(dict(note,digest=objhash(sc),kind=ctrl["kind"]))
        m,t=s.read(j,key)
        x,zones,_=evaluate(sc,dict(j,method="X17P"),m,t)
        cut,_=screen(sc,t)
        mark=m["row"].get("station_alert")
        if j is not anchor:
            if mark:
                assert cut is not None and abs(mark["t"]-cut)<1.e-7 and x["abort_reason"]=="station_stall"
            elif cut is not None:assert x["abort_at_s"] is not None and x["abort_at_s"]<=cut+1.e-7
        if j is anchor:
            first=t["ray_units"][0].copy()
            pose=t["wall_log"][:6,:9].copy()
        else:
            now=t["ray_units"][0]
            keep=(first>0) if j is broad else slice(None)
            np.testing.assert_array_equal(now[keep],first[keep])
            np.testing.assert_array_equal(t["wall_log"][:6,:9],pose)
        if x["ok"]:
            assert x["released"] and not x["stale_nonzero"] and not x["collision"] and x["safe"]
            assert x["max_constraint_deg"]<=3.000001 and x["waypoint_max_m"]<=.05
            assert m["stats"]["min_clearance_m"]>=.05
            assert all(v["axis_ok"] for v in zones)
            assert all(v["ok"] and max(v["drift_m"],v["radius_m"])<=.05 for v in m["stats"]["turns"])
            assert {v["leg"] for v in m["stats"]["turns"]}=={i for i,l in enumerate(sc["legs"]) if l["spin"]}
        assert sc["raw_xy"]==raw["path"] and sc["input"]["spins"]==raw["spins"]
        x.update(method=j["method"],kind=ctrl["kind"],station_trigger=int(bool(mark)),plan_sha=objhash(sc),
           sensor_sha=objhash(j["sensor"]),first_scan_sha=array_sha(t["ray_units"][0]),planned_change=int(objhash(src)!=objhash(sc)),
           vertices=len(raw["path"]),zones=len(raw["heading_constraints"]),directed_turns=len(raw["spins"]),
           ordered=int(m["stats"]["gates_verified"]))
        assert x["scene"]==name and x["tag"]==j["tag"]
        out.append(x)
        angles.extend(zones)
        events.extend(dict(tag=j["tag"],kind=ctrl["kind"],directed=sc["legs"][seg["leg"]]["directed"],**seg)
            for seg in m["stats"]["segments"] if seg["rotation"])
    assert len({r["initial_sha"] for r in out})==1
    assert out[1]["plan_sha"]==out[2]["plan_sha"]
    assert objhash(s.originals()[name])==objhash(s.direct(raw)[2])
    d=s.direct_pair(ctrl,key,True)
    return out,d,angles,events

def by_kind_weights(name,rows,n=10000):
    """Ten-route diagnostic subsets share five starts. Keep both factors crossed."""
    scenes=sorted({r["scene"] for r in rows})
    seeds=sorted({r["seed"] for r in rows})
    assert len(scenes)==10 and seeds==sorted(SEEDS)
    assert len(rows)==len({(r["scene"],r["seed"]) for r in rows})==len(scenes)*len(seeds)
    rng=np.random.default_rng([review.base.SEED,zlib.crc32(name.encode())])
    w=np.ones((n,len(rows)))
    for ids,key in ((seeds,"seed"),(scenes,"scene")):
        draws=rng.multinomial(len(ids),np.ones(len(ids))/len(ids),size=n)
        w*=draws[:,[ids.index(r[key]) for r in rows]]
    assert np.all(w.sum(axis=1)==len(rows))
    return w

def results(out,key):
    rows=[x for group in out for x in group[0]]
    direct=[x for group in out for x in group[1]]
    assert len(rows)==len({x["tag"] for x in rows})==450
    assert len(direct)==len({x["tag"] for x in direct})==300
    assert {v["tag"] for v in rows}=={x["tag"] for x in s.registered()}
    save(rows,key,E)
    stats=[]
    contrasts=[]
    grouped=[]
    for kind in ("all",*KINDS):
        arms={}
        label=FRESH if kind=="all" else FRESH+"_"+kind
        for m in WALL:
            block=arms[m]=[v for v in rows if v["method"]==m and (kind=="all" or v["kind"]==kind)]
            assert len(block)==(150 if kind=="all" else 50)
            g=subgroup(label,m,block)
            g.update(changed=sum(x["planned_change"] for x in block),
                     stalls=sum(x["station_trigger"] for x in block),
                     directed_runs=sum(bool(x["directed_turns"]) for x in block))
            stats.append(g)
            print(label,m,g["passed"],g["n"],g["failures"],g["released"],g["changed"])
            if kind=="all":
                for name in sorted({x["scene"] for x in block}):
                    subset=[r for r in block if r["scene"]==name]
                    assert {r["seed"] for r in subset}==set(SEEDS)
                    grouped.append(dict(subgroup(label,m,subset),scene=name,kind=subset[0]["kind"]))
        with patch.object(review,"weights",review.weights if kind=="all" else by_kind_weights):
            for u,v in zip(WALL,WALL[1:]):contrasts.extend(pairs(label,arms[u],arms[v],u,v))
    effects=[]
    for block,_,_,_ in out:
        for x,y in zip(block,block[1:]):
            effects.append(dict(kind=x["kind"],scene=x["scene"],seed=x["seed"],source=x["tag"],variant=y["tag"],
                plan_changed=x["plan_sha"]!=y["plan_sha"],before=x["failure"],after=y["failure"],
                delta=y["ok"]-x["ok"],released_before=x["released"],released_after=y["released"]))
    for name,data in (("groups",stats),("by_route",grouped),("paired",contrasts),("effects",effects),
                      ("axes",[x for g in out for x in g[2]]),("turns",[x for g in out for x in g[3]])):
        table(E/(name+".csv"),data)
    write(E/"summary.json",dict(lock=key,primary=FRESH,registered=len(rows),groups=stats,
       contrasts=[x for x in contrasts if x["metric"]=="success_pp"],files={p.name:sha(p) for p in E.glob("*.csv")}))
    z=pd.DataFrame(direct)
    groups=[]
    for name,block in z.groupby("method"):
        g=by_group(block)
        groups.append(dict(stage=FRESH,method=name,**g))
        print("D2",name,g["passed"],g["n"],g["failures"],g["unreleased"])
    diff=paired(z[z.method==DIRECT[1]],z[z.method==DIRECT[0]],FRESH,DIRECT[1],DIRECT[0])
    table(DE/"trials.csv",direct)
    table(DE/"groups.csv",groups)
    table(DE/"by_kind.csv",[dict(kind=k,method=m,**by_group(b)) for (k,m),b in z.groupby(["kind","method"])])
    table(DE/"paired.csv",diff)
    table(DE/"failures.csv",[x for x in direct if not x["ok"]])
    write(DE/"summary.json",dict(lock=key,total=len(out),bootstrap=10000,groups=groups,
         success_pp=[r for r in diff if r["metric"]=="ok"],files={p.name:sha(p) for p in DE.glob("*.csv")}))
    print("scan",[(v["source"],v["variant"],v["delta"],v["low"],v["high"]) for v in contrasts if v["metric"]=="success_pp" and v["group"]==FRESH])
    print("D2",[r for r in diff if r["metric"]=="ok"])

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=5)
    parser.add_argument("--smoke",action="store_true")
    args=parser.parse_args()
    key=s.verify()
    alljobs=s.registered()
    data=[]
    for i,v in enumerate(s.tasks()):
        if not args.smoke or i%50==0:data.append((alljobs[3*i:3*i+3],v,key))
    with ProcessPoolExecutor(args.workers) as pool:
        out=[]
        for item in pool.map(audit,data):
            out.append(item)
            if args.smoke:print([(q["scene"],q["method"],q["failure"]) for q in item[0]+item[1]])
            if len(out)%15==0:print(len(out),len(data))
    if not args.smoke:results(out,key)
