"""Truth replay, actuator handover, and 10,000 paired route/start resamples for the integrated study."""
import argparse
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
from common import sha,objhash,load,write,table
from compare import read
from review import subgroup,pairs
from audit_wall import save
from phase_review import evaluate
from corner_review import tail
from station_check import screen
from corner_plan import invariants
from study import array_sha
import joined_study as jn
from joined_study import c,p,st

@lru_cache(maxsize=1)
def earlier():
    deck=load(c.E/"verification.json")
    assert deck["lock"]==sha(c.SPEC/"lock.json") and deck["sha"]==sha(c.E/"trials.csv")
    return {x["tag"]:x for x in read(c.E/"trials.csv") if x["method"] in c.VARIANTS}

@lru_cache(maxsize=1)
def screening():return jn.screens()

def confirm_plan(j):
    sc=jn.scene(j)
    plan=jn.plans()[j["tag"]]
    assert objhash(sc)==plan["digest"]
    if j["profile"] in jn.FAMILIES:
        raw=load(jn.SPEC/"tasks"/(j["scene"]+".json"))
        source,final,expected=jn.program(raw,j)
        assert all(objhash(plan[k])==objhash(v) for k,v in expected.items())
    else:
        parent=jn.ancestors()[jn.oldtag(j)]
        base=c.reference(parent)
        source=c.scene(base) if j["profile"]==c.FRESH else p.scene(base)
        previous=c.scene(parent)
        final,changes=jn.consolidate(source,previous)
        assert objhash(source)==plan["pre"] and objhash(previous)==plan["single"]
        assert objhash(changes)==objhash(plan["merged"])
        source_result=screening()[plan["screen_tag"]]
        assert plan["screen_tag"]==parent.get("identical",parent["tag"])
        assert bool(j.get("identical"))==(not changes and not source_result["branch"])
        if j.get("identical"):
            assert earlier()[j["identical"]]["raw_sha"]==source_result["source_sha"]
    assert objhash(source if j["method"]=="X17P" else final)==objhash(sc)
    invariants(source,sc)
    return sc,plan

def one(job):
    j,key=job
    sc,plan=confirm_plan(j)
    ref=j.get("identical")
    axes=[]
    events=[]
    turns=[]
    diag=None
    if ref:
        original=earlier()[ref]
        m,_=jn.read(j,key,False)
        assert original["raw_sha"]==m["evidence"] and original["state_sha"]==m["state_sha"]
        assert original["plan"]==objhash(sc)
        x=dict(original,tag=j["tag"],method=j["method"],identical_to=ref,source="same_plan")
        turns=[dict(tag=j["tag"],**z) for z in m["stats"]["turns"]]
    else:
        m,t=jn.read(j,key)
        # Reuse the receiver verifier. X means physical shared sensor. Z uses a separate device.
        audit=dict(j,method=j["method"][0]+"17P",profile=p.f.GROUP if j["method"][0]=="Z" else j["profile"])
        x,axes,events=evaluate(sc,audit,m,t)
        x.update(method=j["method"],profile=j["profile"],identical_to=None)
        turns=[dict(tag=j["tag"],**z) for z in m["stats"]["turns"]]
        if x["failure"] in ("no_progress","station_stall","time_reserve","timeout") or not x["released"]:
            diag=tail(j,t,m)
        if j["method"] in jn.VARIANTS:
            cut,w=screen(sc,t)
            marker=m["row"]["station_alert"]
            if marker is not None:
                assert cut is not None and abs(marker["t"]-cut)<1.e-7 and not x["ok"] and x["abort_reason"]=="station_stall"
            elif cut is not None:assert x["abort_at_s"] is not None and x["abort_at_s"]<=cut+1.e-7
        x.update(first_scan_sha=array_sha(t["ray_units"][0]))
    extra={i for i,e in enumerate(sc["legs"]) if e.get("corner_pivot")}
    required={i for i,e in enumerate(sc["legs"]) if e.get("spin")}
    if x["ok"]:
        assert {t["leg"] for t in turns}==required
        assert all(t["ok"] and max(t["drift_m"],t["radius_m"])<=.05 for t in turns)
        assert x["released"] and x["safe"] and not x["collision"] and not x["stale_nonzero"]
        assert x["waypoint_max_m"] is None or x["waypoint_max_m"]<=.05
        assert x["max_constraint_deg"] is None or x["max_constraint_deg"]<=3.000001
    x.update(extra_pivots=len(extra),pivot_done=sum(z["ok"] for z in turns if z["leg"] in extra),
       merged=len(plan["merged"]) if j["method"] in jn.VARIANTS else 0,
       arm_kind="named" if j["profile"] in (jn.WALL,jn.SAME) else "prospective" if j["profile"]==jn.FRESH else "regression",
       plan_sha=objhash(sc),prior_plan=plan["pre"],sensor_sha=objhash(j["sensor"]))
    for t in turns:t["automatic"]=int(t["leg"] in extra)
    return x,axes,turns,diag

def summarize(results,key):
    rows=[s[0] for s in results]
    assert len(rows)==len({z["tag"] for z in rows})==1870
    assert set(r["tag"] for r in rows)=={x["tag"] for x in jn.registered()}
    assert sum(bool(x["identical_to"]) for x in rows)==load(jn.SPEC/"lock.json")["references"]
    groups=[]
    contrasts=[]
    matched=[]
    for g in (*jn.GROUPS,*jn.FAMILIES):
        control=({"fresh_service":"Z17C",jn.FRESH:"X17P",jn.WALL:"Z17M",jn.SAME:"X17M"}).get(g,"X17C")
        pairs_for=([(control,control[:3]+"M")] if g in jn.GROUPS else
               [("X17P","X17M"),("X17M","X34M")] if g==jn.FRESH else [(control,control[0]+"34M")])
        block=[x for x in rows if x["profile"]==g]
        if g in jn.GROUPS:block.extend(x for x in earlier().values() if x["profile"]==g)
        arms={}
        for m in sorted({r["method"] for r in block}):
            values=[r for r in block if r["method"]==m]
            arms[m]=values
            expected=300 if g in (jn.FRESH,c.FRESH) else 100 if g==jn.WALL else 10 if g==jn.SAME else 150
            assert len(values)==expected
            h=subgroup(g,m,values)
            h.update(extra=sum(r["extra_pivots"] for r in values),
               completed=sum(r["pivot_done"] for r in values),
               merged=sum(r.get("merged",0) for r in values),referenced=sum(bool(r.get("identical_to")) for r in values),
               device_zones=sum(r["device_zones"] for r in values),device_met=sum(r["device_met"] for r in values),
               worst_passed_device_deg=max((r["device_peak_deg"] for r in values if r["ok"] and r["device_peak_deg"] is not None),default=None))
            groups.append(h)
            print(g,m,h["passed"],h["failures"],h["released"],h["merged"])
        for a,b in pairs_for:
            A,B=arms[a],arms[b]
            assert len(A)==len(B)
            lookup={(r["scene"],r["seed"]):r for r in A}
            for new in B:
                old=lookup[new["scene"],new["seed"]]
                for k in ("initial_sha","cal_session","signed_injection_deg"):assert old[k]==new[k]
                if g in jn.FAMILIES:
                    assert old["prior_plan"]==new["prior_plan"]
                    if b.endswith("34M"):assert old["plan_sha"]==new["plan_sha"]
                    else:
                        assert old["sensor_sha"]==new["sensor_sha"]
                        np.testing.assert_equal(old["first_scan_sha"],new["first_scan_sha"])
                matched.append(dict(profile=g,scene=new["scene"],seed=new["seed"],source=old["tag"],variant=new["tag"],
                    delta=int(new["ok"])-int(old["ok"]),before=old["failure"],after=new["failure"],
                    released_before=old["released"],released_after=new["released"],merged=new.get("merged",0)))
            contrasts.extend(pairs(g,A,B,a,b))
    names=[]
    for g in jn.FAMILIES:
        for name,m in sorted({(x["scene"],x["method"]) for x in rows if x["profile"]==g}):
            a=[x for x in rows if x["profile"]==g and x["scene"]==name and x["method"]==m]
            assert len(a)==10
            names.append(dict(subgroup(g,m,a),scene=name))
    save(rows,key,jn.E)
    table(jn.E/"angles.csv",[x for _,a,_,_ in results for x in a])
    table(jn.E/"turns.csv",[x for _,_,t,_ in results for x in t])
    table(jn.E/"effects.csv",matched)
    table(jn.E/"groups.csv",groups)
    table(jn.E/"paired.csv",contrasts)
    table(jn.E/"by_route.csv",names)
    diags=[z[3] for z in results if z[3] is not None]
    table(jn.E/"standstill.csv",diags)
    proof=dict(lock=key,primary=jn.FRESH,registered=len(rows),new=sum(not x["identical_to"] for x in rows),
        groups=groups,contrasts=[z for z in contrasts if z["metric"]=="success_pp"],
        files={k.name:sha(k) for k in jn.E.glob("*.csv")})
    write(jn.E/"summary.json",proof)
    print(proof["registered"],proof["new"],[z for z in proof["contrasts"] if z["group"]==jn.FRESH])

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    parser.add_argument("--smoke",action="store_true")
    a=parser.parse_args()
    key=jn.verify()
    todo=jn.registered()
    if a.smoke:
        todo=[j for j in todo if (j["seed"]==jn.FIXED[0] and j["scene"] in ("P1","P8","DeviceRight"))
            or (j["scene"]=="P10_1129319" and j["seed"] in c.SEEDS[:2])
            or (j["scene"]=="P10_1114229" and j["seed"]==1116104)]
    results=[]
    with ProcessPoolExecutor(a.workers) as pool:
        for result in pool.map(one,[(j,key) for j in todo]):
            results.append(result)
            if a.smoke:print(result[0]["tag"],result[0]["failure"])
            if len(results)%100==0:print(len(results),len(todo))
    assert jn.verify()==key
    if not a.smoke:summarize(results,key)
