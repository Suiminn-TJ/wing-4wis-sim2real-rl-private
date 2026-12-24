"""Filter, yaw schedule, pivot control and independent true-state validation."""
import argparse,fcntl,time
from contextlib import nullcontext
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
import ride_study as sim
import pivot_motion as ctrl
import flow_spec as d
from flow_spec import r,w,t,SPEC,OUT,NEW,STRATA,HARD,label,load,write,sha,objhash
from study import physical,array_sha
from station_check import write_branch,restore
from metrics import fields

def path(q,m):return OUT/q["stage"]/label(q,m)
def receipt(q,m):return path(q,m).with_suffix(".result.json")
def source(q,m):
    p=sim.receipt(q,m)
    h=load(p)
    a=h["row"]
    assert h["expected"]["study"]==sha(r.SPEC/"lock.json") and a["tag"]==label(q,m)
    assert a["initial_sha"] and a["first_scan"] and a["physical_sha"]
    return dict(a,source_sha=sha(p),history=a["origin"],origin="previous",pivot_calls=0,pivot_changed=0)

def simulate(q,m,sc,servo):
    ctx=ctrl.apply() if servo else nullcontext(None)
    with ctx as pivots:
        h,u=sim.simulate(q,"A" if m=="A" else "G",sc)
    if servo:u["pivot_motion"]=np.asarray(pivots,dtype=float).reshape(-1,11)
    return h,u

def audit(sc,u,servo):
    f=fields(u)
    active=(f["exiting"]==0)
    live=float(f["dt"][active].sum())
    summary=dict(active_s=live,exit_s=float(f["dt"][~active].sum()),pivot_calls=0,pivot_changed=0)
    assert servo==("pivot_motion" in u)
    if not servo:return summary
    commands=u["pivot_motion"]
    same=ctrl.validate(commands,"joint")
    ids=commands[:,0].astype(int)
    ii=commands[:,1].astype(int)
    np.testing.assert_array_equal(ii,u["tracking"][ids,0])
    np.testing.assert_allclose(commands[:,3],u["tracking"][ids,4],atol=1.e-10,rtol=0)
    assert all(d.automatic(sc["legs"][int(k)]) for k in set(ii))
    if len(ii):
        aim=np.asarray([sc["legs"][i]["x1"] for i in ii])
        np.testing.assert_allclose(commands[:,2],np.linalg.norm(u["control_pose"][ids,:2]-aim,axis=1),atol=1.e-10,rtol=0)
        assert np.abs(commands[:,10]).max()<=.30000001
    summary.update(pivot_calls=same["eligible"],pivot_changed=same["altered"],pivot_sha=array_sha(commands))
    return summary

def examine(q,m,sc,unit,h,u,recheck):
    stats,axes,events=sim.assess(q,"A" if m=="A" else "G",sc,h,u,recheck)
    assert stats["plan_sha"]==unit["plan"] and stats["filtered"]==unit["filtered"]
    assert stats["physical_sha"]==physical(u)
    stats.update(audit(sc,u,unit["servo"]))
    stats.update(tag=label(q,m),method=m,servo=unit["servo"],planned_pivots=unit["pivots"])
    assert abs(stats["elapsed_s"]-stats["active_s"]-stats["exit_s"])<1.e-5
    return stats,axes,events

def run_one(q,m,sc,unit,first,ref,lock,verify,repeat):
    dest=path(q,m)
    proof=receipt(q,m)
    base=ref if ref is not None else {}
    expected=dict(lock=lock,tag=label(q,m),plan=unit["plan"],servo=unit["servo"],filtered=unit["filtered"],
                  parent=first["physical_sha"] if first else None)
    prev=load(proof) if proof.exists() else None
    if prev:assert prev["expected"]==expected
    if prev and not repeat:
        if prev["row"]["origin"]=="receipt":
            assert prev["row"]["ok"] and prev["verified"]
            return prev["row"],None
        h,u=restore(dest,base)
        assert h["expect"]==expected
    else:
        if verify or (repeat and not prev):raise FileNotFoundError(proof)
        h,u=simulate(q,m,sc,unit["servo"])
    row,axes,events=examine(q,m,sc,unit,h,u,not prev or repeat or verify)
    store=q["stage"]==NEW or q["scene"]==HARD or not row["ok"]
    row["origin"]="stored" if store else "receipt"
    if prev:
        old=prev["row"]
        for k in ("origin","plan_sha","physical_sha","first_scan","initial_sha","public_sha","request_sha",
                  "pivot_sha","pivot_calls","sdk_changes","ok","failure","elapsed_s","released"):
            assert old.get(k)==row.get(k),(label(q,m),k)
        if store and not repeat:assert old["file_sha"]==h["evidence"]
        return old,u
    if store:
        write_branch(dest,base,expected,h["row"],h["stats"],u)
        check=load(dest.with_suffix(".json"))
        assert check["state_sha"]==row["physical_sha"]
        row["file_sha"]=check["evidence"]
    write(proof,dict(expected=expected,row=row,axes=axes,events=events,verified=True))
    return row,u

def paired(q,lock,verify,repeat):
    plan=d.plans()[d.family(q)]
    changes=[m for m,x in plan["units"].items() if x["origin"]=="new"]
    if changes:
        scenes,derived=d.compute(q)
        assert objhash(derived)==objhash(plan)
    got={}
    first=None
    ref=None
    for m in d.arms(q):
        unit=plan["units"][m]
        if unit["origin"]=="alias":
            orig=got[unit["original"]]
            item=dict(orig,origin="alias",tag=label(q,m),method=m)
        elif unit["origin"]=="previous":item=source(q,m)
        else:
            item,tape=run_one(q,m,scenes[m],unit,first,ref,lock,verify,repeat)
            if m=="A":ref=tape
        if m=="A":first=item
        for k in ("initial_sha","first_scan"):assert item[k]==first[k]
        assert item["plan_sha"]==unit["plan"] and item["filtered"]==unit["filtered"]
        got[m]=item
    return [(m,v["failure"],round(v["elapsed_s"],2)) for m,v in got.items()]

def pilot(q):
    # Run only already diagnosed examples before registration of new routes.
    plans,check=d.compute(q)
    sc=plans["J"]
    u=check["units"]["J"]
    h,tape=simulate(q,"J",sc,u["servo"])
    info,*_=examine(q,"J",sc,u,h,tape,True)
    return [(k,info[k]) for k in ("scene","seed","ok","failure","elapsed_s","active_s","pivot_calls","pivot_changed","released")]

def work(bundle):
    q,key,v,repeat=bundle
    if key is None:return pilot(q)
    return paired(q,key,v,repeat)

def run(a):
    if a.preview:
        cases=[q for q in r.jobs() if (q["scene"]==HARD and q["seed"]==1219702)
               or (q["scene"]=="P1" and q["seed"]==1149801)]
        assert len(cases)==2
        k=None
    else:
        k=d.verify()
        cases=[q for q in d.jobs() if (not a.stage or q["stage"] in a.stage) and (not a.scene or q["scene"]==a.scene)
               and (not a.seed or q["seed"]==a.seed)]
        d.plans()
    assert cases and (not a.repeat or len(cases)==1)
    print(k,len(cases),flush=True)
    begin=time.perf_counter()
    tally=Counter()
    with ProcessPoolExecutor(a.workers) as pool:
        for i,result in enumerate(pool.map(work,[(q,k,a.verify,a.repeat) for q in cases]),1):
            if not a.preview:tally.update((m,x) for m,x,_ in result)
            if i%10==0 or len(cases)<6:print(i,cases[i-1]["scene"],round(time.perf_counter()-begin,2),result,flush=True)
    print(tally)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",nargs="+",choices=STRATA)
    p.add_argument("--seed",type=int)
    p.add_argument("--scene")
    p.add_argument("--workers",type=int,default=5,choices=range(1,11))
    mode=p.add_mutually_exclusive_group()
    for k in ("preview","verify","repeat"):mode.add_argument("--"+k,action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
