"""Examine automatic pivots separately from raw drawing instructions, without awarding any exit credit."""
import argparse,math
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from collections import Counter
import numpy as np
from metrics import fields
from common import load,sha,objhash,table,write
from compare import read
from review import pairs,subgroup
from audit_wall import save
from phase_review import evaluate
from corner_plan import invariants
import corner_study as c
from corner_study import p

@lru_cache(maxsize=1)
def history():
    proof=load(p.E/"verification.json")
    assert proof["sha"]==sha(p.E/"trials.csv") and proof["lock"]==sha(p.SPEC/"lock.json")
    return {x["tag"]:x for x in read(p.E/"trials.csv")}

@lru_cache(maxsize=1)
def plans():return load(c.SPEC/"plans.json")

def tail(j,t,m):
    # The examiner's high-water station below is a diagnostic only, never an online control signal.
    f=fields(t)
    now=f["time"]
    stop=m["row"].get("abort_at_s") or now[-1]
    last=(now>stop-10.)&(now<stop-1.e-6)
    if not last.any():return None
    w=t["wheels"][last]
    assert t["wheel_channels"][4]=="drive_ref_rpm"
    stopped=np.max(abs(w[:,4]),axis=1)<1.e-6
    demand=np.hypot(f["guard_vx"][last],f["guard_vy"][last])>.001
    demand|=np.abs(f["guard_w"][last])>.003
    best=last_t=0.
    for moment,point in zip(now, f["station"]):
        if moment>stop+1e-6:break
        if point>best+.012:best,last_t=point,moment
    return dict(tag=j["tag"],method=j["method"],profile=j["profile"],scene=j["scene"],seed=j["seed"],
       reason=m["stats"]["failure"],release=m["stats"]["released"],sample_count=int(last.sum()),stop_s=stop,
       truth_last_progress_s=last_t,truth_quiet_s=stop-last_t,
       leg=int(f["public_leg"][last][-1]),gap_min_mm=1000*np.min(f["clearance"][last]),
       zero_wheel_rpm_fraction=np.mean(stopped),demand_no_rpm_fraction=np.mean(stopped&demand),
       motion_box_diagonal_mm=1000*np.linalg.norm(np.ptp(t["trace"][last,2:4],axis=0)),
       steer_lag_p50_deg=np.degrees(np.median(np.max(abs(w[:,0]-w[:,3]),axis=1))),
       peak_guard_mps=np.max(np.hypot(f["guard_vx"][last],f["guard_vy"][last])))

def one(j,key,sc):
    earlier=j["profile"]!=c.FRESH and j["method"] not in c.VARIANTS
    if earlier:
        # The earlier arm has already been independently scored, including physical device directions.
        x=history()[j["tag"]]
        m,t=p.read(j,sha(p.SPEC/"lock.json"))
        assert m["evidence"]==x["raw_sha"] and x["state_sha"]==m["state_sha"] and x["plan"]==objhash(sc)
        events=[]
        axes=[]
    else:
        m,t=c.read(j,key)
        x,axes,events=evaluate(sc,dict(j,method=c.reference(j)["method"]),m,t)
        x["method"]=j["method"]
    added={k for k,e in enumerate(sc["legs"]) if e.get("corner_pivot")}
    turns=[dict(tag=j["tag"],**v) for v in m["stats"]["turns"] if v["leg"] in added]
    if x["ok"]:
        assert {v["leg"] for v in turns}==added
        assert all(v["ok"] and max(v["radius_m"],v["drift_m"])<=.05 for v in turns)
    diag=tail(j,t,m) if x["failure"] in ("no_progress","timeout","time_reserve") or not x["released"] else None
    tight=[a for a in events if a["active"]]
    assert earlier or len(tight)==x["consumed"]
    row=dict(x,extra_pivots=len(added),pivot_done=sum(int(v["ok"]) for v in turns),identical_to=j.get("identical"))
    return row,axes,turns,diag,t["ray_units"][0],t["wall_log"][:6,:9]

def pair(work):
    j,key=work
    a=c.reference(j)
    plan=c.scene(a)
    next_plan=c.scene(j)
    record=plans()[j["tag"]]
    assert record["original"]==objhash(plan) and record["planned"]==objhash(next_plan)
    check,edits=c.revise(plan)
    assert objhash(check)==objhash(next_plan) and objhash(edits)==objhash(record["changes"])
    assert bool(edits)!=bool(j.get("identical"))
    invariants(plan,next_plan)
    left=one(a,key,plan)
    if j.get("identical"):
        assert a["tag"]==j["identical"]
        old=left[0]
        right=(dict(old,tag=j["tag"],method=j["method"],identical_to=a["tag"]),[],[],
               dict(left[3],tag=j["tag"],method=j["method"]) if left[3] is not None else None)
    else:
        right=one(j,key,next_plan)
        # Both arms must consume the same physical initial condition and the same first packet.
        np.testing.assert_array_equal(left[4],right[4])
        np.testing.assert_array_equal(left[5],right[5])
        assert right[0]["extra_pivots"]==len(edits)
    x,y=left[0],right[0]
    assert x["initial_sha"]==y["initial_sha"] and x["signed_injection_deg"]==y["signed_injection_deg"]
    diff=dict(scene=j["scene"],seed=j["seed"],profile=j["profile"],baseline=a["tag"],candidate=j["tag"],
              pivots=len(edits),changed=int(bool(edits)),prior=x["failure"],now=y["failure"],
              prior_release=x["released"],now_release=y["released"],delta=int(y["ok"])-int(x["ok"]),
              added_angle_deg=sum(abs(v["turn_deg"]) for v in edits))
    return left[:4],right[:4],diff

def summary(results,key):
    rows=[arm[0] for both in results for arm in both[:2]]
    updates=[both[2] for both in results]
    turns=[turn for _,b,_ in results for turn in b[2]]
    axes=[axis for both in results for arm in both[:2] for axis in arm[1]]
    diag=[arm[3] for both in results for arm in both[:2] if arm[3] is not None]
    archive=[r for r in rows if r["profile"]==c.FRESH or r["method"] in c.VARIANTS]
    assert len(rows)==1500 and len(archive)==1050 and {r["tag"] for r in archive}=={j["tag"] for j in c.registered()}
    save(archive,key,c.E)
    table(c.E/"matched.csv",rows)
    table(c.E/"effects.csv",updates)
    table(c.E/"extra_turns.csv",turns)
    table(c.E/"examined_axes.csv",axes)
    table(c.E/"standstill.csv",diag)
    sizes=[]
    delta=[]
    for g,source in {**p.GROUPS,c.FRESH:"X17"}.items():
        arms=[]
        for m in (source+"P",source+"C"):
            trials=[x for x in rows if x["method"]==m and x["profile"]==g]
            arms.append(trials)
            assert len(trials)==(300 if g==c.FRESH else 150)
            assert len({x["scene"] for x in trials})==30
            h=subgroup(g,m,trials)
            h.update(extra_pivots=sum(x["extra_pivots"] for x in trials),extra_done=sum(x["pivot_done"] for x in trials),
               reused=sum(bool(x["identical_to"]) for x in trials),device_zones=sum(x["device_zones"] for x in trials),
               device_met=sum(x["device_met"] for x in trials),
               passed_device_peak_deg=max((x["device_peak_deg"] for x in trials if x["ok"] and x["device_peak_deg"] is not None),default=None))
            sizes.append(h)
            print(g,m,h["passed"],h["failures"],h["extra_pivots"],h["released"])
        delta.extend(pairs(g,*arms,source+"P",source+"C"))
    table(c.E/"groups.csv",sizes)
    table(c.E/"paired.csv",delta)
    result=dict(lock=key,primary=c.FRESH,native_runs=sum(not x["identical_to"] for x in archive),
        references=sum(bool(x["identical_to"]) for x in archive),groups=sizes,contrasts=[r for r in delta if r["metric"]=="success_pp"],
        files={t.name:sha(t) for t in c.E.glob("*.csv")})
    write(c.E/"summary.json",result)
    print(result["native_runs"],result["references"],result["contrasts"])

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    args=parser.parse_args()
    key=c.verify()
    tasks=[(j,key) for j in c.registered() if j["method"] in c.VARIANTS]
    results=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for result in pool.map(pair,tasks):
            results.append(result)
            if len(results)%50==0:print(len(results),len(tasks))
    assert key==c.verify()
    summary(results,key)
