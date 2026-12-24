"""Check independence, all matched pairs and fixed upgrade criteria. Keep a full failure denominator."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import argparse,fcntl
import pandas as pd
from common import sha,load,write,table
from v5_watchdog import BUDGET
import flow_study as sim
import flow_spec as d
from flow_spec import r,SPEC,E,NEW,STRATA,FIXED,HARD
import ride_review as review
from ride_spec import QUALITY,EXTRA
from ride_review import vs

def check(arg):
    q,key=arg
    plan=d.plans()[d.family(q)]
    batch={}
    for arm in d.arms(q):
        tag=d.label(q,arm)
        setup=plan["units"][arm]
        kind=setup["origin"]
        p=sim.receipt(q,arm)
        if kind=="alias":
            assert not p.exists()
            prev=batch[setup["original"]]
            row=dict(prev,origin=kind,tag=tag,method=arm)
        elif kind=="previous":
            assert not p.exists()
            row=sim.source(q,arm)
        else:
            h=load(p)
            row=h["row"].copy()
            row["receipt_sha"]=sha(p)
            assert h["verified"] and h["expected"]==dict(lock=key,tag=tag,plan=setup["plan"],servo=setup["servo"],
                filtered=setup["filtered"],parent=batch["A"]["physical_sha"] if batch else None)
            assert row["origin"] in ("receipt","stored")
            assert abs(sum(x["span_s"] for x in h["events"])-row["no_motion_s"])<=1.e-7
            assert (row["origin"]=="stored")==bool(q["stage"]==NEW or q["scene"]==HARD or not row["ok"])
            if row["origin"]=="stored":
                loc=sim.path(q,arm)
                manifest=load(loc.with_suffix(".json"))
                assert manifest["state_sha"]==row["physical_sha"] and manifest["initial_sha"]==row["initial_sha"]
                assert manifest["expect"]==h["expected"]
                assert sha(loc.with_suffix(".npz"))==row["file_sha"]==manifest["evidence"]
            assert row["servo"]==setup["servo"] and 0<=row["pivot_changed"]<=row["pivot_calls"]
            if not row["servo"]:assert row["pivot_calls"]==0
            if row["ok"]:
                assert all(a["axis_ok"] for a in h["axes"])
                assert row["active_s"]<=BUDGET+.020001
            row["reserve_at_exit_s"]=BUDGET-row["active_s"]
        assert row["tag"]==tag and row["method"]==arm
        assert row["plan_sha"]==setup["plan"] and row["filtered"]==setup["filtered"]
        assert row["sdk_bad"]==0 and row["truth_period_ms"]==1
        if row["filtered"]:
            assert row["replayed"]==row["sdk_ticks"] and row["replayed"]>0
            assert row["command_shift_mm"]<=6.000001 and row["command_shift_deg"]<=.750001
        for k in ("kind","stage","scene","seed"):assert row[k]==q[k]
        if batch:
            for k in ("first_scan","initial_sha","session"):assert row[k]==batch["A"][k]
        batch[arm]=dict(row,original_arm=setup["original"],planned=int(row["plan_sha"]!=plan["units"]["A"]["plan"]),
             extra_turns=row["turns_auto"],edits=len(plan["edits"]) if arm in ("L","J") else 0,
             servo=setup["servo"],planned_pivots=setup["pivots"])
    return list(batch.values())

def threshold(v,results):
    rows=v[v.method=="J"]
    common=rows[rows.ok==1]
    core=rows[(rows.stage==FIXED)&rows.scene.isin(vs.CORE)]
    metrics=[x for x in results if x["a"]=="J" and x["b"]=="A"]
    passes=[x for x in metrics if x["metric"]=="ok"]
    main=next(x for x in passes if x["scope"]==NEW)
    paired={x["metric"]:x for x in metrics if x["scope"]==NEW and x["subset"]=="both"}
    risk=(rows.safe==0)|(rows.released==False)|(rows.collision>0)|(rows.stale_nonzero>0)|(rows.rapid_return_pairs>0)
    missed=sum(x["b_only"] for x in passes)
    precision=bool(common.groupby("stage").dense_rms_m.mean().max()<=.02 and
          common.waypoint_max_m.max()<=.05000001 and common.max_constraint_deg.max()<=3.000001 and
          (common.pivot_drift_m.dropna()<=.05000001).all())
    gain=[k for k in QUALITY if k in paired and paired[k]["change_pct"] is not None
          and paired[k]["change_pct"]<=-10. and paired[k]["upper"]<0]
    cost=[k for k in QUALITY+EXTRA if k in paired and paired[k]["lower"]>0]
    covered=len(passes)==len(STRATA) and len(core)==30 and all(k in paired for k in QUALITY+EXTRA)
    ok=bool(covered and precision and not risk.any() and not missed and gain and not cost and core.ok.sum()==30 and main["mean_a"]>=95)
    return dict(arm="J",upgraded=ok,precision=precision,success=main["mean_a"],complete_regression=covered,flags=int(risk.sum()),
          core=int(core.ok.sum()),improved=gain,declined=cost,lost_anywhere=missed,wins=main["a_only"],lost=main["b_only"])

def analyze(rows,key,partial=False):
    df=pd.DataFrame(rows)
    assert not df.tag.duplicated().any() and df.released.dtype==bool
    book=load(SPEC/"lock.json")
    counts=Counter(df.origin.replace({"stored":"new","receipt":"new"}))
    if not partial:
        assert counts==book["counts"] and len(df)==book["rows"]
    groups=[];pairs=[];changes=[]
    for scope,g in df.groupby("stage",sort=False):
        for arm,block in g.groupby("method",sort=False):
            h=review.summarize(block)
            h.update(references=int((block.origin=="previous").sum()),aliases=int((block.origin=="alias").sum()),
                     plan_edits=int((block.edits>0).sum()),servo_active=int((block.pivot_changed>0).sum()))
            groups.append(dict(stage=scope,method=arm,**h))
        for a,b in d.MATCH:
            if a not in set(g.method) or b not in set(g.method):continue
            pairs.extend(review.contrast(scope,g,a,b))
            lhs=g[g.method==a].set_index(["scene","seed"]).sort_index()
            rhs=g[g.method==b].set_index(["scene","seed"]).sort_index()
            assert lhs.index.equals(rhs.index)
            for u,v in zip(lhs.itertuples(),rhs.itertuples(),strict=True):
                both=bool(u.ok and v.ok)
                changes.append(dict(stage=scope,scene=u.Index[0],seed=u.Index[1],variant=a,baseline=b,after=u.tag,before=v.tag,
                      source=v.failure,outcome=u.failure,both=int(both),change=u.ok-v.ok,
                      same_plan=u.plan_sha==v.plan_sha,identical_motion=u.physical_sha==v.physical_sha,
                      **{k:getattr(u,k)-getattr(v,k) if both else None for k in QUALITY+EXTRA}))
        print(scope,[(x["method"],x["passed"],x["n"],x["failures"]) for x in groups if x["stage"]==scope])
    if partial:return
    gate=threshold(df,pairs)
    E.mkdir(exist_ok=True,parents=True)
    df.to_csv(E/"trials.csv",index=False)
    df[df.ok==0].to_csv(E/"failures.csv",index=False)
    df[df.scene==HARD].to_csv(E/"challenge.csv",index=False)
    for label,rows in (("groups",groups),("paired",pairs),("effects",changes)):table(E/(label+".csv"),rows)
    source=load(r.E/"summary.json")
    assert source["lock"]==sha(r.SPEC/"lock.json")
    # Check the attached outcomes against the verified source table including physical fingerprints.
    old=pd.read_csv(r.E/"trials.csv",low_memory=False).set_index("tag")
    subset=df[df.origin=="previous"].set_index("tag")
    for k in ("physical_sha","plan_sha","ok","failure","first_scan","initial_sha"):
        assert (subset[k]==old.loc[subset.index,k]).all()
    runs=df[df.origin.isin(["stored","receipt"])]
    print("gate",gate)
    write(E/"summary.json",dict(lock=key,analysis=sha(__file__),prior=sha(r.E/"summary.json"),counts=dict(counts),n=len(df),
        bootstrap=vs.N_BOOT,pivot_commands=int(runs.pivot_calls.sum()),changed=int(runs.pivot_changed.sum()),
        checks=int(runs.replayed.sum()),groups=groups,gates=[gate],files={p.name:sha(p) for p in E.glob("*.csv")}))

def main(a):
    key=d.verify()
    tasks=[q for q in d.jobs() if not a.primary or q["stage"]==NEW]
    d.plans()
    with ProcessPoolExecutor(a.workers) as pool:
        batches=list(pool.map(check,[(q,key) for q in tasks],chunksize=2))
    analyze([v for b in batches for v in b],key,a.primary)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=4,choices=range(1,10))
    p.add_argument("--primary",action="store_true",help="Check the first 150 paired starts only. Do not publish a decision.")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
