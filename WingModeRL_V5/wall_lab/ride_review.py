"""Independent registration, denominator, raw storage and matched outcome checks for motion filtering."""
from unittest.mock import patch
from concurrent.futures import ProcessPoolExecutor
import argparse,fcntl
import pandas as pd
from common import load,write,table,sha
from compare import joint_weights
import v5_stats as vs
from drawing_review import by_group
import ride_study as lab
import ride_spec as s
from ride_spec import E,PRIMARY,FIXED,QUALITY,EXTRA,SPEC

METRICS=("xy_still_s","rotating_s","moving_s","longest_s","guard_active_motor_low_s","swing_120_s","swing_120_n",
         "sdk_changes","sdk_adjust_s","sdk_standstill_wait_s","sdk_limit_occupied_s")

def verify_trial(arg):
    q,lock=arg
    plan=s.plans()[s.family(q)]
    batch=[]
    seen={}
    parent=None
    for m in q["methods"]:
        ch=s.name(q,m)
        signature=plan["sha"][m],m in lab.FILTERED
        if signature in seen:
            assert not lab.receipt(q,m).exists()
            row=dict(seen[signature],tag=ch,method=m,origin="identical")
        else:
            src=lab.receipt(q,m)
            h=load(src)
            row=h["row"].copy()
            row["receipt_sha"]=sha(src)
            assert row["original"]==row["tag"]==ch
            assert h["expected"]==dict(study=lock,tag=ch,plan=signature[0],filtered=signature[1],
                                         baseline=parent["physical_sha"] if parent else None)
            assert abs(sum(x["span_s"] for x in h["events"])-row["no_motion_s"])<1.e-7
            assert row["released"] in (True,False)
            if row["filtered"]:
                assert row["replayed"]==row["sdk_ticks"] and row["replayed"]>0
                assert row["command_shift_mm"]<=6.00001 and row["command_shift_deg"]<=.75001
            if row["origin"]=="parent":
                assert m in ("A","W") and q["stage"]!=PRIMARY and row["file_sha"]
            else:
                assert h["verified"]
                assert (row["origin"]=="stored")==(not row["ok"] or q["stage"]==PRIMARY or q["scene"]==s.HARD)
                if row["origin"]=="stored":
                    p=lab.file(q,m)
                    meta=load(p.with_suffix(".json"))
                    assert meta["state_sha"]==row["physical_sha"] and meta["initial_sha"]==row["initial_sha"]
                    assert meta["expect"]==h["expected"] and meta["evidence"]==row["file_sha"]==sha(p.with_suffix(".npz"))
                else:assert row["origin"]=="receipt" and row["ok"] and row["stage"]!=PRIMARY
            assert row["sdk_bad"]==0 and row["truth_period_ms"]==1
            if row["ok"]:assert all(a["axis_ok"] for a in h["axes"])
            seen[signature]=row
        if parent is None:
            parent=row
            assert m=="A"
        assert (row["plan_sha"],row["filtered"])==signature
        for k in ("stage","scene","seed","kind"):assert row[k]==q[k]
        assert row["session"]==q["job"]["cal_session"]
        for k in ("initial_sha","first_scan"):assert row[k]==parent[k]
        assert row["ok"] in (1,0)
        batch.append(dict(row,extra_turns=row["turns_auto"],planned=int(row["plan_sha"]!=parent["plan_sha"])))
    return batch

def summarize(g):
    ok=g[g.ok==1]
    out=by_group(g)
    for key in ("no_motion_s","xy_still_s","rotating_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","sdk_changes"):
        out[key]=float(ok[key].mean()) if len(ok) else None
    for key in ("command_shift_mm","command_shift_deg"):
        out[key]=float(g[key].max()) if g[key].notna().any() else None
    out["independent_runs"]=int(g.origin.isin(["stored","receipt"]).sum())
    out["references"]=int((g.origin=="parent").sum())
    out["aliases"]=int((g.origin=="identical").sum())
    return out

def contrast(scope,g,x,y):
    a=g[g.method==x]
    b=g[g.method==y]
    assert len(a)==len(b)
    rows=a.sort_values(["scene","seed"])[["scene","seed"]].to_dict("records")
    def weights(structure,k):
        # Five starts are reused across drawings. Crossed, not independent per-route sampling.
        assert k==1 and len(structure)==(4 if scope==FIXED else 30)
        return joint_weights("fixed" if scope==FIXED else "unseen",rows,vs.N_BOOT)
    with patch.object(vs,"NUMERIC",(*vs.NUMERIC,*METRICS)),patch.object(vs,"weights",weights):
        return vs.paired(a,b,scope,x,y)

def gate(allrows,results,method):
    contrasts=[v for v in results if v["a"]==method and v["b"]=="A"]
    primary=[v for v in contrasts if v["scope"]==PRIMARY]
    seen=[v for v in contrasts if v["metric"]=="ok"]
    losses=sum(v["b_only"] for v in seen)
    motion={v["metric"]:v for v in primary if v["subset"]=="both"}
    ok=next(r for r in primary if r["metric"]=="ok")
    group=allrows[allrows.method==method]
    core=group[(group.stage==FIXED)&group.scene.isin(vs.CORE)]
    full=group[group.ok==1]
    violations=int(((group.safe==0)|(group.released==False)|(group.collision>0)|(group.stale_nonzero>0)
                   |(group.rapid_return_pairs>0)).sum())
    improved=[k for k in QUALITY if k in motion and motion[k]["change_pct"] is not None and
                motion[k]["change_pct"]<=-10 and motion[k]["upper"]<0]
    lost_quality=[k for k in QUALITY+EXTRA if k in motion and motion[k]["lower"]>0]
    support=len(core)==30 and core.ok.sum()==30 and len(seen)==6
    precision=(full.dense_rms_m.mean()<=.02 and full.waypoint_max_m.max()<=.05+1.e-8 and full.max_constraint_deg.max()<=3.000001
               and (full.pivot_drift_m.dropna()<=.05+1.e-8).all())
    eligible=bool(support and precision and not violations and not losses and not lost_quality and improved
                  and ok["mean_a"]>=95 and all(k in motion for k in QUALITY+EXTRA))
    return dict(arm=method,success=ok["mean_a"],wins=ok["a_only"],lost=ok["b_only"],lost_anywhere=losses,
                upgraded=eligible,complete_regression=bool(support),precision=bool(precision),
                flags=violations,improved=improved,declined=lost_quality)

def analyze(batches,lock):
    items=[v for data in batches for v in data]
    m=load(SPEC/"lock.json")
    df=pd.DataFrame(items)
    assert len(df)==m["total"] and df.released.dtype==bool and not df.tag.duplicated().any()
    assert int(df.origin.isin(["stored","receipt"]).sum())==m["expected_runs"]
    assert (df.origin=="identical").sum()==m["aliases"] and (df.origin=="parent").sum()==m["archives"]
    results=[];groups=[];route=[];changes=[]
    for stage,g in df.groupby("stage",sort=False):
        for model,z in g.groupby("method",sort=False):
            groups.append(dict(stage=stage,method=model,**summarize(z)))
            for scene,q in z.groupby("scene"):
                route.append(dict(stage=stage,method=model,scene=scene,kind=q.kind.iloc[0],
                           passed=int(q.ok.sum()),n=len(q),failed=" ".join(sorted(set(q[q.ok==0].failure)))))
        for x,y in s.PAIRS:
            if (not (g.method==x).any()) or (not (g.method==y).any()):continue
            results.extend(contrast(stage,g,x,y))
        print(stage,[(j["method"],j["passed"],j["n"],j["failures"]) for j in groups if j["stage"]==stage])
    for batch in batches:
        methods={v["method"]:v for v in batch}
        for a,b in s.PAIRS:
            if a not in methods or b not in methods:continue
            p,q=methods[b],methods[a]
            good=bool(q["ok"] and p["ok"])
            changes.append(dict(stage=p["stage"],scene=p["scene"],seed=p["seed"],before=p["tag"],after=q["tag"],
                 baseline=b,variant=a,source=p["failure"],outcome=q["failure"],change=int(q["ok"])-int(p["ok"]),both=int(good),
                 same_plan=p["plan_sha"]==q["plan_sha"],**{k:q[k]-p[k] if good else None for k in QUALITY+EXTRA}))
    gates=[gate(df,results,v) for v in s.ARMS[1:]]
    print(gates)
    E.mkdir(parents=True,exist_ok=True)
    df.to_csv(E/"trials.csv",index=False)
    df[df.ok==0].to_csv(E/"failures.csv",index=False)
    for name,data in (("groups",groups),("paired",results),("effects",changes),("routes",route)):table(E/(name+".csv"),data)
    proof=dict(lock=lock,analysis=sha(__file__),bootstrap=vs.N_BOOT,originals=m["archives"],physical=m["expected_runs"],aliases=m["aliases"],
        groups=groups,gates=gates,checks=int(df[df.origin.isin(["stored","receipt"])].replayed.sum()),
        files={f.name:sha(f) for f in sorted(E.glob("*.csv"))})
    write(E/"summary.json",proof)

def main(n):
    lock=s.verify()
    design=s.jobs()
    s.plans()
    with ProcessPoolExecutor(n) as p:
        batches=list(p.map(verify_trial,[(q,lock) for q in design],chunksize=2))
    analyze(batches,lock)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    a=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(a.workers)
