"""Restore physical traces and evaluate the paired experiment without changing any gate."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import argparse,fcntl
import pandas as pd
from common import sha,table,write
import v5_stats as vs
from drawing_review import by_group
import wheel_spec as s
import wheel_study as study
from wheel_spec import D2,SCAN,AFTER,BEFORE,E,NEW

MEASURES=("xy_still_s","rotating_s","moving_s","idle_count","pauses_500ms","longest_s","drive_under_1_s",
    "quiet_after_guard_s","guard_active_motor_low_s","swing_90_s","swing_120_s","swing_150_s","swing_120_n")
QUALITY=("no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s")
EXTRA=("xy_still_s","elapsed_s","dense_rms_m")

def worker(arg):
    q,key=arg
    x,y,events=study.paired(q,key,True,audit=True)
    assert x["tag"]==q["prior_tag"] and y["tag"]==q["tag"]
    for k in ("first_scan","initial_sha","seed","scene","profile","stage","kind"):assert x[k]==y[k]
    if y["origin"]=="identical":
        assert x["file_sha"]==y["file_sha"] and x["physical_sha"]==y["physical_sha"]
        assert x["plan_sha"]==y["plan_sha"] and not y["planned"]
    else:assert x["plan_sha"]!=y["plan_sha"] and y["extra_turns"]>0
    return x,y

def summary(g):
    solved=g[g.ok==1]
    return dict(**by_group(g),identical=int((g.origin=="identical").sum()),stored=int((g.origin=="run").sum()),
        paired_sources=int((g.origin=="input").sum()),full_loss=int((g.failure=="wall_lost").sum()),
        budget=int((g.failure=="time_reserve").sum()),alerts=int(g.protect_stop.sum()),
        idle_s=solved.no_motion_s.mean(),xy_still_s=solved.xy_still_s.mean(),
        steering_deg=solved.steering_total_deg.mean(),jerk=solved.jerk_rms_m_s3.mean(),
        slip_mm_s=1000*solved.slip_mean_m_s.mean(),swings=solved.swing_120_n.mean(),swing_s=solved.swing_120_s.mean())

def decision(profile,groups,stats):
    target=AFTER[profile]
    scope=[x for x in stats if x["a"]==target and x["scope"]==NEW]
    both={x["metric"]:x for x in scope if x["subset"]=="both"}
    verdict=next(x for x in scope if x["metric"]=="ok")
    losses=sum(x["b_only"] for x in stats if x["a"]==target and x["metric"]=="ok")
    # The safety and success gates apply to regression as well as the new cohort.
    protection=sum(int(x[k]) for x in groups if x["method"]==target for k in
        ("unsafe","collisions","unreleased","stale_nonzero","rapid_return"))
    decline=[k for k in (*QUALITY,*EXTRA) if k in both and both[k]["lower"]>0]
    improve=[k for k in QUALITY if k in both and both[k]["change_pct"] is not None and
             both[k]["change_pct"]<=-10 and both[k]["upper"]<0]
    return dict(profile=profile,paired_starts=verdict["pairs"],wins=verdict["a_only"],lost=verdict["b_only"],
        gained_metrics=improve,loss_metrics=decline,any_lost=losses,protection_flags=protection,
        eligible=bool(not decline and improve and not losses and not protection and
            verdict["mean_a"]>=95 and all(k in both for k in (*QUALITY,*EXTRA))))

def evaluate(pairs,lock):
    rows=[row for pair in pairs for row in pair]
    df=pd.DataFrame(rows)
    assert len(df)==4060 and df.released.dtype==bool and not df.tag.duplicated().any()
    assert df.initial_sha.notna().all()
    effects=[dict(stage=x["stage"],profile=x["profile"],scene=x["scene"],seed=x["seed"],kind=x["kind"],
            source=x["tag"],variant=y["tag"],modified=y["planned"],new_turns=y["extra_turns"],
            before=x["failure"],after=y["failure"],gained=y["ok"]-x["ok"],released=y["released"],
            same_dynamic=int(y["physical_sha"]==x["physical_sha"]),common=int(x["ok"] and y["ok"]),
            **{"change_"+k:y[k]-x[k] if x["ok"] and y["ok"] else None for k in (*QUALITY,*EXTRA)}) for x,y in pairs]
    grouped=[];diff=[];section=[]
    for (stage,profile),g in df.groupby(["stage","profile"],sort=False):
        after,before=AFTER[profile],BEFORE[profile]
        q=g[g.method==after];p=g[g.method==before]
        assert len(q)==len(p)
        for arm in (p,q):
            model=arm.method.iloc[0]
            grouped.append(dict(stage=stage,profile=profile,method=model,**summary(arm)))
            if stage in (NEW,s.t.FRESH):
                section.extend(dict(stage=stage,profile=profile,kind=name,method=model,**summary(bucket))
                       for name,bucket in arm.groupby("kind"))
        # Only add output columns. Original weights and estimator remain exactly those of V5.
        with patch.object(vs,"NUMERIC",(*vs.NUMERIC,*MEASURES)):
            diff.extend(vs.paired(q,p,stage,after,before))
        print(stage,profile,len(p),int(q.planned.sum()),int(p.ok.sum()),int(q.ok.sum()))
    assert len(grouped)==20
    gate=[decision(v,grouped,diff) for v in (D2,SCAN)]
    print(gate)
    E.mkdir(parents=True,exist_ok=True)
    df.to_csv(E/"trials.csv",index=False)
    df[df.ok==0].to_csv(E/"failures.csv",index=False)
    table(E/"effects.csv",effects)
    table(E/"paired.csv",diff)
    table(E/"groups.csv",grouped)
    table(E/"by_kind.csv",section)
    write(E/"summary.json",dict(lock=lock,code=sha(__file__),bootstrap=vs.N_BOOT,new_runs=int((df.origin=="run").sum()),
        references=int((df.origin=="input").sum()),identical=int((df.origin=="identical").sum()),
        paired=len(effects),fresh=NEW,groups=grouped,decision=gate,
        success_pp=[x for x in diff if x["metric"]=="ok"],
        files={k:sha(E/k) for k in ("trials.csv","failures.csv","effects.csv","paired.csv","groups.csv","by_kind.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,10),default=5)
    a=p.parse_args()
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        lock=s.verify()
        study.parents()
        jobs=s.jobs()
        if a.smoke:
            keys=list(dict.fromkeys((r["stage"],r["profile"]) for r in jobs))
            jobs=[next(v for v in jobs if (v["stage"],v["profile"])==pair) for pair in keys]
        rows=[]
        with ProcessPoolExecutor(a.workers) as pool:
            for i,v in enumerate(pool.map(worker,[(j,lock) for j in jobs]),1):
                rows.append(v)
                if a.smoke or i%100==0:print(i,len(jobs),v[1]["tag"],v[1]["failure"])
        assert lock==s.verify()
        if not a.smoke:evaluate(rows,lock)
