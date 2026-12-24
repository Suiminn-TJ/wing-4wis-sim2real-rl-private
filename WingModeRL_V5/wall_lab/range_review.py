"""Separate the last lost-scan counterfactual from a full rerun with changed usable range."""
import argparse,fcntl
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import math
import pandas as pd
from common import load,write,sha,table,objhash
from range_experiment import E,PLAN,CHECK,TEST,RADII,d,verify
import range_trials as runner
import ride_review as rr
from ride_spec import QUALITY,EXTRA
from flow_review import vs

MATCH=(("A34","A17"),("J34","J17"),("J17","A17"),("J34","A34"))
def check_one(args):
    (q,groups),lock=args
    pack=[]
    frames=[]
    plan=d.plans()[d.family(q)]
    for m,distances in groups.items():
        for dm in distances:
            p=runner.cert(q,m,dm)
            doc=load(p)
            r=doc["row"]
            label=runner.tag(q,m,dm)
            assert doc["checksum"]==objhash(r) and label==r["tag"]
            job=dict(q["job"],sensor=dict(q["job"]["sensor"],range_m=dm/10))
            assert doc["stamp"]==dict(design=lock,script=sha(runner.__file__),plan=r["plan_sha"],ref=r["reference_sha"],
                                     job=objhash(job),tag=label,seed=q["seed"])
            for k in ("stage","scene","seed"):assert q[k]==r[k]
            assert r["method"]==m and r["dm"]==dm and r["radius_m"]==dm/10
            assert r["filtered"]==(m=="J") and r["truth_period_ms"]==1 and r["sdk_bad"]==0
            if m=="J":
                assert r["replayed"]==r["sdk_ticks"] and r["replayed"]>0
                assert r["command_shift_deg"]<=.750001 and r["command_shift_mm"]<=6.000001
            if dm==17:
                ref=r
                if q["stage"]==CHECK:loc=runner.wheel_study.path(q["prior"],int(m=="W"))
                else:loc=runner.sim.path(q,plan["units"][m]["original"])
                assert r["origin"]=="source" and r["file_sha"]==r["reference_sha"]
            else:
                assert r["origin"] in ("receipt","stored")
                loc=runner.dest(q,m,dm)
                if r["origin"]=="receipt":
                    assert r["ok"] and not loc.with_suffix(".npz").exists()
            if r["origin"]!="receipt":
                a=load(loc.with_suffix(".json"))
                assert a["state_sha"]==r["physical_sha"] and a["initial_sha"]==r["initial_sha"]
                assert a["evidence"]==r["file_sha"]==sha(loc.with_suffix(".npz"))
                if dm>17:assert a["expect"]==doc["stamp"]
            for k in ("plan_sha","reference_sha","initial_sha","session"):assert r[k]==ref[k]
            assert (doc["frame"] is not None)==(ref["failure"]=="wall_lost")
            if doc["frame"]:
                f=doc["frame"]
                if dm==17:assert f["age_ms"]==220 and not f["updated"] and not f["fresh_at_stop"]
                else:assert f["history_sha"]==first["history_sha"] and f["received"]>=first["received"]
                if dm==17:first=f
                assert (f["updated"]==f["fresh_at_stop"]) and f["age_ms"]==(120 if f["updated"] else 220)
                frames.append(dict(stage=q["stage"],scene=q["scene"],seed=q["seed"],arm=m,dm=dm,tag=label,
                      baseline_reason=first["reason"],outcome=r["failure"],accepted=r["ok"],**f))
            pack.append(dict(r,arm=m,method=m+str(dm),proof=sha(p),planned=int(r["plan_sha"]!=plan["units"]["A"]["plan"]),
                             extra_turns=r["turns_auto"]))
    assert len({r["initial_sha"] for r in pack})==1
    for dm in {r["dm"] for r in pack}:assert len({r["first_scan"] for r in pack if r["dm"]==dm})==1
    return pack,frames

def analyze(batches,lock,smoke):
    df=pd.DataFrame([row for records,_ in batches for row in records])
    last=pd.DataFrame([f for _,scans in batches for f in scans])
    assert not df.tag.duplicated().any() and not last.tag.duplicated().any()
    groups=[];diffs=[];conditions=[];pairs=[]
    for (scope,m),b in df.groupby(["stage","method"],sort=False):
        data=rr.summarize(b)
        data={k:None if isinstance(v,float) and not math.isfinite(v) else v for k,v in data.items()}
        data["references"]=int((b.origin=="source").sum())
        groups.append(dict(stage=scope,method=m,arm=b.arm.iloc[0],dm=int(b.dm.iloc[0]),**data,
                wall_lost=int(b.failure.eq("wall_lost").sum()),used_frames=int(b.used_frames.sum()),
                mean_xy_mm=float(b.xy_used_mm.mean()),mean_yaw_deg=float(b.yaw_used_deg.mean()),
                first_returns=float(b.first_returns.mean())))
        print(scope,m,data["passed"],len(b),data["failures"])
    for (scope,dm),z in last.groupby(["stage","dm"]):
        conditions.append(dict(stage=scope,dm=int(dm),n=len(z),received=float(z.received.mean()),
             updated=int(z.updated.sum()),fresh=int(z.fresh_at_stop.sum()),passed=int(z.accepted.sum()),
             updated_but_failed=int(((z.updated==1)&(z.accepted==0)).sum()),
             no_update_but_passed=int(((z.updated==0)&(z.accepted==1)).sum()),
             reasons=dict(Counter(z.reason))))
    print(conditions)
    diagnostic=last[last.stage==CHECK]
    if not smoke:
        assert len(diagnostic)==29*4 and len(df[df.stage==CHECK])==120
        assert set(diagnostic.dm)==set(RADII)
    test=df[df.stage==TEST]
    if smoke or test.empty:return
    assert len(df)==len(load(PLAN)["work"])==720 and len(test)==600
    assert test.scene.nunique()==30 and test.seed.nunique()==5
    for a,b in MATCH:
        pairs.extend(rr.contrast(TEST,test,a,b))
        left=test[test.method==a].set_index(["scene","seed"]).sort_index()
        right=test[test.method==b].set_index(["scene","seed"]).sort_index()
        assert left.index.equals(right.index)
        for x,y in zip(left.itertuples(),right.itertuples(),strict=True):
            both=bool(x.ok and y.ok)
            diffs.append(dict(scope=TEST,scene=x.Index[0],seed=x.Index[1],a=a,b=b,after=x.tag,before=y.tag,
                 baseline=y.failure,outcome=x.failure,delta=x.ok-y.ok,both=int(both),
                 **{k:getattr(x,k)-getattr(y,k) if both else None for k in QUALITY+EXTRA}))
    E.mkdir(parents=True,exist_ok=True)
    df.to_csv(E/"trials.csv",index=False)
    df[df.ok==0].to_csv(E/"failures.csv",index=False)
    last.to_csv(E/"same_history.csv",index=False)
    for k,w in (("groups",groups),("effects",diffs),("paired",pairs)):table(E/(k+".csv"),w)
    write(E/"summary.json",dict(lock=lock,analysis=sha(__file__),runner=sha(runner.__file__),bootstrap=vs.N_BOOT,
        n=len(df),counts=dict(Counter(df.origin)),groups=groups,last=conditions,frames=len(last),
        files={p.name:sha(p) for p in E.glob("*.csv")}))

def run(a):
    key=verify()
    groups=[(v,key) for v in runner.work() if not a.diagnostic or v[0]["stage"]==CHECK]
    d.plans()
    if a.smoke:
        groups=[next(e for e in groups if e[0][0]["stage"]==CHECK)]
    with ProcessPoolExecutor(a.workers) as p:
        analyze(list(p.map(check_one,groups)),key,a.smoke)
if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers",type=int,default=3,choices=range(1,10))
    ap.add_argument("--diagnostic",action="store_true",help="Audit the 3 known problem drawings. Do not publish.")
    ap.add_argument("--smoke",action="store_true",help="Check one completed start.")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(ap.parse_args())
