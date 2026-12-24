"""Compare the steering queue on identical starts and crossed installation/localization error signs."""
import argparse
from collections import Counter
import numpy as np
import pandas as pd
from common import sha,load,table,objhash,write
import v5_stats as vs
from v5_watchdog import BUDGET
from delay_review import interval,TIME,FULL
import pivot_delay as lab
from pivot_delay import DURATIONS,NOM,E,OUT,PLAN

def examine(key,item,paired):
    q=item["case"]
    for m in item["arms"]:
        for ms in item["times"]:
            name=lab.label(q,m,ms)
            f=OUT/(name+".json")
            doc=load(f)
            r=doc["row"]
            assert doc["checksum"]==objhash(r) and r["tag"]==name
            stamp=lab.desired(key,q,m,ms,dict(plan=r["plan_sha"]))
            assert doc["spec"]==stamp and all(r[k]==v for k,v in stamp.items())
            assert r["queue_verified"]==r["sdk_ticks"]>0 and r["sdk_bad"]==0
            assert r["truth_period_ms"]==1 and r["filtered"]==(m in ("G","J"))
            if r["filtered"]:
                assert r["replayed"]==r["queue_verified"] and r["command_shift_mm"]<=6.000001 and r["command_shift_deg"]<=.750001
            if r["ok"]:
                assert r["active_s"]<=BUDGET+.020001 and all(k["axis_ok"] for k in doc["axes"])
            else:
                loc=lab.BASE/"failures"/name
                h=load(loc.with_suffix(".json"))
                assert h["expect"]==stamp and h["state_sha"]==r["physical_sha"] and h["initial_sha"]==r["initial_sha"]
                assert h["evidence"]==r["file_sha"]==sha(loc.with_suffix(".npz"))
            if r["cohort"]=="queue" and paired and ms==NOM:
                base,x=lab.source(q)
                for k in ("plan_sha","physical_sha","request_sha","public_sha","initial_sha","first_scan",
                          "ok","failure","elapsed_s","released","no_motion_s","max_constraint_deg"):
                    assert x[k]==r[k],(name,k,x[k],r[k])
                r["reference"]=sha(base)
            if r["cohort"]=="queue":r["method"]=q["job"]["method"][0]+"17J"
            r.update(reserve_s=BUDGET-r["active_s"],proof=sha(f))
            for k in FULL:
                if k.startswith("servo_"):r[k]=r["sdk_"+k[6:]]
            yield r

def summary(g,ref,metadata):
    assert np.array_equal(g.seed,ref.seed)
    same=(g.ok.to_numpy()==1)&(ref.ok.to_numpy()==1)
    rec=dict(**metadata,passed=int(g.ok.sum()),n=len(g),both=int(same.sum()),
             gained=int(g.ok.sum()-same.sum()),lost=int(ref.ok.sum()-same.sum()),
             collisions=int(g.collision.sum()),unsafe=int((g.safe==0).sum()),stale=int(g.stale_nonzero.sum()),
             unreleased=int((~g.released).sum()),verified=int(g.sdk_verified.sum()),pipeline_ticks=int(g.queue_verified.sum()),
             min_clearance_mm=1000*float(g.min_clearance_m.min()),
             max_required_deg=float(g.max_constraint_deg.max()) if g.max_constraint_deg.notna().any() else None,
             failures=" ".join(f"{name}={n}" for name,n in Counter(g[g.ok==0].failure).items()))
    z=g[g.ok==1]
    for k in TIME+FULL+("reserve_s",):
        rec["mean_"+k]=float(g[k].mean()) if k in FULL else float(z[k].mean()) if len(z) else None
    rec["min_reserve_s"]=float(z.reserve_s.min()) if len(z) else None
    return rec,same

def matched(g,b,same,metadata,crossed):
    # In the crossed design seeds k and k+5 reuse a calibration run, and all four
    # sign combinations of the same seed share one noise stream. Keep them together.
    if crossed:
        assert len(g)==10
        boot=np.tile(vs.weights((("fixed",5),),1),(1,2))
    else:boot=vs.weights((("fixed",len(g)),),1)
    rows=[]
    for k in TIME+FULL:
        matched=k in TIME
        mask=same if matched else np.ones(len(g),bool)
        rec=interval(k,g,b,mask,boot)
        rows.append(dict(**metadata,subset="both" if matched else "all",**rec))
    return rows

def queue_results(df):
    stats=[];pairs=[]
    assert len(df)==175
    for (scene,model),g in df.groupby(["scene","method"],sort=False):
        assert (g.groupby("seed")[["initial_sha","plan_sha","job","first_scan","session"]].nunique()==1).all().all()
        base=g[g.ms==NOM].sort_values("seed")
        assert len(base)==base.seed.nunique()==(5 if scene==lab.s.HARD else 10)
        for ms in DURATIONS:
            sub=g[g.ms==ms].sort_values("seed")
            meta=dict(scene=scene,method=model,ms=ms)
            out,both=summary(sub,base,meta)
            stats.append(out)
            pairs.extend(matched(sub,base,both,meta,False))
        print(scene,[t["passed"] for t in stats[-7:]],dict(Counter(g.failure)))
    return stats,pairs

def cross_results(df):
    stats=[];pairs=[]
    assert len(df)==160 and (df.ms==NOM).all()
    assert (df.groupby("seed").initial_sha.nunique()==1).all()
    assert (df.groupby(["seed","mount"])[["session","first_scan"]].nunique()==1).all().all()
    assert (df.groupby(["seed","mount","method"]).plan_sha.nunique()==1).all()
    assert (df.groupby(["seed","mount","pose"]).job.nunique()==1).all()
    for (pose,mount),g in df.groupby(["pose","mount"]):
        def arm(k):
            h=g[g.method==k].sort_values("seed")
            assert tuple(h.seed)==lab.SEEDS and h.session.nunique()==5
            return h
        for name in lab.ARMS:
            meta=dict(pose=int(pose),mount=int(mount),method=name)
            row,_=summary(arm(name),arm("A"),meta)
            stats.append(row)
        for x,y in (("J","A"),("J","W"),("J","G"),("G","W")):
            meta=dict(pose=int(pose),mount=int(mount),a=x,b=y)
            v,b=arm(x),arm(y)
            _,same=summary(v,b,meta)
            pairs.extend(matched(v,b,same,meta,True))
        print(pose,mount,[(t["method"],t["passed"],t["min_reserve_s"]) for t in stats[-4:]])
    return stats,pairs

def run(a):
    key,groups=lab.registration(False)
    test=[q for q in groups if not a.cohort or q["cohort"]==a.cohort]
    df=pd.DataFrame([r for spec in test for r in examine(key,spec,not a.cohort)])
    assert not df.tag.duplicated().any() and df.released.dtype==bool
    queue=df[df.cohort=="queue"]
    cross=df[df.cohort=="cross"]
    if len(queue):g,p=queue_results(queue)
    if len(cross):u,v=cross_results(cross)
    if a.cohort:return
    assert len(df)==335 and df.reference.notna().sum()==25
    E.mkdir(exist_ok=True,parents=True)
    df.to_csv(E/"trials.csv",index=False)
    df[df.ok==0].to_csv(E/"failures.csv",index=False)
    for file,h in (("groups",g),("paired",p),("cross",u),("cross_paired",v)):table(E/(file+".csv"),h)
    write(E/"summary.json",dict(analysis=sha(__file__),design=sha(PLAN),n=len(df),bootstrap=vs.N_BOOT,
          queue_n=len(queue),cross_n=len(cross),reproduced=25,collision=int(df.collision.sum()),
          unreleased=int((~df.released).sum()),unsafe=int((df.safe==0).sum()),stale=int(df.stale_nonzero.sum()),
          failures=int(len(df)-df.ok.sum()),queue_ticks=int(df.queue_verified.sum()),
          files={p.name:sha(p) for p in E.glob("*.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cohort",choices=("queue","cross"),help="Check one cohort before linking the nominal anchors. No published results.")
    run(p.parse_args())
