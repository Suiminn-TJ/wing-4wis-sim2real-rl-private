"""Summaries stratified by the exact drawing and control law. All starts, including protection events."""
from collections import Counter
import numpy as np
import pandas as pd
import v5_stats as vs
from common import sha,write,table,load
from steering_delay import BASE,CORE,DURATIONS,NOM

E=BASE/"evidence"
TIME=("elapsed_s","no_motion_s","xy_still_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","dense_rms_m")
FULL=("ok","strict_capped_s","servo_changes","servo_standstill_wait_s","servo_adjust_s","servo_limit_occupied_s")

def interval(key,a,b,mask,weights):
    count=int(mask.sum())
    x=a[key].to_numpy(dtype=float)[mask]
    y=b[key].to_numpy(dtype=float)[mask]
    assert np.isfinite(x).all() and np.isfinite(y).all()
    delta=x-y
    w=weights[:,mask]
    denom=w.sum(axis=1)
    draw=denom>0
    out=dict(pairs=len(mask),included=count,metric=key,valid_draws=int(draw.sum()))
    if not count:return dict(out,mean=None,reference=None,delta=None,low=None,high=None)
    boot=(w[draw]@delta)/denom[draw]
    lo,hi=np.quantile(boot,[.025,.975])
    return dict(out,mean=float(x.mean()),reference=float(y.mean()),delta=float(delta.mean()),low=float(lo),high=float(hi))

def evaluate():
    src=load(E/"source.json")
    assert src["design"]==sha(BASE/"design.json") and src["trials"]==sha(E/"trials.csv")
    assert src["failures"]==sha(E/"failures.csv")
    v=pd.read_csv(E/"trials.csv")
    assert len(v)==src["rows"]==385 and not v.tag.duplicated().any()
    assert (v.servo_bad==0).all() and (v.study==src["design"]).all()
    assert (v.groupby("prior")[["initial","plan","first_scan","seed","base_evidence"]].nunique()==1).all().all()
    assert (v.groupby("prior").size()==len(DURATIONS)).all() and v.prior.nunique()==55
    assert v.released.dtype==bool
    stats=[];pairs=[]
    for (scene,model),g in v.groupby(["scene","method"],sort=False):
        def block(delay):
            h=g[g.ms==delay].sort_values("seed")
            assert h.seed.nunique()==len(h)==(10 if scene in CORE else 5)
            return h
        base=block(NOM)
        # Each drawing is kept separate, no inference over new routes from these challenge cases.
        boot=vs.weights((("fixed",len(base)),),1)
        verdict=[]
        for ms in DURATIONS:
            h=block(ms)
            assert np.array_equal(base.prior,h.prior)
            same=((h.ok.to_numpy()==1)&(base.ok.to_numpy()==1))
            fields=dict(scene=scene,method=model,ms=ms)
            flags=dict(passed=int(h.ok.sum()),n=len(h),both=int(same.sum()),lost=int(base.ok.sum()-same.sum()),
                gained=int(h.ok.sum()-same.sum()),collisions=int(h.collision.sum()),unsafe=int((h.safe==0).sum()),
                stale=int(h.stale_nonzero.sum()),unreleased=int((~h.released).sum()),
                failures=" ".join(f"{name}={n}" for name,n in Counter(h[h.ok==0].failure).items()))
            verdict.append(flags["passed"])
            z=h[h.ok==1]
            record=dict(**fields,**flags,
                min_clearance_mm=1000*float(h.min_clearance_m.min()),max_required_deg=float(h.max_constraint_deg.max()) if h.max_constraint_deg.notna().any() else None,
                verified=int(h.servo_verified.sum()),pipeline_ticks=int(h.queue_verified.sum()))
            for k in TIME+FULL:
                matches=k in TIME
                mask=same if matches else np.ones(len(h),bool)
                row=interval(k,h,base,mask,boot)
                pairs.append(dict(**fields,subset="both" if matches else "all",**row))
                record["mean_"+k]=float(z[k].mean()) if matches and len(z) else None if matches else float(h[k].mean())
            stats.append(record)
        print(scene,model,verdict,sorted(Counter(g[g.ok==0].failure).items()))
    assert len(stats)==49 and len(pairs)==49*(len(TIME)+len(FULL))
    table(E/"groups.csv",stats)
    table(E/"paired.csv",pairs)
    write(E/"summary.json",dict(code=sha(__file__),source=sha(E/"source.json"),files={p.name:sha(p) for p in E.glob("*.csv")},
            n=len(v),failures=int(len(v)-v.ok.sum()),unreleased=int((~v.released).sum()),queue_ticks=int(v.queue_verified.sum()),
            collision=int(v.collision.sum()),unsafe=int((v.safe==0).sum()),stale=int(v.stale_nonzero.sum()),
            boot=vs.N_BOOT,meaning="Separate curves, no pooling. Reference 60 ms in each named drawing. 10000 paired draws of the observed starts conditional on their corresponding calibration. Seven samples of a steering FIFO, not a continuous or real-world delay bound. Small denominators and reuse of the same two inspection routes preclude population claims. A degenerate interval for a perfect or failed group does not identify the population risk."))

if __name__=="__main__":evaluate()
