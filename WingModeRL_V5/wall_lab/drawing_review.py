"""Use frozen V5 two-way bootstrap and keep all D2 outcomes separate from the wall cohorts."""
from collections import Counter
import numpy as np
import pandas as pd
from common import load,write,sha,table
from v5_stats import paired,N_BOOT,CORE
import drawing_check as d
from drawing_check import E,PLUS,ORIG,EXTRA

def by_group(g):
    ok=g[g.ok==1]
    def peak(col,mult=1.):
        a=ok[col].dropna()
        return float(a.max()*mult) if len(a) else None
    return dict(n=len(g),passed=int(g.ok.sum()),rate=100*g.ok.mean(),
       routes=g.scene.nunique(),core_n=int(g.scene.isin(CORE).sum()),
       core_pass=int(g[g.scene.isin(CORE)].ok.sum()),unreleased=int((~g.released).sum()),
       collisions=int(g.collision.sum()),unsafe=int((g.safe==0).sum()),
       stale_nonzero=int(g.stale_nonzero.sum()),min_mm=1000*g.min_clearance_m.min(),
       timeouts=int(g.timeout.sum()),rapid_return=int(g.rapid_return_pairs.sum()),
       worst_passed_angle_deg=peak("max_constraint_deg"),worst_waypoint_mm=peak("waypoint_max_m",1000),
       worst_center_drift_mm=peak("pivot_drift_m",1000),worst_center_radius_mm=peak("pivot_radius_m",1000),
       passed_rms_mm=ok.dense_rms_m.mean()*1000,passed_rms_peak_mm=peak("dense_rms_m",1000),
       modified=int(g.planned.sum()),extra_turns=int(g.extra_turns.sum()),
       passed_s=ok.elapsed_s.mean(),capped_s=g.strict_capped_s.mean(),
       failures=" ".join(f"{k}={v}" for k,v in sorted(Counter(g[g.ok==0].failure).items())))

def review():
    key=d.verify()
    r=load(E/"verification.json")
    assert r["lock"]==key and all(sha(E/k)==v for k,v in r["files"].items())
    records=pd.read_csv(E/"trials.csv",low_memory=False)
    assert len(records)==1660 and not records.tag.duplicated().any()
    assert records.released.dtype==bool
    q=pd.read_csv(E/"pairs.csv")
    assert len(q)==830 and not q.tag.duplicated().any()
    out=[]
    stats=[]
    routes=[]
    for stage,n in [("nominal",240),("regression",290),(EXTRA,300)]:
        g=records[records.stage==stage]
        assert len(g)==2*n and g["profile"].eq("D2").all()
        a,b=(g[g.method==m] for m in (PLUS,ORIG))
        matched=a.merge(b,on=["scene","seed"],validate="one_to_one",suffixes=("_a","_b"))
        assert len(matched)==n
        truth=q[q.stage==stage].set_index(["scene","seed"])
        ordered=truth.reindex(pd.MultiIndex.from_frame(matched[["scene","seed"]]))
        assert np.array_equal(ordered.delta,matched.ok_a-matched.ok_b)
        assert np.array_equal(ordered.same_physics,matched.physical_sha_a==matched.physical_sha_b)
        for name,subset in ((PLUS,a),(ORIG,b)):
            result=dict(stage=stage,method=name,**by_group(subset))
            stats.append(result)
            print(stage,name,result["passed"],result["unreleased"],result["failures"],result["passed_rms_mm"])
            for tag,s in subset.groupby("scene"):routes.append(dict(stage=stage,method=name,scene=tag,**by_group(s)))
        out.extend(paired(a,b,stage,PLUS,ORIG))
    table(E/"paired.csv",out)
    table(E/"groups.csv",stats)
    table(E/"by_route.csv",routes)
    summary=dict(lock=key,bootstrap=N_BOOT,denominators=dict(Counter(q.stage)),same_physics=int(q.same_physics.sum()),
        rejected=len(d.refusals()),groups=stats,success_pp=[x for x in out if x["metric"]=="ok"],
        files={v.name:sha(v) for v in E.glob("*.csv")})
    write(E/"summary.json",summary)
    print(summary["success_pp"])

if __name__=="__main__":review()
