"""Post-run range audit. Recast only the triplet of missing returns causing a terminal abort.
All rays use the same horizontal slice and directions as the local scan simulator.
"""
from functools import lru_cache
import numpy as np
from common import load,sha,table
from scenes import fixture
from sensing import ranges,RAY_ANGLES
from wing_mj.v3.route import wrap
from v5_batch import jobs
from v5_exam import series
from v5_task import Y
from v5_prepare import PROTOCOL,verify


def inspect(proto,results,folder):
    config=load(proto/"profiles.json")
    rows=[]
    probes=[]
    @lru_cache(maxsize=4)
    def edges(name):
        return fixture(load(proto/name)).segments
    for j in jobs(proto):
        if j["stage"]!="sensing":continue
        path=results/"sensing"/j["tag"]
        m=load(path.with_suffix(".json"))
        assert sha(path.with_suffix(".npz"))==m["trace_sha"]
        p=config[j["profile"]]
        radius=p.get("range_m",1.7)
        allowed=np.abs(wrap(RAY_ANGLES))>=np.radians(p.get("blind_deg",0))/2.
        muted=p.get("omit_returns",False)
        m=m["metrics"]
        with np.load(path.with_suffix(".npz")) as t:
            tm=t["scan_time"]
            meas=t["scan_range"]
            valid=np.isfinite(meas)
            active=np.where(tm<=m.get("abort_at_s",m["elapsed_s"])+1.e-8)[0] if m.get("abort_at_s") is not None else np.arange(len(tm))
            count=valid.sum(axis=1)
            empty=count==0
            assert len(active)>0 and valid.shape[1]==720
            missing=np.flatnonzero(empty[2:]&empty[1:-1]&empty[:-2])+2
            row=dict(tag=j["tag"],scene=j["scene"],method=j["method"],profile=j["profile"],seed=j["seed"],
                ok=m["ok"],failure=m["failure"],aborted=m["abort_reason"]=="scan_unavailable",
                radius_m=radius,blind_deg=p.get("blind_deg",0),forced_missing=muted,frames=len(tm),
                observed_before_or_at_trigger=len(active),empty_count=int(empty[active].sum()),
                any_return_pct=float(100*np.mean(~empty[active])),
                beam_finite_pct=float(100*valid[active].mean()),released=m["released"])
            if row["aborted"]:
                abort=m["abort_at_s"]
                k=missing[0]
                assert abs(tm[k]-abort)<1.e-6
                times,poses=series(t)
                same_world=edges(j["source"])
                minima=[]
                for i in range(k-2,k+1):
                    frame_s=tm[i]
                    ix=round(frame_s*1000)
                    assert abs(times[ix]-frame_s)<1.e-6
                    v=poses[ix]
                    geom=ranges(v,same_world)
                    nearest=float(geom[allowed].min())
                    visible=int(((geom<=radius)&allowed).sum())
                    n=int(count[i])
                    assert n==0
                    if not muted:assert visible==0
                    minima.append(nearest)
                    probes.append(dict(tag=j["tag"],t_s=frame_s,x=v[0],y=v[1],theta=v[2],
                            range_m=radius,emitted=not muted,recorded_finite=n,
                            geometric_beam_hits=visible,closest_ray_m=nearest))
                row.update(trigger_s=abort,closest_ray_m=min(minima),cause="forced_missing" if muted else "range_empty")
            rows.append(row)
    table(folder/"scan_availability.csv",rows)
    table(folder/"scan_triplets.csv",probes)
    print("D3 scans",len(rows),"recast",len(probes),"triggered without forced loss",
          sum(r.get("cause")=="range_empty" for r in rows))
    return rows


if __name__=="__main__":
    verify(PROTOCOL)
    inspect(PROTOCOL,Y/"results",Y/"tables")
