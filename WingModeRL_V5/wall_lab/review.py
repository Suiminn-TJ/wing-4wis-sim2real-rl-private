"""Pre-specified matched analysis. Fixed named examples are not pooled with unseen route draws."""
from collections import defaultdict,Counter
from statistics import mean
from unittest.mock import patch
import zlib
import numpy as np
from common import load,table,write,sha
import compare as base
from plan_wall import SPEC,E,STRESS,ADDED,SHARED,verify
from compare import read,avg,summary,clean

def session_weights(name,rows,n=10000):
    """All routes share the same first five seeds. Difficult routes also share a second batch of five."""
    rng=np.random.default_rng([base.SEED,zlib.crc32(name.encode())])
    ids=np.array([r["seed"] for r in rows])
    w=np.zeros((n,len(rows)))
    for group in sorted(set((ids//100)*100)):
        active=(ids//100==group//100)
        seq=sorted(set(ids[active]))
        for first in range(0,len(seq),5):
            keys=seq[first:first+5]
            ix=np.flatnonzero(np.isin(ids,keys))
            d=rng.multinomial(len(keys),[1./len(keys)]*len(keys),size=n)
            w[:,ix]=d[:,[keys.index(ids[k]) for k in ix]]
    assert np.all(w.sum(axis=1)==len(rows)),name
    return w

# Capture the upstream function before installing the local named-task weighting rule.
original=base.joint_weights

def weights(name,rows,n=10000):
    if name.startswith("fresh_"):return original("unseen",rows,n)
    return session_weights(name,rows,n)

def subgroup(g,m,rows):
    z=summary(g,m,rows)
    passed=[x for x in rows if x["ok"]]
    restricted=[x["observed_max_deg"] for x in passed if x["observed_max_deg"] is not None]
    scans=[x for x in rows if x.get("frames")]
    def mm(key):
        return max((x[key] for x in passed if x[key] is not None),default=0)*1000 if any(x[key] is not None for x in passed) else None
    z.update(no_handover=len(rows)-z["released"],aborts=sum(bool(x["abort_reason"]) for x in rows),
       worst_passed_peak_deg=max(restricted,default=None),passed_waypoint_peak_mm=mm("waypoint_max_m"),
       passed_center_peak_mm=mm("pivot_drift_m"),passed_xy_peak_mm=mm("dense_peak_m"),
       passed_rms_under20=sum(x["dense_rms_m"]<=.020 for x in passed),
       failed_gt3deg=sum(x["violation_any"] and not x["ok"] for x in rows),
       max_xy_mm=max(x["used_xy_peak_mm"] for x in rows),used_xy_rms_mm=avg(rows,"used_xy_rms_mm"),
       raw_xy_rms_mm=avg(rows,"raw_xy_rms_mm"),observed_max_deg=max((x["observed_max_deg"] for x in rows if x["observed_max_deg"] is not None),default=None),
       stop_delay_s=max((x["abort_release_s"] for x in rows if x["released"] and x["abort_release_s"] is not None),default=None),
       host_mean_tick_ms=avg(scans,"wall_tick_ms"),host_mean_p95_scan_ms=avg(scans,"scan_fit_ms_p95"),
       overlap_runs=sum(x["relative_scans"]>0 for x in scans),frames=sum(x["frames"] for x in scans),
       bad_scans=sum(x["unusable_scans"] for x in scans),crosschecks=sum(x["relative_scans"] for x in scans),
       empty_scans=sum(x["empty_scans"] for x in scans),anchor_scans=sum(x["anchor_scans"] for x in scans))
    return clean(z)

def pairs(name,source,candidate,left,right):
    def keyed(rows):
        d={(x["scene"],x["seed"]):x for x in rows}
        assert len(d)==len(rows)
        return d
    a,b=keyed(source),keyed(candidate)
    common=sorted(a.keys()&b.keys())
    assert len(common)==min(len(a),len(b)) and common
    def group(d):return [dict(d[k],match_key=str(k)) for k in common]
    with patch.object(base,"joint_weights",weights):
        return list(base.compare(name,{left:group(a),right:group(b)},left,right))

def analyze(data,dest):
    groups=defaultdict(lambda:defaultdict(list))
    byname=defaultdict(list)
    for x in data:
        groups[x["profile"]][x["method"]].append(x)
        byname[(x["profile"],x["scene"],x["method"])].append(x)
    rows=[]
    delta=[]
    for group,sets in groups.items():
        for m,items in sets.items():
            z=subgroup(group,m,items)
            rows.append(z)
            print(group,m,z["passed"],"/",z["n"],"end-owner",z["no_handover"],z["failures"])
        if "H" in sets:
            for a in sets:
                if a!="H":delta+=pairs(group,sets[a],sets["H"],a,"H")
            # Joint dynamics change the settling-state bytes. Keep only same-configuration pairings.
            if group in STRESS and group!="joint" and "typical" in groups:
                delta+=pairs(group,groups["typical"]["H"],sets["H"],"H-typical","H")
    table(dest/"groups.csv",rows)
    table(dest/"by_route.csv",[dict(subgroup(g,m,r),scene=n) for (g,n,m),r in byname.items()])
    table(dest/"paired.csv",delta)
    write(dest/"summary.json",dict(trials_sha=sha(dest/"trials.csv"),groups=rows,episodes=len(data),
        comparisons=[r for r in delta if r["metric"]=="success_pp"],
        basis="10,000 paired bootstrap replicates. Both successful only for motion quality. No recovery counted as task success."))

if __name__=="__main__":
    meta=load(E/"verification.json")
    assert verify()==meta["lock"] and sha(E/"trials.csv")==meta["sha"]
    data=read(E/"trials.csv")
    assert len(data)==meta["n"]==load(SPEC/"lock.json")["total"]
    analyze(data,E)
