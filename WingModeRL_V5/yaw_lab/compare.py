"""Paired comparisons. The independent sampling unit is a route and/or a shared initial seed."""
import argparse
import csv
import itertools
import json
import math
from collections import Counter,defaultdict
from statistics import mean
from diagnose import extra_evidence
import zlib
import numpy as np

from common import load,sha,table,write
from registry import REG,LAB,STAGES,MODES,validate

E=LAB/"evidence"
N=10000
SEED=4782851
ORDER=(*MODES,"Fwarm")
QUALITY=("elapsed_s","no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","dense_rms_m","clearance_mm",
         "goal_yaw_deg","waypoint_max_m","switches","rapid_return_pairs")
FLOATS=("signed_injection_deg","bias_median_deg","first_arrow_m","first_arrow_s","first_fit_s","estimate_deg",
        "xy_rms_mm","xy_max_mm","observed_max_deg","goal_yaw_deg","goal_radius_m","clearance_mm","clearance_lt69_s",
        "elapsed_s","no_motion_s","jerk_rms_m_s3","guard_block_s","guard_scaled_s","estimate_abs_max_deg","post_median_deg")
LIST=("seed","tag","scene","method","ok","failure","arrow_count","arrows_passed","timeout","fit_count",
      "protect_stop","released","native_success","xy_visited","directed_ok","gates_verified","safe",*FLOATS)

def convert(v):
    if v in ("",None):return None
    if v in ("True","False"):return v=="True"
    try:
        if v.isdigit():return int(v)
        return float(v)
    except ValueError:return v

def clean(r):
    return {k:(round(v,7) if isinstance(v,float) else v) for k,v in r.items()}

def read(p):
    with p.open(encoding="utf-8-sig",newline="") as f:
        return [{k:convert(v) for k,v in line.items()} for line in csv.DictReader(f)]

def avg(rows,k):
    a=[r[k] for r in rows if r[k] is not None]
    return mean(a) if a else None

def summary(group,method,rows):
    ok=[r for r in rows if r["ok"]]
    anomalies=Counter(r["failure"] for r in rows if not r["ok"])
    return clean(dict(group=group,method=method,n=len(rows),routes=len(set(r["scene"] for r in rows)),
        passed=len(ok),fraction=len(ok)/len(rows),safety_fails=sum(not r["safe"] for r in rows),
        timed_out=sum(r["timeout"] for r in rows),collision=sum(r["collision"] for r in rows),
        stops=sum(r["protect_stop"] for r in rows),released=sum(r["released"] for r in rows),
        stale_nonzero=sum(r["stale_nonzero"] for r in rows),age_max_ms=max(r["age_max_ms"] for r in rows),
        gap_min_mm=min(r["clearance_mm"] for r in rows),lt69_s=sum(r["clearance_lt69_s"] for r in rows),
        guard_block_s=sum(r["guard_block_s"] for r in rows),guard_scaled_s=sum(r["guard_scaled_s"] for r in rows),
        xy_complete=sum(r["xy_visited"] for r in rows),xy_rms_mm=avg(rows,"xy_rms_mm"),
        arrow_miss=sum(not r["intervals_ok"] for r in rows),violated=sum(r["violation_any"] for r in rows),
        fit_started=sum(r["first_fit_s"] is not None for r in rows),first_fit_s=avg(rows,"first_fit_s"),
        raw_rms_deg=avg(rows,"yaw_rms_before_deg"),used_rms_deg=avg(rows,"yaw_rms_used_deg"),
        peak_estimate_deg=max(r["estimate_abs_max_deg"] for r in rows),
        goal_mean_deg=avg(rows,"goal_yaw_deg"),abs_residual_deg=mean(abs(r["post_median_deg"]) for r in rows),
        strict_cap_mean_s=avg(rows,"strict_capped_s"),
        **{"passed_"+k:avg(ok,k) for k in QUALITY},
        failures=" ".join(f"{k}={v}" for k,v in sorted(anomalies.items()))))

def joint_weights(group,rows,n=N):
    """Crossed bootstrap. Initial-condition draws stay shared across every route on which they recur."""
    rng=np.random.default_rng([SEED,zlib.crc32(group.encode())])
    w=np.ones((n,len(rows)),dtype=np.int16)
    by_route=defaultdict(list)
    for i,r in enumerate(rows):by_route[r["scene"]].append(i)
    families=defaultdict(list)
    for name,ix in by_route.items():
        seeds=tuple(sorted(rows[i]["seed"] for i in ix))
        assert len(seeds)==len(set(seeds))
        families[seeds].extend(ix)
    for seeds,ix in families.items():
        draw=rng.multinomial(len(seeds),np.ones(len(seeds))/len(seeds),size=n)
        w[:,ix]=draw[:,[seeds.index(rows[i]["seed"]) for i in ix]]
    if group=="unseen":
        ids=list(by_route)
        assert len(ids)==30 and len(families)==1
        cluster=rng.multinomial(len(ids),np.ones(len(ids))/len(ids),size=n)
        w*=cluster[:,[ids.index(r["scene"]) for r in rows]].astype(w.dtype)
    assert np.all(w.sum(axis=1)==len(rows))
    return w.astype(float)

def compare(group,sets,left,right):
    a,b=sets[left],sets[right]
    assert [x["match_key"] for x in a]==[x["match_key"] for x in b]
    assert all(x["initial_sha"]==y["initial_sha"] and x["signed_injection_deg"]==y["signed_injection_deg"] for x,y in zip(a,b))
    win=sum(not x["ok"] and y["ok"] for x,y in zip(a,b))
    lose=sum(x["ok"] and not y["ok"] for x,y in zip(a,b))
    common=np.array([bool(x["ok"] and y["ok"]) for x,y in zip(a,b)])
    w=joint_weights(group,a)
    for k in ("ok","strict_capped_s",*QUALITY):
        valid=np.ones(len(a),bool) if k in ("ok","strict_capped_s") else common
        x=np.array([r[k] for r in a],float)[valid]
        y=np.array([r[k] for r in b],float)[valid]
        if not len(x):continue
        assert np.isfinite(x).all() and np.isfinite(y).all(),(group,left,right,k)
        scale=100 if k=="ok" else 1.
        d=(y-x)*scale
        weight=w[:,valid]
        mass=weight.sum(axis=1)
        draws=(weight@d)[mass>0]/mass[mass>0]
        lo,hi=np.percentile(draws,[2.5,97.5])
        yield clean(dict(group=group,source=left,variant=right,metric=("success_pp" if k=="ok" else k),
            matched=len(a),paired_pass=int(common.sum()),gained=win,lost=lose,n=len(x),mean_source=float(x.mean()*scale),
            mean_variant=float(y.mean()*scale),delta=float(d.mean()),low=float(lo),high=float(hi),
            valid_boot=len(draws),reps=N,paired_scope="all" if k in ("ok","strict_capped_s") else "both_passed"))

def get_groups(all_rows):
    groups=defaultdict(list)
    for r in all_rows:
        stage=r["stage"]
        if stage in ("constant","challenge"):groups[r["profile"]].append(r)
        else:groups[stage].append(r)
        if stage=="early":groups["start" if r["scene"] in ("P3","P5","P6") else "lead"].append(r)
    return groups

def main(partial):
    lock=validate()
    trials=[]
    keys={}
    for stage in STAGES:
        p=E/(stage+".csv")
        if partial and not p.with_suffix(".json").exists():continue
        meta=load(p.with_suffix(".json"))
        assert meta["hash"]==sha(p) and lock==meta["lock"]
        rows=read(p)
        expected=[j for j in load(REG/"schedule.json") if j["stage"]==stage]
        assert len(rows)==meta["n"]==len(expected)
        assert [r["tag"] for r in rows]==[j["tag"] for j in expected]
        assert all(r["stage"]==stage and r["truth_period_ms"]==1 for r in rows)
        keys[stage]=meta
        trials.extend(rows)
    assert len({r["tag"] for r in trials})==len(trials)
    samples=[{k:r[k] for k in LIST} for r in trials if r["stage"]=="replication"]
    checks={r["scene"]+"__"+str(r["seed"]):r for r in read(E/"yaw3_original.csv")}
    for r in samples:
        if r["method"]!="base":continue
        o=checks[r["scene"]+"__"+str(r["seed"])]
        assert r["failure"]==o["failure"] and r["ok"]==o["ok"]
        for k in ("final_position_pass","final_stopped","final_yaw_pass","first_excess_sample_s","last_true_yaw_max_deg","final_public_yaw_deg"):
            r[k]=o[k]
    summary_rows=[]
    contrast=[]
    scene_rows=[]
    for g,rs in get_groups(trials).items():
        sets={k:sorted([r for r in rs if r["method"]==k],key=lambda r:r["match_key"]) for k in ORDER if any(r["method"]==k for r in rs)}
        for k,rows in sets.items():
            rec=summary(g,k,rows)
            summary_rows.append(rec)
            for name,rr in itertools.groupby(rows,key=lambda r:r["scene"]):
                if g not in ("start","lead"):scene_rows.append(dict(scene=name,**summary(g,k,list(rr))))
        for l,r in itertools.combinations(sets.keys(),2):
            if l=="base" or (l,r) in (("C","F"),("Ccmd","C"),("smooth","F"),("F","Fwarm")):
                contrast.extend(compare(g,sets,l,r))
        print(g,", ".join(f"{k} {sum(r['ok'] for r in rows)}/{len(rows)}" for k,rows in sets.items()))
    table(E/"groups.csv",summary_rows)
    table(E/"by_scene.csv",scene_rows)
    table(E/"paired.csv",contrast)
    table(E/"failures.csv",[r for r in trials if not r["ok"]])
    reasons=Counter(r["failure"] for r in trials if not r["ok"])
    info=dict(stages=keys,total=len(trials),source=lock,complete=len(keys)==len(STAGES),
              counts_by_failure=dict(reasons),modes=dict(Counter(r["mode"] for r in trials)),
              bootstrap_seed=SEED,reps=N,samples=sum(r["truth_samples"] for r in keys.values()))
    write(E/"summary.json",info)
    slim=[clean(r) for r in samples]
    app=dict(info=info,rep=slim,summary=summary_rows,baseline=load(E/"baseline.json"),
        paired=[r for r in contrast if r["metric"]=="success_pp" or
            (r["group"]=="replication" and r["source"]=="C" and r["variant"]=="F")])
    # Build one compact index for the optional local operator console. Files are
    # named by a fixed key from the two manifests. Never take filesystem paths from a browser.
    catalog=list(trials)
    if "early" in keys:
        extra_evidence()
        app["diagnostics"]=load(E/"diagnose.json")
    if "challenge" in keys:
        from mechanism import measure
        measure()
        app["mechanism"]=load(E/"mechanism.json")
    if (E/"sync_summary.json").exists():
        from supplement import verify as check_extension
        sync=load(E/"sync_summary.json")
        assert sha(E/"sync_trials.csv")==sync["hash"] and sync["lock"]==check_extension()
        additions=[row for row in read(E/"sync_trials.csv") if row["source"]=="followup"]
        assert len(additions)==sync["runs"]
        catalog+=additions
        app["sync"]=sync
    assert len({row["tag"] for row in catalog})==len(catalog)
    def rounded(v,n=3):return round(v,n) if v is not None else None
    app["records"]=[[row["stage"],row["tag"],row["failure"],rounded(row["elapsed_s"]),rounded(row["observed_max_deg"],5),
         rounded(row["clearance_mm"]),rounded(row["guard_block_s"]),rounded(row["first_fit_s"]),
         rounded(row["prior_deg"]),rounded(row["first_arrow_s"]),rounded(row["signed_injection_deg"]),
         rounded(row["age_max_ms"]),rounded(row["bias_median_deg"]),rounded(row["post_median_deg"])] for row in catalog]
    (LAB/"summary.js").write_text("window.results="+json.dumps(app,allow_nan=False,separators=(",",":"))+";\n")
    print("Evidence",len(trials),info["modes"],"raw time steps",info["samples"])

if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--partial",action="store_true",help="Only for local UI development")
    main(a.parse_args().partial)
