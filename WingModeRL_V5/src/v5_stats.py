"""Paired route/initial-state/fit bootstrap. Script reads summaries only; v5_verify replays raw arrays."""
from __future__ import annotations
from functools import lru_cache
import math
from pathlib import Path
import numpy as np
import pandas as pd
from common import ROOT,sha,load,table,write
from wing_mj.v4.final_report import estimate,N_BOOT
from v5_batch import jobs,STAGES
from v5_prepare import THRESHOLDS

RNG=THRESHOLDS["bootstrap_seed"]
assert N_BOOT==THRESHOLDS["bootstrap"]==10000
V="V5-OMNI"
O="V5-OPT"
E="V5-EQUAL"
R="V5-RL"
P="PPO"
ORDER=[V,O,E,R,"Omni","Expert",P]
CORE=("P1","P3","P5")
NUMERIC=("elapsed_s","switches","no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s",
         "rapid_return_pairs","min_clearance_m","dense_rms_m","waypoint_max_m","request_to_event_s_sum",
         "steering_peak_deg_s","overshoot_m","max_constraint_deg")
QUALITY=("no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","rapid_return_pairs")
IDENTITY=["stage","tag","scene","profile","seed","method"]


def family(s):
    if s.startswith("P4100"):return P
    if s.startswith("V5-RL-"):return R
    return s


def clean_scalar(v):return not isinstance(v,(dict,list,tuple))
def refine(m):
    return dict(model=family(m["method"]),group=m["scene"].split("_")[0],floor_violation=int(m["min_clearance_m"]<.05),
          observed_max_deg=max((a["peak_deg"] for a in m["angles"] if "peak_deg" in a),default=None),
          reached_arrows=sum(a.get("reached",False) for a in m["angles"]),
          earliest_violated_peak_s=min((a["peak_s"] for a in m["angles"] if a.get("reason")=="angle"),default=None))


def collect(proto,results,folder,*,partial=False,stages=STAGES):
    lock=sha(proto/"matrix.lock.json")
    episodes,angles,turns,events,subsegments=[],[],[],[],[]
    for j in jobs(proto):
        if j["stage"] not in stages:continue
        jf=results/j["stage"]/(j["tag"]+".json")
        if partial and not jf.is_file():continue
        row=load(jf)
        assert row["protocol"]==lock and row["tag"]==j["tag"]
        m=row["metrics"]
        assert all(j[k]==m[k] for k in j)
        key={k:j[k] for k in IDENTITY}
        angles.extend(dict(**key,**a) for a in m["angles"])
        turns.extend(dict(**key,**a) for a in m["turns"])
        events.extend(dict(key,**a) for a in row["events"])
        subsegments.extend(dict(a,**key) for a in m["segments"])
        episodes.append(dict(**{k:v for k,v in m.items() if clean_scalar(v)},**refine(m),
                             trace_sha=row["trace_sha"],start_utc=row["started"],finish_utc=row["completed"]))
    for name,items in [("episodes",episodes),("intervals",angles),("turns",turns),("events",events),("legs",subsegments)]:
        table(folder/(name+".csv"),items)
    df=pd.DataFrame(episodes)
    assert not df.tag.duplicated().any()
    for field in ("initial_x","initial_y","initial_yaw_deg"):
        assert df.groupby(["stage","profile","scene","seed"])[field].nunique().max()==1
    return df


def save_csv(df,p):
    p.parent.mkdir(exist_ok=True,parents=True)
    df.to_csv(p,index=False,encoding="utf-8-sig",float_format="%.12g")


def summarize(g):
    h=g[g.ok==1]
    out=dict(attempts=len(g),passed=int(g.ok.sum()),success_pct=g.ok.mean()*100,initials=g[["scene","seed","profile"]].drop_duplicates().shape[0],
         all_native=int(g.native_success.sum()),original_accept=int(g.v4_engineering_ok.sum()),collisions=int(g.collision.sum()),
         protect=int(g.protect_stop.sum()),floor_breach=int(g.floor_violation.sum()),off_support=int(g.off_wing.sum()),
         timeouts=int(g.timeout.sum()),unreleased=int((~g.released).sum()),stale_commands=int(g.stale_nonzero.sum()),
         aborted=int(g.abort_reason.fillna("").ne("").sum()),angles=int(g.arrow_count.sum()),angles_passed=int(g.arrows_passed.sum()),
         mean_progress=g.progress.mean(),min_gap_mm=g.min_clearance_m.min()*1000,max_age_ms=g.age_max_ms.max(),
         rapid_returns_total=int(g.rapid_return_pairs.sum()),longest_hold_s=g.longest_hold_s.max(),
         average_all_s=g.elapsed_s.mean(),average_cap_s=g.strict_capped_s.mean(),
         iqm_capped_s=estimate(g.strict_capped_s.to_numpy(float),"iqm").item(),
         success_peak_angle_deg=h.observed_max_deg.max(),peak_angle_observed_deg=g.observed_max_deg.max(),
         success_max_pivot_mm=h.pivot_drift_m.max()*1000,success_pivot_radius_mm=h.pivot_radius_m.max()*1000,
         success_max_waypoint_mm=h.waypoint_max_m.max()*1000,success_max_ordered_gate_mm=h.gate_peak_m.max()*1000,
         success_frame_rms_mm=h.dense_rms_m.mean()*1000,success_peak_path_mm=h.dense_peak_m.max()*1000,
         any_rapid=int((g.rapid_return_pairs>0).sum()))
    for k in NUMERIC+("travelled_m","accel_rms_m_s2","goal_radius_m","goal_yaw_deg","hold_fraction","longest_still_s"):
        out["success_mean_"+k]=h[k].mean()
    for k in ("decisions","menu_multi","active_switches","multi_count","masked_proposals","controller_masked",
                "substituted","policy_anomaly_n","requests","ineffective_switches","ticks","over20_wall_n"):
        out["all_"+k]=int(g[k].sum())
    for k in ("decision_full_p95_ms","decision_p95_ms","onnx_p95_ms","obs_p95_ms","control_wall_p95_ms",
              "guard_p95_ms","worker_cpu_s","rtf","elapsed_wall_s","cpu_pct","peak_worker_MiB"):
        out["mean_"+k]=g[k].mean()
    return out


def groups(df,keys):
    return pd.DataFrame([dict(zip(keys,v),**summarize(g)) for v,g in df.groupby(keys,sort=False)])


def scopes(g):
    return {"all":g,"fixed":g[g.group!="P10"],"unseen":g[g.group=="P10"],"core":g[g.scene.isin(CORE)]}


@lru_cache(maxsize=5)
def weights(structure,k):
    """One row index per resampled unit. Sampling weights keep the 10k means memory bounded."""
    rng=np.random.default_rng(RNG)
    chunks=[]
    offset=0
    nroute=0
    size=None
    for name,count in structure:
        if name.startswith(("P10_","T10_")):
            nroute+=1
            if size is None:size=count
            assert size==count
            continue
        chunks.append(offset+rng.integers(count,size=(N_BOOT,count),dtype=np.int32))
        offset+=count
    if nroute:
        picks=rng.integers(nroute,size=(N_BOOT,nroute,1),dtype=np.int32)
        starts=rng.integers(size,size=(N_BOOT,nroute,size),dtype=np.int32)
        chunks.append(offset+(picks*size+starts).reshape(N_BOOT,-1))
        offset+=nroute*size
    idx=np.concatenate(chunks,axis=1)
    fit=rng.integers(k,size=(N_BOOT,1,k),dtype=np.int32)
    idx=(idx[:,:,None]*k+fit).reshape(N_BOOT,offset*k)
    width=offset*k
    linear=(idx+width*np.arange(N_BOOT,dtype=np.int32)[:,None]).ravel()
    counts=np.bincount(linear,minlength=N_BOOT*width).reshape(N_BOOT,width)
    return counts.astype(float)


def align(a,b):
    """Pair by route/start. The three actor fits, when present on both sides, are matched globally."""
    keys=["scene","seed"]
    assert all(x.groupby(keys).size().nunique()==1 for x in (a,b))
    na=a.fit.nunique()
    nb=b.fit.nunique()
    k=max(na,nb)
    if na==nb==k and k>1:
        keys+=["fit"]
        how="one_to_one"
    else:how="many_to_one" if nb==1 else "one_to_many"
    d=a.merge(b,on=keys,suffixes=("_a","_b"),validate=how,how="outer",indicator=True)
    assert (d._merge=="both").all()
    fit="fit" if "fit" in keys else "fit_a" if na>=nb else "fit_b"
    d=d.assign(random=d.scene.str.startswith(("P10_","T10_"))).sort_values(["random","scene","seed",fit])
    structure=tuple((s,int(len(g)//k)) for s,g in d.groupby("scene",sort=False))
    assert len(d)==sum(c for s,c in structure)*k
    return d,structure,k


def paired(a,b,scope,name_a,name_b,brief=False,legacy=False):
    d,structure,k=align(a,b)
    w=weights(structure,k)
    both=(d.ok_a&d.ok_b).to_numpy(bool)
    shared=dict(scope=scope,a=name_a,b=name_b,pairs=len(d),starts=len(d)//k,actor_fits=k,
        both=int(both.sum()),a_only=int(((d.ok_a==1)&(d.ok_b==0)).sum()),
        b_only=int(((d.ok_b==1)&(d.ok_a==0)).sum()),neither=int(((d.ok_a==0)&(d.ok_b==0)).sum()))
    defs=[("ok",False),("strict_capped_s",False)]
    if not brief:defs+= [(c,False) for c in ("native_success","switches","min_clearance_m","progress","slip_mean_m_s","rapid_return_pairs")]
    defs+=[(c,True) for c in (("elapsed_s","no_motion_s","jerk_rms_m_s3","switches","slip_mean_m_s","rapid_return_pairs","steering_total_deg")
             if brief else NUMERIC)]
    out=[]
    cols=[]
    for metric,cond in defs:
        if legacy and metric in ("dense_rms_m","steering_total_deg","max_constraint_deg"):continue
        if metric+"_a" not in d or metric+"_b" not in d:continue
        x=d[metric+"_a"].to_numpy(float)
        y=d[metric+"_b"].to_numpy(float)
        ok=np.isfinite(x)&np.isfinite(y)
        if cond:ok&=both
        if not ok.any():continue
        unit="native"
        if metric in ("ok","native_success","progress"):x=x*100;y=y*100;unit="pp"
        row=dict(**shared,subset="both" if cond else "all",metric=metric,unit=unit,finite=int(ok.sum()))
        out.append(row)
        cols.extend([ok.astype(float),np.where(ok,x,0.),np.where(ok,y,0.)])
    # Same weights for treatment and control. All quantities are means on the matched denominator.
    values=np.column_stack(cols)
    draws=w@values
    means=values.sum(0)
    for i,q in enumerate(out):
        n,x,y=means[3*i:3*i+3]
        den,l,r=draws[:,3*i:3*i+3].T
        valid=den>0
        ci=np.percentile(((l-r)[valid]/den[valid]),[2.5,97.5])
        rel=(r>1e-9)&valid
        ri=np.percentile(100*(l[rel]/r[rel]-1),[2.5,97.5]) if rel.any() else (None,None)
        q.update(mean_a=x/n,mean_b=y/n,delta=(x-y)/n,lower=ci[0],upper=ci[1],valid_draws=int(valid.sum()),
           change_pct=100*(x/y-1) if y>1e-9 else None,change_low_pct=ri[0],change_high_pct=ri[1],relative_draws=int(rel.sum()))
    return out


def compare(nominal):
    out=[]
    for label,g in scopes(nominal).items():
        for a,b in [(O,V),(E,V),(O,E),(R,V),(R,O),(R,P),(V,"Omni"),(V,"Expert"),(V,P),(P,"Expert"),(P,"Omni")]:
            out.extend(paired(g[g.model==a],g[g.model==b],label,a,b,brief=label=="core"))
    for label,g in nominal.groupby("group",sort=False):
        if label=="P10":continue
        for a,b in [(O,V),(E,V),(R,V),(V,"Omni"),(V,"Expert"),(V,P)]:
            out.extend(paired(g[g.model==a],g[g.model==b],label,a,b,brief=True))
    return pd.DataFrame(out)


def stress_pairs(df):
    out=[]
    for stage,ref in [("stress","D2p"),("sensing","D3")]:
        data=df[df.stage==stage]
        for method in [V,O]:
            h=data[data.model==method]
            for profile,g in h.groupby("profile",sort=False):
                if profile!=ref:
                    out.extend(paired(g,h[h.profile==ref],stage+"_"+method,profile,ref,brief=True))
        for profile,g in data.groupby("profile",sort=False):
            out.extend(paired(g[g.model==O],g[g.model==V],stage+"_"+profile,O,V,brief=True))
    return pd.DataFrame(out)


def legacy_comparison(df,proto,folder):
    """Match the original D2 engineering threshold, not V5's new signed-direction clause."""
    hist=ROOT/"tables/episodes.csv"
    old=pd.read_csv(hist,low_memory=False)
    old=old[old.profile_id.eq("D2")&old.stage.eq("ideal")].copy()
    old["model"]=old.method.map(family)
    g=df[df.stage=="regression"].copy()
    g["ok"]=g.v4_engineering_ok.astype(int)
    g["strict_capped_s"]=np.where(g.ok==1,g.elapsed_s,135.)
    meta=pd.read_csv(proto/"geometry.csv")
    different=set(meta[meta.changed_from_v4.astype(str)=="True"].scene)
    key=["scene","seed"]
    physical=old[old.method=="Omni"].copy()
    equal=physical[(physical.alias==0)&~physical.scene.isin(different)]
    ref=g[g.model==V].merge(physical,on=key,validate="one_to_one",how="outer",suffixes=("_v","_old"),indicator=True)
    assert (ref._merge=="both").all()
    ref["same_knots"]=~ref.scene.isin(different)
    ref["paired"]=ref.same_knots&(ref.alias==0)
    for k in ("initial_x","initial_y","initial_yaw_deg"):
        assert np.max(np.abs(ref.loc[ref.paired,k+"_v"]-ref.loc[ref.paired,k+"_old"]))<1.e-8
    save_csv(ref[key+["same_knots","alias","paired","ok_v","ok_old","tag_v","tag_old"]],folder/"legacy_pairs.csv")
    g=g.merge(equal[key],on=key,validate="many_to_one")
    old=old.merge(equal[key],on=key,validate="many_to_one")
    out=[]
    for name,cond in (("matched",lambda d:np.ones(len(d),bool)),("random",lambda d:d.scene.str.startswith("T10_")),
                      ("fixed",lambda d:~d.scene.str.startswith("T10_"))):
        for b in ["Omni","Expert",P,"B3"]:
            a=g[g.model.eq(V)&cond(g)]
            ref=old[old.model.eq(b)&cond(old)]
            out.extend(paired(a,ref,"T_"+name,V,b,legacy=True))
    save_csv(pd.DataFrame(out),folder/"legacy_bootstrap.csv")
    cols=["scene","model","kind","ok","elapsed_s","min_clearance_m"]
    summary=pd.concat([old[cols],g[cols]]).groupby(["scene","model","kind"],as_index=False,sort=False).agg(attempts=("ok","size"),
        passed=("ok","sum"),mean_s=("elapsed_s","mean"),min_gap_m=("min_clearance_m","min"))
    save_csv(summary,folder/"legacy_by_scene.csv")
    write(folder/"legacy_identity.json",dict(source=str(hist),sha256=sha(hist),exclusions=sorted(different),
          historical=len(physical),aliases=int(physical.alias.sum()),eligible=len(equal)))


def recommendation(n,paired_results):
    """No lost successes, no new safety incident; improvement >=10%, without a clear decline."""
    omni=n[n.model==V]
    opt=n[n.model==O]
    c=paired_results
    mask=(c.a==O)&(c.b==V)&(c.scope=="all")
    pairs=c[mask&(c.subset=="both")].set_index("metric")
    lost=int(c[mask&c.metric.eq("ok")].iloc[0].b_only)
    worse=[m for m in QUALITY if m in pairs.index and pairs.loc[m,"lower"]>1e-8]
    better=[m for m in (*QUALITY,"elapsed_s") if m in pairs.index and pairs.loc[m,"change_pct"]<=-10 and pairs.loc[m,"upper"]<0]
    h=opt.merge(omni,on=["scene","seed"],suffixes=("_a","_b"))
    new_unsafe=int(((h.safe_a==0)&(h.safe_b==1)).sum())
    return dict(lost=lost,additional_unsafe=new_unsafe,clear_declines=worse,improvements=better,
          promote=bool(not lost and not new_unsafe and not worse and better))
