"""Generate the trial table, paired analyses and reusable user-facing research materials."""
from __future__ import annotations
import argparse,sys,time
from pathlib import Path
import numpy as np
import pandas as pd
from common import load,write,table,sha,ROOT
from v5_task import Y
from v5_prepare import PROTOCOL,verify
from v5_batch import STAGES,jobs
from v5_stats import (V,O,E,R,P,CORE,QUALITY,ORDER,IDENTITY,THRESHOLDS,collect,groups,
                      compare,legacy_comparison,stress_pairs,save_csv,recommendation,scopes,summarize)


def diagnose(df):
    """A failure can have several observations. Do not infer unobservable causes from a terminal label."""
    basekeys=["scene","method","seed"]
    match=df[df.profile.isin(["D2","D2p","D3"])].set_index(basekeys+["profile"])
    def diagnosis(m):
        info=[]
        if m.collision:info.append("碰撞")
        if m.floor_violation:info.append("净空低于 50 mm")
        if m.protect_stop:info.append("保护预停")
        if m.off_wing:info.append("越出支撑")
        if m.abort_reason:info.append({"stale_pose":"位姿超龄，发起交权","scan_unavailable":"连续丢失扫描，发起交权"}.get(m.abort_reason,m.abort_reason))
        if m.stale_nonzero:info.append("超龄后仍有非零保护命令")
        if m.age_over_200_s>0:info.append("出现大于 200 ms 的观测")
        if not m.released:info.append("终帧未确认空闲交权")
        if m.timeout:info.append("耗尽 135 s" if m.cap_timeout else "进度超时")
        if m.longest_still_s>3:info.append("连续近静止超 3 s")
        if m.longest_discretionary_hold_s>=2:info.append("有选择的 HOLD 达 2 s")
        if m.rapid_return_pairs:info.append("发生快速往返换模")
        if m.guard_block_s>=1:info.append("保护阻断请求累计达 1 s")
        if not m.fixed_ok:info.append("固定航向违约")
        if m.failure=="signed_spin":info.append("有向旋转独立检查失败")
        elif not m.directed_ok and m.spin_count:info.append("未验证全部有向转动")
        if m.observed_max_deg>3+1.e-8:info.append("有观测区间角差越限")
        if m.reached_arrows<m.arrow_count:info.append("未完整验证所有姿态区")
        if not m.ordered or not m.gates_verified:info.append("未按序验证整条路径")
        if m.native_success:info.append("原生成功未通过独立验收")
        if m.goal_radius_m>.05:info.append("终点位置超限")
        if m.goal_yaw_deg>3:info.append("终点航向超限")
        return "、".join(info)
    rows=[]
    for m in df[df.ok==0].itertuples():
        ref="D2p" if m.stage=="stress" and m.profile!="D2p" else "D3" if m.stage=="sensing" and m.profile!="D3" else "D2"
        row={k:getattr(m,k) for k in IDENTITY+["failure","outcome","safe","released","elapsed_s","progress",
            "min_clearance_m","age_max_ms","abort_reason","goal_radius_m","goal_yaw_deg","observed_max_deg",
            "earliest_violated_peak_s","longest_still_s","rapid_return_pairs","guard_block_s","switches","trace_sha"]}
        comp=match.loc[(m.scene,m.method,m.seed,ref)] if (m.scene,m.method,m.seed,ref) in match.index else None
        if comp is not None and comp.tag!=m.tag:row.update(reference_tag=comp.tag,reference_ok=int(comp.ok))
        keys=(m.scene,V,m.seed,"D2")
        if keys in match.index and match.loc[keys].tag!=m.tag:
            row.update(omni_reference=match.loc[keys].tag,omni_ok=int(match.loc[keys].ok))
        row["observations"]=diagnosis(m)
        rows.append(row)
    return pd.DataFrame(rows)


def limits(g,negatives):
    """Per method nominal criteria, preserving all failures."""
    x=g[g.ok==1]
    core=g[g.scene.isin(CORE)]
    results=[
        ("overall","share",g.ok.mean(),">=",.95),
        ("core","share",core.ok.mean(),">=",1.),
        ("collision","count",g.collision.sum(),"=",0),
        ("clearance","count",g.floor_violation.sum(),"=",0),
        ("off_support","count",g.off_wing.sum(),"=",0),
        ("waypoint","mm",x.waypoint_max_m.max()*1000,"<=",50),
        ("ordered_gate","mm",x.gate_peak_m.max()*1000,"<=",50),
        ("heading","degree",x.observed_max_deg.max(),"<=",3),
        ("spin","mm",x.pivot_drift_m.max()*1000,"<=",50),
        ("spin_radius","mm",x.pivot_radius_m.max()*1000,"<=",50),
        ("mean_rms","mm",x.dense_rms_m.mean()*1000,"<=",20),
        ("rapid_return","count",g.rapid_return_pairs.sum(),"=",0),
        ("false_admit","count",negatives,"=",0),
        ("illegal_proposal","count",g.controller_masked.sum(),"=",0),
        ("stale_command","count",g.stale_nonzero.sum(),"=",0),
        ("unreleased","count",(~g.released).sum(),"=",0)]
    for label,unit,obs,relation,value in results:
        yield dict(criterion=label,unit=unit,observed=obs,relation=relation,target=value,passed=int(
          obs<=value+1e-9 if relation=="<=" else obs>=value-1e-9 if relation==">=" else obs==value))


def switches(folder,branch,stages,df):
    items=[]
    for stage in stages:
        path=branch/(stage+".csv")
        selected=df[(df.stage==stage)&(df.model==O)]
        if path.exists():
            r=pd.read_csv(path)
            assert set(r.tag).issubset(set(selected.tag))
            assert selected.active_switches.sum()==r.voluntary.sum()
            if r.voluntary.any():
                assert r.loc[r.voluntary,"prefix_sha"].str.len().eq(64).all()
            items.append(r)
        elif selected.active_switches.sum():raise ValueError("Missing counterfactual replay; run recovery --stage "+stage)
    if not items:return
    req=pd.concat(items,ignore_index=True)
    # 'active_switches' counts active requests, not every actual confirmation.
    save_csv(req,folder/"mode_requests.csv")
    rows=[]
    def summarize_switches(scope,h):
        voluntary=h[h.voluntary==True]
        valid=voluntary[voluntary.both_pass==1]
        rows.append(dict(scope=scope,total=len(h),confirmed=int(h.confirmed.sum()),forced=int((~h.voluntary).sum()),
            voluntary=len(voluntary),paired=int(len(valid)),kept_eligible_to_end=int((voluntary.keep_end=="next_leg").sum()),
            switch_only=int(((voluntary.opt_ok==1)&(voluntary.keep_ok==0)).sum()),
            keep_only=int(((voluntary.opt_ok==0)&(voluntary.keep_ok==1)).sum()),
            predicted_s=valid.predicted_gain_s.mean(),realized_s=valid.realized_gain_s.mean(),
            faster=int((valid.realized_gain_s>1e-8).sum()),slower=int((valid.realized_gain_s< -1.e-8).sum()),
            jerk_delta=(valid.opt_jerk_rms_m_s3-valid.keep_jerk_rms_m_s3).mean(),
            still_delta=(valid.opt_no_motion_s-valid.keep_no_motion_s).mean()))
    for stage,h in req.groupby("stage",sort=False):
        summarize_switches(stage,h)
        if stage in ("nominal","regression"):
            for scene,g in h.groupby("scene",sort=False):summarize_switches(stage+"_"+scene,g)
    save_csv(pd.DataFrame(rows),folder/"switch_value.csv")


def tests(folder,df,base,stages):
    traces=[]
    for k in stages:
        audit=base/"audit"/(k+"_traces.csv")
        g=df[df.stage==k]
        r=pd.read_csv(audit)
        assert len(r)==len(g) and r.verified.all()
        q=g.merge(r,on="tag",validate="one_to_one")
        assert len(q)==len(g) and (q.trace_sha==q.sha256).all()
        traces.append(r)
    a=pd.concat(traces,ignore_index=True)
    from v5_stats import family
    a["model"]=a.method.map(family)
    out=[]
    for (k,method),g in a.groupby(["stage","model"],sort=False):
        total=g.decisions.sum()
        uses_menu=method in (E,R,O)
        mm=int(g.menu_multi.sum()) if uses_menu else None
        record=dict(stage=k,model=method,n=len(g),ticks=g.frames.sum(),truth=g.samples.sum(),decisions=total,
             legal_multi=g.legal_multi.sum(),legal_multi_pct=100*g.legal_multi.sum()/total,
             filtered_multi=mm,filtered_multi_pct=100*mm/total if uses_menu else None)
        if uses_menu:
            for m in ("OMNI","CRUISE","CRAB","SPIN","HOLD"):
                record[m]=int(g["multi_"+m].sum())
        out.append(record)
    save_csv(pd.DataFrame(out),folder/"action_space.csv")
    return a


def reserve_evidence(proto,df,folder,results):
    from v5_advice import guard_warning
    from v5_task import prior
    report=[]
    details=[]
    for p in sorted((proto/"scenes").glob("*.json")):
        sc=load(p)
        w=guard_warning(sc)
        data=df[(df.scene==p.stem)&(df.profile=="D2")&(df.model==V)]
        if not len(data):continue
        where=w["worst"] if w else {}
        report.append(dict(scene=p.stem,reference_lower_mm=sc["min_ref_m"]*1000,warning=bool(w),
               attempts=len(data),passed=int(data.ok.sum()),min_gap_m=data.min_clearance_m.min(),
               segment=where.get("segment"),station_m=where.get("at_m"),any_yaw_upper_m=where.get("any_yaw_upper_m"),
               message=where.get("message")))
        if not w or not p.stem.startswith("T"):continue
        for j in data.itertuples():
            before=ROOT/"results/D2"/f"{p.stem}-D2-{j.seed}-Omni"
            current=results/j.stage/j.tag
            assert np.array_equal(prior(p.stem)["knots"],sc["knots"])
            initial=None
            for k,prefix in [("Omni",before),(V,current)]:
                info=load(prefix.with_suffix(".json"))
                assert sha(prefix.with_suffix(".npz"))==info["trace_sha"]
                with np.load(prefix.with_suffix(".npz")) as t:
                    if initial is None:initial=t["initial"]
                    else:assert np.array_equal(initial,t["initial"])
                    a=t["trace"]
                    d=np.linalg.norm(a[:,2:4]-np.array(where["xy"]),axis=1)
                    i=int(np.argmin(d))
                    details.append(dict(scene=j.scene,seed=j.seed,method=k,outcome=info["outcome"],
                        witness_distance_mm=d[i]*1000,at_s=a[i,0],gap_mm=a[i,10]*1000,
                        min_gap_mm=a[:,10].min()*1000,trace_sha=info["trace_sha"]))
    save_csv(pd.DataFrame(report),folder/"reference_clearance.csv")
    if details:save_csv(pd.DataFrame(details),folder/"close_calls.csv")


def run(a):
    lock=verify(a.protocol)
    base=a.out
    folder=base/"tables"
    folder.mkdir(parents=True,exist_ok=True)
    stages=STAGES if not a.nominal else ("nominal",)
    if a.replot:
        df=pd.read_csv(folder/"episodes.csv",low_memory=False,keep_default_na=True)
        df["abort_reason"]=df.abort_reason.fillna("")
        assert load(folder/"summary.json")["protocol"]==lock
    else:
        df=collect(a.protocol,a.results,folder,partial=a.nominal,stages=stages)
        assert len(df)==sum(load(a.protocol/"matrix.lock.json")["counts"][k] for k in stages)
    n=df[df.stage=="nominal"]
    assert len(n)==2640
    if not a.replot:
        print("evidence",len(df),flush=True)
        audits=tests(folder,df,base,stages)
        reserve_evidence(a.protocol,df,folder,a.results)
        print("checked traces",len(audits))
        reports={"policy":["stage","model"],"fits":["stage","method"],"by_task":["stage","group","model"],
                 "by_profile":["stage","profile","model"],"by_scene":["stage","scene","profile","model"]}
        for name,keys in reports.items():
            save_csv(groups(df,keys),folder/(name+".csv"))
        byscope=[]
        for scope,h in scopes(n).items():
            for k,g in h.groupby("model",sort=False):
                byscope.append(dict(scope=scope,model=k,**summarize(g)))
        save_csv(pd.DataFrame(byscope),folder/"performance.csv")
        fail=diagnose(df)
        save_csv(fail,folder/"failures.csv")
        save_csv(df.groupby(["stage","profile","model","failure"],as_index=False,sort=False).size(),folder/"outcomes.csv")
        p=compare(n)
        save_csv(p,folder/"paired.csv")
        if not a.nominal:
            from v5_visibility import inspect
            inspect(a.protocol,a.results,folder)
            legacy_comparison(df,a.protocol,folder)
            save_csv(stress_pairs(df),folder/"paired_stress.csv")
        neg=pd.read_csv(base/"audit"/"negative_witnesses.csv")
        assert len(neg)==5 and neg.verdict.eq("reject").all()
        gate=pd.DataFrame([dict(model=k,**row) for k,g in n.groupby("model",sort=False)
                           for row in limits(g,len(neg)-int(neg.verdict.eq("reject").sum()))])
        save_csv(gate,folder/"acceptance.csv")
        rec=recommendation(n,p)
        switches(folder,a.branches,stages,df)
        write(folder/"summary.json",dict(protocol=lock,stages=list(stages),counts=df.stage.value_counts().to_dict(),
                attempts=len(df),failures=len(fail),verified=len(audits),truth_samples=int(df.examiner_steps.sum()),
                passed_nominal=gate.groupby("model").passed.min().to_dict(),decision=rec))
        print(pd.DataFrame(byscope).query("scope=='all'")[["model","passed","attempts","success_pct",
              "success_mean_elapsed_s","success_mean_no_motion_s","success_mean_jerk_rms_m_s3"]].round(4).to_string(index=False))
        print(rec)
    if not a.tables_only:
        from v5_dashboard import publish
        publish(df,base)
        if not a.nominal:
            from v5_view import build
            from v5_figures import figures
            from v5_writeup import report
            if base.resolve()==Y.resolve():build()
            figures(base,df,a.protocol,a.results)
            report(base,df,a.protocol)
    print("Ready",folder)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--branches",type=Path,default=Y/"counterfactual")
    p.add_argument("--out",type=Path,default=Y,help="Project root with audit, videos and tables")
    p.add_argument("--nominal",action="store_true",help="Main phase only, before running robustness")
    p.add_argument("--tables-only",action="store_true")
    p.add_argument("--replot",action="store_true",help="Read tables produced by the same verified protocol")
    run(p.parse_args())
