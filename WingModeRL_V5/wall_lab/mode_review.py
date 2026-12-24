"""Restore all paired selector traces and replay the masked actors without the simulator."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
import pandas as pd
from common import actor,decide,load,write,sha,table,MODES
from v5_stats import paired,N_BOOT
from drawing_review import by_group
import mode_study as m
from mode_study import s,E,OPT,EQUAL,RL,OMNI,FRESH

session=lru_cache(maxsize=3)(actor)
QUALITY=("no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s")

def choices(t,fit,is_direct):
    n=len(t["decision"])
    proposal=t["decision"][:,4].astype(int)
    act=t["decision"][:,5].astype(int)
    public=t["mask"].astype(bool)
    assert n==len(public) and np.all(public[np.arange(n),act])
    menu=t.get("menu")
    if is_direct:
        # The base executor has no selector menu. Do not treat the public mask as its decision set.
        assert menu is None or menu.shape==(n,5)
        menu=np.eye(5,dtype=bool)[proposal]
    else:
        assert np.all(menu<=public)
        assert np.all(menu[np.arange(n),proposal])
    multi=menu[:,:4].sum(axis=1)>=2
    result=dict(total_decisions=n,public_multi_n=int((public[:,:4].sum(axis=1)>=2).sum()),
          menu_multi_n=int(multi.sum()),menu_one_n=int((menu[:,:4].sum(axis=1)==1).sum()),
          no_movement_n=int((menu[:,:4].sum(axis=1)==0).sum()),
          menu_hold_n=int(menu[:,4].sum()),proposed_hold_n=int((proposal==4).sum()),
          applied_hold_n=int((act==4).sum()),differed_n=int((proposal!=act).sum()),
          eligible_switch_n=int((multi&(act!=4)&(np.asarray(MODES,dtype=object)[act]!=t["decision"][:,3])).sum()),
          actor_verified_n=0,actor_gap=None,confidence_sum=None,confidence_multi_sum=None)
    for i,label in enumerate(("cruise","crab","omni","spin")):
        result["used_"+label+"_multi_n"]=int(np.count_nonzero(multi&(act==i)))
        result["proposed_"+label+"_n"]=int(np.count_nonzero(proposal==i))
    if fit:
        probs=t["prob"]
        net=session(fit)
        gap=0.
        for i in range(n):
            p,a=decide(net,t["obs"][i],menu[i])
            assert a==proposal[i] and np.isfinite(probs[i]).all()
            assert np.allclose(probs[i],p,atol=2e-7,rtol=1e-6)
            gap=max(gap,float(abs(probs[i]-p).max()))
        result.update(actor_verified_n=n,actor_gap=gap,confidence_sum=float(probs.max(axis=1).sum()),
              confidence_multi_sum=float(probs[multi].max(axis=1).sum()))
    return result

def restore_group(arg):
    variants,lock=arg
    j=variants[0]
    name,seed=j["scene"],j["seed"]
    doc=s.originals()[name]
    base,original,_=m.original(name,seed)
    records=[]
    requests=[]
    for method,x in [(OMNI,None)]+[(u["method"],u) for u in variants]:
        direct=method==OMNI
        if direct:
            h,t=base,original
            tag=m.stim(j).name
            fit=0
            req=[]
        else:
            assert x["scene"]==name and x["seed"]==seed
            h,t=m.result(x,lock,True)
            fit=x["fit"]
            tag=x["tag"]
            req=m.requests(x,h)
            requests.extend([dict(r,method=method,fit=fit,kind=j["kind"]) for r in req])
        row={k:v for k,v in h["stats"].items() if not isinstance(v,(dict,list,tuple))}
        row.update(scene=name,seed=seed,stage=FRESH,profile="D2",kind=j["kind"],tag=tag,method=method,
             model=RL if fit else method,fit=fit,file_sha=h["evidence"],physical_sha=h["state_sha"],
             first_pose_sha=h["initial_sha"],parent_sha=base["evidence"],plan_sha=doc["final"],
             planned=int(doc["prior"]!=doc["final"]),extra_turns=len(doc["moves"]),
             same_trajectory=int(base["state_sha"]==h["state_sha"]),has_selector=int(not direct),
             logged_requests=len(req),confirmed_requests=sum(bool(r["confirmed"]) for r in req),
             voluntary_requests=sum(bool(r["voluntary"]) for r in req),
             **choices(t,fit,direct))
        if direct:
            # V5-OMNI has different logging. Only physical confirmations are comparable.
            row.update(logged_requests=None,confirmed_requests=None,voluntary_requests=None)
        assert row["first_pose_sha"]==base["initial_sha"]
        assert row["controller_masked"]==0
        records.append(row)
    return records,requests

def summarize(g):
    ok=g[g.ok==1]
    n=int(g.total_decisions.sum())
    k=int(g.menu_multi_n.sum())
    actor_n=int(g.actor_verified_n.sum())
    selected=g.has_selector.all()
    return dict(**by_group(g),starts=len(g[["scene","seed"]].drop_duplicates()),
        switches=g.switches.mean(),all_no_motion_s=g.no_motion_s.mean(),no_motion_s=ok.no_motion_s.mean(),
        jerk=ok.jerk_rms_m_s3.mean(),steering_deg=ok.steering_total_deg.mean(),slip_mm_s=1000*ok.slip_mean_m_s.mean(),
        identical_motion=int(g.same_trajectory.sum()),decisions=n,public_multi_n=int(g.public_multi_n.sum()),
        menu_multi_n=k if selected else None,menu_multi_pct=100*k/n if selected else None,
        menu_only_hold_n=int(g.no_movement_n.sum()) if selected else None,hold_n=int(g.applied_hold_n.sum()),
        requests=int(g.logged_requests.sum()) if selected else None,voluntary=int(g.voluntary_requests.sum()) if selected else None,
        confirmed=int(g.confirmed_requests.sum()) if selected else None,multi_changes=int(g.eligible_switch_n.sum()) if selected else None,
        multi_omni_pct=100*g.used_omni_multi_n.sum()/k if k else None,verified_actor_decisions=actor_n,
        mean_confidence=g.confidence_sum.sum()/actor_n if actor_n else None,
        mean_multi_confidence=g.confidence_multi_sum.sum()/k if k and actor_n else None)

def check_candidate(g,out):
    pair=[x for x in out if x["b"]==OMNI and x["a"]==g["method"]]
    both={x["metric"]:x for x in pair if x["subset"]=="both"}
    ok=next(x for x in pair if x["metric"]=="ok")
    def gain(k):
        q=both.get(k)
        return bool(q and q["change_pct"] is not None and q["change_pct"]<=-10 and q["upper"]<0)
    better=[k for k in QUALITY if gain(k)]
    worse=[k for k in QUALITY if k in both and both[k]["lower"]>0]
    clear=not(g["unsafe"] or g["collisions"] or g["unreleased"] or g["stale_nonzero"] or g["rapid_return"])
    upgrade=clear and not ok["b_only"] and not worse and all(k in both for k in QUALITY) and (bool(better) or gain("elapsed_s"))
    return dict(method=g["method"],losses=ok["b_only"],wins=ok["a_only"],clear=clear,
         better10=better,worse=worse,faster10=gain("elapsed_s"),eligible=bool(upgrade))

def review(workers,smoke=False):
    lock=m.verify()
    tasks=m.jobs()
    groups=[tasks[i:i+len(m.METHODS)] for i in range(0,len(tasks),len(m.METHODS))]
    if smoke:groups=[groups[i] for i in (0,50,100)]
    assert all(m.path(j).with_suffix(".json").exists() for batch in groups for j in batch)
    data=[];req=[]
    with ProcessPoolExecutor(workers) as pool:
        for i,(rows,switches) in enumerate(pool.map(restore_group,[(batch,lock) for batch in groups]),1):
            data.extend(rows);req.extend(switches)
            if i%25==0:print("audited",i,len(groups))
    df=pd.DataFrame(data)
    assert len(df)==len(groups)*6 and not df.tag.duplicated().any()
    assert df.groupby(["scene","seed"])[["first_pose_sha","plan_sha"]].nunique().eq(1).all().all()
    assert df.released.dtype==bool
    result=[dict(method=k,**summarize(df[df.model==k])) for k in (OMNI,OPT,EQUAL,RL)]
    onboard=[dict(method=k,**summarize(v)) for k,v in df[df.fit>0].groupby("method")]
    out=[]
    for a,b in [(OPT,OMNI),(EQUAL,OMNI),(RL,OMNI),(RL,OPT),(OPT,EQUAL)]:
        out.extend(paired(df[df.model==a],df[df.model==b],FRESH,a,b))
    gate=[check_candidate(r,out) for r in result[1:]]
    print([(r["method"],r["passed"],r["n"],r["voluntary"],r["verified_actor_decisions"]) for r in result])
    print(gate)
    if smoke:return
    assert len(df)==900 and len(df[df.fit>0])==450
    direct=load(s.DE/"summary.json")
    assert direct["lock"]==s.verify() and all(sha(s.DE/k)==h for k,h in direct["files"].items())
    original=pd.read_csv(s.DE/"trials.csv",low_memory=False)
    fields=["tag","file_sha","physical_sha","first_pose_sha","ok","failure","released"]
    def signature(x):return set(map(tuple,x.loc[x.method==OMNI,fields].to_numpy()))
    assert signature(df)==signature(original)
    assert lock==m.verify()
    # Keep CSV columns stable even if per-arm fields are absent.
    E.mkdir(parents=True,exist_ok=True)
    df.to_csv(E/"trials.csv",index=False)
    df.loc[df.ok==0].to_csv(E/"failures.csv",index=False)
    table(E/"groups.csv",result)
    table(E/"fits.csv",onboard)
    table(E/"paired.csv",out)
    table(E/"requests.csv",req)
    table(E/"by_kind.csv",[dict(kind=k,method=a,**summarize(g)) for (k,a),g in df.groupby(["kind","model"])])
    write(E/"summary.json",dict(lock=lock,parent=sha(s.DE/"summary.json"),code=sha(__file__),
        description="Fixed identical V5-ENTRY plan, known D2 pose, existing controllers unchanged. PPO fits paired to the same 150 starts. Selection counts are not independent trials. Full means for switches and successful means for motion quality. Gate requires the 10 percent gain to exclude zero at 95 percent, zero lost starts and no clear degradation.",
        total=len(df),groups=result,fits=onboard,gate=gate,bootstrap=N_BOOT,
        files={k:sha(E/k) for k in ("trials.csv","failures.csv","groups.csv","fits.csv","paired.csv","requests.csv","by_kind.csv")}))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    p.add_argument("--smoke",action="store_true")
    a=p.parse_args()
    review(a.workers,a.smoke)
