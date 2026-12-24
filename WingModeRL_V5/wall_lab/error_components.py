"""Where does squared path error accrue? Same official progress and measured MuJoCo positions.
No changes to the path, control law or scoring algorithm. Development drawings only.
"""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse,fcntl
import numpy as np
from common import sha,table,load,write,objhash
from wheel_pilot import case,DEV
from station_check import write_branch,restore
from v5_exam import paths,series
from metrics import fields
import flow_study as run
import flow_spec as s
import flow_plan,wheel_pivot

E=DEV/"components"
TRIALS=9
MODELS=("A","W","J")
TYPES=("approach","release","automatic","mandatory","rest","rotating","constant")
def sample(i):
    raw,kind,j=case(i)
    sc=s.t.plan(raw,j)[1]
    w=wheel_pivot.prepare(sc)[0]
    x=flow_plan.prepare(sc)[0]
    q=s.r.unit(j,kind,"wheel_dev")
    return q,dict(A=sc,W=w,J=x)

def unit(m,sc):
    n=sum(map(s.automatic,sc["legs"]))
    return dict(plan=objhash(sc),servo=m=="J" and bool(n),pivots=n,filtered=m=="J")

def profile(sc,h,z,t):
    if z["dense_rms_m"] is None:return [],[]
    time,poses=series(t)
    spans,pivots,gates,err=paths(sc,time,poses)
    assert len(gates)==len(sc["legs"]) and abs(z["dense_rms_m"]-np.sqrt(np.mean(err**2)))<1.e-11
    assert len(time)==len(t["tracking"])*20+1
    radial=np.linalg.norm(np.gradient(poses[:,:2],.001,axis=0),axis=1)
    omega=np.gradient(poses[:,2],.001)
    index=np.minimum(np.arange(len(err))//20,len(t["tracking"])-1)
    exited=fields(t)["exiting"][index]!=0
    moving=radial>=.05
    live=np.flatnonzero(moving)
    labels=np.where(moving,np.where(np.abs(omega)>=.04,5,6),4)
    if len(live):labels[:live[0]]=0
    labels[exited]=1
    turns=[]
    for p in pivots:
        e=sc["legs"][p["leg"]]
        auto=s.automatic(e)
        start=int(round(1000*p["start_s"]))
        end=int(round(1000*p["end_s"]))
        labels[start:end]=2 if auto else 3
        err0=poses[start,:2]-e["x1"]
        prev=sc["legs"][p["leg"]-1] if p["leg"] else None
        nxt=sc["legs"][p["leg"]+1] if p["leg"]+1<len(sc["legs"]) else None
        before=prev["tangent"] if prev and not prev["spin"] else None
        along=(np.dot(err0,[np.cos(before),np.sin(before)]) if before is not None else None)
        turn=p["expected_deg"]
        turns.append(dict(id=h,leg=p["leg"],angle=turn,auto=int(auto),start_s=p["start_s"],end_s=p["end_s"],
                 approach_mm=None if along is None else float(along*1000),radius_mm=p["radius_m"]*1000,
                 drift_mm=p["drift_m"]*1000,entry_mm=float(np.linalg.norm(err0)*1000),
                 end_mm=float(np.linalg.norm(poses[end,:2]-e["x1"])*1000),
                 departure=bool(prev is None),exit=bool(nxt is None)))
    energy=(err*1000)**2
    rows=[]
    for code,label in enumerate(TYPES):
        ix=labels==code
        count=int(ix.sum())
        if not count:continue
        rows.append(dict(id=h,phase=label,ticks=count,time_s=count*.001,share_time=count/len(time),
            mean_mm=float(np.abs(err[ix]).mean()*1000),rms_mm=float(np.sqrt(energy[ix].mean())),
            peak_mm=float(np.max(np.abs(err[ix]))*1000),
            share_square=float(energy[ix].sum()/max(1.e-10,energy.sum())),whole_mm2=float(energy[ix].sum()/len(time)),
            speed_m_s=float(radial[ix].mean()),yaw_rate_rad_s=float(np.abs(omega[ix]).mean())))
    assert sum(e["ticks"] for e in rows)==len(poses)
    assert abs(sum(e["whole_mm2"] for e in rows)-(z["dense_rms_m"]*1000)**2)<1.e-8
    return rows,turns

def collect(args):
    i,smoke,proof=args
    q,plans=sample(i)
    gathered=[]
    for m,sc in plans.items():
        su=unit(m,sc)
        name=q["scene"]+"__"+m
        p=E/"results"/(name+".json")
        stamp=dict(proof=proof,plan=su,task=objhash(q),variant=m)
        if p.exists():
            a=load(p)
            assert a["stamp"]==stamp and a["sha"]==objhash(a["data"])
            data=a["data"]
        else:
            code="J" if m=="J" else "A"
            h,t=run.simulate(q,code,sc,su["servo"])
            z,_,_=run.examine(q,code,sc,su,h,t,True)
            parts,spins=profile(sc,name,z,t)
            data=dict(id=name,method=m,scene=q["scene"],ok=z["ok"],failure=z["failure"],scores=z,parts=parts,turns=spins)
            if not smoke:
                if not z["ok"]:
                    # Failure histories for A and W already exist when they refer to the same rollout.
                    existing=list(DEV.glob("*/failures/"+q["scene"]+"__*.json"))
                    match=next((x for x in existing if load(x)["state_sha"]==h["state_sha"]),None)
                    if not match:
                        loc=E/"failures"/name
                        write_branch(loc,{},stamp,h["row"],h["stats"],t)
                        match=loc.with_suffix(".json")
                    data["failure_source"]=str(match.relative_to(DEV))
                write(p,dict(stamp=stamp,data=data,sha=objhash(data)))
        gathered.append(data)
    assert len({v["scores"]["initial_sha"] for v in gathered})==len({v["scores"]["first_scan"] for v in gathered})==1
    return gathered

def analyze(results,save):
    complete=[x for group in results if all(r["ok"] for r in group) for x in group]
    effects=[]
    for m in MODELS:
        ok=[x for x in complete if x["method"]==m]
        print(m,dict(Counter(x["failure"] for values in results for x in values if x["method"]==m)),"matched",len(ok))
        if not ok:continue
        allparts=[x for r in ok for x in r["parts"]]
        for k in TYPES:
            a=[v for v in allparts if v["phase"]==k]
            if not a:continue
            effects.append(dict(method=m,phase=k,matched=len(ok),present=len(a),
                s=sum(v["time_s"] for v in a)/len(ok),
                rms_mm=float(np.sqrt(sum(v["rms_mm"]**2*v["ticks"] for v in a)/sum(v["ticks"] for v in a))),
                mean_contribution_mm2=sum(v["whole_mm2"] for v in a)/len(ok),
                fraction_pct=100*sum(v["share_square"] for v in a)/len(ok)))
        print([(x["phase"],round(x["rms_mm"],2),round(x["fraction_pct"],1)) for x in effects if x["method"]==m])
    if save:
        table(E/"components.csv",effects)
        allrows=[x for values in results for x in values]
        for file in ("parts","turns"):table(E/(file+".csv"),[p for row in allrows for p in row[file]])
        table(E/"trials.csv",[dict(id=x["id"],method=x["method"],scene=x["scene"],
            **{k:x["scores"][k] for k in ("ok","failure","elapsed_s","no_motion_s","dense_rms_m","max_constraint_deg",
              "min_clearance_m","steering_total_deg","jerk_rms_m_s3","slip_mean_m_s","physical_sha")}) for x in allrows])

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers",type=int,choices=range(1,10),default=3)
    ap.add_argument("--smoke",action="store_true")
    a=ap.parse_args()
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        key=dict(analysis=sha(__file__),study=s.verify(),input=sha(DEV/"first"/"design.json"))
        with ProcessPoolExecutor(a.workers) as pool:
            analyze(list(pool.map(collect,[(k,a.smoke,key) for k in range(1 if a.smoke else TRIALS)])),not a.smoke)
