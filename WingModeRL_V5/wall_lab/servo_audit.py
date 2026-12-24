"""Replay the stopped-drive steering branch, without injecting any signals into the vehicle."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import argparse
import numpy as np
import yaml
from wing_mj.h16_bridge import ROOT
from geometry import WHEEL_XY
from common import sha,table,write
from metrics import fields
from wheel_diagnosis import E,m,s,WHEELS,accounting

OUT=E/"servo"
CFG=ROOT/"vendor/chassis_sdk/config/chassis.rk3588.yaml"
CODE=("vendor/chassis_sdk/src/kinematics.cpp","vendor/chassis_sdk/src/stream.cpp",
      "src/wing_nav_chassis_sim/src/chassis_sim_control.hpp","wing_mj/h16_stream.cpp")
config=yaml.safe_load(CFG.read_text())
MARGIN=config["stream"]["tracking_error_limit_rad"]
STEP=config["stream"]["steering_rate_rpm"]*np.pi/30*.02
LIMIT=np.radians(100.)
for key,xy in zip(WHEELS,WHEEL_XY,strict=True):
    cfg=config["wheels"][key]
    np.testing.assert_allclose([cfg["x_m"],cfg["y_m"]],xy,atol=1e-12,rtol=0)
    assert np.allclose([cfg["steering_range"][k+"_rad"] for k in ("minimum","maximum")],[-LIMIT,LIMIT])

def standby(t):
    """Reconstruct only the at-rest positioning branch at tick i, from the last command and sensed joints i-1."""
    W=t["wheels"]
    f=t["forwarded"][1:]
    valid=np.isfinite(f).all(axis=1)
    vx,vy,w,cx,cy=np.where(valid[:,None],f,0.).T
    dx=vx[:,None]-w[:,None]*(WHEEL_XY[:,1]-cy[:,None])
    dy=vy[:,None]+w[:,None]*(WHEEL_XY[:,0]-cx[:,None])
    last=W[:-1,3]
    actual=W[:-1,0]
    goal=np.arctan2(dy,dx)
    choices=np.stack((goal,goal-np.pi,goal+np.pi))
    distance=np.where(abs(choices)<=LIMIT,abs(choices-last),np.inf)
    branch=np.argmin(distance,axis=0)
    target=np.take_along_axis(choices,branch[None],0)[0]
    moving=np.hypot(dx,dy)>1.e-9
    target=np.where(moving,target,last)
    lead=last-actual
    lag=abs(lead)>MARGIN
    da=target-last
    remain=np.where(lag,np.clip(da,np.minimum(0.,-lead),np.maximum(0.,-lead)),da)
    far=np.max(abs(remain),axis=1)
    locked=(lag|(abs(target-actual)>MARGIN)).any(axis=1)|(far>STEP)
    z=remain*np.minimum(1.,STEP/np.maximum(far,1.e-14))[:,None]
    pred=last+np.clip(z,np.minimum(0.,-MARGIN-lead),np.maximum(0.,MARGIN-lead))
    use=valid&(np.max(abs(W[:-1,4]),axis=1)==0)&locked&moving.all(axis=1)
    active=np.max(abs(W[:-1,4]),axis=1)>0.
    fast=np.max(abs(W[:-1,1]),axis=1)>.5
    # At the first zero write, samples from earlier are inadmissible.
    # Eleven consecutive readings span 0.2 s on a 50 Hz loop.
    recent=np.arange(len(use))-np.maximum.accumulate(np.where(active|fast,np.arange(len(use)),-1))
    waiting=recent<=10
    pred=np.where(waiting[:,None],last,pred)
    return use,target,pred,waiting

def trace(t):
    W=t["wheels"]
    f=fields(t)
    u,goal,estimate,wait=standby(t)
    time=f["time"][1:]
    # Require a complete post-initialization history and continuous execution.
    active=(f["exiting"]==0)&(f["dwell"]==0)&(f["dt"]>.0199999)
    u&=np.convolve(active.astype(int),np.ones(11,int),"full")[1:len(active)]==11
    u[:11]=False
    assert np.max(abs(t["forwarded"][1:][u,3:]),initial=0.)<1e-10
    delta=np.max(abs(estimate-W[1:,3]),axis=1)
    bad=u&((delta>1.e-8)|(np.max(abs(W[1:,4]),axis=1)>1.e-9))
    eligible=u&~wait
    jump=np.zeros_like(goal,bool)
    jump[1:]=(np.abs(np.diff(goal,axis=0))>np.radians(120.))&(eligible[1:]&eligible[:-1])[:,None]
    on_time=(abs(W[1:,3]-W[:-1,0])>=MARGIN-1.e-8).any(axis=1)&eligible
    return time,u,goal,wait,delta,bad,jump,on_time

def measure(tag,t):
    x,u,go,wait,d,bad,jump,limit=trace(t)
    return dict(tag=tag,ticks=len(t["wheels"]),verified=int(u.sum()),bad=int(bad.sum()),
         largest_rad=float(np.max(d[u],initial=0.)),first_error_s=float(x[bad][0]) if bad.any() else None,
         standstill_wait_s=float(.02*(u&wait).sum()),adjust_s=float(.02*(u&~wait).sum()),
         limit_occupied_s=float(.02*limit.sum()),changes=int(jump.sum()),change_frames=int(jump.any(axis=1).sum()),
         **{axis:int(col.sum()) for axis,col in zip(WHEELS,jump.T,strict=True)})

SAMPLE="P10_1213209__fresh_tour__1219701__X17A"

def zoom(tag,t,sc,z):
    s0=fields(t)
    r,= [a for a in accounting(sc,t,z,tag)[1] if a["start_s"]<25.<a["end_s"]]
    x,u,go,wait,d,bad,jump,limit=trace(t)
    w=t["wheels"][1:]
    b=(x>r["start_s"]+1.e-7)&(x<r["end_s"]+1.e-7)
    assert not bad[b].any()
    rows=[]
    for i in np.flatnonzero(b):
        rows.append(dict(t=x[i],at_rest=int(u[i]),waiting=int(u[i] and wait[i]),margin=int(limit[i]),
             computed_rr_deg=float(np.degrees(go[i,3])) if u[i] and not wait[i] else None,
             changed_rr=int(jump[i,3]),issued_rr_deg=float(np.degrees(w[i,3,3])),
             sensed_rr_deg=float(np.degrees(w[i,0,3])),peak_rpm_target=float(max(abs(w[i,4]))),
             measured_station_mm=1000*t["tracking"][i+1,1],true_station_mm=1000*s0["station"][i+1],
             true_yaw_error_deg=float(np.degrees(s0["yaw_error"][i+1]))))
    assert abs(len(rows)*.02-r["span_s"])<1e-8
    return rows

def worker(item):
    j,sig=item
    h,t=s.read(j,sig)
    ref,u,scene=m.original(j["scene"],j["seed"])
    rows=[]
    for method,tag,v,a in (("X17A",j["tag"],h,t),(m.OMNI,m.stim(j).name,ref,u)):
        rows.append(dict(measure(tag,a),method=method,state_sha=v["state_sha"],seed=j["seed"],scene=j["scene"]))
    detail=zoom(j["tag"],t,s.scene(j),h["stats"]) if j["tag"]==SAMPLE else []
    return rows,detail

def evaluate(workers,smoke):
    sig=s.verify()
    jobs=[(j,sig) for j in s.registered() if j["method"]=="X17A" and (not smoke or j["tag"]==SAMPLE)]
    rows=[];sample=[]
    with ProcessPoolExecutor(workers) as pool:
        for batch,spot in pool.map(worker,jobs):
            rows.extend(batch)
            sample.extend(spot)
    assert rows and sample
    groups=[]
    for method in ("X17A",m.OMNI):
        data=[r for r in rows if r["method"]==method]
        stats=dict(method=method,n=len(data),max_error_rad=max(z["largest_rad"] for z in data))
        for k in ("ticks","verified","bad","standstill_wait_s","adjust_s","limit_occupied_s","changes","change_frames",*WHEELS):
            stats[k]=sum(z[k] for z in data)
        groups.append(stats)
        print(stats)
    print("interval",len(sample),sum(z["changed_rr"] for z in sample),sum(z["at_rest"] for z in sample))
    assert not sum(x["bad"] for x in rows),[q["tag"] for q in rows if q["bad"]][:3]
    if smoke:return
    assert len(rows)==300
    for k,v in (("trials",rows),("groups",groups),("window",sample)):table(OUT/(k+".csv"),v)
    write(OUT/"verified.json",dict(groups=groups,window=SAMPLE,study=sig,config=sha(CFG),
        source={k:sha(ROOT/k) for k in CODE},audit=sha(Path(__file__)),
        csv={p.name:sha(p) for p in OUT.glob("*.csv")},
        definition="Recreated steering references only in positioning states with zero preceding drive, nonzero rolling request on all wheels, 11 prior samples, valid forwarded twist and no exit/dwell. Driven steps are out of scope. A change is a computed axis goal jump over 120 degrees in two consecutive eligible positioning frames, not an SDK-reported event or realized rotation. Margin is saturated if at least one reference reaches the 0.15 rad lead bound. No safety claim."))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke",action="store_true")
    parser.add_argument("--workers",type=int,default=3,choices=range(1,9))
    p=parser.parse_args()
    evaluate(p.workers,p.smoke)
