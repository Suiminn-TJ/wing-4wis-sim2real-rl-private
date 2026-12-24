"""Development study: smooth commands on the fixed plan before the unmodified safety layer."""
import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from common import table
from drive_pilot import contributions
from motion_shape import Ramp,clip
from study import array_sha
from sweep_run import make,simulate,lookup,E
from anticipation import prepared
from wing_mj.v4.control import OMNI
from v5_control import Tracker,along,interpolate,V
import v5_run

class SoftCommand:
    """Causal, finite support. A true stop keeps incoming momentum out of the new leg.
    No resampling of the path, no future localization, no smoothing of stops commanded by the shield.
    """
    def __init__(self,variant):
        if variant not in ("bounded","lead","blend"):raise ValueError(variant)
        self.variant=variant
        self.filter=Ramp("joint")
        self.leg=None

    def step(self,raw,psi,enable,leg,index,station,edges):
        if self.leg is not None and self.leg!=index and edges[self.leg]["stop"]:
            self.filter.reset()
        self.leg=index
        remaining=leg["L"]-station+leg["tail"]
        spin=bool(leg["spin"])
        limit=.085 if spin else min(V,interpolate(leg["speed"],station/leg["L"]),
                                    leg["comfort_mps"] if abs(leg["theta1"]-leg["theta0"])>1.e-8 else V)
        ref=raw.copy()
        if self.variant in ("lead","blend") and not spin and remaining>.004:
            # Anticipate 80 ms FIR delay plus one control tick while decelerating.
            dec=.34
            tau=.100
            vmax=math.sqrt((dec*tau)**2+2*dec*(remaining-.004))-dec*tau
            if self.variant=="blend":vmax=max(.026,vmax)
            ref[:2]*=min(1.,vmax/max(1.e-10,math.hypot(*ref[:2])))
        if not enable:
            self.filter.reset()
            return raw.copy(),limit
        out=self.filter.step(ref,psi,True,remaining,spin)
        if self.variant=="blend" and not spin:
            # Near the upcoming stop retain some of the unfiltered braking action.
            w=min(.65,max(0.,(.065-remaining)/.09))
            out[:2]*=1-w
            out[:2]+=w*ref[:2]
        out[:2]*=min(1.,limit/max(1.e-10,math.hypot(*out[:2])))
        return out,limit

def ride(sc,j):
    variant=j["shape"]
    if variant=="base":return simulate(sc,dict(j,method="R"))
    trace=[]
    class Comfort(Tracker):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw)
            self.soft=SoftCommand(variant)
        def command(self,public,action):
            raw=super().command(public,action)
            index=self.exe.interval
            leg=self.edges[index]
            station=along(leg,public.pose)[0]
            enabled=action==OMNI and bool(public.valid)
            out,limit=self.soft.step(raw,public.pose[2],enabled,leg,index,station,self.edges)
            trace.append((int(enabled),public.pose[2],index,station,*raw,*out,limit))
            return out
    with patch.object(v5_run,"Tracker",Comfort):row,m,t=simulate(sc,dict(j,method="R"))
    t["comfort"]=np.asarray(trace)
    row["soft_motion"]=variant
    return row,m,t

def replay_commands(sc,t,kind):
    unit=SoftCommand(kind)
    q=t["comfort"]
    assert q.shape==(len(t["trace"]),11) and np.isfinite(q).all()
    assert np.max(np.linalg.norm(q[:,7:9],axis=1)-q[:,10])<=1.e-9 and np.max(np.abs(q[:,9]))<=.30000001
    assert np.array_equal(q[q[:,0]==0,4:7],q[q[:,0]==0,7:10])
    for row in q:
        i=int(row[2])
        out,limit=unit.step(row[4:7],row[1],bool(row[0]),sc["legs"][i],i,row[3],sc["legs"])
        assert limit==row[10] and np.array_equal(out,row[7:10])

def worker(work):
    name,seed,kind=work
    original=lookup(name)
    sc,ch=prepared(original)
    q=make(name,seed,"R")
    row,z,t=ride(sc,dict(q,shape=kind))
    if kind!="base":replay_commands(sc,t,kind)
    keys=("ok","failure","released","elapsed_s","jerk_rms_m_s3","no_motion_s","min_clearance_m","slip_mean_m_s",
          "steering_total_deg","waypoint_max_m","dense_rms_m","max_constraint_deg","safe","collision","rapid_return_pairs")
    data=dict(scene=name,seed=seed,shape=kind,**{k:z[k] for k in keys},**contributions(t,z),init=array_sha(t["initial"]),changes=len(ch))
    print(name,kind,z["failure"],round(z["jerk_rms_m_s3"],3),round(z["no_motion_s"],2))
    return data

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,6),default=2)
    p.add_argument("--seed",type=int,default=972796)
    p.add_argument("--quick",action="store_true")
    a=p.parse_args()
    scenes=("P9",) if a.quick else ("P1","P2","P3","P4","P5","P6","P7","P8","P9","T7A","P10_978119","P10_881908")
    with ProcessPoolExecutor(a.workers) as pool:
        rows=list(pool.map(worker,[(s,a.seed,k) for s in scenes for k in ("base","bounded","lead","blend")]))
    assert all(len({x["init"] for x in rows if x["scene"]==s})==1 for s in scenes)
    if not a.quick:table(E/("dev_soft_"+str(a.seed)+".csv"),rows)
