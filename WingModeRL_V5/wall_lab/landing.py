"""Approach an existing stop in a delayed 4WIS drive. Simulation research only.
This changes the public SE(2) tracking request, never the station cursor, speed
profile, wheel projection, progress, shield or handover. No extra stopping points.
"""
from contextlib import contextmanager
from unittest.mock import patch
import math
import numpy as np
import v5_control as v

DT=.02
LAG=.10                      # 80 ms transport plus one 20 ms sample / response margin
A=.38                        # same deceleration assumed by the existing planner
ALLOWED=("cap","landing")
START=(.33+A*LAG)**2/(2*A)+.02

def braking(d):
    """After lag L under constant deceleration a, v(t+L) = sqrt(2*a*d) - a*L."""
    return max(0.,math.sqrt(2*A*max(d,0.))-A*LAG)

def project(e,ref,heading,prev,oldrate,stock,vmax,mode):
    _,r,lat,goal,err,dy=ref
    dist=e["L"]-r
    if not e["stop"] or e["spin"] or dist<=0 or dist>START:return None
    # The direction, profile and lateral tracking remain in path coordinates.
    angled=abs(e["theta1"]-e["theta0"])>1.e-8
    lim=min(vmax,v.interpolate(e["speed"],r/e["L"]),e["comfort_mps"] if angled else vmax)
    c,s=math.cos(e["tangent"]-heading),math.sin(e["tangent"]-heading)
    u=c*stock[0]+s*stock[1]
    side=-s*stock[0]+c*stock[1]
    speed=min(lim,braking(dist))
    if not e["hard"] and abs(err)>.045:speed*=.045/abs(err)
    # Never launch again inside the last 11 mm from a stopped state.
    if prev<=1.e-10 and u<=1.e-10:return None
    req=prev+v.sat(speed-prev,v.ACC*DT)
    # 'cap' preserves all earlier slow-downs, including the old near-stop cut.
    if mode=="cap" and req>=u-1.e-10:return None
    if mode=="landing":
        # Continuous braking through the low-speed region. This affects requests only.
        # The original handoff still needs position, speed and heading simultaneously.
        if prev<=.00001:req=min(req,max(0.,u))
        if dist<=.004:req=max(0.,prev-v.ACC*DT)
    req=min(lim,max(0.,req))
    n=math.hypot(req,side)
    scale=min(1.,lim/max(1.e-12,n))
    forward=req*scale
    side*=scale
    rate=oldrate+v.sat(v.sat(forward*dy+3.*err,v.YAW_RATE)-oldrate,v.YAW_ACC*DT)
    out=np.array([c*forward-s*side,s*forward+c*side,rate])
    return out,req,lim

@contextmanager
def apply(mode="landing"):
    if mode not in ALLOWED:raise ValueError(mode)
    logs=[]
    original=v.Tracker.command
    def command(self,public,action):
        old=self.v
        w=self.w
        result=original(self,public,action)
        k=self.exe.interval
        if action!=v.OMNI or not public.valid or k>=len(self.edges)-1:return result
        state=self.reference_log[-1]
        item=project(self.edges[k],state,public.pose[2],old,w,result,self.vmax,mode)
        if item is None:return result
        out,self.v,limit=item
        self.w=float(out[2])
        logs.append((len(self.reference_log)-1,k,old,w,self.vmax,limit,*result,*out,self.v))
        return out
    with patch.object(v.Tracker,"command",command):yield logs

def verify(sc,t,mode):
    entries=t["landings"]
    assert entries.ndim==2 and entries.shape[1]==13
    assert np.isfinite(entries).all() and np.all(np.diff(entries[:,0])>0)
    count=0
    extended=0
    for r in entries:
        tick=int(r[0])
        i=int(r[1])
        e=sc["legs"][i]
        assert i<len(sc["legs"])-1 and not e["spin"] and e["stop"]
        ref=t["tracking"][tick]
        assert int(ref[0])==i
        heading=t["control_pose"][tick,2]
        old,w,vmax,limit=r[2:6]
        raw=r[6:9]
        out=r[9:12]
        result,req,lim=project(e,ref,heading,old,w,raw,vmax,mode)
        assert abs(limit-lim)<1.e-10 and abs(req-r[12])<1.e-10
        assert np.max(abs(out-result))<1.e-10
        assert math.hypot(*out[:2])<=limit+1.e-8 and limit<=min(vmax,v.V)+1.e-10
        assert abs(out[2])<=v.YAW_RATE+1.e-8 and abs(out[2]-w)<=v.YAW_ACC*DT+1.e-8
        assert abs(req-old)<=v.ACC*DT+1.e-8 or (req==limit and old>limit)
        direction=e["tangent"]-heading
        assert out[0]*math.cos(direction)+out[1]*math.sin(direction)>=-1.e-10
        if np.max(abs(raw-out))>1.e-8:count+=1
        if np.linalg.norm(raw[:2])<=1.e-10 and np.linalg.norm(out[:2])>1.e-8:extended+=1
    return dict(samples=len(entries),adjusted=count,continued=extended)
