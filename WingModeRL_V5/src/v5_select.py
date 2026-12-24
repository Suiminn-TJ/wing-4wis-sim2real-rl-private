"""Mode cost over a finite future path; a frozen-actor transfer ablation uses the identical menu."""
import math
import numpy as np
from common import actor,decide
from wing_mj.v4.control import CRUISE,CRAB,OMNI,SPIN,HOLD,MODES
from wing_mj.v3.route import wrap
from v5_control import Tracker,reference,along
from v5_plan import ACC, V, wheel_profile, samples, WHEEL_XY

CAP=(.53,.37,.33,0.)
LIMIT=math.radians(100)
OMEGA=math.radians(300)


def admissible(e,a):
    if e["spin"]:return a in (OMNI,SPIN)
    if a==OMNI:return True
    if a==SPIN or abs(e["theta1"]-e["theta0"])>1.e-7:return False
    return a==CRAB or abs(wrap(e["tangent"]-e["theta0"]))<1.e-5


def costs(edges,i,public,action,equal):
    """Roll out speeds in arc length over up to three pieces. Time includes restart and handover."""
    e=edges[i]
    change=public.mode!=MODES[action]
    velocity=math.hypot(*public.twist[:2])
    brake=velocity/ACC if change else 0.
    switching=(.02 if velocity<.015 and np.max(abs(public.rpm))<.5 else .47) if change else 0.
    settle=.12 if change else 0.
    angle=np.asarray(public.angles)
    roll=0.
    steering=0.
    flips=0.
    peak=0.
    next_switch=0.
    cap=min(CAP[action],V) if equal else CAP[action]
    for k in range(i,min(i+3,len(edges))):
        leg=edges[k]
        if not admissible(leg,action):
            next_switch=.47+.16+(.0 if edges[k-1]["stop"] else velocity/ACC)
            # Price the remainder on the common OMNI reference, including downstream legs.
            roll+=sum(x["estimated_s"] for x in edges[k:i+3])
            break
        if leg["spin"]:
            distance=abs(wrap(leg["theta1"]-public.pose[2])) if k==i else abs(leg["theta1"]-leg["theta0"])
            roll+=distance/.25+.55
            ideal=np.arctan2(WHEEL_XY[:,0],-WHEEL_XY[:,1])[None,:]
            ideal=(ideal+np.pi/2)%np.pi-np.pi/2
            flips+=0.
        else:
            q,f,dy,_=samples(leg,.06)
            x=along(leg,public.pose)[0] if k==i else 0.
            start=min(len(q)-2,max(0,int(x/leg["L"]*(len(q)-1))))
            ideal,ratio=wheel_profile(q[start:],leg["tangent"],dy[start:]/leg["L"])
            flips+=float(np.mean(np.sum(np.abs(np.diff(np.sign(ratio),axis=0)),axis=0)))/2
            s=f[start:]*leg["L"]
            v=np.interp(f[start:],np.linspace(0,1,len(leg["speed"])),leg["speed"])
            v=np.minimum(v,cap if abs(leg["theta1"]-leg["theta0"])<1e-8 else leg["comfort_mps"])
            speed=velocity if k==i and not change else 0.
            if k==i or edges[k-1]["stop"]:
                v=np.minimum(v,np.sqrt(np.maximum(0.,speed**2+2*ACC*(s-s[0]))))
            if leg["stop"]:v=np.minimum(v,np.sqrt(np.maximum(0.,2*ACC*(s[-1]-s))))
            roll+=float(np.sum(2*np.diff(s)/np.maximum(.045,v[1:]+v[:-1])))
            peak=max(peak,float(v.max()))
        # Wheel orientations are equivalent after a half-turn and reversing the drive.
        rel=(ideal[0]-angle+np.pi/2)%np.pi-np.pi/2
        rel=np.where(abs(rel+angle)<=LIMIT,rel,ideal[0]-angle)
        steering+=float(np.max(abs(rel)))/OMEGA
        steering+=float(np.sum(np.max(np.abs(np.diff(ideal,axis=0)),axis=1)))/OMEGA
        angle=ideal[-1]
    # A stop-and-return is expensive. Do not optimize for the number of distinct modes.
    time=roll+brake+switching+settle+steering+next_switch
    quality=1.6*(brake+settle+next_switch)+.55*steering+.35*flips+.22*peak**2
    if action==CRAB:quality+=1.2*abs(public.twist[2])+.10
    if action==CRUISE:quality+=.13
    if action==SPIN:quality+=.05
    return dict(score=round(time+quality,6),seconds=round(time,6),quality=round(quality,6),
                limit_mps=cap,steer_s=round(steering,5),brake_s=round(brake,5),confirm_s=switching,
                restart_s=settle,next_switch_s=round(next_switch,5),reversals=round(flips,4))


class Selector(Tracker):
    def __init__(self,scene,exe,method):
        super().__init__(scene,exe,method)
        self.net=actor(int(method.split("-")[-1])) if method.startswith("V5-RL-") else None
        self.last_change=-np.inf
        self.previous=1
        self.menus=[]
        self.probabilities=[]
        self.infer_ns=[]
        self.override=None

    def select(self,public,mask,now,x):
        from time import perf_counter_ns
        i=self.exe.interval
        e=self.edges[i]
        if public.mode!=self.previous:
            self.previous=public.mode
            self.last_change=now
        current=MODES.index(public.mode)
        r,lat,ref,der=reference(e,public.pose)
        error=abs(wrap(ref-public.pose[2]))
        candidates={}
        for a in (OMNI,CRUISE,CRAB,SPIN):
            if not mask[a] or not admissible(e,a):continue
            # Position and yaw authority cannot be fabricated for a constrained primitive.
            if a==CRAB and (error>math.radians(1.) or abs(public.twist[2])>.035):continue
            if a==CRUISE and (abs(lat)>.012 or error>math.radians(1.4)):continue
            if a==SPIN and math.dist(e["x1"],public.pose[:2])>.013:continue
            if a!=OMNI and a!=current and (now-self.last_change<=1.8 or
                    (not e["spin"] and e["L"]-r<.4)):continue
            candidates[a]=costs(self.edges,i,public,a,self.method=="V5-EQUAL")
        if not candidates:
            # An already confirmed spin can be the only authorized moving action.
            if mask[SPIN] and e["spin"]:
                candidates[SPIN]=costs(self.edges,i,public,SPIN,False)
            else:
                if not mask[HOLD]:raise RuntimeError("No legal fallback")
                candidates[HOLD]=dict(score=0.,seconds=0.,limit_mps=0.)
        menu=np.array([k in candidates for k in range(5)],dtype=bool)
        assert np.all(~menu|mask)
        self.menus.append(menu)
        best=min(candidates,key=lambda a:candidates[a]["score"])
        # Preserve the current feasible mode when the predicted gain is within 0.30 s.
        if current in candidates and candidates[current]["score"]<=candidates[best]["score"]+.30:
            best=current
        policy=best
        prob=np.full(5,np.nan)
        if self.net is not None:
            tic=perf_counter_ns()
            prob,policy=decide(self.net,x,menu)
            self.infer_ns.append(perf_counter_ns()-tic)
            assert menu[policy] and abs(prob.sum()-1.)<1e-5 and not np.any(prob[~menu])
        if self.override is not None:
            policy=self.override(i,now,policy,candidates,current)
        self.probabilities.append(prob)
        self.vmax=candidates[policy]["limit_mps"]
        if policy==SPIN:self.vmax=0.
        if not self.log or policy!=self.log[-1]["selected"] or i!=self.log[-1]["leg"] or (
                policy!=current and policy!=HOLD):
            self.log.append(dict(t=round(now,4),decision=len(self.menus)-1,leg=i,before=public.mode,
                selected=policy,optimizer=best,requested=MODES[policy] or public.mode,candidates=candidates,
                feasible_keep=bool(current in candidates),predicted_gain_s=(
                  candidates[current]["seconds"]-candidates[policy]["seconds"] if current in candidates else None)))
        return prob,policy
