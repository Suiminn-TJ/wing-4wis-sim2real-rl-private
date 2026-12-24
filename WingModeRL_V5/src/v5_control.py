"""Public-state feedback. Keep the V4 supervisor, wheel allocation and handover FSM."""
from __future__ import annotations
from time import perf_counter_ns
import math
import numpy as np
from wing_mj.v4.control import CRUISE, CRAB, OMNI, SPIN, HOLD, MODES, YAW_RATE, TURN_RADIUS
from wing_mj.v3.route import body,wrap
from v5_plan import curve,V,ACC,YAW_ACC

def sat(x,limit):
    return max(-limit,min(limit,x))


def along(e,pose):
    x,y=pose[0]-e["x0"][0],pose[1]-e["x0"][1]
    c,s=math.cos(e["tangent"]),math.sin(e["tangent"])
    return c*x+s*y,c*y-s*x


def reference(e,pose):
    r,lateral=along(e,pose)
    if e["spin"]:
        return r,lateral,e["theta1"],0.
    ratio,der=curve(max(0.,min(1.,r/e["L"])),e["shape"])
    delta=e["theta1"]-e["theta0"]
    return r,lateral,e["theta0"]+ratio*delta,delta*der/e["L"]


def interpolate(values,x):
    i=max(0.,min(1.,x))*(len(values)-1)
    k=int(i)
    return values[k]+(values[min(k+1,len(values)-1)]-values[k])*(i-k)


class Tracker:
    def __init__(self,scene,exe,method):
        self.scene=scene
        self.edges=scene["legs"]
        self.method=method
        self.exe=exe
        self.v=0.
        self.w=0.
        self.leg=-1
        self.spin_start=0.
        self.angular=0.
        self.last_yaw=None
        self.log=[]
        self.trial=[]
        self.vmax=V
        self.reference_log=[]
        self.request=np.zeros(3)
        self.metrics=[]

    def update(self,public):
        # This is only the public cursor. Ground-truth progress in NativeWing is untouched.
        if not public.valid or not np.isfinite(public.pose).all():return
        i=self.exe.interval
        e=self.edges[i]
        if self.last_yaw is not None:
            self.angular+=float(wrap(public.pose[2]-self.last_yaw))
        self.last_yaw=public.pose[2]
        if self.leg!=i:
            self.spin_start=self.angular
            self.leg=i
        if i==len(self.edges)-1:return
        pose=public.pose
        dist=math.dist(pose[:2],e["x1"])
        yaw=abs(wrap(pose[2]-e["theta1"]))
        v=math.hypot(*public.twist[:2])
        if e["spin"]:
            delta=e["theta1"]-e["theta0"]
            turn=(self.angular-self.spin_start)*math.copysign(1.,delta)
            done=dist<=.018 and yaw<.024 and turn>=abs(delta)-.065 and abs(public.twist[2])<.05
        elif e["stop"]:
            done=(dist<=.014 and yaw<.028 and v<.045)
        else:
            r,lat=along(e,pose)
            done=(r>=e["L"]-.008 and abs(lat)<.024 and yaw<.036)
        if done:
            self.exe.interval=i+1
            self.leg=i+1
            self.spin_start=self.angular
            if e["stop"]:
                self.v=0.
                self.w=0.

    def choose(self,public,mask,now):
        self.vmax=V
        return OMNI if mask[OMNI] else HOLD

    def command(self,public,action):
        i=self.exe.interval
        e=self.edges[i]
        pose=public.pose
        r,lateral,ref,dy=reference(e,pose)
        err=float(wrap(ref-pose[2]))
        gap=math.dist(pose[:2],e["x1"])
        delta=e["theta1"]-e["theta0"]
        if e["spin"] and abs(delta)>=math.pi-1e-8:
            if abs(err)>math.pi/2 and abs(self.angular-self.spin_start)<1.2:
                err=math.copysign(abs(err),delta)
        self.reference_log.append((i,r,lateral,ref,err,dy))
        if action==HOLD or not public.valid:
            self.v=self.w=0.
            return np.zeros(3)
        if e["spin"]:
            to=body(np.array(e["x1"])-pose[:2],pose[2])
            vx,vy=(to*min(2.,.085/max(.0001,gap)) if action==OMNI and gap>.004 else (0.,0.))
            goal=sat(2.05*err,min(.28,math.sqrt(2*.44*abs(err))))
            self.w+=sat(goal-self.w,YAW_ACC*.02)
            self.v=0.
            return np.array((vx,vy,self.w))

        # Tangential braking is relative to the next true stop, never an arrow boundary.
        length=e["L"]
        speed_limit=interpolate(e["speed"],r/length)
        limit=min(self.vmax,speed_limit,e["comfort_mps"] if abs(delta)>1e-8 else self.vmax)
        remain=length-r+e["tail"]
        go=min(limit,math.sqrt(2*.38*max(0.,remain-.005)),3.3*max(0.,remain))
        if e["stop"] and remain<0:
            go=max(-.06,3*remain)
        # Before an arrow entry wait on the free side of the boundary, brake on approach.
        if not e["stop"] and self.edges[i+1]["hard"] and abs(wrap(e["theta1"]-pose[2]))>.034:
            if r>length-.20:
                reserve=min(.022,.22*length)
                go=min(go,max(0.,3.*(length-r-reserve)))
                if length-r<reserve+.009:
                    # Converge at the waiting line even on a very short transition.
                    err=float(wrap(e["theta1"]-pose[2]))
                    dy=0.
        if not e["hard"] and abs(err)>.045:go*=max(.2,.045/abs(err))
        self.v+=sat(go-self.v,ACC*.02)
        side=sat(-3.6*lateral,.103)
        if e["stop"] and gap<.011 and abs(err)<.024:
            self.v=0.
            side=0.
        v=self.v
        q=math.hypot(v,side)
        if q>limit:
            v*=limit/q
            side*=limit/q
        c=math.cos(e["tangent"]-pose[2])
        s=math.sin(e["tangent"]-pose[2])
        vx,vy=c*v-s*side,s*v+c*side
        target=sat(v*dy+3.0*err,YAW_RATE)
        if action==CRUISE:
            target=sat(2.5*err-3.2*lateral, min(YAW_RATE,abs(vx)/TURN_RADIUS))
            vy=0.
        if action==CRAB:
            target=0.
        self.w+=sat(target-self.w,YAW_ACC*.02)
        if action==CRAB:
            self.w=0.
        if action==CRUISE:
            self.w=sat(self.w,abs(vx)/TURN_RADIUS)
        return np.array((vx,vy,self.w))


def attach(environment,scene,method,tracker=Tracker):
    """Keep NativeWing.step authority, interlocks, transport queue, original shield, exam and logging."""
    ex=environment.execution
    unit=tracker(scene,ex,method)
    ex.update=unit.update
    def guarded(action,*,planner=None):
        env=environment
        env.step_started=perf_counter_ns()
        env.want=np.zeros(3)
        if env.scan and (len(env.scan.tape)>=3 and
                all(not np.isfinite(s[2]).any() for s in env.scan.tape[-3:])):
            env.v5_abort="scan_unavailable"
        if not env.current.valid or env.public_clock-env.public_stamps[0]>.20000001:
            env.v5_abort="stale_pose"
        if getattr(env,"v5_abort",None) and not env.exiting:
            # Quit through NativeWing's monitored braking, centring and handover. No goal credit.
            env.exiting=True
            env.v5_abort_time=env.elapsed
        command=unit.command(env.current,action)
        if getattr(env,"v5_abort",None):command=np.zeros(3)
        env.last_cmd=ex.limit_twist(env.current,command,observed_s=env.public_stamps[0],now=env.public_clock)
        env.guard_ms=(perf_counter_ns()-env.step_started)/1e6
        unit.request=env.last_cmd
        return env.last_cmd
    environment.guarded_command=guarded
    return unit
