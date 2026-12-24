"""Separate control/sensor adapters around the frozen V5-OMNI experiment. No hardware I/O."""
from collections import deque
import cmath
from dataclasses import replace
import math
from unittest.mock import patch
import numpy as np
from wing_mj.v3.route import wrap
from wing_mj.v4.control import OMNI
from heading import Alignment, DEG, PERIOD
from v5_control import Tracker, V, reference, sat
import run_case
import v5_run

OPTIONS=("base","A","B","C","Cdir","Ccmd","warm","F","Fwarm","smooth")
CAP=V*math.tan(5*DEG)
KI=3.6
DOB_TAU=.22
LAG=1 # integer command samples measured in the pilot run by lag.py
COLUMNS=("t","raw_rad","used_rad","estimate_deg","fit_deg","target_deg","support_m",
    "residual_mm","scale","age_ms","accepted","decision","fit_input_vx","fit_input_vy","time_sigma_deg")
REASONS=("waiting","invalid","timing","low_translation","high_rotation","baseline",
         "direction_change","inconsistent","out_of_range","accepted")
CTRL=("t","variant_enabled","aligned","limited","normal_I","dob_x","dob_y","delta_vx","delta_vy",
      "raw_cmd_vx","raw_cmd_vy","raw_w","feedback_ratio","last_guarded_vx","last_guarded_vy")


def unit(a):
    return complex(math.cos(a),math.sin(a))


def clip(z,r):
    return z if abs(z)<=r else z*(r/abs(z))


class MotionFilter:
    """Command-only complementary filter. The shield, progress and handover retain unsmoothed pose."""
    def __init__(self):
        self.xy=None
        self.angle=0.
        self.prev_v=0j
        self.prev_w=0.
        self.prev_b=0.
        self.tick=None
        self.seen=None

    def command_pose(self,p,t,stamp,beta):
        xy=complex(*p.pose[:2])
        psi=p.pose[2]
        v=unit(psi)*complex(*p.twist[:2])
        w=p.twist[2]
        if self.xy is None or t-self.tick>1.5*PERIOD or not p.valid or t-stamp>.2+1e-7:
            self.xy,self.angle=xy,psi
            self.seen=stamp
        else:
            dt=t-self.tick
            self.xy+=.5*dt*(v+self.prev_v)
            self.angle=wrap(self.angle+.5*dt*(w+self.prev_w)-(beta-self.prev_b))
            if stamp>self.seen+1.e-7:
                # Avoid extrapolation if the packet containing the fix came late.
                step=stamp-self.seen
                self.seen=stamp
                dx,da=xy-self.xy,wrap(psi-self.angle)
                if t-stamp>1e-6 or abs(dx)>.018 or abs(da)>2.*DEG:
                    self.xy,self.angle=xy,psi
                else:
                    k=step/(.34+step)
                    self.xy+=k*dx
                    self.angle=wrap(self.angle+k*da)
        self.tick,self.prev_v,self.prev_w,self.prev_b=t,v,w,beta
        return replace(p,pose=np.array([self.xy.real,self.xy.imag,self.angle]))


class Trial:
    """Only public observations and post-shield command receipts are used for decisions."""
    def __init__(self,variant,prior):
        self.variant=variant
        self.estimator=Alignment(prior=prior)
        self.last_t=-math.inf
        self.public_log=[]
        self.ctrl_log=[]
        self.corrected=None
        self.norm_i=0.
        self.last_dir=None
        self.last_limit=False
        self.last_want=0j
        self.last_guard=0j
        self.dob=0j
        self.prediction=0j
        self.last_stamp=None
        self.commands=deque([0j]*LAG,maxlen=LAG)
        self.good=True
        self.filter=MotionFilter()
        self.control_poses=[]

    def receive(self,p,t,stamp):
        # NativeWing may read the same frame repeatedly during one tick.
        if t==self.last_t:return self.corrected
        self.last_t=t
        raw=p.pose[2]
        est=self.estimator
        v=complex(*p.twist[:2])
        if self.variant=="Ccmd":
            # Ablation: replace wheel feedback by delayed commands, everything else unchanged.
            v=self.last_delayed
        if self.variant in ("C","Ccmd","Cdir","warm","F","Fwarm"):
            est.sample(t,stamp,complex(*p.pose[:2]),raw,v,p.twist[2],p.valid)
        self.corrected=p
        if self.variant in ("C","Ccmd","warm","F","Fwarm") and est.bias:
            pose=p.pose.copy()
            pose[2]=wrap(raw-est.bias)
            self.corrected=replace(p,pose=pose)
        self.public_log.append((t,raw,self.corrected.pose[2],est.bias/DEG,est.raw_fit/DEG,est.target/DEG,
            est.span,1000*est.residual,est.scale,1000*(t-stamp),est.accepted,REASONS.index(est.reason),
            v.real,v.imag,est.sigma/DEG))
        return self.corrected

    def receipt(self,desired,guarded,yaw):
        self.last_limit=bool(np.linalg.norm(guarded-desired)>1e-7)
        self.last_want=complex(*desired[:2])
        self.last_guard=complex(*guarded[:2])
        self.last_delayed=self.commands[0]
        self.commands.append(self.last_guard)
        self.prediction+=self.last_delayed*unit(yaw)*PERIOD

    def feedback(self,p,e,u,action,phase_age):
        v=complex(*p.twist[:2])
        w=self.last_guard
        ratio=abs(v)/max(.01,abs(w))
        direction=e["tangent"]
        corner=self.last_dir is not None and abs(wrap(direction-self.last_dir))>30*DEG
        self.last_dir=direction
        if e["spin"] or corner:
            self.norm_i=0.
            self.dob=0j
            self.last_stamp=None
        desired=complex(*u[:2])
        ok=p.valid and p.mode==5 and action==OMNI and not e["spin"] and abs(desired)>=.05
        # No access to contact truth or actuator internals. Wheel-feedback tracking is
        # deliberately conservative at stops, during alignment, limiting and speed reversal.
        aligned=(abs(w)>.045 and .8<ratio<1.2 and abs(cmath.phase(v*w.conjugate()))<12*DEG)
        integrate=ok and aligned and not self.last_limit and not corner
        delta=0j
        if self.variant=="A":
            _,err,_,_=reference(e,p.pose)
            if integrate:
                # Back-calculate on the normal-axis saturation. Freeze on upstream gating.
                trial=sat(self.norm_i-KI*err*PERIOD,CAP)
                raw=-3.6*err
                self.norm_i=sat(sat(raw+trial,.103)-sat(raw,.103),CAP)
            if ok:
                n=1j*unit(direction-p.pose[2])
                side=(desired*n.conjugate()).real
                delta=n*(sat(side+self.norm_i,.103)-side)
        if self.variant=="B":
            self.good=self.good and integrate
            if phase_age<1e-6:
                xy=complex(*p.pose[:2])
                if self.last_stamp is not None:
                    t0,p0,u0=self.last_stamp
                    dt=self.last_t-t0
                    if self.good and .015<=dt<=.2+1.e-8:
                        inov=(xy-p0-(self.prediction-u0))/dt
                        self.dob=clip(self.dob+dt/(DOB_TAU+dt)*(inov-self.dob),CAP)
                self.last_stamp=self.last_t,xy,self.prediction
                self.good=True
            if ok:delta=-self.dob*unit(-p.pose[2])
        if self.variant=="Cdir" and ok:
            # Transform-only control. Deliberately no change to heading feedback.
            delta=desired*(unit(self.estimator.bias)-1)
        out=u.copy()
        if delta:
            # Retain the original planner's instantaneous translation magnitude cap.
            z=clip(desired+delta,abs(desired))
            out[:2]=z.real,z.imag
        self.ctrl_log.append((self.last_t,int(ok),int(aligned),int(self.last_limit),self.norm_i,self.dob.real,self.dob.imag,
                     out[0]-u[0],out[1]-u[1],*u,ratio,w.real,w.imag))
        return out


def run(sc,profile,seed,variant,*,prior_deg=0.):
    if variant not in OPTIONS or (prior_deg and variant not in ("warm","Fwarm")):raise ValueError("Unsupported variant or calibration")
    if profile.get("layer") not in ("D2","D2p"):raise ValueError("This diagnostic requires the original surveyed map")
    trial=Trial(variant,prior_deg*DEG)
    trial.last_delayed=0j
    base=run_case.Run
    original=v5_run.attach

    class Receiver(base):
        @property
        def current(self):
            p=super().current
            now=self.public_clock-self.clock_origin
            stamp=self.public_stamps[0]-self.clock_origin
            return trial.receive(p,now,stamp)

    def install(env,scene,method,tracker=Tracker):
        obj=original(env,scene,method,tracker)
        before=obj.command
        def command(p,a):
            e=scene["legs"][obj.exe.interval]
            ctl=p
            if variant in ("F","Fwarm","smooth"):
                ctl=trial.filter.command_pose(p,env.public_clock-env.clock_origin,
                      env.public_stamps[0]-env.clock_origin,trial.estimator.bias)
            trial.control_poses.append(ctl.pose)
            x=before(ctl,a)
            return trial.feedback(ctl,e,x,a,env.public_clock-env.public_stamps[0])
        obj.command=command
        guard=env.guarded_command
        def after_guard(action,*,planner=None):
            z=guard(action,planner=planner)
            trial.receipt(env.want,z,env.current.pose[2])
            return z
        env.guarded_command=after_guard
        return obj

    # Each simulation has its own process. No mutation to the checkout or original code.
    with patch.object(run_case,"Run",Receiver), patch.object(v5_run,"attach",install):
        row,t=v5_run.episode(sc,profile,seed,"V5-OMNI")
    est=trial.estimator
    row["observer"]=dict(variant=variant,first_s=est.first,accepted=est.accepted,final_deg=est.bias/DEG,prior_deg=prior_deg,
                         status=list(REASONS))
    t.update(control_pose=np.asarray(trial.control_poses),yaw_log=np.asarray(trial.public_log),yaw_columns=np.asarray(COLUMNS),
             ctrl_log=np.asarray(trial.ctrl_log),ctrl_columns=np.asarray(CTRL))
    n=len(t["trace"])
    if len(t["yaw_log"])==n:
        # Exam stop inside a tick. There was no next sensor frame.
        t["yaw_log"]=np.vstack((t["yaw_log"],t["yaw_log"][-1]))
    assert len(t["yaw_log"])==n+1 and len(t["ctrl_log"])==n
    assert np.allclose(t["trace"][:,15],t["yaw_log"][1:,2],rtol=0.,atol=1.e-9)
    return row,t
