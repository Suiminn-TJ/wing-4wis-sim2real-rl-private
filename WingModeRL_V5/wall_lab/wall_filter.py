"""Causal local pose consistency. Only time-stamped public receipts and surveyed walls enter this file."""
from dataclasses import dataclass
import cmath
import math
import numpy as np
from walls import DT,DEG,Fix,wrap,WallMap,overlap

WHY=("waiting","valid","missing","ambiguous","short","no_wall","wrong_axis","timing","invalid","innovation","insufficient","overlap")
ABORT=("","wall_lost","pose_conflict","wall_disagree","invalid_pose","clock_error")
DETAIL=("tick","stamp","input_x","input_y","input_yaw","vx","vy","gyro","valid",
        "used_x","used_y","used_yaw","scan_stamp","last_wall_stamp","reason","n_chords","sectors","coherence",
        "wall_yaw","bearing_spread_deg","nx","ny","residual_x_mm","residual_y_mm","obs_dx_mm","obs_dy_mm",
        "mount_corrected_offset_deg","map_rotation_deg","map_error_mm","ready","abort","fit_updates","shared_beams","anchor_tick","unmapped_arc_m")

class Fusion:
    """Fixed-lag wheel propagation and wall normals, with a separate raw position consistency check.

    'bearing' replaces yaw only. 'fused' also uses observable wall offsets and registered position
    increments. Neither grants permission to command when the original guard says stop.
    """
    def __init__(self,wall_map,variant="fused",*,mount_rad=0.,offset=0j):
        if variant not in ("bearing","fused","hybrid"):raise ValueError(variant)
        self.map=wall_map
        self.p=wall_map.p
        self.variant=variant
        self.mount=mount_rad
        self.offset=offset
        self.xy=self.last_v=0j
        self.psi=self.last_w=0.
        self.start=self.raw_start=None
        self.previous=self.pose_stamp=self.seen_stamp=-1
        self.wall_stamp=-1
        self.map_angle=self.discrepancy=0.
        self.turn_known=False
        self.n_bad=0
        self.cache={}
        self.abort=""
        self.count=0
        self.ready=False
        self.log=[]
        self.recent=None
        self.anchor_tick=-1
        self.unmapped=0.
        self.shared=0

    def quit(self,cause):
        self.abort=self.abort or cause
        self.ready=False

    def infer(self,tick,packet):
        self.shared=0
        if packet is None:return -1,Fix(reason="waiting")
        stamp,r=packet
        if stamp not in self.cache or stamp<=self.seen_stamp or tick-stamp>10:
            return stamp,Fix(reason="timing")
        self.seen_stamp=stamp
        xy,psi=self.cache[stamp]
        f=self.map.infer(r.astype(float)*.002,xy,psi,self.mount,self.offset)
        if (self.variant=="hybrid" and f.reason=="no_wall" and self.recent is not None and
                0<stamp-self.recent[0]<=10 and self.anchor_tick>=0 and
                stamp-self.anchor_tick<=self.p.max_unmapped_s/DT and self.unmapped<=self.p.max_unmapped_path_m and
                abs(wrap(f.heading-psi))<self.p.max_line_innovation_rad):
            _,old,p0,a0=self.recent
            self.shared,sectors=overlap(old,p0,a0,r,xy+self.offset*cmath.rect(1.,psi),psi+self.mount,self.p)
            if self.shared>=self.p.common_beams and sectors>=self.p.min_coverage:
                # Unmapped returns can corroborate propagation. They may not supply absolute XY or yaw.
                f=Fix(True,"overlap",psi,f.support,f.sectors,f.coherence,f.spread)
        if not f.ok:return stamp,f
        da=wrap(f.heading-psi)
        first=self.wall_stamp<0
        if not first and abs(da)>self.p.innovation_gate:
            f.ok=False
            f.reason="innovation"
            return stamp,f
        # Small-angle update applied at the acquisition tick, propagated only to already-received receipts.
        da*=1. if first else self.p.yaw_gain
        d=complex(f.dx,f.dy)*self.map.rot.conjugate()
        if self.variant=="bearing":d=0j
        if first and abs(d)>self.p.field_check_m:
            self.quit("wall_disagree")
            return stamp,f
        d*=1. if first else self.p.xy_gain
        rot=cmath.rect(1.,da)
        for i in range(stamp,tick+1):
            z,a=self.cache[i]
            self.cache[i]=(xy+d+(z-xy)*rot,wrap(a+da))
        self.xy,self.psi=self.cache[tick]
        if first:self.start=self.cache[stamp][0]
        self.wall_stamp=stamp
        if f.reason=="valid":
            self.anchor_tick=stamp
            self.unmapped=0.
        p0,a0=self.cache[stamp]
        self.recent=(stamp,r,p0+self.offset*cmath.rect(1.,a0),a0+self.mount)
        self.count+=1
        return stamp,f

    def absolute(self,stamp,xy,raw_yaw,fix):
        """Use the newest independent update just once. No prediction is allowed to reset its age."""
        if stamp<=self.pose_stamp:return
        self.pose_stamp=stamp
        if stamp not in self.cache or self.start is None:return
        aligned,psi=self.cache[stamp]
        delta=xy-self.raw_start
        path=aligned-self.start
        if abs(path)>self.p.frame_min_m and abs(delta)>.8*self.p.frame_min_m:
            theta=cmath.phase(delta*path.conjugate())
            if abs(theta)<=self.p.frame_max_rad:
                if self.turn_known:self.map_angle+=.20*wrap(theta-self.map_angle)
                else:self.map_angle=theta
                self.turn_known=True
        projected=self.start+cmath.rect(1.,-self.map_angle)*delta
        error=projected-aligned
        self.discrepancy=abs(error)
        disagree=(abs(wrap(raw_yaw-psi))>self.p.angular_gate or self.discrepancy>self.p.field_check_m)
        self.n_bad=(self.n_bad+1) if disagree else 0
        if self.n_bad>=3:self.quit("pose_conflict")
        if self.variant=="bearing" or not self.turn_known or disagree or self.discrepancy>.025:return
        # A normal with a direct wall return already has a better local observation.
        local=error*self.map.rot
        corr=complex(0. if fix.nx else local.real,0. if fix.ny else local.imag)*self.map.rot.conjugate()
        self.xy+=.18*corr
        self.cache[self.previous]=(self.xy,self.psi)

    def step(self,tick,stamp,xy,yaw,v,w,valid,packet=None):
        """Lengths in metres, angles in radians. The caller supplies integer 20 ms ticks."""
        if tick!=self.previous+1 or stamp>tick or stamp<self.pose_stamp:
            self.quit("clock_error")
            self.cache.clear()
            packet=None
        finite=all(math.isfinite(u) for u in (xy.real,xy.imag,yaw,v.real,v.imag,w))
        if not valid or not finite:self.quit("invalid_pose")
        if not finite:xy,yaw,v,w=self.xy,self.psi,0j,0.
        if not tick:
            self.xy,self.raw_start,self.psi=xy,xy,yaw
        else:
            a=wrap(self.psi+.5*DT*(w+self.last_w))
            self.xy+=.5*DT*(cmath.rect(1.,self.psi)*self.last_v+cmath.rect(1.,a)*v)
            self.psi=a
            self.unmapped+=.5*DT*(abs(v)+abs(self.last_v))
        self.previous,self.last_v,self.last_w=tick,v,w
        self.cache[tick]=(self.xy,self.psi)
        self.cache.pop(tick-18,None)
        scan,obs=self.infer(tick,packet)
        if not self.abort:self.absolute(stamp,xy,yaw,obs)
        if tick-max(0,self.wall_stamp)>self.p.stale/DT:
            self.quit("wall_lost")
        self.ready=bool(self.wall_stamp>=0 and not self.abort)
        pos=xy if self.variant=="bearing" else self.xy
        output=np.array([pos.real,pos.imag,self.psi])
        self.log.append((tick,stamp,xy.real,xy.imag,yaw,v.real,v.imag,w,int(valid),
            *output,scan,self.wall_stamp,WHY.index(obs.reason),obs.support,obs.sectors,obs.coherence,
            obs.heading,obs.spread/DEG,obs.nx,obs.ny,obs.rx*1000,obs.ry*1000,obs.dx*1000,obs.dy*1000,
            wrap(yaw-self.psi)/DEG,self.map_angle/DEG,self.discrepancy*1000,int(self.ready),ABORT.index(self.abort),self.count,self.shared,self.anchor_tick,self.unmapped))
        return output
