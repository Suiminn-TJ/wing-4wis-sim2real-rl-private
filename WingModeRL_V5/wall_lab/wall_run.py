"""Sensor adapter for V5. The safety shield, executor, MuJoCo physics and evaluator are unmodified."""
from collections import deque
from dataclasses import replace
from time import perf_counter_ns
from unittest.mock import patch

import numpy as np
from sensing import Reports
from scenes import fixture
from wing_mj.v4.control import HOLD
from v5_control import Tracker
from drive import MotionFilter
from stimulus import inject
from v5_prepare import sensed_scene
import v5_run
from walls import WallMap,DT,DEG
from wall_filter import Fusion,DETAIL,WHY,ABORT
from ranger import Scan,Laser

def local_map(sc):
    return WallMap(fixture(sc,walls_only=True).segments)

def run_wall(sc,config,seed,variant,*,stim=None,sensor=None,extrinsic=None):
    if config.get("link_ms",0) or config.get("jitter_ms",0):
        raise ValueError("wheel and gyro acquisition stamps must be synchronized")
    if config["layer"] not in ("D2p","D3"):raise ValueError("use estimated pose")
    sensor=Scan(**(sensor or {}))
    if config["layer"]=="D3":
        if sensor!=Scan():raise ValueError("D3 uses the existing simultaneous scan")
        sc=sensed_scene(sc["input"],sc)
    extrinsic=extrinsic or {}
    estimator=Fusion(local_map(sc),variant,mount_rad=extrinsic.get("yaw",0)*DEG,
                     offset=complex(extrinsic.get("x",0),extrinsic.get("y",0)))
    laser=Laser(sensor,seed)
    base_install=v5_run.attach
    clock=[]
    command_poses=[]
    poses=[]
    blocked=[]
    filt=MotionFilter()
    previous=None
    edges=None

    def sample(sensor_source,env,row,original):
        nonlocal edges
        # This is the simulated sensor boundary. Private pose is used only for casting rays.
        p=previous(sensor_source,env,row,original)
        t=row.t-env.clock_origin
        tick=round(t/DT)
        stamp=round((env.pose_stamp-env.clock_origin)/DT)
        if edges is None:edges=env.full.segments
        start=perf_counter_ns()
        packet=laser.emit(tick,env.truth() if tick%sensor.cadence==0 else None,edges)
        at=perf_counter_ns()
        corrected=estimator.step(tick,stamp,complex(*p.pose[:2]),p.pose[2],
                complex(*p.twist[:2]),p.twist[2],p.valid,packet)
        clock.append((at-start,perf_counter_ns()-at))
        if estimator.abort and not getattr(env,"v5_abort",None) and not env.exiting:
            env.v5_abort=estimator.abort
        poses.append(corrected)
        return replace(p,pose=corrected)

    def install(env,scene,method,tracker=Tracker):
        class LocalTracker(tracker):
            def command(self,public,action):
                ctl=filt.command_pose(public,env.public_clock-env.clock_origin,env.public_stamps[0]-env.clock_origin,0.)
                command_poses.append(ctl.pose)
                return super().command(ctl,action if estimator.ready else HOLD)

            def update(self,public):
                if estimator.ready:return super().update(public)
        unit=base_install(env,scene,method,LocalTracker)
        guard=env.guarded_command
        start=env.current.pose[:2].copy()
        # Confirm an unsuccessful launch over two seconds, never loosen the stock limit.
        votes=deque(maxlen=100)
        moved=False
        def gate(action,*,planner=None):
            nonlocal moved
            if sum(votes)>=90 and not moved and not getattr(env,"v5_abort",None) and not env.exiting:
                env.v5_abort="blocked_start"
            safe=guard(action,planner=planner)
            if np.linalg.norm(env.current.pose[:2]-start)>.03 or np.linalg.norm(env.current.twist[:2])>.04:
                moved=True
            rejected=(np.linalg.norm(env.want)>1e-6 and np.linalg.norm(safe)<1e-8)
            votes.append(int(rejected))
            blocked.append([int(moved),int(rejected),sum(votes)])
            return safe
        env.guarded_command=gate
        return unit

    with inject(stim):
        previous=Reports.measurement
        with patch.object(Reports,"measurement",sample),patch.object(v5_run,"attach",install):
            row,tape=v5_run.episode(sc,config,seed,"V5-OMNI")
    logs=np.asarray(estimator.log)
    assert len(DETAIL)==logs.shape[1]
    n=len(tape["trace"])
    assert n<=len(logs)<=n+1 and len(blocked)==n and len(command_poses)==n
    measured=np.array(poses)
    if len(measured)==n:measured=np.vstack([measured,measured[-1]])
    assert np.allclose(measured[1:],tape["trace"][:,13:16],atol=1.e-9,rtol=0)
    scans,ranges=zip(*laser.tape)
    if config["layer"]=="D3":
        native=np.where(np.isfinite(tape["scan_range"]),tape["scan_range"],0.)
        assert np.array_equal(np.rint(native*500).astype(np.uint16),np.array(ranges))
    clock=np.array(clock)
    row["alignment"]=dict(variant=variant,signals=list(WHY),aborts=list(ABORT),
           count=estimator.count,first_ready_s=next((v[0]*DT for v in logs if v[29]),None),
           max_map_error_mm=max(logs[:,28]),map_rotation_deg=logs[-1,27],
           wall_ms_p95=np.percentile(clock[logs[:,12]>=0,1]*1.e-6,95) if np.any(logs[:,12]>=0) else None,
           wall_tick_ms=np.mean(clock[:,1]*1.e-6),ray_ms_p95=np.percentile(clock[::sensor.cadence,0]*1.e-6,95))
    tape.update(wall_log=logs,wall_columns=np.array(DETAIL),wall_clock_ns=clock,
        ray_tick=np.array(scans,dtype=np.int32),ray_units=np.array(ranges),gate_votes=np.array(blocked,dtype=np.uint8),
        control_pose=np.asarray(command_poses))
    return row,tape
