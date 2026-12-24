"""Single-process adapter (one simulator per process). Never patch V4 on disk."""
from unittest.mock import patch
from contextlib import ExitStack
import math, numpy as np
from time import perf_counter
import run_case
from common import ROOT, load, write, sha
from physics_log import compiled
from v5_task import NEW,Y,from_csv
from v5_control import Tracker,attach,reference
from v5_cases import case

def episode(scene,profile,seed,method,*,override=None):
    if method in NEW:
        if method=="V5-OMNI":
            tracker=Tracker
        else:
            from v5_select import Selector
            tracker=Selector
    elif method not in ("Omni","Expert","P41001","P41002","P41003","B3"):
        raise ValueError(method)
    if profile.get("mass",1)!=1. or profile.get("inertia",1)!=1.:
        # CorridorPhysics mutates its cached mjModel for mass/inertia.
        compiled.cache_clear()
    state={}
    dense=[]
    original=run_case.Run
    def create(*args):
        env=original(*args)
        # Examiner is write-only to the policy. Copy poses before the reused native buffer advances.
        state["env"]=env
        record=env.exam.record
        def observe(count,poses,masks,hits,now):
            dense.append(poses[:count][:,[0,1,5]].copy())
            return record(count,poses,masks,hits,now)
        env.exam.record=observe
        if method in NEW:
            state["unit"]=attach(env,scene,method,tracker)
        return env
    def select(_,env,policy,x,mask):
        unit=state["unit"]
        if hasattr(unit,"select"):
            unit.override=override
            return unit.select(env.current,mask,env.elapsed,x)
        a=unit.choose(env.current,mask,env.elapsed)
        return np.full(5,np.nan),a
    try:
        with ExitStack() as ctx:
            ctx.enter_context(patch.object(run_case,"Run",create))
            if method in NEW:
                ctx.enter_context(patch.object(run_case,"choose",select))
            row,tape=run_case.episode(scene,profile,seed,method)
        if method in NEW:
            unit=state["unit"]
            env=state["env"]
            row["abort_reason"]=getattr(env,"v5_abort","")
            row["abort_at_s"]=getattr(env,"v5_abort_time",None)
            # Retain the unmodified exit code, even when an aborted out-and-back stopped at its goal.
            row["native_exit_flag"]=env.outcome
            if row["abort_reason"] and env.outcome=="success":
                row["outcome"]="early_release"
            row["selection"]=unit.log
            if hasattr(unit,"menus"):
                tape["menu"]=np.asarray(unit.menus)
                if unit.net is not None:
                    row["fit"]=int(method.split("-")[-1])
                    row["onnx_p50_ms"],row["onnx_p95_ms"]=np.percentile(unit.infer_ns,[50,95])/1.e6
                    tape["inference_ns"]=np.asarray(unit.infer_ns)
            tape["tracking"]=np.array(unit.reference_log)
            tape["tracking_columns"]=["leg","along","cross","psi_ref","error","yaw_slope"]
            assert len(tape["tracking"])==len(tape["trace"])
        truth=np.concatenate(dense)
        assert len(truth)==row["examiner_steps"] and np.isfinite(truth).all()
        # Archive deltas at 0.1 micrometre, 0.1 microradian resolution. Score on the same wire format.
        xyz=np.rint(truth*1.e7).astype(np.int64)
        change=np.diff(xyz,axis=0,prepend=np.zeros((1,3),dtype=np.int64))
        assert np.max(np.abs(change))<2**31
        tape["exam_delta_1e7"]=change.astype(np.int32)
        stop=np.cumsum(np.rint(tape["trace"][:,1]*1000).astype(int))-1
        assert np.max(abs(truth[stop]-tape["trace"][:,2:5]))<1e-10
        return row,{k:np.asarray(v) for k,v in tape.items()}
    finally:
        if profile.get("mass",1)!=1. or profile.get("inertia",1)!=1.:compiled.cache_clear()


def task(name,building="T2A",start=0):
    from pathlib import Path
    p=Path(name)
    if p.suffix.lower()==".csv":
        return from_csv(p.read_text(encoding="utf-8-sig"),building,start)
    if p.suffix.lower()==".json":
        return load(p)
    return case(name)
