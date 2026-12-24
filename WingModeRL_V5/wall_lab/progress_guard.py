"""Causal liveness monitor, counterfactual physical braking and handover without goal credit.

Apply the earlier V5 watchdog to *unfiltered public* pose, the same signal used for progress.
Never override a safety stop. Never extend a timeout or set ownership directly.
"""
import argparse,fcntl
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from common import load,write,sha,table
from v5_faults import digest,details
from v5_control import reference,wrap
from v5_watchdog import Watch,STALL,STEP,BUDGET
from study import physical,array_sha
from metrics import fields
from v5_task import Y
import v5_run
import sweep_study as s
import reach_study as r
import auto_study as a

BASE=s.W/"evidence"/"progress"

def check(detector,scene,now,leg,pose):
    along,_,goal,_=reference(scene["legs"][leg],pose)
    return detector.check(now,leg,along,float(wrap(goal-pose[2])))

def screen(sc,t):
    f=fields(t)
    watch=Watch(sc)
    for i,e in enumerate(t["tracking"]):
        if i and f["exiting"][i-1]:break
        # At step i the controller sees sensor row i. Logged physics row i is the *post*-step state.
        now=.02*i
        code=check(watch,sc,now,int(e[0]),t["wall_log"][i,9:12])
        if code:return code,now,watch.peak
    return "",None,watch.peak

def monitored(sc,j,compute=r.longer):
    attach=v5_run.attach
    event=[]
    def install(env,scene,method,*args):
        unit=attach(env,scene,method,*args)
        standard=env.guarded_command
        watch=Watch(scene)
        def protect(action,*,planner=None):
            if not env.exiting and not getattr(env,"v5_abort",None) and env.current.valid:
                result=check(watch,scene,env.elapsed,env.execution.interval,env.current.pose)
                if result:
                    env.v5_abort=result
                    event.append(dict(reason=result,leg=int(env.execution.interval),time=float(env.elapsed)))
            return standard(action,planner=planner)
        env.guarded_command=protect
        return unit
    with patch.object(v5_run,"attach",install):row,m,t=compute(sc,j)
    row["progress_watch"]=dict(triggers=event,limit_s=STALL,step_m=STEP,budget_s=BUDGET)
    return row,m,t

def identity():
    return {f.name:sha(f) for f in (Y/"src"/"v5_watchdog.py",Y/"src"/"v5_faults.py",s.W/"progress_guard.py")}

def one(work):
    suite,j,key,only=work
    mod={"R":s,"R34":r,"K":a}[suite]
    sc=mod.scene(j["scene"]) if mod!=r else s.scene(j["scene"])
    meta,t=mod.read(j,key)
    reason,cut,peak=screen(sc,t)
    z=meta["stats"]
    out=dict(tag=j["tag"],method=j["method"],profile=j["profile"],scene=j["scene"],seed=j["seed"],
        original_passed=int(z["ok"]),prior=z["failure"],prior_released=int(z["released"]),
        source=meta["evidence"],stall_peak_s=peak,trigger=reason,trigger_at=cut)
    if not reason:return out
    # This diagnostic never replaces the source tape. Keep the 20 ms and 1 ms braking tail only.
    prefix=digest(t,cut)
    rec=BASE/"branches"/j["tag"]
    n=rec.with_suffix(".npz")
    p=rec.with_suffix(".json")
    expect=dict(lock=key,input=meta["evidence"],prefix=prefix,trigger=reason,when=cut,code=identity())
    if not p.is_file():
        if only:raise FileNotFoundError(p)
        from sweep_audit import check_one
        row,m,tape=monitored(sc,j)
        d=details(m,tape,sc,cut,reason)
        assert m["abort_reason"]==reason and not m["ok"] and abs(cut-d["trigger_s"])<1.e-7,d
        assert d["prefix_sha"]==prefix and row["progress_watch"]["triggers"]
        q=dict(row=row,stats=m,initial_sha=array_sha(tape["initial"]),state_sha=physical(tape),evidence=None)
        check_one(sc,dict(j,method="R"),tape,q)
        assert q["initial_sha"]==meta["initial_sha"]
        f=fields(tape)
        ix=f["time"]>=cut-1.e-8
        keep={k:tape[k][ix] for k in ("trace","wheels","qpos_qvel","phase","tracking")}
        rec.parent.mkdir(exist_ok=True,parents=True)
        np.savez_compressed(n,**keep,trace_columns=tape["trace_columns"],wheel_channels=tape["wheel_channels"],
            exam_delta_1e7=tape["exam_delta_1e7"][round(cut*1000):])
        write(p,dict(expect=expect,tail_sha=sha(n),detail=d,stats=m,progress=row["progress_watch"]))
    data=load(p)
    assert data["expect"]==expect and sha(n)==data["tail_sha"]
    d=data["detail"]
    with np.load(n,allow_pickle=False) as trace:
        f=fields(trace)
        staged=np.abs(f["guard_vx"])+np.abs(f["guard_vy"])+np.abs(f["guard_w"])
        assert int(np.sum(staged[f["time"]>cut+1.e-8]>1.e-7))==d["nonzero_after_abort"]
        assert bool(f["owner"][-1]==0 and trace["phase"][-1]=="idle")==d["confirmed_end"]
        assert len(trace["exam_delta_1e7"])==round((d["elapsed_s"]-cut)*1000)
    return dict(out,**d,tail_sha=data["tail_sha"])

def main(args):
    todo=[]
    for label,mod in (("R",s),("R34",r),("K",a)):
        if label not in args.suites:continue
        key=mod.verify()
        for j in load(mod.SPEC/"jobs.json"):
            if label!="K" and j["method"]!=label:continue
            if j["profile"] not in ("sweep_unknown","rolling"):continue
            if args.scene and j["scene"]!=args.scene:continue
            todo.append((label,j,key,args.verify))
    assert todo
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        for x in pool.map(one,todo):
            rows.append(x)
            if x["trigger"]:
                print(x["tag"],x["prior"],x["trigger"],x["trigger_at"],x["confirmed_end"],x["release_s"],x["post_trigger_mm"])
            if len(rows)%100==0:print(len(rows),len(todo))
    combo=Counter((r["method"],r["prior"],r["trigger"]) for r in rows)
    print(combo)
    if not args.scene and len(args.suites)==3:
        assert len(rows)==750
        flagged=[r for r in rows if r["trigger"]]
        table(BASE/"screen.csv",rows)
        table(BASE/"triggered.csv",flagged)
        write(BASE/"summary.json",dict(code=identity(),n=len(rows),triggers=len(flagged),
             would_interrupt_pass=sum(r["original_passed"] for r in flagged),
             handoff=sum(r["confirmed_end"] for r in flagged),nonzero=sum(r["nonzero_after_abort"] for r in flagged),
             remaining_unreleased=[r["tag"] for r in rows if not r.get("confirmed_end",r["prior_released"])],
             release_max_s=max((r["release_s"] for r in flagged if r["confirmed_end"]),default=None),
             travel_max_mm=max((r["post_trigger_mm"] for r in flagged),default=None),
             sha=sha(BASE/"screen.csv")))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene")
    p.add_argument("--suites",nargs="+",choices=("R","R34","K"),default=["R","R34","K"])
    p.add_argument("--workers",type=int,choices=range(1,8),default=3)
    p.add_argument("--verify",action="store_true")
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
