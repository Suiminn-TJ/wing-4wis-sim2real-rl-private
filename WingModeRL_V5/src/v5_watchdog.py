"""Exploratory safe-stop ablation. No original outcome can be changed or upgraded.
Read each public trace causally, rerun every triggering trajectory with the real handoff state machine.
The 15 s no-progress / 125 s wall of sim time thresholds are hypotheses, not device settings.
"""
import argparse,math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch
import numpy as np
from common import write,load,table,sha
from metrics import fields
from v5_prepare import verify,PROTOCOL
from v5_batch import jobs,STAGES,query,read
from v5_control import reference,wrap
from v5_task import Y
from v5_exam import assess
from v5_faults import details,digest
import v5_run

STALL=15.
BUDGET=125.
STEP=.012


class Watch:
    def __init__(self,scene):
        self.spin=[v["spin"] for v in scene["legs"]]
        self.leg=-1
        self.last=0.
        self.best=0.
        self.peak=0.

    def check(self,now,i,along,err):
        # A pivot is progressing when the remaining angular distance to its signed endpoint falls.
        # This is a liveness detector only. The independent test still verifies direction and drift.
        progress=-.20*abs(err) if self.spin[i] else along
        if i!=self.leg or progress>self.best+STEP:
            self.leg=i
            self.last=now
            self.best=progress
        gap=now-self.last
        self.peak=max(self.peak,gap)
        if now>=BUDGET-1.e-8:return "time_reserve"
        if gap>=STALL-1.e-8:return "no_progress"


def screen(sc,t):
    detector=Watch(sc)
    trace=t["trace"]
    f=fields({"trace":trace,"trace_columns":t["trace_columns"]})
    for k,row in enumerate(t["tracking"]):
        if k and f["exiting"][k-1]:break
        now=float(f["time"][k-1]) if k else 0.
        reason=detector.check(now,int(row[0]),float(row[1]),float(row[4]))
        if reason:return reason,now,detector.peak
    return "",None,detector.peak


def branch(sc,profile,seed,method):
    attach=v5_run.attach
    def wrap_attach(env,*args):
        unit=attach(env,*args)
        standard=env.guarded_command
        detector=Watch(sc)
        def protected(action,*,planner=None):
            if not env.exiting and env.current.valid:
                i=env.execution.interval
                pose=env.current.pose
                s,_,target,_=reference(sc["legs"][i],pose)
                reason=detector.check(env.elapsed,i,s,float(wrap(target-pose[2])))
                if reason:env.v5_abort=reason
            # Only initiate the original monitored exit. No reset of owner, pose or physical velocity.
            return standard(action,planner=planner)
        env.guarded_command=protected
        return unit
    with patch.object(v5_run,"attach",wrap_attach):
        return v5_run.episode(sc,profile,seed,method)


def run(work):
    j,proto,results,out,lock,script,check=work
    path=results/j["stage"]/j["tag"]
    data=query(path,lock)
    if not data:raise ValueError("missing "+str(path))
    base=data["metrics"]
    scene=read(proto/j["source"])
    with np.load(path.with_suffix(".npz")) as t:
        reason,cut,peak=screen(scene,t)
        h=digest(t,cut) if reason else None
    result=dict(stage=j["stage"],tag=j["tag"],method=j["method"],scene=j["scene"],profile=j["profile"],seed=j["seed"],
           original_ok=base["ok"],original_failure=base["failure"],original_released=base["released"],
           original_speed=base["final_speed_mps"],original_end_s=base["elapsed_s"],wait_max_s=peak,trigger=reason)
    if not reason:return result
    dest=out/"records"/j["tag"]
    key=dict(script=script,deps=sha(Y/"src/v5_faults.py"),protocol=lock,original_sha=data["trace_sha"],
             digest=h,trigger=reason,cut_s=cut)
    file=dest.with_suffix(".json")
    if not file.exists():
        if check:raise FileNotFoundError(file)
        profile=read(proto/"profiles.json")[j["profile"]]
        row,tape=branch(scene,profile,j["seed"],j["method"])
        m=assess(scene,row,tape)
        extra=details(m,tape,scene,cut,reason)
        assert extra["prefix_sha"]==h and abs(extra["trigger_s"]-cut)<1.e-7
        assert m["ok"]==0 and m["abort_reason"]==reason
        f=fields(tape)
        keep=f["time"]>=cut-1.e-8
        dest.parent.mkdir(exist_ok=True,parents=True)
        end=dest.with_suffix(".npz")
        # Keep just the braking tail. The input and entire common prefix are already in results.
        np.savez_compressed(end,**{k:tape[k][keep] for k in ("trace","wheels","qpos_qvel","phase")},
                  trace_columns=tape["trace_columns"],wheel_channels=tape["wheel_channels"],
                  exam_delta_1e7=tape["exam_delta_1e7"][round(cut*1000):])
        write(file,dict(key=key,detail=extra,tail_sha=sha(end)))
    saved=load(file)
    assert saved["key"]==key and saved["tail_sha"]==sha(dest.with_suffix(".npz"))
    with np.load(dest.with_suffix(".npz")) as z:
        f=fields(z)
        post=f["time"]>cut+1.e-8
        d=saved["detail"]
        commands=np.abs(f["guard_vx"])+np.abs(f["guard_vy"])+np.abs(f["guard_w"])
        assert (commands[post]>1.e-7).sum()==d["nonzero_after_abort"]
        assert bool(f["owner"][-1]==0 and z["phase"][-1]=="idle")==d["confirmed_end"]
        assert len(z["exam_delta_1e7"])==round((d["elapsed_s"]-cut)*1000)
    return dict(**result,**saved["detail"],tail_sha=saved["tail_sha"])


def main(a):
    lock=verify(a.protocol)
    script=sha(Path(__file__))
    q=[j for j in jobs(a.protocol) if j["method"].startswith("V5-")
       and (a.stage=="all" or j["stage"]==a.stage) and (not a.tag or a.tag==j["tag"])]
    if not q:raise ValueError("No matching V5 record")
    work=[(j,a.protocol,a.results,a.out,lock,script,a.check) for j in q]
    with ProcessPoolExecutor(a.workers) as pool:
        rows=[]
        for r in pool.map(run,work,chunksize=4):
            rows.append(r)
            if len(rows)%500==0:print(len(rows),len(q))
    hits=[r for r in rows if r["trigger"]]
    summary=dict(protocol=lock,script=script,stall_s=STALL,budget_s=BUDGET,step_m=STEP,
          screened=len(rows),original_pass=sum(r["original_ok"] for r in rows),
          no_handoff=sum(not r["original_released"] for r in rows),
          fired=len(hits),lost=sum(r["original_ok"] for r in hits),
          released=sum(r["confirmed_end"] for r in hits),
          unsafe=sum(not r["safe"] for r in hits),
          original_idle_missed=sum(not r["original_released"] and not r["trigger"] for r in rows),
          residual_commands=sum(r["nonzero_after_abort"] for r in hits))
    print(summary)
    if a.tag:
        print(hits or rows)
    else:
        table(a.out/(a.stage+".csv"),rows)
        write(a.out/(a.stage+".json"),summary)
    assert verify(a.protocol)==lock and sha(Path(__file__))==script


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=Y/"watchdog")
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--stage",choices=(*STAGES,"all"),default="all")
    p.add_argument("--tag")
    p.add_argument("--workers",type=int,choices=range(1,9),default=3)
    p.add_argument("--check",action="store_true")
    main(p.parse_args())
