"""Isolated direction watchdog; no edits to V17, V4, reference planner or pass criteria."""
from unittest.mock import patch
import numpy as np
import sweep_run
from sweep import TimedFusion
import v5_run
import qualify as q
from integrity import DirectionCheck,preview
from wall_run import local_map

REASON="direction_conflict"

def examine(sc,job,tape):
    e=job["extrinsic"]
    return preview(tape["wall_log"],local_map(sc).rot,complex(e["x"],e["y"]))

def run(sc,job):
    if job["sensor"]["lag_ms"]!=100:raise ValueError("direction check needs 100 ms scans")
    trigger=[]
    checks=[]
    class Receiver(TimedFusion):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            self.check=DirectionCheck(self.map.rot,self.offset)
            checks.append(self.check)
        def step(self,*args,**kwargs):
            result=super().step(*args,**kwargs)
            if not self.check.first_alarm:
                self.check.step(self.log,len(self.log)-1)
            return result
    attach=v5_run.attach
    def install(env,scene,method,*args):
        unit=attach(env,scene,method,*args)
        standard=env.guarded_command
        def protect(action,*,planner=None):
            alarm=checks[0].first_alarm
            if alarm and not env.exiting and not getattr(env,"v5_abort",None):
                env.v5_abort=REASON
                trigger.append(dict(time=env.elapsed,leg=env.execution.interval,alarm=alarm))
            return standard(action,planner=planner)
        env.guarded_command=protect
        return unit
    with patch.object(sweep_run,"TimedFusion",Receiver),patch.object(v5_run,"attach",install):
        row,z,t=q.integrated(sc,dict(job,method="V17"))
    control,=checks
    assert len(trigger)<=1
    if trigger:
        assert abs(trigger[0]["time"]-trigger[0]["alarm"]["time_s"])<1.e-7
        assert z["abort_reason"]==REASON and not z["ok"]
    row["direction_check"]=dict(credible=control.credible,first_alarm=control.first_alarm,trigger=trigger)
    return row,z,t

def pilot():
    from common import load,sha
    from study import physical,array_sha
    from v5_faults import digest,details
    from sweep_audit import check_one
    import mount_roll as parent
    key=parent.verify()
    for j in load(parent.SPEC/"jobs.json"):
        if j["scene"]!="P9" or j["seed"]!=parent.FIXED[0]:continue
        meta,t=parent.read(j,key)
        sc=q.scene(j["scene"])
        watch=examine(sc,j,t)
        row,m,tape=run(sc,j)
        assert row["direction_check"]["first_alarm"]==watch.first_alarm
        if watch.first_alarm:
            cut=watch.first_alarm["time_s"]
            x=details(m,tape,sc,cut,REASON)
            assert digest(t,cut)==x["prefix_sha"] and not x["nonzero_after_abort"] and not x["stale_nonzero"]
            print(j["tag"],m["failure"],cut,x["stable_ms"],x["post_trigger_mm"],x["confirmed_end"],x["release_s"])
        else:
            assert physical(t)==physical(tape)
            print(j["tag"],"no change",m["failure"])
        check_one(sc,dict(j,method="R"),tape,dict(row=row,stats=m,initial_sha=array_sha(tape["initial"]),state_sha=physical(tape),evidence=None))

if __name__=="__main__":pilot()
