"""Additional stop request from an ordered route cursor. No simulator state, steering or exit override."""
from contextlib import contextmanager
from unittest.mock import patch
from scenes import fixture
from wing_mj.v4.observation import advance_leg
from wing_mj.v4.route import POSITION_TOLERANCE
from v5_watchdog import STALL,STEP
import v5_run

class StationWatch:
    """The V4 deadline measures ordered station. The V5 follower uses a different, tighter cursor."""
    def __init__(self,route):
        self.route=route
        self.leg=0
        self.high=0.
        self.last=0.
        self.peak=0.

    def observe(self,t,pose):
        if t<=1.e-8:return False
        f=self.route
        self.leg=advance_leg(f,pose,self.leg,tolerance=POSITION_TOLERANCE)
        station=f.project(pose,self.leg)
        if station>self.high+STEP:
            self.high=station
            self.last=t
        gap=t-self.last
        self.peak=max(self.peak,gap)
        return gap>=STALL-1.e-8

@contextmanager
def protection():
    """Install inside existing guards in one isolated simulation process."""
    base=v5_run.attach
    markers=[]
    def install(env,scene,method,*args):
        unit=base(env,scene,method,*args)
        previous=env.guarded_command
        watch=StationWatch(fixture(scene))
        def gate(action,*,planner=None):
            if not env.exiting and not getattr(env,"v5_abort",None) and env.current.valid:
                if watch.observe(env.elapsed,env.current.pose):
                    env.v5_abort="station_stall"
                    markers.append(dict(t=env.elapsed,leg=watch.leg,last=watch.last,station=watch.high))
            return previous(action,planner=planner)
        env.guarded_command=gate
        return unit
    with patch.object(v5_run,"attach",install):yield markers
