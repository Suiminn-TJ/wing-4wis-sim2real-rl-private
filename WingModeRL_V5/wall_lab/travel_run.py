"""A slow inspection test with a motion-limited evidence window. Only the translational cap changes."""
from unittest.mock import patch
from contextlib import ExitStack
import v5_run
from v5_control import Tracker
from wall_run import local_map
from distance_check import TravelCheck,replay
import integrity_run
from integrity_run import q

CAP=.100

class Inspection(Tracker):
    def command(self,public,action):
        # The base selector resets vmax at every decision. Limit the raw request before the shield.
        self.vmax=min(self.vmax,CAP)
        cmd=super().command(public,action)
        if cmd[0]**2+cmd[1]**2>CAP**2+1.e-10:raise ValueError("speed cap exceeded")
        return cmd

def examine(sc,job,tape):
    e=job["extrinsic"]
    return replay(tape["wall_log"],local_map(sc).rot,complex(e["x"],e["y"]))

def run(sc,job):
    with ExitStack() as stack:
        if job["profile"].startswith("crawl_"):
            stack.enter_context(patch.object(v5_run,"Tracker",Inspection))
        if job["method"]=="V17":
            return q.integrated(sc,job)
        if job["method"]=="D17":
            stack.enter_context(patch.object(integrity_run,"DirectionCheck",TravelCheck))
        elif job["method"]!="I17":raise ValueError("V17, I17 or D17 required")
        return integrity_run.run(sc,job)
