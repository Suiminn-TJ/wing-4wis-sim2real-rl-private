"""Offline consistency alarm from a NumPy observation capture. No actuator or simulator API."""
import argparse,json
from pathlib import Path
from unittest.mock import patch
import numpy as np
import public_replay
from integrity import DirectionCheck
from distance_check import TravelCheck

def evaluate(data):
    """Evaluate both diagnostics at receipt time, including vetoes that would end a mission.

    A clean diagnostic never implies a valid extrinsic calibration, nor does it authorize motion.
    A stream that has already failed the primary observation check is not used for further tests.
    """
    public_replay.validate(data)
    if not int(data["direction"]) or np.any(data["arrival_ms"]-data["first_ms"]!=100):
        raise ValueError("requires full 100 ms rotating scans with 100 ms first-to-arrival")
    hooks={}
    class Receiver(public_replay.TimedFusion):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            hooks.update(short=DirectionCheck(self.map.rot,self.offset),distance=TravelCheck(self.map.rot,self.offset))
            self.unavailable=False
        def step(self,tick,stamp,*args,**kwargs):
            pose=super().step(tick,stamp,*args,**kwargs)
            self.unavailable=self.unavailable or bool(self.abort) or tick-stamp>10
            if not self.unavailable:
                for sensor in hooks.values():
                    if not sensor.first_alarm:sensor.step(self.log,tick)
            return pose
    with patch.object(public_replay,"TimedFusion",Receiver):
        records=public_replay.replay(data)
    report=dict(observation=public_replay.summary(data,records))
    for name,obj in hooks.items():
        report[name]=dict(supported_windows=obj.credible,first_alarm=obj.first_alarm,
          interpretation="direction_conflict" if obj.first_alarm else "insufficient_motion_or_support"
                         if not obj.credible else "no_alarm_in_supported_windows")
    return report,hooks

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture",type=Path)
    p.add_argument("--check",choices=("short","distance"),default="distance")
    args=p.parse_args()
    with np.load(args.capture,allow_pickle=False) as f:summary,_=evaluate(dict(f))
    print(json.dumps(summary,indent=2,allow_nan=False))
    if summary["observation"]["abort_reason"]:raise SystemExit(3)
    if summary[args.check]["first_alarm"]:raise SystemExit(1)
    if not summary[args.check]["supported_windows"]:raise SystemExit(2)
