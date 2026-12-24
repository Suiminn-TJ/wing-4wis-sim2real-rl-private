"""Offline yaw fit from a completed, synchronized public calibration recording only.
Requires NumPy, the surveyed orthogonal walls and a known mounting translation.
A stopped trial with no excitation must never return a passing calibration.
"""
import argparse,json
from pathlib import Path
import numpy as np
from public_replay import validate
from sweep import phases,corrected_points,bin_first
from registration import calibrate
from walls import DEG,WallMap

def fit(capture):
    validate(capture)
    t=capture["tick_ms"]
    if not np.all(capture["valid"]) or np.any(t-capture["pose_ms"]>200):
        return dict(qualified=False,reason="invalid_pose")
    direction=int(capture["direction"])
    first=capture["first_ms"]//20
    if np.any(capture["arrival_ms"]-capture["first_ms"]>200):
        return dict(qualified=False,reason="stale_scan")
    if np.any(capture["pose_ms"][first]!=t[first]):
        return dict(qualified=False,reason="unaligned_pose")
    mount=capture["mount"]
    arm=complex(*mount[:2])
    grid=WallMap(capture["segments"])
    prior=np.column_stack([capture["pose"],capture["twist"][:,:2]])
    units=capture["units"]
    def evaluate(yaw):
        if direction:
            raw=[bin_first(corrected_points(u,capture["twist"][k:k+6],phases(direction),yaw,arm))
                 for k,u in zip(first,units)]
            used=np.asarray(raw)
        else:used=units
        return calibrate(grid,prior,first,used,mount=mount[2],arm=arm)
    a=evaluate(mount[2])
    if not direction or not a["qualified"]:return a
    # Only repeat the motion correction, using the first estimate for the laser's direction.
    # The wall fit still sees the original mounting prior. Never add the bias twice.
    b=evaluate(a["calibrated_mount_deg"]*DEG)
    if b["qualified"]:
        b["first_fit_deg"]=a["calibrated_mount_deg"]
        if abs(a["calibrated_mount_deg"]-b["calibrated_mount_deg"])>.5:
            b.update(qualified=False,reason="inconsistent_deskew")
            b.pop("calibrated_mount_deg")
    return b

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording",type=Path)
    a=p.parse_args()
    with np.load(a.recording,allow_pickle=False) as f:result=fit(dict(f))
    print(json.dumps(result,indent=2))
    if not result["qualified"]:raise SystemExit(1)
