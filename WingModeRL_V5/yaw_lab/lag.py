"""Development-only command to feedback lag calibration. Values are simulator-specific."""
import numpy as np
from metrics import fields
from common import write
from pathlib import Path

L=Path(__file__).resolve().parent


def calibrate():
    names=[]
    scores=[]
    for p in sorted((L/"scratch/raw").glob("*.npz")):
        with np.load(p) as t:
            f=fields(t)
            w=f["guard_vx"]+1j*f["guard_vy"]
            v=f["pub_vx"]+1j*f["pub_vy"]
            ix=np.where((abs(w)>.06)&(abs(v)>.05)&(f["exiting"]==0)&(f["time"]>.5))[0]
            if not len(ix):
                continue
            names.append(p.stem)
            scores.append([float(np.mean((abs(w[ix-i])-abs(v[ix]))**2)) for i in range(10)])
    if not scores:
        raise ValueError("Generate pilot raw base first")
    write(L/"evidence/dev_lag.json",dict(note="End-of-tick lag between guarded command speed and public translation speed",rms=np.sqrt(np.mean(scores,axis=0)),files=names,lag_ms=(np.arange(10)*20),per_file=np.sqrt(scores)))
    print(np.sqrt(np.mean(scores,axis=0)).round(6),np.argmin(scores,axis=1))


if __name__=="__main__":
    calibrate()
