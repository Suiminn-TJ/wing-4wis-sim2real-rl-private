"""Replay a measurement-only file with the optional neighboring-beam sampler. No actuator outputs."""
import argparse,json
from pathlib import Path
from unittest.mock import patch
import numpy as np
from public_replay import replay as original,summary,save_csv
from phase_scan import surface,PhaseMap,COLUMNS

def replay(data):
    used=[]
    def factory(grid):
        used.append(PhaseMap(grid))
        return used[-1]
    with patch.object(surface,"SurfaceMap",factory):
        records=original(data)
    grid,=used
    by_tick={test[0]:test for test in grid.tests}
    for i,record in enumerate(records):
        info=by_tick.get(i)
        record.update({k:int(info[q]) if info else None for q,k in enumerate(COLUMNS) if q})
        record["sample_checked"]=bool(info)
        record["sample_used"]=bool(info and info[-1] and record["signal"]=="valid" and record["observation_valid"])
    return records

def describe(data,records):
    return dict(summary(data,records),sample_checks=sum(x["sample_checked"] for x in records),
        sample_updates=sum(x["sample_used"] for x in records),
        first_update_ms=next((r["t_ms"] for r in records if r["sample_used"]),None))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--csv",type=Path)
    args=p.parse_args()
    with np.load(args.path,allow_pickle=False) as f:d=dict(f)
    output=replay(d)
    print(json.dumps(describe(d,output),indent=2))
    if args.csv:save_csv(args.csv,output)
    if output[-1]["latched_error"] or not any(v["observation_valid"] for v in output):raise SystemExit(1)
