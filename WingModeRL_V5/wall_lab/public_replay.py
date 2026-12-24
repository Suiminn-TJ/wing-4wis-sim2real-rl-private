"""Read-only replay. The ordinary import path requires just NumPy and the estimator files.
No simulator, goal, truth trajectory, actuator, ROS or network endpoint is used for estimation.
"""
import argparse,csv,json
from pathlib import Path
import numpy as np
from walls import WallMap,DEG,RAYS
from sweep import TimedFusion
from wall_filter import WHY

FIELDS={"tick_ms","pose_ms","pose","twist","valid","segments","mount","first_ms","arrival_ms","units","direction"}

def validate(d):
    if set(d)!=FIELDS:raise ValueError("unexpected or missing capture fields")
    n=len(d["tick_ms"])
    m=len(d["arrival_ms"])
    if not n or not m:raise ValueError("missing capture")
    dimensions=dict(tick_ms=(n,),pose_ms=(n,),pose=(n,3),twist=(n,3),valid=(n,),mount=(3,),
                    first_ms=(m,),arrival_ms=(m,),units=(m,RAYS),direction=())
    for k,shape in dimensions.items():
        if d[k].shape!=shape or not np.isfinite(d[k]).all():raise ValueError("invalid "+k)
    if d["units"].dtype!=np.uint16 or d["direction"].item() not in (-1,0,1) or not np.isin(d["valid"],[0,1]).all():
        raise ValueError("invalid ranges, beam direction or quality flags")
    for k in ("tick_ms","pose_ms","first_ms","arrival_ms"):
        t=d[k]
        if t.dtype.kind!="i" or np.any(t<0) or np.any(t%20) or np.any(np.diff(t)<(0 if k=="pose_ms" else 1)):
            raise ValueError("invalid monotonic 20 ms timestamps for "+k)
    if not np.array_equal(d["tick_ms"],20*np.arange(n)) or np.any(d["pose_ms"]>d["tick_ms"]):
        raise ValueError("missing tick or pose from the future")
    delay=d["arrival_ms"]-d["first_ms"]
    if np.any(delay<(100 if int(d["direction"]) else 0)) or max(d["arrival_ms"])>=n*20:
        raise ValueError("incomplete or undeliverable scan")

def replay(data):
    """Only published values and actual arrival timestamps can update the state."""
    validate(data)
    x,y,a=data["mount"]
    direction=int(data["direction"])
    grid=WallMap(data["segments"])
    fusion=TimedFusion(grid,"hybrid",mount_rad=a,offset=complex(x,y),deskew=bool(direction),direction=direction or 1)
    packets={int(t//20):(int(s//20),v) for s,t,v in zip(data["first_ms"],data["arrival_ms"],data["units"])}
    records=[]
    latch=""
    for tick,now in enumerate(data["tick_ms"]):
        pose=data["pose"][tick]
        twist=data["twist"][tick]
        pose_time=int(data["pose_ms"][tick])
        state=fusion.step(tick,pose_time//20,complex(*pose[:2]),pose[2],complex(*twist[:2]),twist[2],
                          bool(data["valid"][tick]),packets.get(tick))
        if not latch:
            if now-pose_time>200:latch="stale_pose"
            elif fusion.abort:latch=fusion.abort
        rec=fusion.log[-1]
        age=int(now-20*fusion.wall_stamp) if fusion.wall_stamp>=0 else None
        usable=bool(fusion.ready and not latch)
        if usable:assert age is not None and 0<=age<=200 and now-pose_time<=200
        records.append(dict(t_ms=int(now),pose_age_ms=int(now)-pose_time,scan_age_ms=age,
              x_m=float(state[0]),y_m=float(state[1]),yaw_rad=float(state[2]),
              normals_x=int(rec[20]),normals_y=int(rec[21]),signal=WHY[int(rec[14])],
              observation_valid=usable,latched_error=latch))
    return records

def summary(d,records):
    active=[r for r in records if r["observation_valid"]]
    gap=d["arrival_ms"][1:]-20-d["first_ms"][:-1]
    return dict(ticks=len(records),received_scans=len(d["first_ms"]),valid_ticks=len(active),
        first_usable_ms=active[0]["t_ms"] if active else None,
        first_abort_ms=next((r["t_ms"] for r in records if r["latched_error"]),None),
        abort_reason=records[-1]["latched_error"],peak_usable_scan_age_ms=max((r["scan_age_ms"] for r in active),default=None),
        delivery_age_max_ms=int((d["arrival_ms"]-d["first_ms"]).max()),
        age_if_every_frame_matched_ms=int(gap.max()) if len(gap) else None,
        both_normals=sum(bool(r["normals_x"] and r["normals_y"]) and r["signal"]=="valid" for r in records),
        relative_only=sum(r["signal"]=="overlap" for r in records),
        note="Offline observation consistency only. No control output or positioning accuracy certificate.")

def save_csv(path,records):
    with path.open("x",encoding="utf-8-sig",newline="") as fd:
        writer=csv.DictWriter(fd,fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--csv",type=Path)
    args=p.parse_args()
    with np.load(args.path,allow_pickle=False) as f:fields=dict(f)
    rows=replay(fields)
    if args.csv:save_csv(args.csv,rows)
    print(json.dumps(summary(fields,rows),indent=2))
    if rows[-1]["latched_error"] or not any(v["observation_valid"] for v in rows):raise SystemExit(1)
