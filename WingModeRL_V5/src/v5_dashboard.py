"""Small read-only browser index; raw sensor and wheel data stay in the NPZ files."""
from pathlib import Path
import os,subprocess
from common import load
import numpy as np
import pandas as pd
from v5_task import Y
from v5_view import jsfile,BUILT
from v5_video import gallery
from v5_prepare import PROTOCOL

def publish(df,base=Y):
    tiny=df[["stage","scene","profile","seed","method","ok","failure","elapsed_s","no_motion_s","switches",
             "rapid_return_pairs","jerk_rms_m_s3","released","collision","floor_violation","dense_rms_m",
             "min_clearance_m","observed_max_deg","waypoint_max_m","slip_mean_m_s","progress","arrow_count",
             "arrows_passed","strict_capped_s","abort_reason","menu_multi","decisions","steering_total_deg",
             "stale_nonzero","protect_stop","native_success","gates_verified","max_stale_motion_mps"]].copy()
    names={"elapsed_s":"time","no_motion_s":"still","rapid_return_pairs":"rapid","jerk_rms_m_s3":"jerk",
        "dense_rms_m":"rms","min_clearance_m":"gap","observed_max_deg":"angle","waypoint_max_m":"point",
        "slip_mean_m_s":"slip","strict_capped_s":"cap","steering_total_deg":"steer"}
    tiny.rename(columns=names,inplace=True)
    for k in ("rms","gap","point","slip"):tiny[k]*=1000
    for k in ("abort_reason",):tiny[k]=tiny[k].fillna("")
    tiny=tiny.round(6).astype(object)
    tiny=tiny.where(pd.notna(tiny),None)
    meta=pd.read_csv(PROTOCOL/"geometry.csv")
    labels=dict(zip(meta.scene,meta.label))
    videos=[]
    for name,speed,tags,title in gallery():
        file=base/"videos"/(name+".mp4")
        if not file.is_file():continue
        poster=base/"web"/"poster"/(name+".webp")
        poster.parent.mkdir(parents=True,exist_ok=True)
        if not poster.exists() or poster.stat().st_mtime<file.stat().st_mtime:
            subprocess.run(["ffmpeg","-v","error","-y","-ss","3","-i",str(file),"-frames:v","1",
                "-vf","scale=640:-2","-quality","88","-threads","1",str(poster)],check=True)
        videos.append(dict(name=name,title=title,tags=tags,speed=speed))
    jsfile(base/"web"/"results.js","V5_EVIDENCE",
           dict(columns=tiny.columns.tolist(),rows=tiny.values.tolist(),labels=labels,videos=videos,built=BUILT))
