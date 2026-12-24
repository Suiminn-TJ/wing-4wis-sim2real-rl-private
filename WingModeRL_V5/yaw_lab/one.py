"""Run a personal drawing or a named task on the same frozen controller with a selectable adapter."""
import argparse
from datetime import datetime
from pathlib import Path
from unittest.mock import patch

import numpy as np
from common import load, write, sha
from v5_task import Y, Rejection
from v5_run import task
from v5_prepare import identity
import v5_one
from registry import LAB, REG, MODES, scene, validate
from drive import run
from supplement import P as SYNC_SPEC, synchronized, lookup
from functools import lru_cache

@lru_cache(maxsize=1)
def lab_profiles():
    settings={k:p for k,p in load(Y/"protocol/profiles.json").items() if p["layer"] in ("D2","D2p")}
    for ms in (40,80,140):
        settings[f"yaw3_pose{ms}"]=dict(layer="D2p",yaw_deg=3,pose_ms=ms)
    return settings

PERSONAL=LAB/"personal"
POLICIES={"V5-OMNI":"base", **{"YAW-"+k:k for k in (*MODES,"S") if k!="base"}}

def personal(raw,profile,variant,seed,dest,*,movie=False,calibration=None):
    if profile not in lab_profiles():
        raise ValueError("航向实验仅支持 D2、D2p 及其定位与执行扰动。")
    if variant=="S" and set(lab_profiles()[profile])&{"link_ms","jitter_ms"}:
        raise ValueError("S 只支持独立时间戳与同步轮速，暂不支持链路延迟或抖动。")
    if variant not in (*MODES,"S","Fwarm"):raise ValueError("未知控制方案")
    if not 0<=seed<2**31:raise ValueError("初态种子超出范围")
    if (variant=="Fwarm")!=(calibration is not None):raise ValueError("Fwarm 须指定独立标定文件")
    extra={}
    prior=0.
    if calibration is not None:
        c=load(calibration)
        if c.get("kind")!="bearing-calibration-v1" or not c.get("qualified"):
            raise ValueError("没有可复用的标定结果")
        extra=dict(calibration_sha=sha(calibration))
        if c.get("profile")!=profile or c.get("source_seed")!=seed:
            raise ValueError("本地仿真更换初态或条件后扰动可能改变，请用相同条件及种子重新运行独立标定。")
        cal=calibration.parent
        if c.get("source_sha")!=sha(cal/"run.npz"):
            raise ValueError("独立标定的原始数据与记录不一致")
        source=load(cal/"run.json")
        if (source["observer"]["variant"]!="C" or source["observer"]["final_deg"]!=c.get("estimate_deg")
            or source["seed"]!=seed or source["profile_id"]!=profile or not load(cal/"metrics.json")["ok"]):
            raise ValueError("独立标定与源仿真不一致")
        prior=float(c["estimate_deg"])
    method="V5-OMNI" if variant=="base" else "YAW-"+variant
    def episode(sc,cfg,sd,requested):
        assert requested==method
        operation=synchronized if variant=="S" else run
        row,t=operation(sc,cfg,sd,variant,prior_deg=prior)
        row["method"]=method
        row.update(extra)
        return row,t
    def local_identity():
        return dict(identity(),yaw=sha(REG/"lock.json"),sync=sha(SYNC_SPEC/"lock.json"),adapter=sha(__file__))
    with patch.object(v5_one,"episode",episode),patch.object(v5_one,"identity",local_identity),patch.object(v5_one,"profiles",lab_profiles):
        sc,z=v5_one.run(raw,profile,method,seed,dest,movie=False)
    if movie:
        from screen import personal_movie
        personal_movie(dest)
    return sc,z


def calibration_record(folder):
    """Export a simulation calibration explicitly. No implicit reuse between unrelated runs."""
    row=load(folder/"run.json")
    m=load(folder/"metrics.json")
    sc=load(folder/"scene.json")
    observer=row["observer"]
    if not (m["ok"] and m["released"] and observer["accepted"]>=5 and observer["variant"]=="C"
            and len(sc["raw_xy"])==2 and sc["length_m"]>=2 and not sc["arrows"] and not m["spin_count"]):
        raise ValueError("需使用 C 在至少 2 米无标注直线上取得足够有效样本并完成交权")
    if row["trace_sha"]!=sha(folder/"run.npz"):raise ValueError("原始仿真校验失败")
    with np.load(folder/"run.npz") as tape:
        z=tape["yaw_log"]
        last=z[np.r_[False,np.diff(z[:,10])>0],3][-10:]
    if np.ptp(last)>.5 or abs(observer["final_deg"]-np.median(last))>.35:
        raise ValueError("最后的航向估计尚未稳定")
    record=dict(kind="bearing-calibration-v1",estimate_deg=observer["final_deg"],qualified=True,
        session_warning="仅在传感器偏差与外参保持不变的仿真会话中复用。变更初态种子时原扰动方向可能变化。",
        source_sha=row["trace_sha"],source_seed=row["seed"],profile=row["profile_id"])
    write(folder/"calibration.json",record)
    print("Calibration",record["estimate_deg"],"deg",folder/"calibration.json")


def named(text,building="T2A"):
    if Path(text).suffix.lower() in (".csv",".json"):
        p=Path(text)
        p=p if p.is_absolute() else Y/p
        return task(str(p),building)
    if text.startswith("P10_") and text[4:].isdigit() and (SYNC_SPEC/"scenes"/(text+".json")).is_file():
        return lookup(text)["input"]
    if text=="CalLine" or text.startswith("P10_") and text[4:].isdigit() and (REG/"scenes"/(text+".json")).is_file():
        return scene(text)["input"]
    return task(text,building)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",nargs="?",default="P1")
    p.add_argument("--map",default="T2A")
    p.add_argument("--variant",choices=(*MODES,"S","Fwarm"),default="F")
    p.add_argument("--seed",type=int,default=810001)
    p.add_argument("--profile",default="yaw_deg_3")
    p.add_argument("--out",type=Path)
    p.add_argument("--movie",action="store_true")
    p.add_argument("--demo",choices=("p1","lag"),help="Replay a registered pair without rerunning dynamics")
    p.add_argument("--save-calibration",action="store_true")
    p.add_argument("--calibration",type=Path)
    a=p.parse_args()
    print("Verified",validate())
    if a.demo:
        from screen import duo
        print(duo(a.demo))
        raise SystemExit(0)
    dest=a.out or PERSONAL/(datetime.now().strftime("%Y%m%d-%H%M%S-%f")+"_"+a.variant)
    if not dest.is_absolute():dest=LAB/dest
    if a.calibration and not a.calibration.is_absolute():a.calibration=LAB/a.calibration
    print("Output",dest)
    try:
        sc,z=personal(named(a.path,a.map),a.profile,a.variant,a.seed,dest,movie=a.movie,calibration=a.calibration)
        est=load(dest/"run.json")["observer"]
        print("first active / s",est["first_s"],"estimate / deg",round(est["final_deg"],4),"released",z["released"])
        if a.save_calibration:calibration_record(dest)
        if not z["ok"]:raise SystemExit(1)
    except Rejection as ex:
        print("Rejected",ex.record)
        raise SystemExit(2)
