"""Verified archive reader and portable time-sliced sensor replays."""
import argparse
from functools import lru_cache
from pathlib import Path
import base64,gzip,json
import numpy as np
from common import load,sha,plain,write
from metrics import fields
from wing_mj.v3.route import wrap
from v5_control import reference
from v5_view import jsfile
import v5_view
from wall_filter import WHY
from walls import DT,DEG
from study_wall import read
from one_wall import CODES,ALL_APPROACH,SMOOTH_NAMES,WHEEL_VARIANTS,RANGES
from placement import guide
import surface_plan as jp
import confirm as kp
import calibration as cp
import sweep_study as sp
import reach_study as rp
import auto_study as ap
import qualify as qp
import mount_roll as mp
import integrity_study as ip
import travel_study as dp
import interruption as bp
import field_study as fp
import common_study as co
import distance_trial as exr
import phase_study as phase
import corner_study as corner
import joined_study as joined
import arrival_study as arrival
import tour_study as tour
import common_axis as shared
from study import physical
from plan_wall import W,E,SPEC,lookup,scoring,verify,WITH_RAYS
from compare import read as csv_read

ORIGINAL=v5_view.unpack
VIRTUAL=W/"registered"
@lru_cache(maxsize=1)
def registered():
    jobs={j["tag"]:j for j in load(SPEC/"jobs.json")}
    assert len(jobs)==load(SPEC/"lock.json")["total"]
    for x in load(jp.SPEC/"jobs.json"):
        if x.get("reference"):continue
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in kp.registry().values():
        if kp.reference(x):continue
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(bp.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for study in (ip,dp,fp,co,exr,phase,corner,joined,arrival,tour):
        for x in study.registered():
            assert x["tag"] not in jobs
            jobs[x["tag"]]=x
    for x in load(mp.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(qp.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(ap.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(rp.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(sp.SPEC/"jobs.json"):
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    for x in load(cp.SPEC/"lock.json")["jobs"]:
        assert x["tag"] not in jobs
        jobs[x["tag"]]=x
    return jobs

def wheel_unpack(tag):
    """Restore the recorded pair, without simulating the wheels from the reference."""
    import wheel_spec as s
    import wheel_study as study
    record=next(q for q in s.jobs() if q["tag"]==tag or q["prior_tag"]==tag)
    sd=record["seed"]
    candidate=record["tag"]==tag
    sc,alt,notes=study.plans(record)
    key=sha(s.SPEC/"lock.json")
    h,t=study.acquire(record,0,sc,key,True)
    if candidate and notes:
        h,t=study.acquire(record,1,alt,key,True,h,t)
        sc=alt
    scan=record["profile"]==s.SCAN
    j=record["job"]
    cfg=j["config"] if scan else {"layer":"D2"}
    recipe=j if scan else dict(config=cfg,seed=sd)
    row=dict(h["row"],method=tag.split("__")[-1],seed=sd,profile_id=record["profile"],profile=cfg,
        trace_sha=h["evidence"],signal_recipe=recipe,wheel_plan=notes if candidate else [])
    stats=study.d.verify_score(sc,h["row"],t)
    for k in ("ok","elapsed_s","failure","released"):assert h["stats"][k]==stats[k]
    if scan:
        stats,_=co.score(sc,t,stats,j["sensor"],tag)
        info=mp.fit_for(j["cal_session"])
        row.update(method="WALL-"+row["method"],profile_id=record["stage"],
             external_calibration=dict(angle=info["calibrated_mount_deg"],session=info["session"],time=info["duration_s"]))
    return scoring(sc,cfg),row,stats,t

def unpack(path):
    if path.parent!=VIRTUAL:return ORIGINAL(path)
    if "__KEEP-" in path.name or "__ENTRY-RL-" in path.name:
        from choice_clips import unpack as choice
        return choice(path.name)
    if path.name not in registered():
        import replay_motion
        if path.name in replay_motion.registry():return replay_motion.unpack(path.name)
    if path.name.endswith(("__X17W","__V5-WHEEL")) or "__fresh_wheel__" in path.name:
        return wheel_unpack(path.name)
    j=registered()[path.name]
    if j["method"]=="JC":
        p=cp.OUT/j["tag"]
        meta=load(p.with_suffix(".json"))
        assert meta["registration"]==sha(cp.SPEC/"lock.json") and meta["evidence"]==sha(p.with_suffix(".npz"))
        m=meta["job"]
        assert all(m[k]==v for k,v in j.items() if k!="extrinsic")
        c=cp.HOME/"sessions"/(j["cal_session"]+".json")
        assert m["calibration_sha"]==sha(c) and m["extrinsic"]["yaw"]==load(c)["result"]["calibrated_mount_deg"]
        with np.load(p.with_suffix(".npz")) as a:t=dict(a)
        assert physical(t)==meta["state_sha"]
        j=m
    elif j["profile"]==tour.FRESH:
        meta,t=tour.read(j,sha(tour.SPEC/"lock.json"))
    elif arrival.registry_key(j):
        meta,t=arrival.read(j,sha(arrival.SPEC/"lock.json"))
    elif joined.registry_key(j):
        meta,t=joined.read(j,sha(joined.SPEC/"lock.json"))
    elif j["method"] in corner.VARIANTS or j["profile"]==corner.FRESH:
        meta,t=corner.read(j,sha(corner.SPEC/"lock.json"))
    elif j["method"] in phase.VARIANTS or j["profile"]==phase.FRESH:
        meta,t=phase.read(j,sha(phase.SPEC/"lock.json"))
    elif j["method"] in exr.VARIANTS:
        meta,t=exr.read(j,sha(exr.SPEC/"lock.json"))
    elif j["profile"] in co.PROFILES:
        meta,t=co.read(j,sha(co.SPEC/"lock.json"))
    elif j["profile"]==fp.GROUP or j["method"]=="Z17" and j["profile"] in fp.FIXED:
        meta,t=fp.read(j,sha(fp.SPEC/"lock.json"))
    elif j["profile"] in bp.PHASE:
        meta,t=bp.read(j,sha(bp.SPEC/"lock.json"))
    elif j["profile"] in dp.OFFSETS:
        meta,t=dp.read(j,sha(dp.SPEC/"lock.json"))
    elif j["profile"] in ip.OFFSETS or j["method"]=="I17":
        meta,t=ip.read(j,sha(ip.SPEC/"lock.json"))
    elif j["profile"]=="rolling_mount":
        meta,t=mp.read(j,sha(mp.SPEC/"lock.json"))
    elif j["method"] in qp.METHODS:
        meta,t=qp.read(j,sha(qp.SPEC/"lock.json"))
    elif j["method"] in ap.METHODS:
        meta,t=ap.read(j,sha(ap.SPEC/"lock.json"))
    elif j["method"] in rp.DISTANCE:
        meta,t=rp.read(j,sha(rp.SPEC/"lock.json"))
    elif j["method"] in ("R","U","G"):
        meta,t=sp.read(j,sha(sp.SPEC/"lock.json"))
    elif j["method"]=="K" or j["stage"] in ("new","repeat"):
        meta,t=kp.read(j,sha(kp.SPEC/"lock.json"))
    elif j["method"]=="J" or j["stage"]=="confirm":
        from robustness import read as read_surface
        meta,t=read_surface(j,sha(jp.SPEC/"lock.json"))
    else:meta,t=read(j,sha(SPEC/"lock.json"))
    row=dict(meta["row"],method=CODES[j["method"]],profile_id=j["profile"],profile=j["config"],
             trace_sha=meta["evidence"],signal_recipe=j)
    if j["profile"]==tour.FRESH or arrival.registry_key(j) or joined.registry_key(j):
        module=tour if j["profile"]==tour.FRESH else arrival if arrival.registry_key(j) else joined
        info=mp.fit_for(j["cal_session"])
        row["external_calibration"]=dict(angle=info["calibrated_mount_deg"],session=info["session"],time=info["duration_s"])
        note=module.plans()[j["tag"]]
        row["advance_planning"]=note["advance"]
        if j["method"] in (*joined.VARIANTS,*arrival.VARIANTS):
            extra={u["vertex"]:u for u in note["merged"]+note.get("arrival",[])}
            row["corner_plan"]=[{**v,**extra.get(v["vertex"],{})} for v in note["pivots"]]
        sc=module.scene(j)
        result=meta["stats"]
        if j["method"].startswith("X"):result,_=co.score(sc,t,result,j["sensor"],j["tag"])
        return scoring(sc,j["config"]),row,result,t
    if j["method"] in corner.VARIANTS or j["profile"]==corner.FRESH:
        info=mp.fit_for(j["cal_session"])
        row["external_calibration"]=dict(angle=info["calibrated_mount_deg"],session=info["session"],time=info["duration_s"])
        entry=load(corner.SPEC/"plans.json")[j["tag"][:-1]+"C"]
        row["advance_planning"]=entry["advance"]
        if j["method"] in corner.VARIANTS:row["corner_plan"]=entry["changes"]
        sc=corner.scene(j)
        result=meta["stats"]
        if j["profile"]!=fp.GROUP:result,_=co.score(sc,t,result,j["sensor"],j["tag"])
        return scoring(sc,j["config"]),row,result,t
    planning_job=exr.source(j) if j["method"] in exr.VARIANTS else phase.source(j)
    if j["profile"]==phase.FRESH:
        row["advance_planning"]=load(phase.SPEC/"plans.json")[co.key_for(planning_job)]["changes"]
    elif j["profile"] in co.PROFILES:
        row["advance_planning"]=load(co.SPEC/"plans.json")[co.key_for(planning_job)]["changes"]
    elif j["method"] in (*qp.METHODS,"Z17P","Z17","Z34","I17","D17"):
        plans=fp.SPEC if j["profile"]==fp.GROUP else qp.SPEC
        row["advance_planning"]=load(plans/"plans.json").get(j["scene"],[])
    if j["method"] in ap.METHODS:
        row["advance_planning"]=load(ap.SPEC/"plans.json").get(j["scene"],[])
    if j["method"]=="K":
        row["advance_planning"]=load(kp.SPEC/"plans.json").get(j["scene"],[])
    if j["method"]=="JC":
        info=load(cp.HOME/"sessions"/(j["cal_session"]+".json"))["result"]
        row["external_calibration"]=dict(angle=info["calibrated_mount_deg"],session=j["cal_session"],time=info["source_s"])
    if j["method"] in ("Z17","X17","Z34","X34",*phase.VARIANTS):
        info=mp.fit_for(j["cal_session"])
        row["external_calibration"]=dict(angle=info["calibrated_mount_deg"],session=info["session"],time=info["duration_s"])
    if j["profile"] in (*co.PROFILES,phase.FRESH):
        sc=phase.scene(j) if j["profile"]==phase.FRESH else co.scene(planning_job)
        result,_=co.score(sc,t,meta["stats"],j["sensor"],j["tag"])
        return scoring(sc,j["config"]),row,result,t
    if j["method"] in (*qp.METHODS,"Z17P","Z17","Z34","I17","D17"):sc=fp.scene(j["scene"])
    elif j["method"] in ap.METHODS:sc=ap.scene(j["scene"])
    elif j["method"] in ("G","U","R","R24","R34"):sc=sp.scene(j["scene"])
    else:sc=kp.scene(j["scene"],j["method"])
    return scoring(sc,j["config"]),row,meta["stats"],t

def log_for(t):
    f=fields(t)
    n=len(f["time"])
    y=t["trace"][:,13:16]
    raw=y.copy()
    if "yaw_log" in t:raw[:,2]=t["yaw_log"][1:,1]
    r=t.get("wall_log")
    if r is not None:raw[:]=r[np.minimum(np.arange(n)+1,len(r)-1),2:5]
    d=np.column_stack([wrap(raw[:,2]-f["yaw"])/DEG,wrap(y[:,2]-f["yaw"])/DEG,
         1.e3*np.hypot(raw[:,0]-f["x"],raw[:,1]-f["y"]),1.e3*np.hypot(y[:,0]-f["x"],y[:,1]-f["y"])])
    return raw,y,d

def message(z):
    code=z["failure"]
    text={
        "direction_conflict":"轮速推算与墙面观测的移动方向持续不一致。请复核测距安装角、轮组反馈、打滑与同步。此次停机不计成功。",
        "station_stall":"独立路线进度连续 15 秒未达到增量要求，已请求交权。请复查短段上的转动和制动过程。",
        "no_progress":"持续 15 秒未取得足够进展，已请求受控退出。请检查短段转向与转向轮对齐状态。",
        "time_reserve":"超出 125 秒仿真任务预算，已请求受控退出。",
        "blocked_start":"起点附近持续被原保护拦截。请核查起步朝向、贴墙距离和原线上的放车位置。",
        "wall_lost":"局部观测连续失效。请核查遮挡、可见墙面、外参和数据年龄。",
        "wall_disagree":"首帧墙面残差过大。请核查地图与设备安装参数。",
        "pose_conflict":"外部定位与传感器观测持续不一致。请复核坐标系、定位和安装外参。",
        "stale_pose":"定位过期，保护层要求停车。",
        "protection":"仿真真值保护中止。检查整车位置、定位坐标系与净空。",
        "device_axis":"车头通过了原验收，实际设备轴未满足标注。检查测距与任务方向是否共用正确的安装角。",
        "dock_miss":"终点位置或姿态未持续达标。",
        "interval_yaw":"强制区内的真实朝向超出容差。请检查标注入口附近的定位误差。",
        "fixed_yaw":"固定航向超差。请检查起步时的定位偏差。",
        "timeout":"超时。请检查保护限停、方向切换和控制权状态。",
    }.get(code,"" if z["ok"] else "未满足原验收要求。")
    if not z["released"]:text+=" 末帧未确认交权。"
    elif not z["ok"]:text+=" 已交权，仍按失败计。"
    return text

def detail(path):
    from unittest.mock import patch
    sc,row,z,t=unpack(path)
    with patch.object(v5_view,"unpack",lambda p:(sc,row,z,t)):
        replay=v5_view.replay(path)
    _,_,delta=log_for(t)
    align=dict(values=np.round(delta,4).tolist(),signals=list(WHY))
    if "wall_log" in t:
        r=t["wall_log"]
        recent=np.maximum.accumulate(np.where(r[:,12]>=0,np.arange(len(r)),0))
        i=recent[np.minimum(len(r)-1,np.arange(len(delta))+1)]
        align["wall"]=np.column_stack([r[i,14],r[i,15],r[i,20]+r[i,21],r[i,32],r[i,27],r[i,12]*DT]).round(4).tolist()
    replay["alignment"]=align
    replay["yawOrigin"]=float(sc["legs"][0]["theta0"])
    replay["diagnosis"]=message(z)
    if z["failure"]=="blocked_start":
        advice=guide(sc,row["signal_recipe"]["config"],t)
        if advice:replay["diagnosis"]+="\n"+advice["text"]
    if row["method"] in ("WALL-I17","WALL-D17"):
        from integrity_run import examine as short
        from travel_run import examine as distance
        check=(short if row["method"]=="WALL-I17" else distance)(sc,row["signal_recipe"],t)
        alarm=check.first_alarm
        value=(f"第 {alarm['time_s']:.2f} s 方向差 {alarm['degree']:+.2f}°，观测跨度 {alarm['span_m']:.2f} m。"
               if alarm else f"可判读的方向比较共 {check.credible} 次。未触发退出，不等于标定通过。" if check.credible else "缺少足够的连续位移，方向一致性无法判定。")
        replay["diagnosis"]=(replay["diagnosis"]+"\n"+value).strip()
        replay["directionAlarm"]=alarm
    if row.get("external_calibration"):replay["calibration"]=row["external_calibration"]
    if "sweep_coverage" in t:
        name={**{CODES[k]:f"{RANGES[k]:.1f} m "+v for k,v in SMOOTH_NAMES.items()},**{CODES[k]:f"{RANGES[k]:.1f} m 同机标定 · 舵轮回转对照" for k in ("X20W","X24W","X34W")},"WALL-X17W":"1.7 m 同机标定 · 舵轮回转对照","WALL-X20A":"2.0 m 同机标定 · 进点姿态","WALL-X24A":"2.4 m 同机标定 · 进点姿态","WALL-X17A":"1.7 m 同机标定 · 进点姿态","WALL-X34A":"3.4 m 同机标定 · 进点姿态","WALL-X17M":"1.7 m 同机标定 · 合并自由段转向","WALL-X34M":"3.4 m 同机标定 · 合并自由段转向","WALL-Z17M":"1.7 m 独立标定 · 合并自由段转向","WALL-Z34M":"3.4 m 独立标定 · 合并自由段转向","WALL-X17C":"同机标定 · 邻束取样与拐点转向","WALL-Z17C":"独立标定 · 邻束取样与拐点转向","WALL-X17P":"同机共用标定 · 邻束取样","WALL-Z17P":"定位独立标定 · 邻束取样","WALL-X34":"3.4 m 假设 · 定位和任务共用标定","WALL-Z34":"3.4 m 假设 · 单独标定定位","WALL-X17":"同一台雷达 · 定位和任务共用标定","WALL-I17":"方向检查 · 4 秒窗口","WALL-D17":"方向检查 · 按位移积累","WALL-Z17":"1.7 m 逐束测距与独立标定","WALL-V17":"1.7 m 联合规划与停滞保护","WALL-V34":"3.4 m 联合规划与停滞保护","WALL-L34":"3.4 m 平顺性对照","WALL-K17":"1.7 m 运动校正与提前规划","WALL-K34":"3.4 m 运动校正与提前规划","WALL-R24":"2.4 m 运动校正","WALL-R34":"3.4 m 运动校正","WALL-R":"1.7 m 运动校正","WALL-U":"未作运动校正","WALL-G":"同时采集参考"}[row["method"]]
        if row["profile_id"] in dp.OFFSETS:name+="，低速检查 0.10 m/s"
        replay["sweep"]=f'{name}。按首束计龄，接收时 {row["signal_recipe"]["sensor"]["lag_ms"]} ms。'
    if "phase_checks" in t:
        checks=t["phase_checks"]
        log=t["wall_log"]
        accepted=[int(k) for k in checks[checks[:,-1]>0,0] if log[k,29] and log[k,13]==log[k,12]]
        replay["phaseTimes"]=[k*DT for k in accepted]
        replay["diagnosis"]+=f"\n固定抽样证据不足 {len(checks)} 帧，使用邻束更新 {len(accepted)} 帧。预检沿用固定抽样。"
    if row["method"] in ("WALL-X17C","WALL-Z17C","V5-OMNI+","V5-ENTRY",*[CODES[m] for m in (*joined.VARIANTS,*ALL_APPROACH)]):
        if "innovation" in row:
            a=row["innovation"]
            replay["diagnosis"]+=f'\n逐拍复核 {a["replayed"]} 次控制输入。位置和航向修正峰值 {a["command_shift_mm"]:.2f} mm、{a["command_shift_deg"]:.3f}°。进度和保护沿用未滤波定位。'
        if "pivot_control" in row:
            motor=row["pivot_control"]
            replay["diagnosis"]+=f'\n自动转身共 {motor["eligible"]} 拍，其中 {motor["altered"]} 拍调整过角速度或车心修正速度。指定原地掉头沿用原控制。'
        if row["method"] in [CODES[k] for k in WHEEL_VARIANTS]:
            extra=[e for e in sc["legs"] if e.get("wheel_pivot")]
            replay["wheelPlan"]=row.get("wheel_plan",[])
            replay["diagnosis"]+="\n舵轮回转对照。" + ("、".join(
                ("起点" if e is sc["legs"][0] else "第 "+str(e["segment"]+1)+" 个点")+
                f'原地转 {np.degrees(e["theta1"]-e["theta0"]):.1f}°' for e in extra)+"。" if extra
                else "未增加转身。")
            count=sum(bool(n.get("flow")) for n in replay["wheelPlan"])
            if count:replay["diagnosis"]+=f"对 {count} 段自由区重新安排了朝向变化。"
        pivots=[e for e in sc["legs"] if e.get("corner_pivot")]
        replay["diagnosis"]+=f"\n利用原有拐点停转 {len(pivots)} 次。额外转向也验收转心和转角。"
    if row["profile_id"] in bp.PHASE:
        when=row["signal_recipe"]["sensor"]["blackout_s"]
        replay["diagnosis"]+=f"\n第 {when:.2f} s 起回波全部缺失，保留首个受影响扫描中的早期实测光束。"
    if "advance_planning" in row:replay["anticipation"]=row["advance_planning"]
    if path.parent==VIRTUAL:
        cohort=row.get("motion_record")
        j=row["signal_recipe"] if cohort else registered()[path.name]
        replay["sealed"]=dict(stage=j["stage"],profile=j["profile"],stim=j.get("stim"))
        if cohort:
            replay["sealed"]["motion"]=cohort
            if cohort=="delay":
                replay["diagnosis"]+=f'\n转向指令延迟 {j["config"]["steering_ms"]} ms，定位系偏转 {j["stim"]["deg"]:+.1f}°，设备偏装 {j["sensor"]["drift_deg"]:+.1f}°。'
    from placement import preview
    view=preview(sc)
    if "corner_plan" in row:view["corners"]=row["corner_plan"]
    if "wheel_plan" in row:view["wheelPlan"]=row["wheel_plan"]
    if "advance_planning" in row:view["advance"]=row["advance_planning"]
    recipe=row["signal_recipe"]
    if "continuity" in t and (not z["ok"] or "innovation" in row or "wheel_plan" in row or row["method"] in ("WALL-R24","WALL-R34","WALL-K17","WALL-K34","WALL-I17","WALL-D17","WALL-Z17","WALL-X17","WALL-X34","WALL-Z34","WALL-X17P","WALL-Z17P","WALL-X17C","WALL-Z17C","WALL-X17W","WALL-X17A","WALL-X20A","WALL-X24A","WALL-X34A","WALL-X17M","WALL-Z17M","WALL-X34M","WALL-Z34M","WALL-V17","WALL-V34","WALL-L34")):
        from guidance import check
        opts=recipe["sensor"]
        view["visibility"]=check(sc,recipe.get("extrinsic") or {},opts.get("range_m",1.7),blind=opts.get("blind_deg",0.))
        if "sweep_coverage" in t and opts.get("dropout",0)>=.20:
            from signal_preview import preview as risk_preview
            view["stress"]=risk_preview(sc,recipe["extrinsic"],opts)
    from guidance import loss
    marker=loss(sc,z,t)
    if marker:
        view["loss"]=marker
        replay["diagnosis"]+="\n"+marker["message"]
    drawing=sc["input"]
    if "physical_device_deg" in z:
        view["plannedDevice"]=z["planning_device_deg"]
        replay["physicalDevice"]=z["physical_device_deg"]
        replay["priorVerdict"]=z["before_axis_failure"]
        replay["diagnosis"]+=(f'\n同一台雷达。换算采用 {view["plannedDevice"]:+.3f}°，仿真安装 {replay["physicalDevice"]:+.1f}°。'
             f'车头约束峰值 {z["before_axis_peak_deg"]:.3f}°，设备区间通过 {z["physical_device_met"]}/{z["device_zones"]}。')
        folder={tour.FRESH:tour.SPEC,arrival.FRESH:arrival.SPEC,phase.FRESH:phase.SPEC,corner.FRESH:corner.SPEC,joined.FRESH:joined.SPEC,joined.SAME:joined.SPEC}.get(row["profile_id"],co.SPEC)
        if row.get("motion_record"):
            from one_wall import named
            drawing=named(sc["id"])
        else:drawing=load(folder/"tasks"/(sc["id"]+".json")) if path.parent==VIRTUAL else load(path.parent/"input.json")
    return dict(plan=view,task=drawing,replay=replay)

def instrument_signal(sc,z,times,trace):
    """Signed error at public plot samples. Interval boundaries and peaks are scored at 1 ms."""
    from v5_task import target
    if not any(a["axis"]=="device" for a in sc["arrows"]):return []
    assume=sc["input"]["device_yaw_deg"]
    mount=z.get("physical_device_deg",assume)
    xy=np.asarray(sc["raw_xy"])
    intervals={v["index"]:v for v in z["angles"] if "start_s" in v}
    out=[]
    for a in sc["arrows"]:
        if a["axis"]!="device" or a["index"] not in intervals:continue
        edge=intervals[a["index"]]
        select=np.flatnonzero((times>=edge["start_s"]-1e-9)&(times<=edge["end_s"]+1e-9))
        i=a["segment"]
        step=xy[i+1]-xy[i]
        s=(trace[select,2:4]-xy[i])@(step/np.linalg.norm(step))
        err=(np.rad2deg(trace[select,4]-target(a,s))+mount-assume+180.)%360.-180.
        assert not len(err) or max(abs(err))<=edge["peak_deg"]+.0002
        out.append(dict(index=a["index"],from_s=edge["start_s"],to_s=edge["end_s"],peak_deg=edge["peak_deg"],
                     peak_s=edge["peak_s"],tol=a["tol"],points=np.c_[times[select],err].round(6).tolist()))
    return out

def slice_trial(tag):
    sc,row,z,t=unpack(VIRTUAL/tag)
    f=fields(t)
    raw,used,delta=log_for(t)
    j=row.get("signal_recipe") or registered()[tag]
    times=f["time"]
    speed=np.hypot(*t["qpos_qvel"][:,15:17].T)
    # 20 ms dynamics are retained; case files also contain the full unmodified 1 ms exam tape.
    heading=[reference(sc["legs"][int(k)],pose)[2] for k,pose in zip(f["public_leg"],t["trace"][:,2:5])]
    signal=np.column_stack([times,t["trace"][:,2:5],raw,used,heading,delta,f["clearance"]*1000,speed,
         f["age_ms"],f["mode"],f["owner"],f["exiting"],f["public_leg"],f["want_vx"],f["want_vy"],
         f["guard_vx"],f["guard_vy"]])
    pack=[]
    if "wall_log" in t:
        r=t["wall_log"]
        history=r[np.minimum(np.arange(len(times))+1,len(r)-1)]
        good=history[:,13]>=0
        signal=np.column_stack([signal,np.where(good,np.rint((history[:,0]-history[:,13])*DT*1000),-1),history[:,29]])
        packets=dict(zip(t["ray_tick"],t["ray_units"]))
        ex=j["extrinsic"]
        resampling={item[0]:item.tolist() for item in t.get("phase_checks",[])}
        for x in r[r[:,12]>=0]:
            # Display in the sensor's own frame. Project wall outlines from the calibrated pose
            # at acquisition. We never warp a later pose back into the scan.
            k=int(x[12])
            values=packets[k]
            origin=r[k,9:12].copy()
            a=origin[2]
            c,s=np.cos(a),np.sin(a)
            origin[:2]+=np.dot([[c,-s],[s,c]],[ex.get("x",0.),ex.get("y",0.)])
            origin[2]+=ex.get("yaw",0.)*DEG
            b64=base64.b64encode(values.astype("<u2").tobytes()).decode("ascii")
            pack.append([round(x[0]*DT,3),round(k*DT,3),WHY[int(x[14])],int(x[15]),int(x[16]),
                int(x[20]+x[21]),int(x[32]),int(np.count_nonzero(values)),round(x[27],4),*origin.round(6).tolist(),b64,
                *(t["continuity"][int(x[0])].tolist() if "continuity" in t else [])])
            if j["method"] in ("R","R24","R34","K17","K34","Z17","X17","Z34","X34","I17","D17",*qp.METHODS,*phase.VARIANTS,*corner.VARIANTS,*joined.VARIANTS,*arrival.VARIANTS):
                from sweep import phases,corrected_points,bin_first,STEPS
                relative=r[k:k+STEPS+1,5:8]
                cloud=corrected_points(values,relative,phases(j["direction"]),ex["yaw"]*DEG,complex(ex["x"],ex["y"]))
                result=bin_first(cloud)
                assert len(pack[-1])==15
                assert np.count_nonzero(result)==t["sweep_coverage"][len(pack)-1,3]
                pack[-1].append(base64.b64encode(result.astype("<u2").tobytes()).decode())
                if int(x[0]) in resampling:
                    extra=resampling[int(x[0])]
                    pack[-1].append([extra[1],extra[3],extra[-1],int(x[29] and x[13]==x[12] and extra[-1])])
    elif "scan_range" in t:
        for stamp,origin,ranges in zip(t["scan_time"],t["scan_origin"],t["scan_range"]):
            units=np.rint(500*np.where(np.isfinite(ranges),ranges,0.)).astype("<u2")
            units64=base64.b64encode(units.tobytes()).decode("ascii")
            pack.append([round(stamp,3),round(stamp,3),"native",0,0,0,0,int(np.count_nonzero(units)),0.,*origin.round(6).tolist(),units64])
    events=[{k:a[k] for k in ("start_s","end_s","peak_s","peak_deg","ok")} for a in z["angles"] if "peak_s" in a]
    keys=("ok","failure","elapsed_s","max_constraint_deg","min_clearance_m","released","abort_reason",
          "no_motion_s","dense_rms_m","arrow_count","arrows_passed","progress","goal_yaw_deg","collision",
          "abort_release_s","guard_block_s","age_max_ms","switches","jerk_rms_m_s3","ordered","safe","truth_period_ms")
    return dict(method=j["method"],scene=j["scene"],tag=tag,profile=j["profile"],seed=j["seed"],stim=j.get("stim"),
        axisTrace=instrument_signal(sc,z,times,t["trace"]),
        spec=j.get("sensor"),device=z.get("physical_device_deg",sc["input"].get("device_yaw_deg")),plannedDevice=sc["input"].get("device_yaw_deg"),series=np.round(signal,6).tolist(),scans=pack,events=events,metrics={k:z[k] for k in keys},
        abort=row.get("abort_at_s"),note=message(z),path=sc["raw_xy"],free=sc["world"]["free_rects"],
        walls=[e["rect"] for e in sc["world"]["walls"]],arrows=sc["arrows"],hash=row["trace_sha"],
        objects=[] if j["config"]["layer"]=="D3" else [e["rect"] for e in sc["world"]["objects"]],
        initial=sha_initial(t),placement=guide(sc,j["config"],t) if z["failure"]=="blocked_start" else None)

def sha_initial(t):
    from study import array_sha
    return array_sha(t["initial"])

def packed(tag):
    return base64.b64encode(gzip.compress(json.dumps(slice_trial(tag),allow_nan=False,default=plain,
                         separators=(",",":")).encode(),compresslevel=6,mtime=0)).decode("ascii")

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("tags",nargs="*")
    a=p.parse_args()
    print(sp.verify(),cp.verify())
    for k in a.tags:
        if k not in registered():raise ValueError("unregistered trial")
        target=W/"bundle"/(k+".js")
        q=packed(k)
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text('window.cacheWall["'+k+'"]="'+q+'";\n')
        print(k,len(q))
