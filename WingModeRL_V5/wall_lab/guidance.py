"""Read-only survey warnings and stop forensics. Neither changes the safety or scoring logic."""
from sightline import groups, inspect
from walls import DT, Parameters
from wall_filter import WHY
import numpy as np

MIN_SECTORS=Parameters().min_coverage

def span(g):
    start,stop=g["from_m"],g["to_m"]
    distance=f"{start:.2f}～{stop:.2f} m" if stop>start+1.e-4 else f"{start:.2f} m 附近"
    return f"第 {g['segment']+1} 段 {distance}"

def check(scene,mount,radius=1.7,*,blind=0.,step=.050,limit=1000):
    rows,complete=inspect(scene,mount,radius,step=step,blind_deg=blind,limit=limit)
    alerts=groups(rows)
    # Keep the original hard warning distinct from a match exactly at the support threshold.
    thin=groups([dict(r,ok=not(r["ok"] and r["sectors"]==MIN_SECTORS),
                     reason="minimal_support",first_supported_probe_m=None) for r in rows])
    notes=[]
    if alerts:
        e=alerts[0]
        notes.append(f"“测”标出 {len(alerts)} 处单帧匹配不足。首处在{span(e)}，测距按 {radius:.1f} m 试算。")
        if e["first_supported_m"]:
            notes.append(f"首处在 {e['first_supported_m']:.1f} m 试算中恢复匹配，请确认现场有效测距或补充定位依据。")
        else:notes.append("请复核遮挡或补充独立定位依据。")
    else:notes.append(f"已采样位置在 {radius:.1f} m 内均有墙面匹配。")
    if thin:
        notes.append(f"“弱”标出 {len(thin)} 处刚好达到 {MIN_SECTORS} 个有效角扇区的区间。首处在{span(thin[0])}。运动和缺测可能导致失锁。")
    if not complete:notes.append("超出预览采样上限，后续未检查。")
    notes.append("静态预览不保证动态通过，标记与实际失锁点可能不同。")
    return dict(samples=len(rows),complete=complete,alerts=alerts,thin=thin,message="".join(notes),
        range_m=radius,step=step,blind_deg=blind,walls_only=scene.get("prior")=="walls_only")

def loss(scene,z,t):
    """For replay only. The marker is the actual centre at the first request to stop."""
    if z["failure"]!="wall_lost" or z.get("abort_at_s") is None or "wall_log" not in t:return None
    log=t["wall_log"]
    k=min(int(round(z["abort_at_s"]/DT)),len(log)-1)
    latest=np.flatnonzero(log[:k+1,12]>=0)
    i=int(latest[-1]) if len(latest) else None
    leg=int(t["tracking"][min(k,len(t["tracking"])-1),0])
    segment=scene["legs"][leg]["segment"]
    xy=t["trace"][max(0,min(k-1,len(t["trace"])-1)),2:4].tolist()
    age=int(round(1e3*(log[k,0]-log[k,13])*DT)) if log[k,13]>=0 else None
    note=f"“失”标出第 {segment+1} 段 {k*DT:.2f} s 请求退出时的实际车心。"
    note+=f"距上次有效观测的采集时刻已过 {age} ms。" if age is not None else "此前未收到有效观测。"
    reason=WHY[int(log[i,14])] if i is not None else "waiting"
    result=dict(segment=segment,xy=xy,time_s=k*DT,age_ms=age,reason=reason)
    if i is not None:
        stamp=log[i,12]*DT
        sectors=int(log[i,16])
        result.update(sectors=sectors,stamp_s=stamp,arrival_s=i*DT)
        note+=f"最近一帧于 {stamp:.2f} s 开始采集，{i*DT:.2f} s 送达，有效角扇区 {sectors} 个。"
        if reason=="ambiguous" and sectors<MIN_SECTORS:
            note+=f"未达到 {MIN_SECTORS} 个扇区的匹配下限。"
    result["message"]=note
    return result
