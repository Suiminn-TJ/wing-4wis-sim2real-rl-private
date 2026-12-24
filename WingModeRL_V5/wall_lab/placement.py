"""Public receipt only. Never issues motion or alters the task. Distinguish static envelope and the live brake check."""
from types import SimpleNamespace
import math
import numpy as np
from wing_mj.v3.route import wrap
from wing_mj.v4.shield import GAP
from sensing import SurveyDistance,route_view
from scenes import fixture

def guide(scene,profile,tape):
    if "wall_log" not in tape:return
    rows=tape["wall_log"]
    # An accepted wall update is required. Do not give precise advice from a missing observation.
    support=rows[(rows[:,0]<=10)&(rows[:,29]>0)&(rows[:,13]>=0)&(rows[:,20]+rows[:,21]>=8)]
    if not len(support):return dict(available=False,text="启动时没有独立墙面依据，请先核对定位、遮挡和外参。")
    first=support[0]
    pose=first[9:12]
    planned=np.asarray(scene["knots"][0],float)
    bare=profile["layer"]=="D3"
    evaluator=SurveyDistance(SimpleNamespace(route=route_view(fixture(scene,walls_only=bare))))
    gap=evaluator(pose)
    ref=evaluator(planned)
    shift=1000*(planned[:2]-pose[:2])
    turn=math.degrees(wrap(planned[2]-pose[2]))
    valid=ref>=GAP
    observed=int(first[20]>0)+int(first[21]>0)
    info=dict(available=True,first_s=.02*first[0],start_pose=pose.tolist(),target=planned.tolist(),
         measured_gap_mm=gap*1000,goal_gap_mm=ref*1000,minimum_mm=1000*GAP,delta_mm=shift.tolist(),delta_deg=turn,
         static_target_clear=bool(valid),static_initial_clear=bool(gap>=GAP),observable_axes=observed,walls_only=bare)
    label=("仅先验墙体" if bare else "已知地图")
    text=f"起点{label}静态净空估计 {gap*1000:.1f} mm，原线首点参考姿态 {ref*1000:.1f} mm。"
    if not valid:
        text+="首点参考姿态本身低于预测要求。"
        if scene["legs"][0]["hard"] or scene["legs"][0]["spin"]:
            text+="起点已有姿态或动作约束，请复查该处空间，原线和标注保持不变。"
        else:
            # Static what-if at exactly the first point. Never adopt a different start automatically.
            trial=planned.copy()
            for k in range(1,181):
                choices=[]
                for a in (-.25*k,.25*k):
                    trial[2]=wrap(planned[2]+math.radians(a))
                    value=evaluator(trial)
                    if value>=GAP:choices.append((value,a,float(math.degrees(trial[2]))))
                if choices:
                    margin,offset,angle=max(choices)
                    info.update(alternative_deg=angle,alternative_delta_deg=offset,alternative_gap_mm=margin*1000)
                    text+=f"若允许在原首点重设初始朝向，按 0.25° 网格试算，{angle:+.2f}°（相对原设置 {offset:+.2f}°）静态值约 {margin*1000:.1f} mm。需要重新规划验证整段，尚未改动原设置。"
                    break
            else:text+="在原首点 ±45° 内未找到静态通过的初始角。"
    elif observed<2:
        text+="仅一个位置方向有墙面依据，请独立核对沿墙位置。"
    else:
        text+=f"建议重新放车至原首点。相对初始估计，地图 Δx {shift[0]:+.1f} mm，Δy {shift[1]:+.1f} mm，车头 {turn:+.2f}°。"
    text+="仅供复核放车位置，实际制动保护仍独立生效。"
    info["text"]=text
    return info

def preview(scene):
    """Augment the engineering sweep with the original shield's stationary query. Command limits are untouched."""
    from v5_view import compact
    from v5_plan import samples,FLOOR
    view=compact(scene)
    bare=scene.get("prior")=="walls_only"
    from guard_witness import conflicts
    route=route_view(fixture(scene,walls_only=bare))
    distance=SurveyDistance(SimpleNamespace(route=route))
    certificates=conflicts(scene,route)
    if certificates:view["staticConflicts"]=certificates
    items=[]
    for ix,e in enumerate(scene["legs"]):
        # At least every 10 mm of translation or footprint sweep. This remains a sampled warning.
        q,u,*_=samples(e,.010)
        gap=np.array([distance(p) for p in q])
        k=int(gap.argmin())
        if gap[k]>=GAP:continue
        s=e["start"]+u[k]*e["L"]
        warning=(f"第 {e['segment']+1} 段 {s:.3f} m 处，原保护静态查询为 {1000*gap[k]:.2f} mm，"
            f"低于 {1000*GAP:.0f} mm。请复查原线该处的车身朝向与空间。")
        items.append(dict(segment=e["segment"],leg=ix,at_m=s,xy=q[k,:2].tolist(),all_yaws_below_guard=False,
           gap_m=gap[k],conservative_m=gap[k],any_yaw_upper_m=None,message=warning,kind="static_shield_sample"))
    if items:
        current=view.get("warning") or {}
        existing=current.get("locations",[])
        all_items=existing+items
        worst=min(all_items,key=lambda v:(not v["all_yaws_below_guard"],v["conservative_m"]))
        view["warning"]=dict(guard_m=GAP,floor_m=FLOOR,worst=worst,locations=all_items)
    if certificates:
        worst=min(certificates,key=lambda x:x["any_yaw_upper_m"])
        view["warning"]=dict(view.get("warning") or {},guard_m=GAP,floor_m=FLOOR,
             worst=worst,locations=(view.get("warning") or {}).get("locations",[])+certificates)
    return view
