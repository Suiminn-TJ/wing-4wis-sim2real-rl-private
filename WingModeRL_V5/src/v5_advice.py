"""Explain a rejected sketch. Suggestions never change the task given to the solver or the examiner."""
import copy,math
import numpy as np
from geometry import FOOTPRINT_RADIUS as R,HALF,FLOOR,separations
from wing_mj.v3.route import wrap
from v5_task import Rejection,prepare,target
from v5_plan import compile_task,obstacle_distance


def stationary_turn(task,j,at):
    """Give a verified, optional amendment for two hard yaw intervals meeting at one vertex."""
    if at>1.e-7 or not task["raw"].get("allow_stop_and_rotate",True) or task["spins"][j]:return
    if j:
        incoming=[a for a in task["arrows"][j-1] if a["end"]>=task["L"][j-1]-1.e-8]
        if not incoming:return
        last=incoming[0]["yaw1"]
    else:last=task["start"]
    head=[a for a in task["arrows"][j] if a["start"]<1.e-8]
    if not head:return
    delta=math.degrees(wrap(head[0]["yaw0"]-last))
    if abs(delta)<=3:return
    item=dict(vertex=j,delta_deg=round(delta,9))
    other=copy.deepcopy(task["raw"])
    other.setdefault("spins",[]).append(item)
    try:alternate=compile_task(other)
    except Rejection:return
    assert alternate["raw_xy"]==task["raw"]["path"]
    assert other["heading_constraints"]==task["raw"]["heading_constraints"]
    return dict(spin=item,proposal_lower_m=alternate["min_ref_m"],
      advice=f"若允许在点 {j+1} 先停转 {delta:+.1f}°，原线和强制姿态的全程参考扫掠可通过。采纳后请运行仿真单独验收。")


def explain(raw,rejection):
    result=dict(rejection)
    if rejection["code"] not in ("entry_heading","conflict","sweep"):return result
    task=prepare(raw)
    j=rejection.get("segment")
    at=rejection.get("at_m") or 0.
    if j is None:return result
    A=task["arrows"][j]
    L=task["L"][j]
    if rejection["code"]=="entry_heading":
        proposal=stationary_turn(task,j,at)
        if proposal:result.update(proposal)
        else:result["advice"]=f"从第 {j+1} 段的 {at:.2f} m 处检查相邻姿态的衔接和进入前的转向空间。"
    elif rejection["code"]=="conflict":
        ids=[str(a["index"]+1) for a in A if a["start"]<=at+1.e-8 and a["end"]>at]
        result["advice"]="请复核标注 "+ "、".join(ids)+" 的重叠部分。原文件未更改。"
    else:
        world=task["world"]
        count=math.ceil(L/.005)
        x=np.linspace(task["xy"][j],task["xy"][j+1],count+1)
        s=np.linspace(0.,L,count+1)
        free=obstacle_distance(x,world)
        i=int(np.argmin(free))
        min_room=float(free[i]-min(HALF))
        if min_room<FLOOR:
            reason="可能直接与实体重叠" if min_room<0 else "无法保留 50 mm 底线"
            result["advice"]=f"第 {j+1} 段 {s[i]:.2f} m 的最近边界距中心仅 {free[i]*1000:.0f} mm，车体内切半径为 200 mm，{reason}。请复核此处的路径或障碍位置。"
            result.update(witness_at_m=float(s[i]),witness="inscribed_disk")
            return result
        for a in A:
            q=(s>=a["start"])&(s<=a["end"])
            if not np.any(q):continue
            poses=np.column_stack((x[q],target(a,s[q])))
            hull,wheel=separations(poses,world)
            # A rotation by epsilon cannot improve separation by more than R*epsilon.
            upper=np.minimum(hull,wheel)+R*math.radians(a["tol"])
            i=int(np.argmin(upper))
            if upper[i]<FLOOR:
                result["advice"]=f"第 {j+1} 段 {s[q][i]:.2f} m 处，即使用足 ±{a['tol']:g}°，净空上界也仅 {1000*upper[i]:.1f} mm。请复核标注 {a['index']+1} 所在位置。"
                result.update(witness_at_m=float(s[q][i]),witness="required_pose")
                return result
        index=np.flatnonzero((s<=at)&(free>=R+FLOOR))
        if len(index):
            pos=s[index[-1]]
            result["advice"]=f"同段较早的 {pos:.2f} m 位置可容纳整圈旋转，可在附近复核转向时机。仍需重新检查全线。"
        else:
            result["advice"]=f"第 {j+1} 段 {at:.2f} m 之前没有找到可容纳整圈扫掠的采样点。请检查更早的开阔位置。"
    return result


def guard_warning(scene):
    """A sufficient warning. The static floor and the online braking check remain distinct.
    In D3 consult only the plan and its wall-only world. Never use held-out object coordinates.
    """
    from wing_mj.v4.shield import GAP
    if scene["min_ref_m"]>=GAP:return None
    from v5_plan import scan
    from v5_task import build_map
    world=scene["world"]
    if scene.get("prior")=="walls_only":
        world=build_map(dict(free_rects=world["free_rects"]))
    candidates=[]
    for i,e in enumerate(scene["legs"]):
        if e["min_m"]>=GAP:continue
        q,f,_,pad,h,r=scan(e,world,.0025,True)
        min_gap=np.minimum(h,r)
        dr=obstacle_distance(q,world)
        k=int(np.argmin(dr))
        inc=float(dr[k]-min(HALF))
        universal=inc<GAP
        if not universal:k=int(np.argmin(min_gap))
        j=e["segment"]
        st=e["start"]+float(f[k])*e["L"]
        xy=q[k,:2].tolist()
        gap=float(min_gap[k])
        desc=(f"车心精确经过这里时，任何车头方向的净空上界仅 {inc*1000:.1f} mm。" if universal else
              f"规划姿态的采样净空为 {gap*1000:.1f} mm，考虑采样间隙后不能保证预测裕量。")
        reason=f"第 {j+1} 段 {st:.3f} m 处接近制动保护边界。"+desc
        if universal:
            reason+=f"请复核 ({xy[0]:.3f}, {xy[1]:.3f}) 附近的路径点。即使静止，中心至最近边界也至少应有 {(min(HALF)+GAP)*1000:.0f} mm 才可能满足原预测裕量。"
        else:reason+="建议在前一开阔位置检查转向时机。"
        candidates.append(dict(segment=j,leg=i,at_m=st,xy=xy,all_yaws_below_guard=bool(universal),
            gap_m=gap,conservative_m=float(np.min(min_gap)-pad),any_yaw_upper_m=inc if universal else None,
            message=reason))
    if not candidates:return None
    worst=min(candidates,key=lambda c:(not c["all_yaws_below_guard"],c["conservative_m"]))
    return dict(worst=worst,locations=candidates,guard_m=float(GAP),floor_m=float(FLOOR))
