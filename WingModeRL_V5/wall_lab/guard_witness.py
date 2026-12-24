"""Sufficient certificate for an *exact* XY conflict with the surveyed static shield.

A disk of radius min(HALF) is inside every yaw of the rectangular hull. At any
specified centre its distance to a particular surveyed point is an upper
bound on the distance from the hull to the nearest sample. Subtract the
original 5 mm sampling allowance, as in v4.route.Fixture and distance.c.
This is separate from a collision check, a waypoint tolerance and a stop distance.
"""
from math import ceil
import numpy as np
from wing_mj.v4.route import HALF
from wing_mj.v4.shield import GAP

def conflicts(scene,route):
    points=route.boundary
    radius=float(min(HALF))
    padding=float(-route.clearance(np.r_[points[0],0.]))
    if abs(padding-.005)>1.e-10:raise ValueError("待复核原有边界离散余量")
    raw=np.asarray(scene["raw_xy"],float)
    result=[]
    for j,(a,b) in enumerate(zip(raw,raw[1:])):
        v=b-a
        length=float(np.linalg.norm(v))
        if length<1.e-10:continue
        # Project *all* known map samples onto this ordered segment. No path step or angle grid.
        u=np.clip(((points[:,0]-a[0])*v[0]+(points[:,1]-a[1])*v[1])/(length*length),0.,1.)
        delta=a+u[:,None]*v-points
        d2=delta[:,0]**2+delta[:,1]**2
        k=int(np.argmin(d2))
        d=float(np.sqrt(d2[k]))
        upper=max(0.,d-radius)-padding
        if upper>=GAP-1.e-10:continue
        t=float(u[k])
        s=length*t
        centre=(a+v*t).tolist()
        vertex=j if t<1.e-8 else j+1 if t>1.-1.e-8 else None
        if result and vertex==j and result[-1]["vertex"]==vertex:continue
        where=f"路径点 {vertex+1}" if vertex is not None else f"第 {j+1} 段 {s:.3f} m"
        need=radius+padding+GAP-d
        away=delta[k]/d if d>1.e-10 else None
        direction=("沿地图 "+("+" if away[np.argmax(abs(away))]>0 else "−")+"XY"[int(np.argmax(abs(away)))]+" 方向"
            if away is not None and max(abs(away))>.995 else "向远离红色边界点的一侧")
        msg=(f"{where} 处车心若精确过线，任何朝向的静态保护净空都不超过 {upper*1000:.1f} mm"
             f"（含原 {padding*1000:.0f} mm 采样余量），低于 {GAP*1000:.0f} mm。"
             f"建议{direction}检查改线位置。车心离该边界样点至少还需增加 {ceil(need*1000-1.e-8)} mm，"
             "制动和定位余量另计。原线未变。")
        result.append(dict(segment=j,at_m=s,vertex=vertex,xy=centre,boundary=points[k].tolist(),
             pad_m=padding,radius_m=radius,guard_m=GAP,any_yaw_upper_m=upper,
             shortfall_m=need,distance_m=d,all_yaws_below_guard=True,kind="inscribed_survey_sample",message=msg))
    return result
