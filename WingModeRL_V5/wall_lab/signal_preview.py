"""Advisory static sweep stress test using public plan and survey only. Not a motion permit."""
import cmath
from collections import Counter
import numpy as np
from v5_plan import samples
from scenes import fixture
from sensing import ranges,RAY_ANGLES
from surface import SurfaceMap
from wall_run import local_map
from walls import DEG,RAYS
from guidance import span

DRAWS=8
SEED=4027301
GRID=.100
LIMIT=400

def stress(sc,mount,radius=1.7,*,dropout=.2,noise_mm=5.,blind_deg=0.,limit=LIMIT):
    if not 0<=dropout<=1 or not 0<=noise_mm<50 or not 0<radius<60:raise ValueError("sensor parameters")
    rng=np.random.default_rng(SEED)
    arm=complex(mount.get("x",0.),mount.get("y",0.))
    yaw=mount.get("yaw",0.)*DEG
    blind=abs(np.angle(np.exp(1j*RAY_ANGLES)))<blind_deg*DEG/2
    grid=SurfaceMap(local_map(sc))
    edges=fixture(sc,walls_only=sc.get("prior")=="walls_only").segments
    checks=[]
    reasons=Counter()
    complete=True
    for i,leg in enumerate(sc["legs"]):
        pts,f,*_=samples(leg,GRID)
        count=len(pts) if i+1==len(sc["legs"]) else len(pts)-1
        for slot in range(count):
            if limit and len(checks)>=limit:
                complete=False
                break
            x,y,psi=pts[slot]
            z=complex(x,y)+cmath.rect(1.,psi)*arm
            distance=ranges(np.array([z.real,z.imag,psi+yaw]),edges)
            ok=np.isfinite(distance)&(distance<=radius)&~blind
            keep=ok&(rng.random((DRAWS,RAYS))>=dropout)
            d=distance+rng.standard_normal((DRAWS,RAYS))*noise_mm*.001
            draws=np.where(keep,np.clip(np.rint(500*d),1,65535)*.002,0.)
            failures=Counter()
            for r in draws:
                fit=grid.infer(r,complex(x,y),psi,yaw,arm)
                if not fit.ok:failures[fit.reason]+=1
            reasons.update(failures)
            checks.append(dict(leg=i,segment=leg["segment"],x_m=x,y_m=y,
                 along_m=float(leg["start"]+leg["L"]*f[slot]),failed=sum(failures.values()),
                 reason=failures.most_common(1)[0][0] if failures else "valid"))
        if not complete:break
    # Contiguous warning runs are split on the ordered segment index, also on a return leg.
    alerts=[]
    for k,r in enumerate(checks):
        if not r["failed"]:continue
        if not k or not checks[k-1]["failed"] or checks[k-1]["segment"]!=r["segment"]:
            alerts.append(dict(segment=r["segment"],from_m=r["along_m"],peak=0,count=0))
        h=alerts[-1]
        h["to_m"]=r["along_m"]
        h["count"]+=1
        if r["failed"]>h["peak"]:
            h.update(peak=r["failed"],weak_xy=[float(r["x_m"]),float(r["y_m"])],reason=r["reason"])
    label=f"静态缺测试算按 {100*dropout:g}% 独立丢束、{noise_mm:g} mm 测距噪声，每个采样位姿重放 {DRAWS} 组。"
    if alerts:
        h=max(alerts,key=lambda v:v["peak"])
        label+=f"“缺”标出 {len(alerts)} 处可能失配的区间，{span(h)}最差采样有 {h['peak']}/{DRAWS} 组未匹配。请复核当地有效测距或增加独立定位依据。"
    else:label+="采样处未发现失配。"
    if not complete:label+="超出采样上限的部分未检查。"
    label+="不含运动畸变，不能据此放行。"
    return dict(complete=complete,trials_per_pose=DRAWS,samples=len(checks),grid_m=GRID,rng_seed=SEED,
       radius_m=radius,dropout=dropout,noise_mm=noise_mm,alerts=alerts,message=label,
       peak=max((r["failed"] for r in checks),default=0),failed=sum(reasons.values()),reasons=dict(reasons))

def preview(sc,mount,spec):
    return stress(sc,mount,spec.get("range_m",1.7),dropout=spec["dropout"],
                  noise_mm=spec["noise_mm"],blind_deg=spec.get("blind_deg",0.))
