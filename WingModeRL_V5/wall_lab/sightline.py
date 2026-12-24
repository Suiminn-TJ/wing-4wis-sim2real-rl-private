"""Advisory visibility test on fixed poses and surveyed geometry, never controller input.

A reference pose gives an expected return pattern, not proof of dynamic observability.
Unknown objects are excluded in D3. No enlargement or smoothing of a submitted route.
"""
import cmath
import numpy as np
from v5_plan import samples
from scenes import fixture
from sensing import ranges,RAY_ANGLES
from surface import SurfaceMap
from wall_run import local_map
from walls import DEG

def inspect(scene,mount,cutoff=1.7,*,step=.050,blind_deg=0.,limit=1000):
    blind=abs(np.angle(np.exp(1j*RAY_ANGLES)))<blind_deg*DEG/2
    grid=SurfaceMap(local_map(scene))
    bare=scene.get("prior")=="walls_only"
    edges=fixture(scene,walls_only=bare).segments
    offset=complex(mount.get("x",0.),mount.get("y",0.))
    yaw=mount.get("yaw",0.)*DEG
    rows=[]
    offsets=[q for q in (cutoff,2.4,3.4) if q>=cutoff]
    offsets=sorted(set(offsets))
    for i,leg in enumerate(scene["legs"]):
        poses,f,*_=samples(leg,step)
        # Evaluate the shared vertex once; a directed pivot has its own intermediate samples.
        stop=len(poses) if i==len(scene["legs"])-1 else len(poses)-1
        for slot in range(stop):
            if limit and len(rows)>=limit:return rows,False
            x,y,psi=poses[slot]
            z=complex(x,y)+cmath.rect(1.,psi)*offset
            d=ranges(np.array([z.real,z.imag,psi+yaw]),edges)
            possible=None
            for radius in offsets:
                echo=np.where((d<=radius)&np.isfinite(d)&~blind,np.rint(500*d)*.002,0.)
                fix=grid.infer(echo,complex(x,y),psi,yaw,offset)
                if radius==cutoff:
                    base=fix
                    count=int(np.count_nonzero(echo))
                if fix.ok:
                    possible=radius
                    break
            rows.append(dict(leg=i,segment=leg["segment"],along_m=leg["start"]+leg["L"]*f[slot],
                  x_m=x,y_m=y,yaw_deg=psi/DEG,returns=count,ok=base.ok,reason=base.reason,sectors=base.sectors,
                  support=base.support,nx=base.nx,ny=base.ny,cutoff_m=cutoff,first_supported_probe_m=possible))
    return rows,True

def groups(rows):
    holes=[]
    for k,r in enumerate(rows):
        if r["ok"]:continue
        if not holes or holes[-1][-1]!=k-1 or rows[holes[-1][0]]["segment"]!=r["segment"]:
            holes.append([])
        holes[-1].append(k)
    out=[]
    for part in holes:
        r=rows[part[0]]
        last=rows[part[-1]]
        weakest=min((rows[k] for k in part),key=lambda s:(s["sectors"],s["support"],s["returns"]))
        radius=[rows[k]["first_supported_probe_m"] for k in part]
        out.append(dict(segment=r["segment"],from_m=float(r["along_m"]),to_m=float(last["along_m"]),
            count=len(part),weak_xy=[float(weakest["x_m"]),float(weakest["y_m"])],min_sectors=int(weakest["sectors"]),
            first_supported_m=None if None in radius else max(radius),reason=weakest["reason"]))
    return out

def check(scene,mount,radius=1.7,*,blind=0.,step=.050,limit=1000):
    rows,complete=inspect(scene,mount,radius,step=step,blind_deg=blind,limit=limit)
    alerts=groups(rows)
    if alerts:
        e=alerts[0]
        span=f"{e['from_m']:.2f}～{e['to_m']:.2f} m" if e["to_m"]>e["from_m"]+1.e-4 else f"{e['from_m']:.2f} m 附近"
        message=(f"第 {e['segment']+1} 段 {span} 预计缺少独立墙面依据。"
                 f"有效测距按 {radius:.1f} m 计算，共 {len(alerts)} 处。")
        if e["first_supported_m"]:
            message+=f"首处在 {e['first_supported_m']:.1f} m 试算中恢复匹配，请确认现场有效测距或补充定位依据。"
        else:message+="请复核遮挡或补充独立定位依据。"
    else:message=f"已采样位置在 {radius:.1f} m 内均有墙面匹配。"
    if not complete:message+="超出预览采样上限，后续未检查。"
    message+="仅为静态可见性提示，不保证实际通过。"
    return dict(samples=len(rows),complete=complete,alerts=alerts,message=message,
        range_m=radius,step=step,blind_deg=blind,walls_only=scene.get("prior")=="walls_only")
