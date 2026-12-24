"""Plan on the original directed polyline. Geometry over heading sweeps, never round corners."""
from __future__ import annotations
import math
import numpy as np
from scipy.optimize import minimize_scalar
from geometry import separations, WHEEL_XY, FOOTPRINT_RADIUS as R, FLOOR
from wing_mj.v4.shield import GAP, MAX_LINK_S, DECEL_MPS2, ANGULAR_DECEL
from wing_mj.v4.control import YAW_RATE
from wing_mj.v3.route import wrap
from v5_task import EPS, prepare, fail, target

PI=math.pi
V=.33
# No body accelerations in this planner exceed the assumed braking rates.
ACC=.43
YAW_ACC=.52
SHAPE={"early":(.0,.63),"smooth":(.0,.91),"late":(.10,.98),"linear":(0.,1.)}


def curve(f, shape):
    """Yaw progress and derivative wrt normalized segment length."""
    if shape=="linear":
        return f, np.ones_like(f) if isinstance(f,np.ndarray) else 1.
    lo,hi=SHAPE[shape]
    u=(f-lo)/(hi-lo)
    u=np.clip(u,0,1) if isinstance(f,np.ndarray) else min(1.,max(0.,u))
    return u**3*(10-15*u+6*u*u),30*u*u*(1-u)**2/(hi-lo)


def pieces(task):
    out=[]
    for j,(L,A) in enumerate(zip(task["L"],task["arrows"])):
        for rot in task["spins"][j]:
            out.append(dict(j=j,s=0.,e=0.,turn=rot,vertex=j))
        cuts=sorted({0.,float(L),*(float(a[k]) for a in A for k in ("start","end"))})
        for s,e in zip(cuts,cuts[1:]):
            if e-s<EPS:continue
            at=[a for a in A if a["start"]<=(s+e)/2<=a["end"]]
            required=None
            if at:
                values=[]
                for u in (s,e):
                    first=float(target(at[0],u))
                    yaw=[(first+float(wrap(target(a,u)-first)),math.radians(a["tol"])) for a in at]
                    l=max(a-b for a,b in yaw)
                    h=min(a+b for a,b in yaw)
                    if l>h+EPS:
                        fail("conflict",f"第 {j+1} 段 {s:.2f}～{e:.2f} m 有冲突的箭头，请修改重叠区间",j,s)
                    values.append(.5*(l+h))
                required=values
            out.append(dict(j=j,s=s,e=e,required=required))
    for rot in task["spins"][-1]:
        out.append(dict(j=len(task["L"])-1,s=float(task["L"][-1]),e=float(task["L"][-1]),
                        turn=rot,vertex=len(task["xy"])-1))
    return out


def xyz(task,j,pos):
    a,b=task["xy"][j:j+2]
    if pos<EPS:return a
    if pos>task["L"][j]-EPS:return b
    return a+(b-a)*(pos/task["L"][j])


def edge(t,p,a,b,shape="linear"):
    j,s,e=p["j"],p["s"],p["e"]
    x0,x1=xyz(t,j,s),xyz(t,j,e)
    return dict(segment=j,start=s,end=e,L=e-s,x0=x0.tolist(),x1=x1.tolist(),
                theta0=a,theta1=b,tangent=float(t["tangents"][j]),shape=shape,spin=e==s,
                hard=bool(p.get("required") or "turn" in p),directed="turn" in p)


def samples(E,step):
    a,b=E["theta0"],E["theta1"]
    lo,hi=SHAPE[E["shape"]]
    factor=1. if E["shape"]=="linear" else 1.875/(hi-lo)
    span=E["L"]+R*abs(b-a)*factor
    n=max(1,math.ceil(span/step))
    f=np.linspace(0.,1.,n+1)
    y,dy=curve(f,E["shape"])
    poses=np.column_stack((np.linspace(E["x0"],E["x1"],n+1),a+(b-a)*y))
    return poses,f,dy*(b-a),span/(2*n)


def obstacle_distance(points,w):
    """Distance to nearest wall/object for cheap broad phase."""
    x,y=points.T[:2]
    x0,y0,x1,y1=w["support"]
    distance=np.minimum.reduce([x-x0,x1-x,y-y0,y1-y])
    for o in w["walls"]+w["objects"]:
        l,b,r,t=o["rect"]
        d=np.hypot(np.maximum(np.maximum(l-x,x-r),0),np.maximum(np.maximum(b-y,y-t),0))
        distance=np.minimum(distance,d)
    return distance


def scan(E,w,step,full=False):
    q,u,dy,pad=samples(E,step)
    if not full:
        d=obstacle_distance(q,w)-R
        if d.min()-pad>=.105:
            return q,u,dy,pad,d,d
    gap,wheel=separations(q,w)
    return q,u,dy,pad,gap,wheel


def wheel_profile(q,theta,deriv):
    """Wheel axes and signed speeds per unit station/s, ±100 degrees with reverse."""
    y=theta-q[:,2]
    x=np.cos(y)[:,None]-deriv[:,None]*WHEEL_XY[:,1]
    z=np.sin(y)[:,None]+deriv[:,None]*WHEEL_XY[:,0]
    line=np.arctan2(z,x)
    folded=(line+np.pi/2)%np.pi-np.pi/2
    # Preserve the same branch across 90° while feasible (not a physical rate override).
    direct=(abs(line).max(0)<=math.radians(100))
    flip=wrap(line+np.pi)
    reverse=(abs(flip).max(0)<=math.radians(100))
    ang=np.where(direct,line,np.where(reverse,flip,folded))
    ratio=x*np.cos(ang)+z*np.sin(ang)
    return ang,ratio


def score(E,w):
    q,f,dy,pad,h,r=scan(E,w,.019)
    g=float(np.minimum(h,r).min()-pad)
    if g<FLOOR:
        q,f,dy,pad,h,r=scan(E,w,.0025,True)
        g=float(np.minimum(h,r).min()-pad)
    if g<FLOOR:return math.inf
    L=E["L"]
    rot=abs(E["theta1"]-E["theta0"])
    # Time to stop, steer wheels, rotate at a point and settle is explicit.
    if E["spin"]:
        return 2.1+rot/.25+.12/max(.01,g-GAP)
    ang,ratio=wheel_profile(q,E["tangent"],dy/L)
    roll=float(abs(np.diff(ang,axis=0)).sum()/4)
    reversals=float(np.sum(np.abs(np.diff(np.sign(ratio),axis=0))))/8
    lower=np.maximum(1/V,abs(dy/L)/.24)
    transit=L*float((lower[1:]+lower[:-1]).mean())/2
    risk=L*.020/max(.008,g-GAP)
    return transit+roll*.14+.22*reversals+rot*.46+risk+.004*(E["shape"]!="smooth" and rot>EPS)


def choices(t,P,i,yaw):
    p=P[i]
    if "turn" in p:
        # Half-turn direction is retained even at the ±π wrap.
        n=max(1,math.ceil((abs(p["turn"])-EPS)/PI))
        yield [edge(t,p,yaw+k*p["turn"]/n,yaw+(k+1)*p["turn"]/n) for k in range(n)]
        return
    if p["required"] is not None:
        a,b=p["required"]
        if abs(wrap(a-yaw))<=EPS:
            yield [edge(t,p,yaw,yaw+b-a)]
        return
    forced=None
    upcoming=[]
    turns=0.
    for k in range(i+1,len(P)):
        z=P[k]
        if "turn" in z:
            turns+=z["turn"]
        elif z["required"] is not None:
            wanted=z["required"][0]-turns
            if k==i+1: forced=wanted
            upcoming.append(wanted)
            break
    targets=[yaw,*upcoming,t["tangents"][p["j"]],t["tangents"][p["j"]]+PI/2]
    if forced is not None:
        targets=[forced]
    seen=set()
    for y in targets:
        d=float(wrap(y-yaw))
        if round(d,7) in seen:continue
        seen.add(round(d,7))
        if abs(d)<EPS:
            yield [edge(t,p,yaw,yaw)]
            continue
        for delta in ([d,-d] if abs(abs(d)-PI)<EPS else [d]):
            for shape in ["smooth","early","late"]:
                yield [edge(t,p,yaw,yaw+delta,shape)]
            if t["raw"].get("allow_stop_and_rotate",True) and p["e"]-p["s"]>.20:
                # The standstill lies strictly inside the unconstrained part.
                for f in (.18,.82):
                    r=p["s"]+f*(p["e"]-p["s"])
                    yield [edge(t,dict(p,e=r),yaw,yaw),edge(t,dict(p,s=r,e=r),yaw,yaw+delta),
                           edge(t,dict(p,s=r),yaw+delta,yaw+delta)]


def search(t):
    P=pieces(t)
    valid=[(0.,t["start"],[])]
    for i,p in enumerate(P):
        nexts={}
        best_failure=None
        for previous,y,edges in valid:
            for trial in choices(t,P,i,y):
                new=trial[-1]["theta1"]
                key=round(math.remainder(new,2*PI),6)
                rot=abs(y-new)
                if key in nexts and previous+(p["e"]-p["s"])/V+rot*.46>=nexts[key][0]:continue
                cost=previous
                for e in trial:
                    # Skip dominated additional point turns if a translating solution exists.
                    if len(trial)==3 and key in nexts and previous+2.1+rot/.25+(.99*(p["e"]-p["s"])/V)>=nexts[key][0]:
                        cost=math.inf
                        break
                    c=score(e,t["world"])
                    if not math.isfinite(c):
                        best_failure=e
                        cost=math.inf
                        break
                    cost+=c
                if math.isfinite(cost) and (key not in nexts or cost<nexts[key][0]):
                    nexts[key]=(cost,new,edges+trial)
        if not nexts:
            j,s=p["j"],p["s"]
            if best_failure is None:
                fail("entry_heading",f"第 {j+1} 段入口航向没有过渡空间。请调整初始航向、预留自由区或显式标记停转",j,s)
            e=best_failure
            q,f,dy,pad,h,r=scan(e,t["world"],.0025,True)
            k=int(np.argmin(np.minimum(h,r)))
            pos=float(e["start"]+e["L"]*f[k])
            gap=float(min(h[k],r[k])-pad)
            fail("sweep",f"第 {j+1} 段约 {pos:.2f} m 无通过预检的候选，示例扫掠净空下界 {gap*1000:.1f} mm。请提前调整朝向或把转向点移至开阔处",
                 j,pos,gap_m=gap,pose=q[k].tolist())
        valid=sorted(nexts.values(),key=lambda q:q[0])[:8]
    return valid[0][2]


def profile(e,building):
    q,f,dy,pad,h,w=scan(e,building,.0025,True)
    lower=np.minimum(h,w)-pad
    i=int(np.argmin(lower))
    if lower[i]<FLOOR:
        fail("sweep","完整扫掠检查未通过",e["segment"],e["start"]+float(f[i])*e["L"],gap_m=float(lower[i]))
    e.update(hull_m=float(h.min()),wheel_m=float(w.min()),bound_m=pad,min_m=float(lower[i]),
             closest_m=float(e["start"]+f[i]*e["L"]),samples=len(f))
    if e["spin"]:
        e.update(speed=[],estimated_s=abs(e["theta1"]-e["theta0"])/.24+1.)
        return
    # Independent tangential and yaw limits plus the most restrictive steering/rolling demand.
    d=dy/e["L"]
    angles,r=wheel_profile(q,e["tangent"],d)
    density=np.maximum(.001,np.max(abs(r),axis=1))
    ds=e["L"]/(len(f)-1)
    angle_rate=abs(np.diff(angles,axis=0))
    derivative=np.max(np.where(angle_rate<1.,angle_rate,0.),axis=1)/ds
    rate=np.maximum(np.r_[0.,derivative],np.r_[derivative,0.])
    # Reserve headroom for the feedback term. Optimise a continuous profile scale under all caps.
    yaw_gradient=np.abs(np.gradient(d,ds))
    limits=np.minimum.reduce([np.full_like(f,.53), .25/np.maximum(.001,abs(d)),
                             4.2/np.maximum(.001,rate), 1.0/density,
                             np.sqrt(.44/np.maximum(.001,yaw_gradient))])
    # Coasting reserve includes 2 links, boundary sampling and rotational sweep.
    k=1+R*abs(d)
    dec=np.minimum(DECEL_MPS2,ANGULAR_DECEL*k/np.maximum(.001,abs(d)))
    tau=2*MAX_LINK_S+.02
    reserve=np.maximum(0.,lower-GAP-.006)
    cap=dec*(np.sqrt(tau*tau+2*reserve/dec)-tau)/k
    # The shield always independently checks complete sweeps, even for slow crawling.
    limits=np.minimum(limits,np.maximum(.018,cap))
    grid=np.linspace(0,1,max(3,math.ceil(e["L"]/.03)+1))
    # Retain minima in bins, then apply forward and backward acceleration constraints.
    ds1=e["L"]/(len(grid)-1)
    speed=np.full(len(grid),.53)
    np.minimum.at(speed,np.rint(f*(len(grid)-1)).astype(int),limits)
    for i in range(1,len(grid)):speed[i]=min(speed[i],math.sqrt(speed[i-1]**2+2*ACC*ds1))
    for i in range(len(grid)-2,-1,-1):speed[i]=min(speed[i],math.sqrt(speed[i+1]**2+2*ACC*ds1))
    # Bounded scalar optimisation trades transit time against yaw, steering and lateral jerk penalties.
    curvature=float(np.mean(yaw_gradient**2))
    def objective(k):
        v=np.minimum(speed,k)
        return float(np.mean(1/v+(.7+min(curvature,80)*.18)*(v/.33)**4))
    result=minimize_scalar(objective,bounds=(.14,V),method="bounded")
    scale=float(result.x) if abs(e["theta1"]-e["theta0"])>EPS else V
    e.update(speed=speed.round(7).tolist(),comfort_mps=scale,estimated_s=float(np.mean(1/np.minimum(speed,scale))*e["L"]),
             wheel_turn_rad=float(angle_rate.sum()/4),wheel_flips=int((angle_rate>1).sum()),
             peak_ratio=float(density.max()))


def compile_task(raw):
    t=prepare(raw)
    edges=search(t)
    for e in edges:
        profile(e,t["world"])
    # A guidance interval inside an original straight never becomes an obligatory stop.
    for i,e in enumerate(edges):
        n=edges[i+1] if i+1<len(edges) else None
        e["stop"]=bool(not n or e["spin"] or n["spin"] or abs(wrap(e["tangent"]-n["tangent"]))>1e-6)
        e["tail"]=0. if e["stop"] else n["L"]
    for i in range(len(edges)-2,-1,-1):
        e,n=edges[i:i+2]
        if not e["stop"]:
            e["tail"]=n["L"]+n["tail"]
            limits=e["speed"]
            d=e["L"]/(len(limits)-1)
            after=min(n["speed"][0],n["comfort_mps"])
            for k in reversed(range(len(limits))):
                limits[k]=min(limits[k],after)
                after=math.sqrt(limits[k]**2+2*ACC*d)
    knots=[[*t["xy"][0],t["start"]]]+[[*e["x1"],e["theta1"]] for e in edges]
    fixed=bool(np.ptp(np.array(knots)[:,2])<EPS and all(e["hard"] for e in edges))
    scene=dict(id=t["id"],label=raw.get("label",t["id"]),task=raw.get("family","Custom"),
               kind="V5",style="planned",raw_xy=t["raw"]["path"],world=t["world"],knots=knots,
               fixed_heading=fixed,draw_seed=raw.get("draw_seed",0),source_sha=t["digest"],input=raw,
               legs=edges,arrows=[a for group in t["arrows"] for a in group],
               min_ref_m=min(e["min_m"] for e in edges),length_m=float(sum(t["L"])),
               estimated_s=sum(e["estimated_s"] for e in edges))
    return scene
