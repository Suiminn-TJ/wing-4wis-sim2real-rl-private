"""Hold-out inspection drawings. Only the click pattern, annotations and independent map clearance decide membership."""
from math import cos,sin,dist,ceil,radians
import numpy as np
from common import load,objhash
from v5_cases import a
import arrival_study as old
from arrival_study import q,co,jn,c

FIRST=1213001
SEEDS=tuple(range(1219701,1219706))
KINDS={"return":"折线原路返回","cross":"交叉处两次经过","aisle":"多段巡检"}

def task(seed,kind,slot):
    """Slot selects a fixed type of annotation. Independent geometry is drawn once before any simulation."""
    g=np.random.default_rng([seed,76209])
    mirror=1 if slot%2==0 else -1
    yaw=float(g.integers(-45,46))
    spins=[]
    # At least one manual direction is attached to the ranging device itself.
    if kind=="return":
        x,y,w=g.uniform(1.5,2.4),g.uniform(1.2,2.),g.uniform(1.2,2.)
        p=[[0.,0.],[x,0.],[x,y],[x+w,y+g.uniform(-.7,.7)]]
        p+=p[-2::-1]
    elif kind=="cross":
        x,y=g.uniform(1.4,2.2,2)
        p=[[0.,0.],[x,y],[0.,y],[x,0.],[x+g.uniform(.8,1.5),g.uniform(.6,1.3)],
            [x+g.uniform(1.8,2.5),g.uniform(.9,2.2)]]
    else:
        x,y,u,v=g.uniform(1.65,2.7),g.uniform(1.05,1.7),g.uniform(.6,1.2),g.uniform(.55,1.1)
        end=x+u+g.uniform(1.4,2.2)
        p=[[0.,0.],[x,0.],[x,y],[x+u,y+v],[end,y+v],
            [end+g.uniform(.65,1.4),y],[end+g.uniform(2.35,3.1),y]]
    # Retain exact right angles on even-numbered drawings and vary the map orientation on the others.
    phi=radians(g.uniform(-25.,25.) if slot%2 else 0.)
    path=[[round(x*cos(phi)-mirror*y*sin(phi),5),round(x*sin(phi)+mirror*y*cos(phi),5)] for x,y in p]
    edges=list(zip(path,path[1:]))
    lengths=[dist(*e) for e in edges]
    marks=[]
    def mark(i,lo,hi,angle,axis="body",relative=False):
        z=a(i,round(lengths[i]*lo,6),lengths[i] if hi==1 else round(lengths[i]*hi,6),float(angle),relative)
        marks.append(dict(z,axis=axis))
    if kind=="return":
        mark(0,.36,.79,-90,"device",True)
        view=int(g.integers(-60,61))
        signed=(180 if slot%2==0 else -180) if slot<5 else 0
        if signed:spins.append(dict(vertex=3,delta_deg=signed))
        mark(2,.28,1.,view)
        mark(3,0.,.66,(view+signed+180)%360-180)
        mark(5,.22,.82,-90,"device",slot%2==0)
    elif kind=="cross":
        mark(0,.33,.67,-90,"device",True)
        mark(2,.33,.67,int(g.integers(-150,151)))
        mark(3,.26,.74,90,"device",True)
        mark(4,.31,.84,int(g.integers(-150,151)))
    else:
        mark(0,.38,.87,-90,"device",True)
        mark(1,.19,.74,int(g.integers(-150,151)))
        view=int(g.integers(-75,76))
        mark(2,.29,1.,view)
        mark(3,0.,.58,view)
        mark(5,.2,.86,90,"device",True)
    # Same axis-aligned corridor strip union as the existing hand-drawn generator.
    half=g.uniform(.40,.74)
    rects=[]
    for u,v in edges:
        xy=np.linspace(u,v,ceil(dist(u,v)/.85)+1)
        for l,r in zip(xy,xy[1:]):
            rects.append([*(np.minimum(l,r)-half).round(5).tolist(),*(np.maximum(l,r)+half).round(5).tolist()])
    rects=[list(item) for item in dict.fromkeys(tuple(z) for z in rects)]
    return dict(id=f"P10_{seed}",family="P10",label=KINDS[kind]+f" · {seed}",path=path,
            start_yaw_deg=yaw,device_yaw_deg=25.,heading_constraints=marks,spins=spins,
            mandatory_vertices=list(range(len(path))),map=dict(free_rects=rects),draw_seed=seed,
            allow_path_deviation=False,allow_stop_and_rotate=True,unconstrained_heading="auto")

def existing():
    s=q.a.s
    specs=(s.PROTOCOL,s.REG,s.supplement.P,s.h.SPEC,s.j.SPEC,s.k.SPEC,s.SPEC,q.SPEC,jn.f.SPEC)
    seen={objhash(load(r)["raw_xy"]) for spec in specs for r in (spec/"scenes").glob("*.json")}
    seen.update(objhash(load(r)["path"]) for spec in (co.SPEC,jn.p.SPEC,c.SPEC,jn.SPEC,old.SPEC) for r in (spec/"tasks").glob("*.json"))
    seen.update(objhash(q.random_task(i)["path"]) for ix in (range(910001,910011),range(881900,881931)) for i in ix)
    return seen

def bank():
    seen=existing()
    routes={}
    audit=[]
    for index,kind in enumerate(KINDS):
        seed=FIRST+index*100
        slot=0
        while slot<10:
            if seed>=FIRST+(index+1)*100:raise RuntimeError(kind)
            raw=task(seed,kind,slot)
            key=objhash(raw["path"])
            bound=q.disk_bound(raw)
            reason="eligible"
            if key in seen:reason="duplicate"
            elif bound<.05:reason="disk"
            else:
                try:q.compile_task(raw)
                except q.Rejection as err:reason=err.record["code"]
            audit.append(dict(kind=kind,slot=slot,seed=seed,path_sha=key,bound_m=bound,
              length_m=sum(dist(l,r) for l,r in zip(raw["path"],raw["path"][1:])),decision=reason))
            if reason=="eligible":
                routes[raw["id"]]=(kind,raw)
                seen.add(key)
                slot+=1
            seed+=1
    return routes,audit
