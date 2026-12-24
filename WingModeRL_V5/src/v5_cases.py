"""Protocol definitions. P10 comes from a seed stream disjoint from V4 and V5 development."""
import math
import numpy as np
from v5_task import legacy, prior, map_spec
from scenes import box, world

def a(j,lo,hi,deg,rel=False):
    return dict(segment=j,start_m=lo,end_m=hi,type="relative_to_path" if rel else "world",
                angle_deg=deg,tolerance_deg=3,required=True)

def rect(x,y,h=.85):
    return [[-.8,-h,x+.8,y+h]]

def fixed():
    bank={}
    def add(n,label,path,arrows,rectangles,ob=(),yaw=0,spin=()):
        k=f"P{n}"
        bank[k]=dict(id=k,family=k.split("_")[0],label=label,path=path,start_yaw_deg=yaw,
                     heading_constraints=arrows,spins=list(spin),map=map_spec(world(rectangles,ob)),
                     allow_path_deviation=False,allow_stop_and_rotate=True,unconstrained_heading="auto",
                     mandatory_vertices=list(range(len(path))),schema=1)
    add(1,"中段朝右 · 10 米走廊",[[0,0],[10,0]],[a(0,3,7,-90,True)],rect(10,0),
        [box(4.6,.49,5.4,.84),box(8.6,-.83,9.2,-.49,"overhang",.115,.46)])
    add(2,"同一直线 · 两个朝向区",[[0,0],[9.6,0]],[a(0,2.3,3.6,-60),a(0,6.8,8.2,50)],rect(9.6,0))
    add(3,"L 形 · 固定世界朝向",[[0,0],[2.3,0],[2.3,2.1]],[a(0,0,2.3,30),a(1,0,2.1,30)],
        [[-.8,-.66,3,.66],[1.6,0,3,2.85]],[box(2.76,1.2,2.95,1.7)],yaw=30)
    add(4,"连续折线 · 跨拐角姿态",[[0,0],[1.9,0],[1.9,1.4],[3.5,1.4],[3.5,-.3],[5.4,-.3]],
        [a(1,.28,1.4,-35),a(2,0,.66,-35),a(4,.48,1.35,55)],
        [[-.72,-1.02,6.14,2.1]],[box(2.46,-.86,2.94,.63),box(4.01,.46,4.55,2.)])
    add(5,"原路折返 · 保持车头",[[0,0],[2.8,0],[0,0]],[a(0,0,2.8,0),a(1,0,2.8,0)],rect(2.8,0,.55))
    add(6,"原路折返 · 往返朝向相反",[[0,0],[3.5,0],[0,0]],[a(0,0,1.45,0),a(1,1.90,3.5,180)],
        [[-.69,-.54,2.6,.54],[2.6,-1.,4.21,1.]])
    add(7,"入窄廊前完成转向",[[0,0],[4.5,0]],[a(0,2.62,4.5,0)],
        [[-.8,-.74,2.88,.74],[2.88,-.31,5.15,.31]],yaw=-90)
    add(8,"绕柱后原地顺时针掉头",[[0,0],[1.6,0],[1.6,1.3],[3.4,1.3],[1.6,1.3],[1.6,0],[0,0]],
        [a(2,.42,1.8,0),a(3,0,1.1,-180)],[[-1,-.74,4.15,2.06]],
        [box(2.11,-.7,2.66,.80)],spin=[dict(vertex=3,delta_deg=-180)])
    add(9,"复合巡检 · 横移、斜移、掉头与重叠返程",
        [[0,0],[2.45,0],[2.45,1.26],[3.75,2.56],[5.3,2.56],[3.75,2.56],[2.45,1.26],[2.45,0],[0,0]],
        [a(0,1.72,2.45,-70),a(1,0,.65,-70),a(3,.75,1.55,0),a(4,0,.85,180),a(7,.85,2.45,135)],
        [[-.75,-.75,6.1,3.28]],[box(.65,.63,1.9,3.1),box(3.7,.1,5.75,1.61,"overhang",.115,.6)],
        spin=[dict(vertex=4,delta_deg=180)])
    add("11_conflict","不相容的重叠姿态",[[0,0],[3,0]],[a(0,.6,2,0),a(0,1.5,2.5,-90)],rect(3,0))
    add("11_spin","狭窄直角内强制旋转",[[0,0],[1.6,0],[1.6,1.36]],
        [a(0,0,1.6,0),a(1,0,1.36,90)],prior("T7A")["world"]["free_rects"],spin=[dict(vertex=1,delta_deg=90)])
    add("11_throat","喉口窄于车宽",[[0,0],[3,0]],[],prior("T7A_block")["world"]["free_rects"])
    add("11_roof","低悬挑阻断路径",[[0,0],[3,0]],[],rect(3,0),[box(1.35,-.84,1.78,.84,"overhang",.115,.54)])
    add("11_side","强制横摆后宽度不足",[[0,0],[3,0]],[a(0,1.5,2.7,-90)],rect(3,0,.275),yaw=0)
    return bank


def random_task(seed):
    g=np.random.default_rng(seed)
    n=int(g.integers(3,7))
    pts=[[0.,0.]]
    h=g.uniform(-.7,.7)
    lengths=g.uniform(.55,2.1,n)
    for i,L in enumerate(lengths):
        if i:h+=g.choice([-1,1])*g.uniform(.48,2.69)
        pts.append([round(pts[-1][0]+L*math.cos(h),5),round(pts[-1][1]+L*math.sin(h),5)])
    # Union of hand-drawn corridor strips. No enlargement following a feasibility test.
    half=g.uniform(.39,.75)
    rects=[]
    for p,q in zip(pts,pts[1:]):
        steps=math.ceil(math.dist(p,q)/.85)
        for left,right in zip(np.linspace(p,q,steps+1),np.linspace(p,q,steps+1)[1:]):
            rects.append([*(np.minimum(left,right)-half).round(5).tolist(),*(np.maximum(left,right)+half).round(5).tolist()])
    j=1
    constraints=[]
    for idx in sorted(set([j,n-1])):
        L=math.dist(pts[idx],pts[idx+1])
        angle=float(g.choice([-135,-90,-60,-45,-30,30,45,60,90,135]))
        constraints.append(a(idx,round(L*g.uniform(.14,.36),6),round(L*g.uniform(.63,.91),6),
                             angle,bool(g.integers(2))))
    return dict(id=f"P10_{seed}",family="P10",label=f"未知折线 · {seed}",path=pts,
                start_yaw_deg=int(g.integers(-70,71)),heading_constraints=constraints,
                map=dict(free_rects=rects),draw_seed=int(seed))


def case(name):
    if name.startswith("P10_"):
        return random_task(int(name.split("_")[1]))
    if name.startswith("T"):
        return legacy(name)
    return fixed()[name]
