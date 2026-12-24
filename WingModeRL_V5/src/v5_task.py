"""V5 task format. All distances are metres. Yaw is counterclockwise about +z, body +x forward."""
from __future__ import annotations
import copy, csv, io, math, re
from pathlib import Path
import numpy as np
from common import ROOT, load, sha, objhash
from scenes import box, world
from wing_mj.v3.route import wrap

Y = Path(__file__).resolve().parents[1]
EPS = 1e-8
METHODS = ("Omni", "Expert", "P41001", "P41002", "P41003", "V5-OMNI", "V5-OPT", "V5-EQUAL")
METHODS += tuple(f"V5-RL-{s}" for s in (41001,41002,41003))
NEW = tuple(k for k in METHODS if k.startswith("V5-"))


class Rejection(ValueError):
    def __init__(self, code, message, segment=None, at=None, **details):
        self.record = dict(code=code, message=message, segment=segment, at_m=at, **details)
        super().__init__(message)


def fail(code, message, *a, **kw):
    raise Rejection(code, message, *a, **kw)


def finite(x):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        fail("number", "坐标、角度和距离须是有限数值")
    return float(x)


def degrees(x):
    return math.radians(finite(x))


def index(i, limit):
    if type(i) is not int or not 0 <= i < limit:
        fail("index", "路段或顶点编号越界，编号从零开始")
    return i


def prior(name):
    bank = ROOT/"protocol"
    h = load(bank/"routes.lock.json")["routes"].get(name)
    if not h:
        fail("map", "未找到冻结的 V4 场景")
    file = bank/"routes"/(name+".json")
    if sha(file) != h:
        raise RuntimeError("V4 fixture SHA mismatch")
    return load(file)


def map_spec(w):
    return dict(free_rects=w["free_rects"], objects=w["objects"])


def build_map(spec):
    if isinstance(spec, str):
        return prior(spec)["world"]
    if not isinstance(spec,dict) or not isinstance(spec.get("free_rects"),list):
        fail("map","地图必须含有可通行的矩形区域")
    rects=spec["free_rects"]
    objects=spec.get("objects",[])
    if not 1<=len(rects)<=40 or not isinstance(objects,list) or len(objects)>50:
        fail("size","地图区域数量超限")
    def rect(r):
        if not isinstance(r,list) or len(r)!=4 or any(abs(finite(x))>100 for x in r) or min(r[2]-r[0],r[3]-r[1])<.001:
            fail("map","地图矩形无效或越界")
        return r
    obs=[]
    for o in objects:
        if not isinstance(o,dict) or o.get("kind","block") not in ("block","overhang"):
            fail("object","仅支持立柱与有实体碰撞高度的悬挑物")
        z=o.get("z",[0,.65])
        if not isinstance(z,list) or len(z)!=2 or not (0<=finite(z[0])<.192 and max(z[0],.122)<finite(z[1])<=10):
            fail("height","仅接受与当前车身高度带相交的障碍物")
        obs.append(box(*rect(o.get("rect")),o.get("kind","block"),*z))
    return world([rect(r) for r in rects],obs)


def from_csv(text, building="T2A", start=0.):
    reader=csv.DictReader(io.StringIO(text.lstrip("\ufeff")))
    fields=reader.fieldnames
    if fields not in (["x_m","y_m"],["x_m","y_m","yaw_deg"]):
        fail("csv","CSV 表头为 x_m,y_m 或 x_m,y_m,yaw_deg")
    rows=[]
    for r in reader:
        if None in r or any(not r.get(k) for k in fields):
            fail("csv","CSV 存在空值或多余字段")
        rows.append([finite(float(r[k])) for k in fields])
    if len(rows)<2:
        fail("csv","至少需要两个点")
    return explicit(rows,building) if len(fields)==3 else dict(path=rows,map=building,start_yaw_deg=start)


def explicit(rows,building):
    """Unwrapped SE(2) waypoints retain their exact endpoints and signed in-place turn."""
    points=[rows[0][:2]]
    headings=[]
    spins=[]
    for a,b in zip(rows,rows[1:]):
        delta=b[2]-a[2]
        if abs(delta)>180+1e-7:
            fail("yaw_branch","显式 CSV 每步转角不可超过 180°，请给出展开角")
        n=len(points)-1
        length=math.dist(a[:2],b[:2])
        if length<EPS:
            if abs(delta)<EPS:
                fail("duplicate","同位姿重复，请删除重复点")
            spins.append(dict(vertex=n,delta_deg=delta))
        else:
            points.append(b[:2])
            headings.append(dict(segment=n,start_m=0,end_m=length,type="world",angle_deg=a[2],
                                 end_angle_deg=b[2],tolerance_deg=3,required=True))
    return dict(path=points,map=building,start_yaw_deg=rows[0][2],
                heading_constraints=headings,spins=spins,source="SE2")


def legacy(name):
    r=prior(name)
    path=r["raw_xy"]
    if r["kind"]=="A" and r["style"]=="keep":
        task=dict(path=path,start_yaw_deg=math.degrees(r["knots"][0][2]),map=name)
    else:
        task=explicit([[x,y,math.degrees(a)] for x,y,a in r["knots"]],name)
    return dict(task,id=name,label=r["label"],family=r["task"],origin="T",draw_seed=r["draw_seed"])


def prepare(raw):
    if not isinstance(raw,dict):
        fail("task","需要一个任务 JSON 对象")
    t=copy.deepcopy(raw)
    if t.get("schema",1)!=1 or t.get("allow_path_deviation",False) is not False or t.get("unconstrained_heading","auto")!="auto":
        fail("schema","仅支持 V5 格式 1，自动规划自由区姿态并严格保留原线")
    invalid=set(t)-set("schema path heading_constraints spins start_yaw_deg device_yaw_deg map allow_path_deviation allow_stop_and_rotate unconstrained_heading mandatory_vertices id label family origin draw_seed source".split())
    if invalid:
        fail("field","无法识别任务字段 "+str(sorted(invalid)))
    if type(t.get("allow_stop_and_rotate",True)) is not bool:
        fail("stop","停转选项必须为布尔值")
    pts=t.get("path")
    if not isinstance(pts,list) or not 2<=len(pts)<=101:
        fail("path","请给出 2～101 个有序路径点")
    for p in pts:
        if not isinstance(p,list) or len(p)!=2 or any(abs(finite(x))>100 for x in p):
            fail("xy","路径点应是有效的米制二维坐标")
    xy=np.array(pts,float)
    L=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    if min(L)<.001 or sum(L)>100:
        fail("length","重合点请用原地转向标记，总长限定在 100 m 内")
    if "mandatory_vertices" in t:
        for v in t["mandatory_vertices"]:
            index(v,len(pts))
    t.setdefault("map",dict(free_rects=[[-1.,-1.,11.,1.]]))
    building=build_map(t["map"])
    for i,(x,y) in enumerate(xy):
        if not any(a<=x<=c and b<=y<=d for a,b,c,d in building["free_rects"]):
            fail("outside",f"第 {i+1} 个点位于走廊外，请将该点移入走廊",min(i,len(L)-1),0.)
    yaw=degrees(t.get("start_yaw_deg",0))
    if abs(yaw)>8*math.pi:
        fail("heading","初始角度应在 ±1440° 以内")
    tangents=np.arctan2(*np.diff(xy,axis=0).T[::-1])
    active=[[] for _ in L]
    def items(key,allowed):
        arr=t.get(key,[])
        if not isinstance(arr,list) or len(arr)>100 or any(not isinstance(a,dict) or set(a)-set(allowed.split()) for a in arr):
            fail("items","任务包含未知或过多字段 "+key)
        return arr
    arrows=items("heading_constraints","segment start_m end_m type angle_deg end_angle_deg axis tolerance_deg required")
    for n,a in enumerate(arrows):
        j=index(a.get("segment"),len(L))
        start=finite(a.get("start_m",0))
        end=finite(a.get("end_m",L[j]))
        typ=a.get("type","world")
        if typ not in ("relative_to_path","world") or a.get("required",True) is not True:
            fail("constraint","仅支持强制世界方向和相对路径方向",j,start)
        if not -EPS<=start<end<=L[j]+EPS or end-start<.001:
            fail("interval",f"第 {j+1} 段标注超出原段长 {L[j]:.4f} m 或区间太短",j,start)
        tol=finite(a.get("tolerance_deg",3))
        if not 0<tol<=3:
            fail("tolerance","姿态容差必须大于 0° 且不超过 3°",j,start)
        axis=a.get("axis","body")
        if axis not in ("body","device") or axis=="device" and "device_yaw_deg" not in t:
            fail("extrinsic","设备方向需要明确填写相对车头的安装偏角",j,start)
        origin=(tangents[j] if typ=="relative_to_path" else 0.)-(degrees(t["device_yaw_deg"]) if axis=="device" else 0.)
        a0=degrees(a.get("angle_deg"))+origin
        a1=degrees(a.get("end_angle_deg",a["angle_deg"]))+origin
        if abs(a1-a0)>np.pi+EPS:
            fail("branch","单段航向变化请控制在 ±180° 以内",j,start)
        active[j].append(dict(index=n,segment=j,start=float(max(start,0.)),end=float(min(end,L[j])),
                              yaw0=float(a0),yaw1=float(a1),tol=tol,axis=axis))
    rotations=[[] for _ in xy]
    for a in items("spins","vertex delta_deg"):
        i=index(a.get("vertex"),len(pts))
        delta=degrees(a.get("delta_deg"))
        if not t.get("allow_stop_and_rotate",True) or not math.radians(3)<abs(delta)<=math.tau+EPS:
            fail("spin","原地转角须大于 3° 且不超过 360°，并允许停转",max(0,i-1))
        rotations[i].append(delta)
    name=t.get("id","Draw_"+objhash(t)[:12])
    if not isinstance(name,str) or not re.fullmatch("[A-Za-z0-9_-]{1,64}",name):
        fail("id","任务编号仅支持字母、数字、短横线和下划线")
    return dict(raw=t,xy=xy,L=L,start=yaw,arrows=active,spins=rotations,world=building,id=name,
                digest=objhash(raw),tangents=tangents)


def target(a,s):
    return a["yaw0"]+(a["yaw1"]-a["yaw0"])*np.clip((s-a["start"])/(a["end"]-a["start"]),0,1)
