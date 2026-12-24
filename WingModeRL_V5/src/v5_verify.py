"""Independent archived-data checks. No control or simulator calls. Refuse partial final evidence."""
import argparse,csv,hashlib,math,os,json,time
from collections import Counter
from pathlib import Path
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from metrics import fields
from common import load,table,write,sha,plain
from geometry import FLOOR,HALF,WHEEL_R,WHEEL_XY
from v5_task import Y
from v5_batch import jobs,query,STAGES
from v5_exam import assess,series
from v5_prepare import PROTOCOL,verify
from wing_mj.v3.route import wrap


def negative_cases(root):
    """Analytical witnesses at fixed XY. Distinguish actual overlap from <50 mm clearance."""
    assert np.allclose(HALF,[.25,.20]) and abs(FLOOR-.05)<1e-12
    assert np.all(np.abs(WHEEL_XY)+WHEEL_R<HALF)
    out=[]
    for file in sorted((root/"reject").glob("*.json")):
        s=file.stem
        task=load(root/"tasks"/file.name)
        walls=task["map"]["free_rects"]
        a=task["heading_constraints"]
        if s=="P11_conflict":
            assert max(v["start_m"] for v in a)<min(v["end_m"] for v in a)
            delta=abs(math.degrees(wrap(math.radians(a[1]["angle_deg"]-a[0]["angle_deg"]))))
            deficit=delta-sum(v["tolerance_deg"] for v in a)
            assert deficit>0
            why=f"同一位置容许角区间相隔 {deficit:g}°"
            margin=None
        elif s=="P11_roof":
            obj=task["map"]["objects"][0]
            assert obj["z"][0]<.192 and obj["z"][1]>.122
            l,b,r,t=obj["rect"]
            assert l<1.5<r and b<0<t
            why="路径中心 (1.5,0) 被占据，Z 高度与车体重叠"
            margin=-min(1.5-l,r-1.5,-b,t)
        elif s=="P11_throat":
            assert walls[1][0]<1.56<walls[1][2] and walls[1][0]<1.56-.2 and walls[1][2]>1.56+.2
            margin=(walls[1][3]-walls[1][1])/2-min(HALF)
            why="车身内切圆直径 400 mm 大于喉口全宽"
        elif s=="P11_side":
            # For yaw in [-93,-87] degrees the smallest y projection is at -90.
            assert a[0]["angle_deg"]==-90 and a[0]["tolerance_deg"]==3
            margin=(walls[0][3]-walls[0][1])/2-HALF[0]
            why="横置时半长 250 mm，单侧最多 25 mm。违反安全裕量"
        elif s=="P11_spin":
            # +90 rotation at the fixed vertex must cross atan2(hx,hy).
            assert task["spins"]==[{"vertex":1,"delta_deg":90}] and a[0]["angle_deg"]==0
            assert walls[1][1]>=0 and task["path"][1]==[1.6,0]
            margin=-walls[0][1]-math.hypot(*HALF)
            why="转过 51.34° 时下角扫过下墙，指定转心不动"
        else:raise ValueError(s)
        assert margin is None or margin<FLOOR
        out.append(dict(scene=s,verdict="reject",reason=load(file)["code"],independent_witness=why,
                        upper_clearance_mm=None if margin is None else round(margin*1000,3)))
    assert len(out)==5
    return out


def eq(a,b):
    if isinstance(a,dict):return a.keys()==b.keys() and all(eq(v,b[k]) for k,v in a.items())
    if isinstance(a,(tuple,list)):return len(a)==len(b) and all(eq(x,y) for x,y in zip(a,b))
    if a is None or isinstance(a,(str,bool)):return a==b
    return math.isclose(float(a),float(b),abs_tol=1.e-9,rel_tol=1.e-10)


def turn_diagnostics(sc,tape):
    f=fields(tape)
    tt,pose=series(tape)
    t=f["time"]
    d=[]
    for i,e in enumerate(sc["legs"]):
        if not e["spin"]:continue
        where=np.flatnonzero(f["public_leg"]==i)
        if len(where)<1:continue
        a,b=int(where[0]),int(where[-1])
        lo,hi=round(1000*(t[a]-f["dt"][a])),round(1000*t[b])
        q=pose[lo:hi+1]
        err=lambda v:abs(math.degrees(wrap(v-e["theta1"])))
        speed=np.linalg.norm(tape["qpos_qvel"][:,15:17],axis=1)
        move=np.flatnonzero((speed>.030)&(f["public_leg"]>i))
        d.append(dict(leg=i,expected_deg=math.degrees(e["theta1"]-e["theta0"]),
             public_start_s=tt[lo],public_end_s=tt[hi],advanced=b<len(t)-1,
             turn_deg=math.degrees(q[-1,2]-q[0,2]),exit_err_deg=err(q[-1,2]),
             peak_shift_mm=1000*np.linalg.norm(q[:,:2]-q[0,:2],axis=1).max(),
             peak_radius_mm=1000*np.linalg.norm(q[:,:2]-e["x0"],axis=1).max(),
             move_s=t[move[0]] if move.size else None,move_err_deg=err(f["yaw"][move[0]]) if move.size else None))
    return d


read=lru_cache(maxsize=35)(load)
def check(arg):
    job,root,dest,lock=arg
    path=dest/job["stage"]/job["tag"]
    record=query(path,lock)
    assert record and all(job[k]==record[k] for k in job)
    m=record["metrics"]
    assert all(m[k]==job[k] for k in job)
    scene=read(root/job["source"])
    with np.load(path.with_suffix(".npz"),allow_pickle=False) as z:
        t={k:z[k] for k in z.files}
    f=fields(t)
    mask=t["mask"]
    d=fields(t,"decision")
    n=m["decisions"]
    assert t["obs"].shape==(n,270) and t["obs"].dtype==np.float32 and np.isfinite(t["obs"]).all()
    assert mask.shape==(n,5) and mask.dtype==np.bool_
    assert np.all(mask[np.arange(n),d["action"].astype(int)])
    menu=t.get("menu",mask)
    assert np.all(menu.sum(1)>0) and np.all(~menu|mask)
    if job["method"].startswith(("P","V5-RL")):
        p=t["prob"]
        assert np.isfinite(p).all() and np.allclose(p.sum(1),1.,atol=1e-5)
        assert np.all(p[~menu]==0) and np.array_equal(p.argmax(1),d["proposal"])
    assert np.isfinite(t["qpos_qvel"]).all() and np.isfinite(t["wheels"]).all()
    assert np.allclose(t["qpos_qvel"][:,7:15:2],t["wheels"][:,0],atol=1e-10)
    assert len(t["exam_delta_1e7"])==m["examiner_steps"]==round(m["elapsed_s"]*1000)
    tot=np.cumsum(t["exam_delta_1e7"],axis=0)[np.rint(f["time"]*1000).astype(int)-1]
    assert np.array_equal(tot,np.rint(t["trace"][:,2:5]*1e7))
    u=assess(scene,dict(m,events=record["events"],selection=record["selection"]),t)
    bad=[k for k in m if k!="profile" and not eq(m[k],u[k])]
    if bad:raise ValueError((path,bad))
    if u["ok"]:
        assert u["safe"] and u["released"] and not u["stale_nonzero"] and u["intervals_ok"] and u["directed_ok"]
        assert u["goal_radius_m"]<=.0500001 and u["goal_yaw_deg"]<=3.000001
    live=(menu[:,:4].sum(1)>=2)
    sel=d["action"].astype(int)
    chosen=np.bincount(sel[live],minlength=5)
    summary=dict(tag=job["tag"],stage=job["stage"],scene=job["scene"],profile=job["profile"],seed=job["seed"],
      method=job["method"],sha256=record["trace_sha"],initial_sha=hashlib.sha256(t["initial"].tobytes()).hexdigest(),
      samples=len(t["exam_delta_1e7"]),frames=len(t["trace"]),decisions=n,
      legal_multi=int(np.sum(mask[:,:4].sum(1)>=2)),menu_multi=int(live.sum()),
      **{"multi_"+k:int(v) for k,v in zip(["CRUISE","CRAB","OMNI","SPIN","HOLD"],chosen)},
      verified=1)
    turns=[dict(**{k:job[k] for k in ("tag","scene","stage","profile","seed","method")},**v)
           for v in turn_diagnostics(scene,t)] if m["spin_count"] else []
    return summary,turns


def replay_check(a):
    lock=verify(a.protocol)
    table(a.out/"negative_witnesses.csv",negative_cases(a.protocol))
    selected=jobs(a.protocol)
    for stage in STAGES if a.stage=="all" else [a.stage]:
        todo=[j for j in selected if j["stage"]==stage]
        if a.partial:
            todo=[j for j in todo if (a.results/stage/(j["tag"]+".json")).is_file()]
        if a.limit:todo=todo[:a.limit]
        if not todo:continue
        rows,turns=[],[]
        start=time.perf_counter()
        paired={}
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            for v,d in pool.map(check,((j,a.protocol,a.results,lock) for j in todo),chunksize=2):
                key=(v["scene"],v["seed"],v["profile"])
                assert paired.setdefault(key,v["initial_sha"])==v["initial_sha"],(key,v["method"])
                rows.append(v)
                turns.extend(d)
                if len(rows)%250==0:print(stage,len(rows),flush=True)
        print(stage,len(rows),"episodes",len(paired),"paired conditions",sum(r["samples"] for r in rows),
              "truth samples in",round(time.perf_counter()-start,1),"s")
        if not a.limit and not a.partial:
            table(a.out/(stage+"_traces.csv"),rows)
            if turns:table(a.out/(stage+"_spin_audit.csv"),turns)
    assert lock==verify(a.protocol)
    print("Verified",lock)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--out",type=Path,default=Y/"audit")
    p.add_argument("--stage",choices=(*STAGES,"all"),default="all")
    p.add_argument("--workers",type=int,choices=range(1,13),default=4)
    p.add_argument("--limit",type=int)
    p.add_argument("--partial",action="store_true")
    replay_check(p.parse_args())
