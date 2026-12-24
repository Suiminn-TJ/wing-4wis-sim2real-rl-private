"""Build the small offline, synchronized trace viewer from the verified replication data."""
import argparse
import base64
import csv
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict
import json
from types import SimpleNamespace
import zlib
import numpy as np
from audit import coverage, xy_only, SurveyDistance, route_view, fixture
from common import load,sha
from metrics import fields
from registry import REG,LAB,scene,validate,MODES
from study import read_data
from wing_mj.v3.route import wrap

E=LAB/"evidence"

def pack(a):
    a=np.rint(a)
    return a.astype(int).tolist() if np.isfinite(a).all() else [int(v) if np.isfinite(v) else None for v in a]

def stream(sc,j,lock,stat,gap):
    record,tape=read_data(j,lock)
    assert stat["raw_sha"]==record["evidence"]
    f=fields(tape)
    times=f["time"]
    tt,q,z,bad=coverage(sc,tape)
    e,_=xy_only(sc,q)
    ix=np.rint(1000*times).astype(int)
    public=np.column_stack([f["pub_x"],f["pub_y"],f["pub_yaw"]])
    clearance=1000*f["clearance"]
    gap_est=1000*np.array([gap(p) for p in public])
    state=tape["qpos_qvel"]
    vel=np.linalg.norm(state[:,15:17],axis=1)
    w=np.abs(state[:,20])
    stopped=(vel<.018)&(w<.035)
    exit_i=np.flatnonzero(f["exiting"])
    settled=np.flatnonzero(np.logical_and.accumulate(stopped[::-1])[::-1])
    def at(loc):
        return float(times[loc[0]]) if len(loc) else None
    def has(prefix):
        return np.hypot(f[prefix+"_vx"],f[prefix+"_vy"])+abs(f[prefix+"_w"])>1.e-7
    act=has("guard")
    change=np.linalg.norm(np.column_stack([f["want_"+a]-f["guard_"+a] for a in ("vx","vy","w")]),axis=1)>1.e-8
    guard=np.select([has("want")&~act, act&change,has("want")],[3,2,1],default=0)
    assert abs(f["dt"][guard==3].sum()-float(stat["guard_block_s"]))<1.e-8
    assert abs(f["dt"][guard==2].sum()-float(stat["guard_scaled_s"]))<1.e-8
    yaw=tape["yaw_log"][1:]
    def err(a):
        return np.degrees(wrap(a-f["yaw"]))
    lanes=dict(t=times*1000,zone=z[ix]*1000,dist=e[ix]*1.e5,speed=vel*1000,
        gap=clearance*100,est=gap_est*100,raw=err(yaw[:,1])*1000,correct=err(yaw[:,2])*1000,
        offset=yaw[:,3]*1000,goal=np.degrees(wrap(f["yaw"]-sc["knots"][-1][2]))*1000,
        guard=guard,x=f["x"]*1000,y=f["y"]*1000,yaw=np.degrees(f["yaw"])*100)
    assert len(set(map(len,lanes.values())))==1
    return dict(end=float(times[-1]),entry=float(stat["first_arrow_s"]) if stat["first_arrow_s"] else None,
                bad=bad,exit=at(exit_i),halt=at(settled),tight=float(times[clearance.argmin()]),
                pmin=float(gap_est.min()),data={k:pack(x) for k,x in lanes.items()})

def build(args):
    key,jobs,idx,lock=args
    sc=scene(jobs[0]["scene"])
    gap=SurveyDistance(SimpleNamespace(route=route_view(fixture(sc))))
    out=dict(key=key,xy=sc["raw_xy"],lanes={j["method"]:stream(sc,j,lock,idx[j["tag"]],gap) for j in jobs})
    assert set(out["lanes"])==set(MODES)
    body=json.dumps(out,separators=(",",":"),allow_nan=False).encode()
    data=base64.b64encode(zlib.compress(body,6)).decode("ascii")
    path=LAB/"replay"/(key+".js")
    path.write_text('window.readYaw("'+key+'","'+data+'");\n',encoding="ascii")
    return key,len(data)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,7),default=3)
    p.add_argument("--case")
    a=p.parse_args()
    protocol=validate()
    meta=load(E/"replication.json")
    assert protocol==meta["lock"] and sha(E/"replication.csv")==meta["hash"]
    with (E/"replication.csv").open(encoding="utf-8-sig",newline="") as f:
        index={r["tag"]:r for r in csv.DictReader(f)}
    groups=defaultdict(list)
    for j in load(REG/"schedule.json"):
        if j["stage"]=="replication":groups[j["scene"]+"__"+str(j["seed"])].append(j)
    (LAB/"replay").mkdir(exist_ok=True)
    work=[(k,jobs,{j["tag"]:index[j["tag"]] for j in jobs},protocol) for k,jobs in groups.items() if not a.case or k==a.case]
    assert work
    with ProcessPoolExecutor(a.workers) as pool:
        for pair,size in pool.map(build,work):
            print(pair,size)
    assert protocol==validate()
