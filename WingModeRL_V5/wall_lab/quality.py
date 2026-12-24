"""Original 1 ms exam plus independent user-axis scoring, replay of every beam and paired contrasts."""
import argparse,math
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,write,table,sha
from v5_exam import series,paths
from v5_plan import compile_task
from v5_prepare import disk_bound
from anticipation import prepared,invariants
from sweep_audit import check_one
from auto_audit import examiner
from soft_motion import replay_commands
from v5_faults import details
from review import pairs,subgroup
from audit_wall import save
from compare import read as csvread
from sightline import check
import qualify as q

def verify_design(name):
    old=q.scene(name,False)
    target=q.scene(name)
    fresh=name in load(q.SPEC/"lock.json")["routes"]
    if fresh or name=="DeviceRight":assert old==compile_task(old["input"])
    copy,notes=prepared(old)
    assert copy==target and notes==load(q.SPEC/"plans.json").get(name,[])
    invariants(old,target)
    raw=old["input"]
    angles=raw.get("heading_constraints",[])
    axes=[a.get("axis","body") for a in angles]
    warn={}
    for dist in (1.7,3.4):
        preview=check(target,q.a.s.h.EXTRINSIC,dist)
        assert preview["complete"]
        warn["weak_"+str(round(10*dist))]=len(preview["alerts"])
    return dict(scene=name,group="fresh" if fresh else "fixed",device_mount_deg=raw.get("device_yaw_deg"),
          body=axes.count("body"),device=axes.count("device"),edited=len(notes),
          ref_gap_mm=target["min_ref_m"]*1000,disk_mm=disk_bound(raw)*1000 if fresh else None,**warn)

def axis_check(sc,t,tag,actual=None):
    """Re-evaluate requested axes straight from drawing JSON. Share only ordered visit windows
    with the original adjudicator. Never read compiled yaw, commanded pose or localization.
    """
    raw=sc["input"]
    path=np.array(raw["path"],float)
    tt,xyz=series(t)
    spans=paths(sc,tt,xyz)[0]
    rows=[]
    for i,zone in enumerate(raw.get("heading_constraints",[])):
        k=zone["segment"]
        p=path[k]
        delta=path[k+1]-p
        length=math.hypot(*delta)
        edge=math.degrees(math.atan2(delta[1],delta[0]))
        left=zone.get("start_m",0.)
        right=zone.get("end_m",length)
        origin=edge if zone["type"]=="relative_to_path" else 0.
        kind=zone.get("axis","body")
        mount=0. if kind=="body" else raw["device_yaw_deg"] if actual is None else actual
        a=zone["angle_deg"]
        b=zone.get("end_angle_deg",a)
        tol=zone.get("tolerance_deg",3.)
        points=[]
        for section,lo,hi in spans:
            if section!=k:continue
            xy=xyz[lo:hi+1,:2]
            theta=np.rad2deg(xyz[lo:hi+1,2])
            when=tt[lo:hi+1]
            s=((xy[:,0]-p[0])*delta[0]+(xy[:,1]-p[1])*delta[1])/length
            if left<=1.e-8 and math.dist(p,xy[0])<=.05:s[0]=0.
            if right>length-1.e-8:
                d=np.linalg.norm(xy-path[k+1],axis=1)
                if min(d)<=.05:s[d.argmin()]=length
            valid=(s>=left-1.e-10)&(s<=right+1.e-10)
            if valid.any():points.append(np.c_[when[valid],s[valid],theta[valid]])
            for station in (left,right):
                side=s-station
                crosses=np.flatnonzero((side[:-1]*side[1:])<0)
                for m in crosses:
                    f=(station-s[m])/(s[m+1]-s[m])
                    points.append(np.array([[(1-f)*when[m]+f*when[m+1],station,(1-f)*theta[m]+f*theta[m+1]]]))
        row=dict(tag=tag,index=i,axis=kind,segment=k,hardware_offset_deg=mount,axis_origin_deg=origin,
                 requested_deg=a,requested_end_deg=b,start_m=left,end_m=right,allowed_deg=tol,
                 samples=0,crossed=False,axis_ok=False,max_error_deg=None,entry_s=None,exit_s=None,
                 entered_axis_deg=None,peak_s=None)
        if points:
            p3=np.vstack(points)
            time,x,yaw=p3[np.argsort(p3[:,0])].T
            target=origin+a+(b-a)*np.clip((x-left)/(right-left),0.,1.)
            err=np.abs((yaw+mount-target+180.)%360.-180.)
            entry=time[x<=left+1.e-7]
            exit=time[x>=right-1.e-7]
            complete=bool(len(entry) and len(exit) and entry[0]<=exit[-1])
            row.update(samples=len(err),crossed=complete,axis_ok=bool(complete and max(err)<=tol+1.e-10),
                max_error_deg=float(max(err)),entry_s=time[0],exit_s=time[-1],
                entered_axis_deg=(yaw[0]+mount+180.)%360.-180.,peak_s=time[err.argmax()])
        rows.append(row)
    return rows

def verify_one(work):
    j,key=work
    m,t=q.read(j,key)
    tag=j["tag"]
    sc=q.scene(j["scene"])
    z=m["stats"]
    old=q.scene(j["scene"],False)
    x=check_one(sc,dict(j,method="R"),t,m)
    source=examiner(old,m,t)
    axes=axis_check(old,t,tag)
    actual={item["index"]:item for item in z["angles"]}
    assert len(actual)==len(axes)
    for item in axes:
        r=actual[item["index"]]
        assert bool(item["axis_ok"])==bool(r["ok"]),(tag,item,r)
        if item["samples"]:
            assert abs(item["max_error_deg"]-r["peak_deg"])<1.e-6,(tag,item,r)
        else:assert r["reason"]=="not_reached"
    if j["method"]=="L34":replay_commands(sc,t,"bounded")
    else:assert "comfort" not in t
    if z["abort_at_s"] is not None:
        stop=details(z,t,sc,z["abort_at_s"],z["abort_reason"])
        assert not z["ok"] and not stop["nonzero_after_abort"]
    reason,at,peak=q.guard.screen(sc,t)
    events=m["row"]["progress_watch"]["triggers"]
    if events:
        assert reason==events[0]["reason"] and abs(at-events[0]["time"])<1.e-7
        assert not z["ok"]
    else:assert not reason or z["abort_reason"],(tag,reason,at)
    # A separate geometry-only mounting sensitivity check, never part of the official score.
    devices=[v for v in axes if v["axis"]=="device"]
    peaks=[v["max_error_deg"] for v in devices if v["samples"]]
    shift=[]
    if devices:
        for sign in (-1,1):
            other=axis_check(old,t,tag,actual=old["input"]["device_yaw_deg"]+sign*3.)
            shift.append(int(all(it["axis_ok"] for it in other if it["axis"]=="device")))
    return dict(x,tag=tag,method=j["method"],original_verdict=source,device_zones=len(devices),
           device_met=sum(v["axis_ok"] for v in devices),device_peak_deg=max(peaks,default=None),
           minus3_offline=shift[0] if shift else None,plus3_offline=shift[-1] if shift else None,
           stall_s=peak,watch_reason=events[0]["reason"] if events else "",range_m=q.METHODS[j["method"]]),axes

def analyze():
    from insights import checked
    rows=checked(q.E,q.verify())
    groups=defaultdict(lambda:defaultdict(list))
    starts={}
    for v in rows:
        groups[v["profile"]][v["method"]].append(v)
        assert starts.setdefault((v["profile"],v["seed"],v["scene"]),v["initial_sha"])==v["initial_sha"]
    paired=[]
    summary=[]
    sensor=[]
    for group,methods in groups.items():
        for label,rr in methods.items():
            g=subgroup(group,label,rr)
            summary.append(g)
            dev=[v for v in rr if v["device_zones"]]
            good=[v for v in dev if v["ok"]]
            if dev:sensor.append(dict(group=group,method=label,runs=len(dev),total_zones=sum(v["device_zones"] for v in dev),
                zones_met=sum(v["device_met"] for v in dev),complete_tasks=len(good),
                peak_in_passes=max((v["device_peak_deg"] for v in good),default=None),
                also_met_if_minus3=sum(v["minus3_offline"] for v in good),also_met_if_plus3=sum(v["plus3_offline"] for v in good)))
            print(group,label,g["passed"],"/",g["n"],g["failures"],"unreleased",g["no_handover"])
        for left,right in (("V17","V34"),("V34","L34")):
            paired+=pairs(group,methods[left],methods[right],left,right)
    table(q.E/"groups.csv",summary)
    table(q.E/"paired.csv",paired)
    table(q.E/"device_summary.csv",sensor)
    forecast={row["scene"]:row for row in csvread(q.E/"design.csv")}
    predictions=[]
    for method in q.METHODS:
        arm=groups["fresh_axis"][method]
        for name in sorted({v["scene"] for v in arm}):
            seq=[v for v in arm if v["scene"]==name]
            zone=forecast[name]["weak_"+str(round(q.METHODS[method]*10))]
            predictions.append(dict(scene=name,method=method,samples=len(seq),static_alerts=zone,
                     passed=sum(row["ok"] for row in seq),lost=sum(row["failure"]=="wall_lost" for row in seq),
                     failure=str(dict(Counter(r["failure"] for r in seq if not r["ok"])))))
    table(q.E/"visibility.csv",predictions)
    write(q.E/"summary.json",dict(n=len(rows),groups=summary,device=sensor,
          contrasts=[v for v in paired if v["metric"]=="success_pp"],
          evidence={k:sha(q.E/k) for k in ("trials.csv","groups.csv","paired.csv","axes.csv","device_summary.csv","visibility.csv","design.csv")}))

def main(args):
    key=q.verify()
    if args.review:return analyze()
    jobs=[j for j in load(q.SPEC/"jobs.json") if not args.group or j["profile"] in args.group]
    assert jobs
    rows=[]
    axes=[]
    with ProcessPoolExecutor(args.workers) as pool:
        plan=list(pool.map(verify_design,sorted({j["scene"] for j in jobs})))
        print("Plans",len(plan))
        for x,check in pool.map(verify_one,((j,key) for j in jobs)):
            rows.append(x)
            axes+=check
            if len(rows)%50==0:print(len(rows),len(jobs))
    assert key==q.verify()
    print(len(rows),len(axes),Counter((x["method"],x["failure"]) for x in rows))
    if args.group:return
    table(q.E/"design.csv",plan)
    table(q.E/"axes.csv",axes)
    save(rows,key,q.E)
    analyze()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--review",action="store_true")
    p.add_argument("--workers",type=int,default=4,choices=range(1,9))
    p.add_argument("--group",nargs="+",choices=q.GROUPS)
    main(p.parse_args())
