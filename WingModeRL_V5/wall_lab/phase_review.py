"""Re-evaluate both arms at 1 ms, replay public measurements, and audit all replacement slots."""
import argparse,math
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
from common import load,write,table,sha,objhash
from v5_exam import series
from quality import axis_check
from sweep_audit import check_one
from audit_wall import save
from review import pairs,subgroup
from walls import DEG,wrap,Parameters
from wall_filter import WHY
import interruption as faults
import phase_study as p
from phase_study import ph

def changes(j,t):
    r=t["wall_log"]
    _,q=series(t)
    result=[]
    limits=Parameters()
    for a in t.get("phase_checks",[]):
        d=dict(zip(ph.COLUMNS,map(int,a)))
        k=d["tick"]
        sample=r[k]
        start=int(sample[12])
        assert 0<=start<=k and k-start<=10
        picked=d["resampled"]
        if picked:
            assert d["support"]>=limits.min_support and d["sectors"]>=limits.min_coverage
            assert d["on_map"]>=8 and d["kept_extra"]>0
        assert t["continuity"][k,1]==d["kept_base"]+picked*d["kept_extra"]
        active=bool(picked and sample[29] and sample[13]==start and WHY[int(sample[14])]=="valid")
        gt=q[k*20]
        d.update(tag=j["tag"],stamp_s=.02*start,receipt_s=.02*k,age_ms=(k-start)*20,
            signal=WHY[int(sample[14])],active=int(active),ready=int(sample[29]),exit_code=int(sample[30]),
            x_m=gt[0],y_m=gt[1],error_deg=abs(wrap(sample[11]-gt[2]))/DEG,xy_mm=1.e3*np.linalg.norm(sample[9:11]-gt[:2]))
        result.append(d)
    return result

def evaluate(sc,j,m,t):
    sid=j["tag"]
    if j["method"] in p.VARIANTS:
        with p.receiver() as units:x=check_one(sc,dict(j,method="R"),t,m)
        grid,=units
        np.testing.assert_array_equal(ph.tape(grid),t["phase_checks"])
    else:x=check_one(sc,dict(j,method="R"),t,m)
    z=m["stats"]
    if j["profile"]==p.f.GROUP:
        axes=axis_check(sc,t,sid)
    else:
        z,axes=p.co.score(sc,t,z,j["sensor"],sid)
        for k in ("ok","failure","max_constraint_deg","arrows_passed","intervals_ok","entry_error_deg","strict_capped_s"):
            x[k]=z[k]
        x["violation_any"]=any(a.get("peak_deg",0.)>a.get("tolerance_deg",3.)+1.e-10 for a in z["angles"])
        x["observed_max_deg"]=max((a["peak_deg"] for a in z["angles"] if "peak_deg" in a),default=None)
    if z["ok"]:assert all(a["axis_ok"] for a in axes)
    ev=changes(j,t)
    used=[v for v in ev if v["active"]]
    devices=[a for a in axes if a["axis"]=="device"]
    x.update(method=j["method"],plan=objhash(sc),prior_verdict=m["stats"]["failure"],cal_session=j["cal_session"],
       range_m=j["sensor"].get("range_m",1.7),shift_tests=len(ev),consumed=len(used),
       peak_shift_xy_mm=max((e["xy_mm"] for e in used),default=None),peak_shift_deg=max((e["error_deg"] for e in used),default=None),
       device_peak_deg=max((a["max_error_deg"] for a in devices if a["samples"]),default=None),
       device_zones=len(devices),device_met=sum(a["axis_ok"] for a in devices),
       shared_arrays=len(m.get("shared",[])),shared_bytes=sum(t[k].nbytes for k in m.get("shared",[])))
    return x,axes,ev

def pair(info):
    b,key=info
    a=p.source(b)
    assert p.extend(a)==b
    sc=p.scene(b)
    m,t=p.previous(b,key)
    n,u=p.read(b,key)
    assert n["paired_sha"]==m["evidence"] and m["initial_sha"]==n["initial_sha"]
    left=evaluate(sc,a,m,t)
    right=evaluate(sc,b,n,u)
    assert left[0]["plan"]==right[0]["plan"]
    fired=next((d["tick"] for d in right[2] if d["resampled"]),None)
    upto=fired+1 if fired is not None else len(t["wall_log"])
    # Mechanical readings and forecasts must coincide up to the first changed packet, inclusive.
    np.testing.assert_array_equal(t["wall_log"][:upto,:9],u["wall_log"][:upto,:9])
    mask=t["ray_tick"]+a["sensor"]["lag_ms"]//20<upto
    np.testing.assert_array_equal(t["ray_units"][mask],u["ray_units"][:mask.sum()])
    if fired is None:
        assert m["state_sha"]==n["state_sha"] and left[0]["ok"]==right[0]["ok"]
        np.testing.assert_array_equal(t["wall_log"],u["wall_log"])
    return left,right

def blackout(j):
    # Fixed-input negative control. Never infer an alternative closed-loop success from this replay.
    from sweep import TimedFusion
    from wall_run import local_map
    old,t=faults.read(j,sha(faults.SPEC/"lock.json"))
    sc=p.q.scene(j["scene"])
    r=t["wall_log"]
    ex=j["extrinsic"]
    delay=j["sensor"]["lag_ms"]//20
    streams={int(s)+delay:(int(s),v) for s,v in zip(t["ray_tick"],t["ray_units"])}
    with p.receiver():
        f=TimedFusion(local_map(sc),"hybrid",mount_rad=ex["yaw"]*DEG,offset=complex(ex["x"],ex["y"]),
                       deskew=True,direction=j["direction"])
        for i,row in enumerate(r):
            f.step(i,int(row[1]),complex(*row[2:4]),row[4],complex(*row[5:7]),row[7],bool(row[8]),streams.get(i))
    out=np.asarray(f.log)
    cause=j["sensor"]["blackout_s"]
    ev=ph.tape(f.map)
    active=[int(k) for k in ev[ev[:,-1]>0,0] if out[k,29] and out[k,13]==out[k,12]]
    # No shifted candidate may use an entirely absent scan or a stale record.
    assert all(np.count_nonzero(streams[k][1]) and streams[k][0]*.02<cause for k in active)
    assert not np.any((out[:,29]>0)&(out[:,0]-out[:,13]>10))
    def cut(arr):
        points=np.flatnonzero(arr[:,30]>0)
        return .02*int(points[0]) if len(points) else None
    new=cut(out)
    return dict(tag=j["tag"],loss_time_s=cause,before_s=cut(r),after_s=new,activated=len(active),
       delay_ms=None if new is None else (new-cause)*1000,replay_equal=bool(np.array_equal(out,r)),
       reason=f.abort,baseline_release=old["stats"]["released"])

def summarise(data,controls,key):
    frames=[v for both in data for _,_,ev in both for v in ev]
    axes=[v for both in data for _,zones,_ in both for v in zones]
    pool=[x for both in data for x,_,_ in both]
    new=[x for x in pool if x["profile"]==p.FRESH or x["method"] in p.VARIANTS]
    assert len(pool)==900 and {x["tag"] for x in new}=={j["tag"] for j in p.registered()}
    save(new,key,p.E)
    table(p.E/"matched.csv",pool)
    table(p.E/"axes.csv",axes)
    table(p.E/"frames.csv",frames)
    table(p.E/"blackouts.csv",controls)
    stats=[]
    delta=[]
    for g,left in p.GROUPS.items():
        groups=[]
        for m in (left,left+"P"):
            q=[x for x in pool if x["profile"]==g and x["method"]==m]
            groups.append(q)
            assert len(q)==150 and len({x["scene"] for x in q})==30 and len({x["seed"] for x in q})==5
            h=subgroup(g,m,q)
            h.update(shifted_frames=sum(x["consumed"] for x in q),shifted_trials=sum(int(x["consumed"]>0) for x in q),
                device_zones=sum(x["device_zones"] for x in q),device_met=sum(x["device_met"] for x in q),
                passed_device_peak_deg=max((x["device_peak_deg"] for x in q if x["ok"] and x["device_peak_deg"] is not None),default=None))
            stats.append(h)
            print(g,m,h["passed"],h["failures"],h["shifted_frames"],h["released"])
        delta.extend(pairs(g,*groups,left,left+"P"))
    table(p.E/"groups.csv",stats)
    table(p.E/"paired.csv",delta)
    cuts=[e for e in controls if e["after_s"] is not None]
    result=dict(lock=key,primary=p.FRESH,groups=stats,contrasts=[z for z in delta if z["metric"]=="success_pp"],
         source_reuse=dict(runs=sum(bool(x["shared_arrays"]) for x in new),bytes_raw=sum(x["shared_bytes"] for x in new)),
         replay=dict(n=len(controls),cut=len(cuts),same=sum(e["replay_equal"] for e in controls),
             max_lag_ms=max((e["delay_ms"] for e in cuts),default=None),modified=sum(e["activated"] for e in controls)),
         files={k.name:sha(k) for k in p.E.glob("*.csv")})
    write(p.E/"summary.json",result)
    print(result["contrasts"],result["source_reuse"],result["replay"])

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=6)
    parser.add_argument("--blackout-only",action="store_true")
    args=parser.parse_args()
    frozen=p.verify()
    fault_key=faults.verify()
    with ProcessPoolExecutor(args.workers) as pool:
        controls=list(pool.map(blackout,load(faults.SPEC/"jobs.json")))
        print("Blackouts",len(controls),Counter((v["reason"],v["replay_equal"]) for v in controls))
        if args.blackout_only:raise SystemExit
        tasks=[(j,frozen) for j in p.registered() if j["method"] in p.VARIANTS]
        data=[]
        for row in pool.map(pair,tasks):
            data.append(row)
            if len(data)%50==0:print(len(data),len(tasks))
    assert frozen==p.verify() and fault_key==faults.verify()
    summarise(data,controls,frozen)
