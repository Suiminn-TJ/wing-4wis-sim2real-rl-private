"""Frozen-motion diagnosis up to the first observed stop. Never assign a new task verdict.

Two separate comparisons:
* Apply time correction to the SAME raw quantised rotating scan stream.
* Re-cast ONLY the sensor on the recorded physical poses, holding the original public
  wheel, pose and gyro transcript fixed. Preserve every near return and the dropout mask.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
from v5_exam import series
from common import table,load
from scenes import fixture
from wall_filter import WHY
from sweep_sensor import SweepingLaser
from ranger import Scan
from sweep import TimedFusion
from wall_run import local_map
from walls import DEG
from sweep_study import W,read,verify,SPEC,scene,path

def fit_at_stop(j,scene_data,log,stamps,units,cut,deskew):
    ex=j["extrinsic"]
    f=TimedFusion(local_map(scene_data),"hybrid",deskew=deskew,direction=j["direction"],
         mount_rad=ex["yaw"]*DEG,offset=complex(ex["x"],ex["y"]))
    incoming={int(stamp)+j["sensor"]["lag_ms"]//20:(int(stamp),r) for stamp,r in zip(stamps,units)}
    for i,item in enumerate(log[:cut+1]):
        f.step(i,int(item[1]),complex(*item[2:4]),item[4],complex(*item[5:7]),item[7],bool(item[8]),incoming.get(i))
    q=np.array(f.log)
    last=q[np.flatnonzero(q[:,12]>=0)[-1]]
    return q,dict(signal=WHY[int(last[14])],stamp_s=float(last[12]*.020),sectors=int(last[16]),support=int(last[15]),
          concentration=float(last[17]),match_count=int(last[20]+last[21]),overlap=int(last[32]),
          age_ms=int((cut-q[-1,13])*20),abort=f.abort,valid=f.ready)

def cast(scene_data,j,t,captured,radius):
    cfg=dict(j["sensor"],range_m=radius)
    radar=SweepingLaser(Scan(**cfg),j["seed"],direction=j["direction"])
    positions=np.vstack([series(t)[1][0],t["trace"][:,2:5]])
    world=fixture(scene_data).segments
    for k in range(len(t["wall_log"])):radar.emit(k,positions[k],world)
    ticks,units=zip(*radar.tape)
    np.testing.assert_array_equal(ticks,t["ray_tick"])
    more=np.asarray(units)
    np.testing.assert_array_equal(more[captured!=0],captured[captured!=0])
    return more

def compare(item):
    j,key=item
    meta,t=read(j,key)
    sc=scene(j["scene"])
    r=t["wall_log"]
    original=t["ray_units"]
    stamps=t["ray_tick"]
    k=round(meta["stats"]["abort_at_s"]/.020)
    q,first=fit_at_stop(j,sc,r,stamps,original,k,j["method"]=="R")
    np.testing.assert_allclose(q,r[:k+1],atol=1.e-9,rtol=0.)
    assert not first["valid"] and first["abort"]=="wall_lost"
    out=[]
    for change in (["deskew"] if j["method"]=="U" else ["2.4","3.4"]):
        units=original if change=="deskew" else cast(sc,j,t,original,float(change))
        _,alt=fit_at_stop(j,sc,r,stamps,units,k,True)
        target=round(first["stamp_s"]/.020)
        ix,=np.nonzero(stamps==target)
        assert len(ix)==1
        old=int(np.count_nonzero(original[ix[0]]))
        new=int(np.count_nonzero(units[ix[0]]))
        out.append(dict(tag=j["tag"],scene=j["scene"],seed=j["seed"],profile=j["profile"],method=j["method"],
            change=change,t_s=k*.020,body_x=t["trace"][k-1,2],body_y=t["trace"][k-1,3],
            gap_at_stop_mm=1000*t["trace"][k-1,10],episode_min_gap_mm=1000*meta["stats"]["min_clearance_m"],
            raw_returns=old,extra_returns=new-old,**{"before_"+key:v for key,v in first.items()},
            **{"after_"+key:v for key,v in alt.items()}))
    return out

def main(args):
    key=verify()
    jobs=[]
    for j in load(SPEC/"jobs.json"):
        if j["method"] not in ("R","U") or j["profile"] not in ("rolling","sweep_unknown","sweep_map","sweep_reverse"):continue
        if args.examples and j["tag"] not in ("P9__rolling__1026301__U","P10_1024102__sweep_unknown__1026501__R"):continue
        z=load(path(j).with_suffix(".json"))["stats"]
        if z["abort_reason"]=="wall_lost":jobs.append(j)
    with ProcessPoolExecutor(args.workers) as pool:
        results=[entry for group in pool.map(compare,[(j,key) for j in jobs]) for entry in group]
    assert key==verify()
    print("Counterfactual valid at the original stop tick",Counter((x["profile"],x["change"],x["after_valid"]) for x in results))
    if args.examples:
        for q in results:print({k:v for k,v in q.items() if k in ("tag","change","before_signal","after_signal","before_sectors","after_sectors","raw_returns","extra_returns","gap_at_stop_mm")})
    else:table(W/"evidence"/"library"/"same_motion.csv",results)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=2,choices=range(1,7))
    p.add_argument("--examples",action="store_true")
    main(p.parse_args())
