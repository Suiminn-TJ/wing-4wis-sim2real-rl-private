"""Frozen measurement substitution and full 1.7/2.0/2.4/3.4 m runs. Never reuse a future observation."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from unittest.mock import patch
from functools import lru_cache
import time,argparse,fcntl
import numpy as np
from study import array_sha
from common import objhash,load,write,sha
from metrics import fields
from wall_filter import WHY
import sweep_audit as laser
from station_check import write_branch,restore
from phase_study import receiver
import support_range
import wheel_study
import flow_study as sim
from range_experiment import d,OUT,CHECK,TEST,PLAN,verify,ROOT

def tag(q,m,dm):return d.label(q,m)+"__range"+str(dm)
def cert(q,m,dm):return ROOT/"cases"/q["stage"]/(tag(q,m,dm)+".json")
def dest(q,m,dm):return OUT/q["stage"]/tag(q,m,dm)

@lru_cache(None)
def work():
    keys={(q["stage"],q["scene"],q["seed"]):q for q in d.jobs()}
    groups={}
    for row in load(PLAN)["work"]:
        key=row["stage"],row["scene"],row["seed"]
        groups.setdefault(key,{}).setdefault(row["method"],[]).append(row["dm"])
    return [(keys[k],v) for k,v in groups.items()]

def parents(q):
    if q["stage"]==CHECK:
        main=q["prior"]
        a,b,_=wheel_study.plans(main)
        m,u=restore(wheel_study.path(main,0),{})
        n,v=restore(wheel_study.path(main,1),u)
        assert m["expect"]["plan"]==objhash(a) and n["expect"]["plan"]==objhash(b)
        return dict(A=(a,m,u),W=(b,n,v))
    scenes,setup=d.compute(q)
    assert objhash(setup)==objhash(d.plans()[d.family(q)])
    m,u=restore(sim.path(q,"A"),{})
    name=setup["units"]["J"]["original"]
    n,v=restore(sim.path(q,name),u)
    assert m["expect"]["plan"]==objhash(scenes["A"]) and n["expect"]["plan"]==objhash(scenes["J"])
    return dict(A=(scenes["A"],m,u),J=(scenes["J"],n,v))

def get_measurement(sc,j,t,index,dm):
    # Truth belongs exclusively to this synthetic first-return generator.
    f=fields(t)
    p=laser.series(t)[1][0]
    pose=np.vstack([p,np.column_stack((f["x"],f["y"],f["yaw"]))])
    spec=laser.Scan(**dict(j["sensor"],range_m=dm/10.))
    src=laser.SweepingLaser(spec,j["seed"],direction=j["direction"])
    edges=laser.fixture(sc).segments
    for tick in range(index+1):sample=src.emit(tick,pose[tick],edges)
    if sample is None:raise ValueError(index)
    start,packet=sample
    record=t["ray_units"][start//5]
    if dm==17:np.testing.assert_array_equal(record,packet)
    np.testing.assert_array_equal(packet[record!=0],record[record!=0])
    return start,packet

def substitution(sc,j,t,stats,options):
    """Replace only the most recent received sweep, from the same poses and random stream."""
    stop=round(stats["abort_at_s"]/.02)
    r=t["wall_log"]
    k=int(np.flatnonzero(r[:stop+1,12]>=0)[-1])
    delay=j["sensor"]["lag_ms"]//20
    assert k==stop-1 and k-delay==r[k,12] and stop-r[stop,13]==11
    ex=j["extrinsic"]
    packets={int(s)+delay:(int(s),x) for s,x in zip(t["ray_tick"],t["ray_units"])}
    def feed(f,n,p):
        a=r[n]
        f.step(n,int(a[1]),complex(*a[2:4]),a[4],complex(*a[5:7]),a[7],bool(a[8]),p)
    with receiver():
        unit=laser.TimedFusion(laser.local_map(sc),"hybrid",mount_rad=ex["yaw"]*laser.DEG,
               offset=complex(ex["x"],ex["y"]),deskew=True,direction=j["direction"])
        for tick in range(k):feed(unit,tick,packets.get(tick))
        np.testing.assert_allclose(unit.log,r[:k],rtol=0,atol=1.e-9)
        evidence={}
        for dm in options:
            packet=get_measurement(sc,j,t,k,dm)
            now=deepcopy(unit)
            feed(now,k,packet)
            feed(now,stop,None)
            log=np.asarray(now.log)
            if dm==17:np.testing.assert_allclose(log,r[:stop+1],atol=1.e-9,rtol=0)
            u=log[k]
            _,_,raw,used=now.coverage[-1]
            before=int(now.map.counts[k][1])
            backup=next((p for p in now.map.tests if p[0]==k),None)
            evidence[dm]=dict(t=k*.02,abort_s=stop*.02,stamp=packet[0]*.02,
                received=int(raw),deskewed=int(used),continuous=before,
                chords=int(u[15]),sectors=int(u[16]),coherence=u[17],reason=WHY[int(u[14])],
                revised_chords=int(backup[5]) if backup is not None else None,
                revised_sectors=int(backup[6]) if backup is not None else None,
                updated=int(u[13]==packet[0]),fresh_at_stop=int(log[stop,29]),age_ms=int((stop-log[stop,13])*20),
                first_sha=array_sha(packet[1]),normal_points=int(u[20]+u[21]),history_sha=array_sha(r[:k,:14]))
            assert not evidence[dm]["updated"] or (u[15]>=16 and u[16]>=3 and u[17]>=.87)
    return evidence

def inspect(q,m,dm,sc,h,t,first,u,check=True):
    lever=q["stage"]==TEST and m=="J"
    servo=bool(lever and d.plans()[d.family(q)]["units"][m]["servo"])
    unit=dict(plan=objhash(sc),filtered=lever,servo=servo,pivots=sum(map(d.automatic,sc["legs"])))
    v,axes,events=sim.examine(q,m if lever else "A",sc,unit,h,t,check)
    assert v["initial_sha"]==first["initial_sha"]
    np.testing.assert_array_equal(t["wall_log"][:6,:9],u["wall_log"][:6,:9])
    # Only ranges beyond the shorter first-return cut may differ for the common launch.
    a=u["ray_units"][0]
    np.testing.assert_array_equal(t["ray_units"][0][a!=0],a[a!=0])
    ok=t["wall_log"][:,29]>0
    active=np.flatnonzero(ok)
    pose=laser.series(t)[1]
    assert np.all(t["wall_log"][ok,0]-t["wall_log"][ok,13]<=10)
    active=active[active*20<len(pose)]
    err=t["wall_log"][active,9:12]-pose[active*20]
    angle=np.angle(np.exp(1j*err[:,2]))/laser.DEG
    v.update(method=m,dm=dm,tag=tag(q,m,dm),radius_m=dm/10.,reference_sha=first["evidence"],
        first_returns=int(np.count_nonzero(t["ray_units"][0])),scans=len(t["ray_units"]),used_frames=len(active),
        yaw_used_deg=float(np.sqrt(np.mean(angle**2))) if len(active) else None,
        xy_used_mm=float(1000*np.sqrt(np.mean(np.sum(err[:,:2]**2,axis=1)))) if len(active) else None)
    return v

def trial(arg):
    q,suite,key,check,repeat,preview=arg
    prev=parents(q)
    rows=[]
    for m,options in suite.items():
        sc,first,u=prev[m]
        if preview:options=options[:2]
        lost=first["stats"]["failure"]=="wall_lost"
        frames=substitution(sc,q["job"],u,first["stats"],options) if lost else {}
        for dm in options:
            job=q["job"]
            revised=dict(job,sensor=dict(job["sensor"],range_m=dm/10.))
            job_q=dict(q,job=revised)
            stamp=dict(design=key,script=sha(__file__),plan=objhash(sc),ref=first["evidence"],job=objhash(revised),
                      tag=tag(q,m,dm),seed=q["seed"])
            p=cert(q,m,dm)
            old=load(p) if p.is_file() else None
            if old:
                assert old["stamp"]==stamp and old["frame"]==frames.get(dm)
            if dm==17:
                h,t=first,u
                origin="source"
            elif old and not repeat:
                if old["row"]["origin"]=="receipt":
                    assert old["row"]["ok"] and old["row"]["initial_sha"]==first["initial_sha"]
                    assert old["checksum"]==objhash(old["row"])
                    rows.append(old["row"])
                    continue
                h,t=restore(dest(q,m,dm),u)
                assert h["expect"]==stamp
                origin="stored"
            else:
                if check:raise FileNotFoundError(p)
                filtered=q["stage"]==TEST and m=="J"
                servo=bool(filtered and d.plans()[d.family(q)]["units"][m]["servo"])
                if dm==34:
                    config=dict(job_q,job=dict(revised,method="X34A"))
                    h,t=sim.simulate(config,"J" if filtered else "A",sc,servo)
                else:
                    assert not filtered
                    with patch.object(sim.t,"simulate",support_range.simulate):
                        h,t=sim.simulate(job_q,"A",sc,False)
                origin="receipt" if h["stats"]["ok"] else "stored"
            v=inspect(job_q,m,dm,sc,h,t,first,u)
            if origin=="receipt" and (not v["ok"] or q["seed"] in (1349701,d.SEEDS[0])):origin="stored"
            if origin=="stored" and not old and not preview:
                write_branch(dest(q,m,dm),u,stamp,h["row"],h["stats"],t)
                h["evidence"]=sha(dest(q,m,dm).with_suffix(".npz"))
            v.update(origin=origin,file_sha=old["row"]["file_sha"] if old and repeat else h.get("evidence"))
            if old:
                for k in ("physical_sha","public_sha","request_sha","ok","failure","elapsed_s","released","file_sha"):
                    assert v[k]==old["row"][k],(tag(q,m,dm),k)
                assert old["checksum"]==objhash(old["row"])
            elif not preview:write(p,dict(stamp=stamp,row=v,frame=frames.get(dm),checksum=objhash(v)))
            rows.append(v)
    assert len({r["initial_sha"] for r in rows})==1
    for dm in set(r["dm"] for r in rows):
        assert len({r["first_scan"] for r in rows if r["dm"]==dm})==1
    return [(r["tag"],r["failure"],round(r["elapsed_s"],2)) for r in rows]

def run(a):
    key=verify()
    d.plans()
    groups=[(q,arms,key,a.verify,a.repeat,a.preview) for q,arms in work() if q["stage"]==a.stage
             and (not a.scene or q["scene"]==a.scene) and (not a.seed or q["seed"]==a.seed)]
    if a.preview:groups=groups[:1]
    if not groups or (a.repeat and len(groups)!=1):raise ValueError("select one start for --repeat")
    begin=time.monotonic()
    with ProcessPoolExecutor(a.workers) as pool:
        for ix,val in enumerate(pool.map(trial,groups),1):
            if ix%5==0 or len(groups)<=2:print(ix,len(groups),round(time.monotonic()-begin),val,flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--stage",choices=(CHECK,TEST),default=CHECK)
    p.add_argument("--scene")
    p.add_argument("--seed",type=int)
    p.add_argument("--workers",type=int,choices=range(1,10),default=3)
    g=p.add_mutually_exclusive_group()
    for k in ("verify","repeat","preview"):g.add_argument("--"+k,action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
