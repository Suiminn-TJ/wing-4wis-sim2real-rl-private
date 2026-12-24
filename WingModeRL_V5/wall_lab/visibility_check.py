"""Post-hoc checks of the preflight warning. Nothing in this module sends a command.

Separate the geometry of a nominal static pose from noise on that pose and from the
original rolling stopping trace. The last test edits just the last delivered packet
and holds the entire measured history through that instant fixed.
"""
import argparse,cmath
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from common import load,write,sha,table
from compare import read
from walls import BEAM,DEG,RAYS
from sightline import inspect
from surface import SurfaceMap
from wall_run import local_map
from scenes import fixture
from sensing import ranges,_ray_distance
from ranger import Scan
from sweep import phases
from sweep_sensor import projection
from countercheck import fit_at_stop
from v5_exam import series
from wall_filter import WHY
import qualify as q

E=q.E
DRAWS=8
SEED=1077051

def probe(name):
    sc=q.scene(name)
    noise,missing=.003,.10
    ex=q.a.s.h.EXTRINSIC
    h=ex["yaw"]*DEG
    mount=complex(ex["x"],ex["y"])
    edges=fixture(sc).segments
    grid=SurfaceMap(local_map(sc))
    rows,complete=inspect(sc,ex,1.7)
    assert complete
    generator=np.random.default_rng([SEED,sc["draw_seed"]])
    profiles=[]
    for k,item in enumerate(rows):
        xy=complex(item["x_m"],item["y_m"])
        psi=item["yaw_deg"]*DEG
        origin=xy+mount*cmath.rect(1.,psi)
        d=ranges(np.array([origin.real,origin.imag,psi+h]),edges)
        support=(d<=1.7)&np.isfinite(d)
        usable=0
        for i in range(DRAWS):
            valid=support&(generator.random(RAYS)>=missing)
            echo=np.where(valid,np.clip(np.rint((d+noise*generator.standard_normal(RAYS))*500),1.,65535.)*.002,0.)
            fit=grid.infer(echo,xy,psi,h,mount)
            usable+=int(fit.ok)
        profiles.append(dict(scene=name,point=k,segment=item["segment"],along_m=item["along_m"],
           clean_sectors=item["sectors"],clean_support=item["support"],clean_ok=int(item["ok"]),lost=DRAWS-usable))
    return profiles

def compare(f):
    scene=f[0]["scene"]
    weak=max(f,key=lambda d:d["lost"])
    return dict(scene=scene,positions=len(f),clean_warning=int(any(not v["clean_ok"] for v in f)),
        one_sector_margin=int(any(v["clean_sectors"]<=3 for v in f)),
        noisy_warning=int(weak["lost"]>0),total_failures=sum(v["lost"] for v in f),
        worst_station_count=weak["lost"],segment=weak["segment"],at_m=weak["along_m"])

def at_stop(j):
    from replay_wall import unpack,VIRTUAL
    sc,row,z,t=unpack(VIRTUAL/j["tag"])
    assert z["failure"]=="wall_lost"
    r=t["wall_log"]
    spec=Scan(**j["sensor"])
    assert spec.cadence==1 and spec.lag_ms==100 and spec.noise_mm>0 and spec.dropout>0
    cut=round(z["abort_at_s"]/.02)
    last=r[np.flatnonzero(r[:cut+1,12]>=0)[-1]]
    tick=int(last[12])
    n=int(np.flatnonzero(t["ray_tick"]==tick)[0])
    assert tick==n*5
    poses=np.vstack([series(t)[1][0],t["trace"][:,2:5]])[tick:tick+6]
    origins,dirs=projection(poses,phases(j["direction"]),spec)
    ranges=_ray_distance(origins,dirs,fixture(sc).segments)
    rng=np.random.default_rng([j["seed"],530701])
    for _ in range(n+1):
        coin=rng.random(RAYS)
        noise=rng.standard_normal(RAYS)
    result=[]
    for test,drop,sd,radius in (("original",spec.dropout,spec.noise_mm,spec.range_m),
                  ("no_noise",spec.dropout,0.,spec.range_m),("no_dropout",0.,spec.noise_mm,spec.range_m),
                  ("clean",0.,0.,spec.range_m),("more_range",spec.dropout,spec.noise_mm,3.4)):
        units=t["ray_units"].copy()
        d=ranges+noise*sd*.001
        units[n]=np.where(np.isfinite(ranges)&(ranges<=radius)&(coin>=drop),np.clip(np.rint(500*d),1,65535),0.).astype(np.uint16)
        if test=="original":np.testing.assert_array_equal(units,t["ray_units"])
        x,info=fit_at_stop(j,sc,r,t["ray_tick"],units,cut,True)
        if test=="original":np.testing.assert_allclose(x,r[:cut+1],atol=1.e-9,rtol=0.)
        # Only a single delivered frame changes. No unchecked trajectory splicing or retiming.
        np.testing.assert_allclose(x[:int(last[0])],r[:int(last[0])],atol=1.e-9,rtol=0.)
        index=int(t["tracking"][min(cut,len(t["tracking"])-1),0])
        result.append(dict(tag=j["tag"],change=test,sector_min=3,frame=tick*.02,stop=cut*.02,
                  route_segment=sc["legs"][index]["segment"],episode_released=z["released"],aligned_age_at_cut_ms=info["age_ms"],
                  echoes=np.count_nonzero(units[n]),distance_limit=radius,**info))
    return result

def main(args):
    key=q.verify()
    if args.probe:
        routes=load(q.SPEC/"lock.json")["routes"]
        with ProcessPoolExecutor(args.workers) as pool:r=list(pool.map(probe,routes))
        rows=[compare(p) for p in r]
        table(E/"station_tests.csv",[d for p in r for d in p if d["lost"] or not d["clean_ok"]])
        table(E/"station_summary.csv",rows)
        print(len(rows),sum(len(p) for p in r),sum(z["noisy_warning"] for z in rows))
        write(E/"probe.json",dict(key=key,test=sha(__file__),draws=DRAWS,seed=SEED,assumption="1.7 m stationary scan, 10% missing, 3 mm independent range noise, every 50 mm of combined sweep, no overlap or map drift. Post-hoc warning only.",summary=sha(E/"station_summary.csv")))
        return
    jobs=[j for j in load(q.SPEC/"jobs.json") if j["profile"]=="fresh_axis"]
    if args.example:jobs=[j for j in jobs if j["scene"]=="P10_1045603" and j["method"]=="V17"]
    failed=[j for j in jobs if load(q.path(j).with_suffix(".json"))["stats"]["failure"]=="wall_lost"]
    cases=[]
    for j in failed:
        for r in at_stop(j):
            print(j["tag"],r["change"],r["echoes"],r["sectors"],r["signal"],r["valid"])
            cases.append(r)
    if args.example:return
    table(E/"last_frame.csv",cases)
    assert load(E/"probe.json")["test"]==sha(__file__) and load(E/"probe.json")["summary"]==sha(E/"station_summary.csv")
    rows=read(E/"station_summary.csv")
    lost=Counter(j["scene"] for j in failed if j["method"]=="V17")
    for row in rows:row["losses"]=lost[row["scene"]]
    for key in ("clean_warning","one_sector_margin","noisy_warning"):
        print(key,Counter((r[key],int(bool(r["losses"]))) for r in rows))
    table(E/"warning_outcomes.csv",rows)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--probe",action="store_true")
    p.add_argument("--example",action="store_true")
    p.add_argument("--workers",type=int,default=2,choices=range(1,5))
    main(p.parse_args())
