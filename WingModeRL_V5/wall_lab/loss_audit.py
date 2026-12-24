"""Which planned positions were warned about, and why did the actual last sweep fail?
Only post-hoc tests. Do not replace a failed run with a single recovered frame.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from common import sha,load,table,write
from compare import read
import arrival_study as a
import phase_study as p
from signal_preview import preview
from guidance import check,loss
from visibility_check import at_stop
import numpy as np

E=a.W/"evidence"/"support"
CHANGES=("original","no_noise","no_dropout","clean","more_range")
COHORTS=(a.jn.FRESH,a.FRESH)

def checks(j):
    sc=a.scene(j)
    scan=j["sensor"]
    g=check(sc,j["extrinsic"],scan.get("range_m",1.7))
    n=preview(sc,j["extrinsic"],scan)
    assert n["complete"] and g["complete"]
    return n,g

def last_packet(j,when):
    """at_stop also asserts byte identity of the original ranges and identical fusion before this frame."""
    with p.receiver() as units:
        rows=at_stop(j)
    assert len(rows)==len(units)==len(CHANGES)
    for item,unit,change in zip(rows,units,CHANGES):
        assert item["change"]==change
        tick=round(when/.02)
        last=unit.tests[-1] if unit.tests and unit.tests[-1][0]==tick else None
        item.update(scene=j["scene"],profile=j["profile"],seed=j["seed"],arrival_s=when,
              original_chords=unit.counts[tick][1] if last is None else last[1],
              neighboring=bool(last),new_chords=last[3] if last else 0,
              neighbor_support=last[5] if last else None,neighbor_sectors=last[6] if last else None,
              neighbor_on_map=last[7] if last else None,neighbor_taken=bool(last and last[8]))
    assert not rows[0]["valid"] and rows[0]["abort"]=="wall_lost"
    return rows

def work(data):
    j,verdict,key=data
    sc=a.scene(j)
    n,g=checks(j)
    frames=[]
    missing=verdict=="wall_lost"
    marker=None
    if missing:
        meta,t=a.read(j,key)
        marker=loss(sc,meta["stats"],t)
        assert marker and marker["arrival_s"]<=marker["time_s"]
        frames=last_packet(j,marker["arrival_s"])
        assert frames[0]["age_ms"]==marker["age_ms"]
    hard=bool(g["alerts"])
    weak=bool(g["thin"])
    uncertain=bool(n["alerts"])
    alerts=g["alerts"]+g["thin"]+n["alerts"]
    same=[v for v in alerts if marker and v["segment"]==marker["segment"]]
    return dict(tag=j["tag"],profile=j["profile"],scene=j["scene"],seed=j["seed"],failure=verdict,
       lost=int(missing),static=int(hard),thin=int(weak),noisy=int(uncertain),joint=int(bool(alerts)),
       samples=n["samples"],trials=n["trials_per_pose"],failed_probes=n["failed"],max_failed=n["peak"],
       lost_segment=marker["segment"] if marker else None,at_s=marker["time_s"] if marker else None,
       same_segment=int(bool(same)),age_ms=marker["age_ms"] if marker else None,
       closest_m=min((float(np.linalg.norm(np.subtract(v["weak_xy"],marker["xy"]))) for v in same if "weak_xy" in v),default=None)),frames

def summarize(data,key):
    records=[r for r,frames in data]
    frames=[f for r,s in data for f in s]
    assert len(records)==len({x["tag"] for x in records})==450
    assert len(frames)==len(CHANGES)*sum(v["lost"] for v in records)
    alarms=[]
    tests=[]
    for profile in COHORTS:
        part=[v for v in records if v["profile"]==profile]
        assert len(part)==(300 if profile==COHORTS[0] else 150) and len({v["scene"] for v in part})==30
        for method in ("static","thin","noisy","joint"):
            v=Counter((q["lost"],q[method]) for q in part)
            alarms.append(dict(profile=profile,test=method,n=len(part),lost=v[1,0]+v[1,1],hit=v[1,1],
               missed=v[1,0],warned_but_no_loss=v[0,1],quiet_success=v[0,0],
               affected_paths=len({x["scene"] for x in part if x["lost"]})))
        for change in CHANGES:
            part=[q for q in frames if q["profile"]==profile and q["change"]==change]
            tests.append(dict(profile=profile,change=change,n=len(part),valid=sum(x["valid"] for x in part),
                 tried_nearby=sum(x["neighboring"] for x in part),matched_nearby=sum(x["neighbor_taken"] for x in part)))
    table(E/"alerts.csv",records)
    table(E/"last_sweep.csv",frames)
    table(E/"warnings.csv",alarms)
    table(E/"single_change.csv",tests)
    for q in alarms:
        if q["test"]=="joint":print(q)
    print([(q["profile"],q["change"],q["valid"]) for q in tests])
    write(E/"verification.json",dict(lock=key,source=sha(a.E/"trials.csv"),code=sha(a.W/"loss_audit.py"),
       scans=len(frames)//len(CHANGES),episodes=len(records),condition="One final frame only, full rolling replay up to stop request. More_range is 3.4 m on this one frame only. Correlated starts. No release or success inferred.",
       files={f.name:sha(f) for f in E.glob("*.csv")}))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,choices=range(1,9),default=4)
    parser.add_argument("--smoke",action="store_true")
    args=parser.parse_args()
    key=a.verify()
    jobs=[j for j in a.registered() if j["method"]=="X17A"]
    if args.smoke:
        for scene,failure in (("P10_1148304","wall_lost"),("P10_1148306","success")):
            j=next(j for j in jobs if j["scene"]==scene)
            x,f=work((j,failure,key))
            print(x)
            if f:print(f[0])
    else:
        summary=load(a.E/"summary.json")
        assert key==summary["lock"] and sha(a.E/"trials.csv")==summary["files"]["trials.csv"]
        lookup={v["tag"]:v["failure"] for v in read(a.E/"trials.csv")}
        with ProcessPoolExecutor(args.workers) as pool:
            summarize(list(pool.map(work,[(j,lookup[j["tag"]],key) for j in jobs])),key)
