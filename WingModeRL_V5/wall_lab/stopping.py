"""Separate controller abort, physical stop and verified release. No success criteria are changed."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import table,load,write,sha
from compare import read
from v5_faults import details,digest
from replay_wall import unpack,VIRTUAL,registered
from insights import DEST
from wall_filter import WHY

def inspect(tag):
    job=registered()[tag]
    sc,row,m,t=unpack(VIRTUAL/tag)
    if m["abort_at_s"] is None:return None
    trigger=m["abort_at_s"]
    injection=4. if job["profile"]=="blackout" else 0. if job["profile"]=="no_echo" else trigger
    check=details(m,t,sc,injection,m["abort_reason"])
    baseline=None
    if job["profile"]=="blackout":
        # Both receive exactly the same simulated signals before the first zero-return frame.
        prior=tag.replace("__blackout__","__typical__")
        _,_,_,tt=unpack(VIRTUAL/prior)
        assert digest(tt,injection)==check["prefix_sha"]
        baseline=prior
    assert not check["nonzero_after_abort"] and not check["stale_nonzero"]
    assert not m["ok"]
    r=t["wall_log"]
    d=int(round(trigger/.020))
    i=min(d,len(r)-1)
    assert abs(r[i,0]*.02-trigger)<.020001
    age=round((r[i,0]-r[i,13])*20) if r[i,13]>=0 else None
    last=np.nonzero(r[:i+1,12]>=0)[0]
    latest=r[last[-1]] if len(last) else None
    settling=check["stable_ms"]
    stop_ms=settling-check["detection_ms"] if settling is not None else None
    return dict(tag=tag,scene=job["scene"],method=job["method"],seed=job["seed"],profile=job["profile"],
        outcome=m["failure"],matched=baseline,observed_age_ms=age,pose_age_ms=(r[i,0]-r[i,1])*20.,
        latest_packet=WHY[int(latest[14])] if latest is not None else "none",
        start_basis="first_empty_frame" if job["profile"] in ("blackout","no_echo") else "stop_request",
        rest_from_stop_ms=stop_ms,waiting_after_rest_s=check["release_s"]-stop_ms*.001 if stop_ms is not None and check["release_s"] is not None else None,
        **check)

def main(a):
    if a.preview:
        todo=[k for k,j in registered().items() if j["method"]=="H" and j["profile"]=="blackout"]
    else:
        lib=load(DEST/"verification.json")
        assert lib["sha"]["library.csv"]==sha(DEST/"library.csv")
        todo=[q["tag"] for q in read(DEST/"library.csv") if q["storage"]=="new" and not q["ok"] and q["abort_reason"]]
    with ProcessPoolExecutor(a.workers) as pool:res=list(pool.map(inspect,todo))
    assert len(res)==len(todo)>0 and all(res)
    groups=defaultdict(list)
    for r in res:groups[r["method"],r["profile"],r["reason"]].append(r)
    summary=[]
    for (m,g,cause),rr in sorted(groups.items()):
        maxima={}
        for key in ("detection_ms","speed_mps","stable_ms","drift_mm","post_trigger_mm","post_trigger_deg",
                    "rest_from_stop_ms","release_s","waiting_after_rest_s","observed_age_ms"):
            vals=[z[key] for z in rr if z[key] is not None]
            maxima["max_"+key]=max(vals,default=None)
        item=dict(method=m,profile=g,reason=cause,n=len(rr),moving=sum(z["moving"] for z in rr),
            released=sum(bool(z["confirmed_end"]) for z in rr),collision=sum(z["collisions"] for z in rr),
            post_motion_commands=sum(z["nonzero_after_abort"] for z in rr),
            min_gap_mm=1000*min(z["floor_m"] for z in rr),**maxima)
        summary.append(item)
        print(m,g,cause,len(rr),item["released"],item["moving"],"max rest ms",item["max_rest_from_stop_ms"],
              "coast mm",item["max_post_trigger_mm"],"release s",item["max_release_s"])
    if not a.preview:
        table(DEST/"stops.csv",res)
        table(DEST/"stop_groups.csv",summary)
        write(DEST/"stop_check.json",dict(sha=sha(DEST/"stops.csv"),all_rows=len(res),
              confirmed=sum(bool(a["confirmed_end"]) for a in res),verified_prefixes=sum(q["matched"] is not None for q in res),
              basis="v5_faults.details. Settled continuously through the end below 0.018 m/s and 0.035 rad/s. Raw guard commands inspected after abort."))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--workers",type=int,default=3,choices=range(1,8))
    main(p.parse_args())
