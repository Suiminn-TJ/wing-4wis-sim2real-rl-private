"""Verify independent calibration recordings and the paired rolling-mount missions."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import argparse
import numpy as np
from common import load,write,sha,table
from audit_wall import save
from sweep_audit import check_one
from auto_audit import examiner
from quality import axis_check
from review import subgroup,pairs
from mount_fit import fit
import mount_roll as mod

def check_session(row):
    f=mod.SESSIONS/(row["session"]+".npz")
    assert sha(f)==row["digest"]
    arrays,res=mod.session(row["seed"],row["condition"])
    with np.load(f,allow_pickle=False) as z:d=dict(z)
    assert set(d)==set(arrays)
    for k,v in arrays.items():np.testing.assert_array_equal(d[k],v)
    for k,v in fit(d).items():assert row[k]==v
    for k,v in res.items():assert row[k]==v
    assert row["qualified"]==(row["condition"] not in ("absent","parallel"))
    return row["residual_deg"]

def check_pair(work):
    left,right,key=work
    assert (left["method"],right["method"])==("V17","Z17")
    assert all(left[f]==right[f] for f in ("profile","seed","scene","config","stim","direction","sensor"))
    item=mod.fit_for(right["cal_session"])
    assert item["seed"]!=left["seed"]
    assert item["calibrated_mount_deg"]==right["extrinsic"]["yaw"]
    assert left["extrinsic"]==mod.EXTRINSIC
    sc=mod.q.scene(left["scene"])
    original=mod.q.scene(left["scene"],False)
    rows=[]
    first=start=None
    for j in (left,right):
        meta,t=mod.read(j,key)
        if first is None:first=t["ray_units"][0].copy()
        if start is None:start=meta["initial_sha"]
        assert start==meta["initial_sha"] and np.array_equal(first,t["ray_units"][0])
        x=check_one(sc,dict(j,method="R"),t,meta)
        result=examiner(original,meta,t)
        axes=axis_check(original,t,j["tag"])
        if meta["stats"]["ok"]:assert all(z["axis_ok"] for z in axes)
        rows.append(dict(x,tag=j["tag"],method=j["method"],original_verdict=result,first_scan_equal=True,
             calibration=j.get("cal_session"),fitted_deg=j["extrinsic"]["yaw"],prior_deg=left["extrinsic"]["yaw"],
             actual_deg=j["sensor"]["mount_deg"]+j["sensor"]["drift_deg"],
             device_peak=next((a["max_error_deg"] for a in axes if a["axis"]=="device"),None)))
    return rows

def run(args):
    key=mod.verify()
    jobs=load(mod.SPEC/"jobs.json")
    sessions=load(mod.SPEC/"sessions.json")
    if args.first:jobs=jobs[:2]
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool:
        errors=list(pool.map(check_session,sessions[:2] if args.first else sessions))
        for pair in pool.map(check_pair,[(a,b,key) for a,b in zip(jobs[::2],jobs[1::2])]):rows.extend(pair)
    print(Counter((x["method"],x["failure"]) for x in rows))
    assert mod.verify()==key
    if args.first:return
    assert len(rows)==60
    save(rows,key,mod.E)
    arms={m:[x for x in rows if x["method"]==m] for m in ("V17","Z17")}
    overview=[subgroup("rolling_mount",k,r) for k,r in arms.items()]
    contrasts=pairs("rolling_mount",arms["V17"],arms["Z17"],"V17","Z17")
    table(mod.E/"paired.csv",contrasts)
    table(mod.E/"groups.csv",overview)
    summary=dict(primary=contrasts[0],groups=overview,n_session=len(sessions),rejected=errors.count(None),
        peak_abs_residual_deg=max(abs(d) for d in errors if d is not None),lock=key,
        data={name:sha(mod.E/name) for name in ("sessions.csv","trials.csv","groups.csv","paired.csv")})
    write(mod.E/"summary.json",summary)
    print(contrasts[0])

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--first",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,8),default=3)
    run(p.parse_args())
