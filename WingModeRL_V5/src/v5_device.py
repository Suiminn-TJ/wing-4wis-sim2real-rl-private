"""Supplementary calibration consistency check. D2p plus a hypothetical +25 degree rigid offset.
Always score the actual device axis in the common physical interval. Never change the registered set.
"""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import argparse,copy,hashlib
import numpy as np
from common import load,write,sha,table
from v5_task import Y
from v5_prepare import PROTOCOL,verify
from v5_plan import compile_task
from v5_exam import assess,series
from v5_run import episode

SEEDS=tuple(range(902101,902106))
TRUE_OFFSET=25.
CONDITIONS=("device_calibrated","body_manual","device_wrong_zero")


def study_inputs():
    raw=load(Y/"examples/device_right.json")
    zone=raw["heading_constraints"][0]
    assert raw["path"]==[[0.,0.],[6.,0.]] and raw["device_yaw_deg"]==TRUE_OFFSET
    assert (zone["start_m"],zone["end_m"],zone["angle_deg"],zone["type"],zone["axis"])==(2.9,5.,-90.,"relative_to_path","device")
    manual=copy.deepcopy(raw)
    manual["heading_constraints"][0].update(axis="body",angle_deg=-115.)
    manual.pop("device_yaw_deg")
    return [raw,manual,dict(raw,device_yaw_deg=0.)]


def measure(delta):
    # Independent scoring in the world frame. The mast has no mass/optical effects in this test.
    xyz=np.cumsum(delta,axis=0,dtype=np.int64)/1.e7
    x=xyz[:,0]
    yaw=np.unwrap(xyz[:,2])
    angle=yaw[(x>=2.9)&(x<=5.)]
    boundaries=[]
    for mark in (2.9,5.):
        cuts=np.flatnonzero((x[:-1]-mark)*(x[1:]-mark)<0)
        for k in cuts:
            boundaries.append(yaw[k]+(yaw[k+1]-yaw[k])*(mark-x[k])/(x[k+1]-x[k]))
    if not len(angle) or max(x)<5. or min(x)>2.9:
        return dict(zone_samples=len(angle),device_peak_deg=None,device_mean_deg=None,physical_axis_ok=False)
    aim=np.degrees(np.r_[angle,boundaries])+TRUE_OFFSET
    err=abs((aim+90.+180.)%360.-180.)
    return dict(zone_samples=len(aim),device_peak_deg=float(max(err)),device_mean_deg=float(np.mean(err)),physical_axis_ok=bool(max(err)<=3.))


def run(arg):
    seed,dest,locked,signature,check=arg
    root=dest/str(seed)
    jf=root.with_suffix(".json")
    zf=root.with_suffix(".npz")
    tasks=study_inputs()
    contract=dict(seed=seed,protocol=locked,script=signature,inputs=tasks,fixture_offset_deg=TRUE_OFFSET,
        method="V5-OMNI",profile="D2p")
    if not jf.exists():
        if check:raise FileNotFoundError(jf)
        signals={}
        tested=[]
        initial=None
        scene_refs=None
        for name,raw in zip(CONDITIONS,tasks):
            sc=compile_task(raw)
            if name=="device_calibrated":scene_refs=sc["knots"]
            if name=="body_manual":assert np.allclose(scene_refs,sc["knots"],atol=1.e-10,rtol=0.)
            row,t=episode(sc,load(PROTOCOL/"profiles.json")["D2p"],seed,"V5-OMNI")
            m=assess(sc,row,t)
            if initial is None:initial=t["initial"]
            assert np.array_equal(initial,t["initial"])
            signal=t["exam_delta_1e7"]
            digest=hashlib.sha256(signal.tobytes()).hexdigest()
            # Two equivalent commands can produce the very same sampled trajectory. Store it once.
            signals.setdefault(digest,signal)
            tested.append(dict(condition=name,seed=seed,program_ok=m["ok"],declared_peak_deg=m["max_constraint_deg"],
                failure=m["failure"],elapsed_s=m["elapsed_s"],safe=m["safe"],released=m["released"],
                switches=m["switches"],initial_sha=hashlib.sha256(initial.tobytes()).hexdigest(),
                pose_sha=digest,**measure(signal)))
        dest.mkdir(exist_ok=True,parents=True)
        np.savez_compressed(zf,initial=initial,**signals)
        write(jf,dict(contract=contract,tests=tested,file_sha=sha(zf)))
    item=load(jf)
    assert item["contract"]==contract and item["file_sha"]==sha(zf)
    with np.load(zf) as stored:
        for r in item["tests"]:
            assert r["initial_sha"]==hashlib.sha256(stored["initial"].tobytes()).hexdigest()
            s=stored[r["pose_sha"]]
            assert hashlib.sha256(s.tobytes()).hexdigest()==r["pose_sha"]
            assert all(r[k]==v for k,v in measure(s).items())
    return item["tests"]


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,6),default=2)
    p.add_argument("--out",type=Path,default=Y/"audit/device")
    p.add_argument("--check",action="store_true")
    args=p.parse_args()
    lock=verify(PROTOCOL)
    digest=sha(Path(__file__))
    with ProcessPoolExecutor(args.workers) as pool:
        tests=list(pool.map(run,[(s,args.out,lock,digest,args.check) for s in SEEDS]))
    flat=[t for group in tests for t in group]
    table(args.out/"calibration.csv",flat)
    for k in CONDITIONS:
        g=[s for s in flat if s["condition"]==k]
        print(k,len(g),sum(s["program_ok"] for s in g),sum(s["physical_axis_ok"] for s in g),max(s["device_peak_deg"] for s in g))
    print("identical body/device trajectories",sum(t[0]["pose_sha"]==t[1]["pose_sha"] for t in tests))
    assert lock==verify(PROTOCOL) and sha(Path(__file__))==digest
