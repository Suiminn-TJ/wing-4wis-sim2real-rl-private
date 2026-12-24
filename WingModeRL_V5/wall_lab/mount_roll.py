"""Independent rotating-sensor mounting test. The estimator consumes only a public recording."""
import argparse,fcntl
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from common import load,write,sha,table
from calibration import source,source_job,lookup,REG,study,CAL_SEEDS,SAMPLES
from metrics import fields
from scenes import fixture
from sweep_sensor import SweepingLaser
from ranger import Scan
from mount_fit import fit
from walls import DEG
from plan_wall import TYPICAL,MOUNT,EXTRINSIC
import qualify as q
import study_wall as store

W=q.W
BASE=W/"rolling_mount"
E=BASE/"evidence"
SPEC=BASE/"spec"
SESSIONS=BASE/"sessions"
OUT=BASE/"runs"
FIXED=tuple(range(1053901,1053906))
TASKS=("DeviceRight","P1","P3","P5","P7","P9")

def session(seed,name):
    """Feed the sensor the archived physical motion. Never put the motion or perturbation in the capture."""
    public,poses,elapsed,origin=source(seed)
    meta,t=study.read_data(source_job(seed),sha(REG/"lock.json"))
    assert origin==meta["evidence"]
    log=fields(t)
    # Start at the first 100 ms pose update so that the gyro, velocity and stamp are all measured.
    pub=public[5:]
    truth=poses[5:]
    twist=np.column_stack([pub[:,3:5],log["pub_w"][4:]])
    tick=np.arange(len(pub))*20
    stamps=tick-np.rint(log["age_ms"][4:]).astype(np.int64)
    valid=(log["fault"][4:]==0)
    assert np.array_equal(pub[:,3:5],np.column_stack([log["pub_vx"],log["pub_vy"]])[4:])
    assert len(truth)==len(tick)
    scene=lookup("CalLine")
    edges=fixture(scene).segments
    prior=fixture(scene,walls_only=True).segments
    if name=="parallel":
        def sides(e):
            e=np.asarray(e)
            return e[abs(e[:,1,0]-e[:,0,0])>abs(e[:,1,1]-e[:,0,1])]
        prior=sides(prior)
        edges=sides(edges)
    opts=dict(TYPICAL,**MOUNT,cadence=1,lag_ms=100,drift_deg=SAMPLES[name])
    if name=="absent":opts["dropout"]=1.
    laser=SweepingLaser(Scan(**opts),seed)
    for i,p in enumerate(truth):laser.emit(i,p,edges)
    first,units=zip(*laser.tape)
    first=np.asarray(first)*20
    d=dict(tick_ms=tick,pose_ms=stamps,pose=pub[:,:3],twist=twist,valid=valid,
        segments=np.asarray(prior),mount=np.array([EXTRINSIC["x"],EXTRINSIC["y"],EXTRINSIC["yaw"]*DEG]),
        units=np.asarray(units),first_ms=first,arrival_ms=first+100,direction=np.array(1))
    result=fit(d)
    score=dict(result,source=origin,seed=seed,condition=name,duration_s=elapsed,injected_deg=SAMPLES[name],
              residual_deg=(result["calibrated_mount_deg"]-MOUNT["mount_deg"]-SAMPLES[name]) if result["qualified"] else None)
    return d,score

def identity():
    return dict(primary=q.verify(),code={k:sha(W/k) for k in ("mount_fit.py","mount_roll.py","public_replay.py")})

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    key=identity()
    jobs=[]
    sessions=[]
    for seed in CAL_SEEDS:
        for name in SAMPLES:
            d,score=session(seed,name)
            if name in ("absent","parallel"):assert not score["qualified"]
            slug=f"{name}_{seed}"
            f=SESSIONS/(slug+".npz")
            # The archive of raw captures is needed for exact, simulator-free reproduction.
            SESSIONS.mkdir(exist_ok=True,parents=True)
            if f.is_file():
                with np.load(f,allow_pickle=False) as x:
                    assert set(x.files)==set(d)
                    for k,v in d.items():np.testing.assert_array_equal(x[k],v)
            else:np.savez_compressed(f,**d)
            sessions.append(dict(score,session=slug,digest=sha(f)))
    for name in TASKS:
        for i,sd in enumerate(FIXED):
            slug="left_"+str(CAL_SEEDS[i])
            row=next(r for r in sessions if r["session"]==slug)
            assert row["qualified"] and sd!=row["seed"]
            for method in ("V17","Z17"):
                j=q.recipe(name,sd,"V17","look_right",3.*q.session_sign(i))
                j.update(profile="rolling_mount",tag=f"{name}__rolling_mount__{sd}__{method}",method=method,
                          sensor=dict(j["sensor"],drift_deg=3.))
                if method=="Z17":
                    j.update(extrinsic=dict(j["extrinsic"],yaw=row["calibrated_mount_deg"]),cal_session=slug)
                jobs.append(j)
    assert len(set(j["tag"] for j in jobs))==len(jobs)==60
    write(SPEC/"sessions.json",sessions)
    table(E/"sessions.csv",sessions)
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{k:j.get(k) for k in ("tag","method","profile","seed","scene","cal_session")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=key,scenarios=TASKS,seeds=FIXED,total=len(jobs),sessions=len(sessions),
       procedure="Independent CalLine recordings with five starting seeds. 25 constant offsets incl zero plus 10 negative checks. Calibration fit uses no target, control route, truth or injected error.",
       compare="The physical ranging device is at +28 deg while the nominal prior is +25 deg. V17 keeps nominal; Z17 reuses a +3 deg error calibration from a separate completed recording. Same rotated pose frame (+/-3), robot and raw first sweep.",
       caveat="A separate inspection axis stays at its requested angle. The fit is not a calibration of that axis. Known lever arm, surveyed walls, non-slipping calibration motion, synchronized clocks and a rigid mount are assumptions.",
       entries={f.name:sha(f) for f in SPEC.iterdir() if f.is_file()}))

def verify():
    spec=load(SPEC/"lock.json")
    assert spec["identity"]==identity()
    for k,v in spec["entries"].items():assert sha(SPEC/k)==v
    return sha(SPEC/"lock.json")

def path(j):return OUT/j["tag"]

def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def fit_for(name):
    item=next(r for r in load(SPEC/"sessions.json") if r["session"]==name)
    file=SESSIONS/(name+".npz")
    assert item["digest"]==sha(file)
    with np.load(file,allow_pickle=False) as f:info=fit(dict(f))
    assert info["qualified"] and info["calibrated_mount_deg"]==item["calibrated_mount_deg"]
    return item

def run(sc,j):
    if j["method"]=="Z17":
        item=fit_for(j["cal_session"])
        assert item["seed"]!=j["seed"] and item["calibrated_mount_deg"]==j["extrinsic"]["yaw"]
    return q.integrated(sc,dict(j,method="V17"))

def worker(work):
    j,key,only=work
    p=path(j)
    if p.with_suffix(".json").exists():meta=read(j,key,False)[0]
    elif only:raise FileNotFoundError(p)
    else:
        with patch.object(store,"simulate",run),patch.object(store,"lookup",q.scene):
            meta=store.record(p,j,key)
    return j["method"],meta["stats"]["failure"],meta["stats"]["released"]

def main(args):
    if args.probe:
        for k in SAMPLES:
            _,r=session(CAL_SEEDS[0],k)
            print(k,r["qualified"],r["reason"],r["residual_deg"],r["two_axis"])
        return
    if args.freeze:freeze()
    key=verify()
    jobs=load(SPEC/"jobs.json")
    print(key,len(jobs))
    if args.spec:return
    with ProcessPoolExecutor(args.workers) as pool:results=list(pool.map(worker,((j,key,args.verify) for j in jobs)))
    assert key==verify()
    print(Counter(results))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--probe",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--workers",type=int,choices=range(1,7),default=3)
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
