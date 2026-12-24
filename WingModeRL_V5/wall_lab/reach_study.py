"""Post-hoc sensing horizon study. Keep the entire original 1.7 m sweep trial unchanged."""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from unittest.mock import patch
from common import sha,write,load,table
import sweep_study as s
import study_wall as store
from sweep_run import simulate
from sightline import check

W=s.W
BASE=W/"reach_trial"
SPEC=BASE/"spec"
E=BASE/"evidence"
OUT=BASE/"runs"
DISTANCE={"R24":2.4,"R34":3.4}
DEV=("P10_1024102","P10_1024105")

def identity():
    return dict(parent=s.verify(),scripts={p:sha(W/p) for p in ("sightline.py","reach_study.py")})

def expand():
    for j in load(s.SPEC/"jobs.json"):
        if j["method"]!="R" or j["profile"] not in ("rolling","sweep_unknown"):continue
        for m,distance in DISTANCE.items():
            if m=="R24" and j["scene"] not in DEV:continue
            yield dict(j,tag=j["tag"][:-1]+m,method=m,paired=j["tag"],sensor=dict(j["sensor"],range_m=distance))

def freeze():
    if SPEC.exists():raise FileExistsError(SPEC)
    parent=identity()
    jobs=list(expand())
    assert len(set(j["tag"] for j in jobs))==len(jobs)==235
    write(SPEC/"jobs.json",jobs)
    table(SPEC/"jobs.csv",[{k:j[k] for k in ("tag","scene","seed","method","profile","paired")} for j in jobs])
    write(SPEC/"lock.json",dict(identity=parent,total=len(jobs),distances=DISTANCE,controlled_diagnosis=DEV,
        question="After observing failures on the 1.7 m study, can *additional* returns restore localization? A sensitivity study, not a new held-out score.",
        fixed="No change to pose, noise, wall/obstacle geometry, zones, motion, shield, age, scan timing, controller or independent exam.",
        compare="R34 doubles accepted sensor horizon. All 75 fixed and 150 unseen-condition starts. R24 additionally covers only the two development cases.",
        preview="Check noiseless simultaneous geometry every 50 mm of combined translation and rotational sweep. No truth trace, trial results or controller state used. An advisory only.",
        caution="Extra valid returns are an explicit sensor capability hypothesis. The 1.7 m failures remain failures.",
        statistics="10,000 paired resamples. Cross route and seed on all 30 routes. Two-case R24 is descriptive only.",
        entries={p.name:sha(p) for p in SPEC.glob("*") if p.is_file()}))

def verify():
    info=load(SPEC/"lock.json")
    assert info["identity"]==identity()
    for name,digest in info["entries"].items():assert sha(SPEC/name)==digest
    assert list(expand())==load(SPEC/"jobs.json")
    return sha(SPEC/"lock.json")

def path(j):return OUT/j["stage"]/j["tag"]

def read(j,key,full=True):
    with patch.object(store,"path",path):return store.read(j,key,full)

def longer(scene,j):
    return simulate(scene,dict(j,method="R"))

def worker(work):
    j,key,only=work
    p=path(j)
    if p.with_suffix(".json").exists():a=read(j,key,False)[0]
    elif only:raise FileNotFoundError(p)
    else:
        with patch.object(store,"lookup",s.scene),patch.object(store,"simulate",longer):
            a=store.record(p,j,key)
    return j["profile"],j["method"],a["stats"]["failure"]

def main(a):
    if a.freeze:freeze()
    key=verify()
    todo=list(expand())
    if a.known:todo=[j for j in todo if j["scene"] in DEV]
    print(key,len(todo))
    if a.spec:return
    if a.smoke:
        from sweep_audit import check_one
        from study import physical,array_sha
        for j in todo:
            if j["scene"] not in DEV or j["seed"]!=s.FRESH[0]:continue
            sc=s.scene(j["scene"])
            copy=dict(j,seed=972783)
            row,z,t=longer(sc,copy)
            desc=dict(job=copy,stats=z,row=row,evidence=None,state_sha=physical(t),initial_sha=array_sha(t["initial"]))
            check_one(sc,dict(copy,method="R"),t,desc)
            print(j["scene"],j["method"],z["failure"],z["released"])
        return
    counts=Counter()
    with ProcessPoolExecutor(a.workers) as pool:
        for n,cue in enumerate(pool.map(worker,((j,key,a.verify) for j in todo)),1):
            counts[cue]+=1
            if n%25==0:print(n,"/",len(todo),dict(counts))
    assert verify()==key
    print("Completed",dict(counts))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--known",action="store_true")
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--spec",action="store_true")
    p.add_argument("--workers",type=int,default=3,choices=range(1,8))
    with open(__file__) as fd:
        fcntl.flock(fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
