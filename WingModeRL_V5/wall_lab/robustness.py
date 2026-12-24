"""Run a separately registered, resumable verification of the surface consistency check."""
import argparse,fcntl,time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from common import load,sha
import study_wall as prior
from profile_wall import surface_sim
from surface_plan import SPEC,BASE,path,lookup,verify,freeze,h

def read(j,lock,full=True):
    if j.get("reference"):
        actual={k:v for k,v in j.items() if k!="reference"}
        return prior.read(actual,sha(h.SPEC/"lock.json"),full)
    with patch.object(prior,"path",path):
        return prior.read(j,lock,full)

def worker(work):
    j,key,mode=work
    if "reference" in j or path(j).with_suffix(".json").is_file():
        a,_=read(j,key,False)
        kind="linked" if "reference" in j else "verified"
    elif mode=="check":raise FileNotFoundError(path(j))
    else:
        simulate=surface_sim if j["method"]=="J" else prior.simulate
        with patch.object(prior,"lookup",lookup),patch.object(prior,"simulate",simulate):
            a=prior.record(path(j),j,key)
        kind="new"
    return a["initial_sha"],kind,a["stats"]["failure"]

def main(a):
    if a.freeze:freeze()
    key=verify()
    todo=[j for j in load(SPEC/"jobs.json") if (not a.profile or j["profile"] in a.profile)
          and (not a.stage or j["stage"] in a.stage)]
    if a.limit:todo=todo[:a.limit]
    assert todo
    print(key,len(todo),dict(Counter(j["stage"] for j in todo)))
    if a.action=="spec":return
    outputs=Counter()
    outcomes=Counter()
    digest={}
    start=time.monotonic()
    with ProcessPoolExecutor(a.workers) as pool:
        for n,(j,(initial,kind,reason)) in enumerate(zip(todo,pool.map(worker,((j,key,a.action) for j in todo))),1):
            k=j["tag"].rsplit("__",1)[0]
            assert digest.setdefault(k,initial)==initial
            outputs[kind]+=1
            outcomes[reason]+=1
            if n%25==0 or n==len(todo):print(n,"/",len(todo),j["profile"],dict(outputs),round(time.monotonic()-start,2))
    print(dict(outcomes))
    assert verify()==key

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze",action="store_true")
    p.add_argument("--stage",nargs="+")
    p.add_argument("--profile",nargs="+")
    p.add_argument("--workers",type=int,default=5,choices=range(1,9))
    p.add_argument("--limit",type=int)
    p.add_argument("--action",choices=("run","check","spec"),default="run")
    with open(__file__) as f:
        fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        main(p.parse_args())
