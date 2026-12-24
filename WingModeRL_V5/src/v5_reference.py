"""A small development-only V4 pilot before the independent V5 controller is connected."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter
from common import load,write,table,ROOT,sha
from v5_cases import case
from v5_plan import compile_task
from v5_task import Y,Rejection
from run_case import episode,save
from batch import check_lock

def run(arg):
    name,method,base=arg
    sc=load(base/(name+".json"))
    out=base/(name+"_"+method)
    if not out.with_suffix(".json").exists():
        row,tape=episode(sc,dict(layer="D2"),900011,method)
        save(out,row,tape)
    row=load(out.with_suffix(".json"))
    assert row["trace_sha"]==sha(out.with_suffix(".npz"))
    return [name,method,row["outcome"],round(row["elapsed_s"],2),row["switches"],round(row["elapsed_wall_s"],3)]

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--out",type=type(Y),default=Y/"audit"/"pilot")
    p.add_argument("--check",action="store_true")
    a=p.parse_args()
    print("V4",check_lock())
    a.out.mkdir(exist_ok=True,parents=True)
    from v5_cases import fixed
    for name in [*fixed(),"P10_910001","P10_910002"]:
        st=perf_counter()
        try:
            sc=compile_task(case(name))
            print(name,len(sc["legs"]),round(sc["min_ref_m"],3),round(sc["estimated_s"],1),round(perf_counter()-st,3))
            assert not name.startswith("P11")
            if name in ("P1","P4","P8"):
                f=a.out/(name+".json")
                if not f.exists():write(f,sc)
        except Rejection as e:
            print(name,e)
            assert name.startswith("P11")
    if not a.check:
        jobs=[(s,m,a.out) for s in ("P1","P4","P8") for m in ("Omni","Expert","P41001")]
        with ProcessPoolExecutor(4) as pool:
            for r in pool.map(run,jobs):print(*r,flush=True)
