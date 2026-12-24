"""Small development and counterexample runs for the continuity filter. Never alter the H archive."""
from unittest.mock import patch
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import table,load
from wall_filter import WHY
from surface import SurfaceFusion
from plan_wall import W,E,SPEC,TYPICAL,BASIC,STRESS,lookup,scoring,verify,canonical
from study_wall import simulate
from audit_wall import verify_one
from study import array_sha,physical
import wall_run

def surface_sim(sc,j):
    active=[]
    def make(*args,**kwargs):
        instance=SurfaceFusion(*args,**kwargs)
        active.append(instance)
        return instance
    with patch.object(wall_run,"Fusion",make):
        row,m,t=simulate(sc,dict(j,method="H"))
    unit,=active
    grid=unit.map
    t["continuity"]=np.array(grid.counts,dtype=np.uint16)
    assert len(t["continuity"])==len(t["wall_log"])
    row["alignment"].update(surface_checked=grid.total,surface_rejected=grid.rejected)
    return row,m,t

def dev(j):
    sc=lookup(j["scene"])
    row,m,t=surface_sim(sc,j)
    meta=dict(row=row,stats=m,initial_sha=array_sha(t["initial"]),state_sha=physical(t),evidence=None)
    checked=verify_one(scoring(sc,j["config"]),dict(j,method="H"),meta,t,SurfaceFusion)
    print(j["tag"],m["failure"],m["released"],np.round([m["min_clearance_m"]*1.e3,m["max_constraint_deg"],row["alignment"]["wall_ms_p95"]],3))
    return dict(checked,surface_checked=row["alignment"]["surface_checked"],surface_rejected=row["alignment"]["surface_rejected"],method="J",
                tag=j["tag"].rsplit("__",1)[0]+"__J",source="development")

def smoke():
    for scene in ("P1","P3","P7","T7A","P9","P10_881903","P10_881908"):
        for label in ("typical","joint","unknown_mount","known_mount","d3","blackout","no_echo"):
            j=canonical(label,scene,0,"H","pilot")
            if label=="d3":j.update(config=dict(layer="D3"),sensor={})
            elif label in STRESS:
                cfg,s,mount=STRESS[label]
                j.update(config={**BASIC,**cfg},sensor={**TYPICAL,**s},extrinsic=mount)
            j["seed"]=972627
            j["tag"]=j["tag"].replace("994101","972627")
            yield j

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=3,choices=range(1,7))
    p.add_argument("--which",choices=("dev","tight"),default="dev")
    a=p.parse_args()
    print(verify())
    jobs=list(smoke()) if a.which=="dev" else [j for j in load(SPEC/"jobs.json") if j["stage"]=="tight" and j["method"]=="H"]
    with ProcessPoolExecutor(a.workers) as pool:
        results=list(pool.map(dev,jobs))
    print(Counter(x["failure"] for x in results))
    table(E/("dev_surface_"+a.which+".csv"),results)
