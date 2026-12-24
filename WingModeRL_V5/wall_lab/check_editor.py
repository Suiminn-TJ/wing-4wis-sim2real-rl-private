"""Compare UI runs with registered physics and complete planned trajectories; never modify recorded inputs."""
from pathlib import Path
import argparse,math,re
import numpy as np
import ride_spec as r
import ride_study as ride
import flow_spec as f
import flow_study as flow
from common import load,objhash
from study import physical

def normalize(task):
    """Expand only the editor's optional defaults. An unlabelled axis means body."""
    from copy import deepcopy
    x=deepcopy(task)
    for k,v in (("spins",[]),("start_yaw_deg",0),("heading_constraints",[])):x.setdefault(k,v)
    for a in x["heading_constraints"]:
        i=a["segment"]
        a.setdefault("start_m",0.)
        a.setdefault("end_m",math.dist(*x["path"][i:i+2]))
        a.setdefault("type","world")
        a.setdefault("axis","body")
    return x

def verify(spec):
    key,id=spec.split("=")
    if not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9a-f]{8}",id):raise ValueError("id")
    folder=r.W/"personal"/id
    act=load(folder/"scene.json")
    run=load(folder/"run.json")
    z=load(folder/"metrics.json")
    trial,token,radius=key.partition("__range")
    method=trial.split("__")[-1]
    is_new=method in ("J","P","L") or "__fresh_flow__" in key
    lib=f if is_new else r
    q,=[j for j in lib.jobs() if r.name(j,method)==trial]
    plan=lib.compute(q)[0][method]
    if token:
        from range_experiment import ROOT
        expected=load(ROOT/"cases"/q["stage"]/(key+".json"))["row"]
        assert float(radius)/10==expected["radius_m"]
    elif not is_new:
        stored=r.plans()[r.family(q)]["sha"]
        m=next(k for k in q["methods"] if (stored[k],k in ride.FILTERED)==(stored[method],method in ride.FILTERED))
        expected=load(ride.receipt(q,m))["row"]
    else:
        setup=f.plans()[r.family(q)]["units"][method]
        m=setup["original"]
        path=ride.receipt(q,m) if f.plans()[r.family(q)]["units"][m]["origin"]=="previous" else flow.receipt(q,m)
        expected=load(path)["row"]
    with np.load(folder/"run.npz",allow_pickle=False) as t:
        assert physical(t)==expected["physical_sha"]==run.get("actuation_sha",expected["physical_sha"])
    assert objhash(act)==run.get("motion_plan_sha",objhash(act)) and objhash(plan)==expected["plan_sha"]
    # JSON 0 and 0.0 compare as equal numbers. Disallow any different motion or geometry.
    for k in (set(act)|set(plan))-{"source_sha","input"}:assert act[k]==plan[k],(key,k)
    assert normalize(act["input"])==normalize(plan["input"])
    assert run["seed"]==q["seed"]==expected["seed"]
    for k in ("ok","failure","elapsed_s","no_motion_s","min_clearance_m","released"):
        assert z[k]==expected[k],(key,k,z[k],expected[k])
    print(key,id,z["failure"],"physics identical","plan identical" if objhash(act)==objhash(plan) else "same plan after JSON defaults")

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("spec",nargs="+",help="SCENE__STAGE__SEED__ARM=personal-folder-id")
    for value in p.parse_args().spec:verify(value)
