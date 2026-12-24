"""Read-only restoration of registered trajectory arrays. A receipt never becomes a fabricated movie."""
from functools import lru_cache
from common import sha,load,objhash
from study import array_sha,physical
import ride_spec as r
import ride_study as ride
import flow_spec as s
import flow_study as flow
import range_experiment as grid
import range_trials as sweep
import pivot_delay as fifo
import mount_roll
from station_check import restore
from one_wall import CODES,WHEEL_VARIANTS,SMOOTH,named,price_turns

@lru_cache(maxsize=1)
def registry():
    # Only exact registered names can enter the path constructors below.
    index={}
    for q in r.jobs():
        for m in q["methods"]:index[r.name(q,m)]=("ride",q,m,None)
    for q in s.jobs():
        for m in s.arms(q):
            tag=s.label(q,m)
            if tag not in index:index[tag]=("flow",q,m,None)
    if grid.PLAN.exists():
        for q,arms in sweep.work():
            for m,distances in arms.items():
                for dm in distances:index[sweep.tag(q,m,dm)]=("range",q,m,dm)
    if fifo.PLAN.exists():
        for entry in load(fifo.PLAN)["work"]:
            q=entry["case"]
            for m in entry["arms"]:
                for ms in entry["times"]:index[fifo.label(q,m,ms)]=("delay",q,m,ms)
    return index

def ride_branch(q,m):
    plans,compiled=r.compute(q)
    assert objhash(compiled)==objhash(r.plans()[r.family(q)])
    keys=compiled["sha"]
    actual=next(k for k in q["methods"] if (keys[k],k in ride.FILTERED)==(keys[m],m in ride.FILTERED))
    def get(k,prior):
        path=ride.receipt(q,k)
        stamp=load(path)
        assert stamp["expected"]["study"]==sha(r.SPEC/"lock.json")
        info=stamp["row"]
        if info["origin"]=="parent":h,t=ride.fetch(q,k,plans[k],prior)
        elif info["origin"]=="stored":
            h,t=restore(ride.file(q,k),{} if not prior else prior[1])
            assert h["expect"]==stamp["expected"]
        else:raise ValueError("Only a verified receipt is stored. Use the matching replay command.")
        assert h["evidence"]==info["file_sha"]
        return (h,t),info
    base,_=get("A",None)
    (h,t),row=get(actual,base) if actual!="A" else (base,load(ride.receipt(q,"A"))["row"])
    return plans["A"],plans[m],h,t,row

def flow_branch(q,m):
    plans,compiled=s.compute(q)
    assert objhash(compiled)==objhash(s.plans()[s.family(q)])
    actual=compiled["units"][m]["original"]
    if compiled["units"][actual]["origin"]=="previous":return ride_branch(q,actual)
    stamp=load(flow.receipt(q,actual))
    assert stamp["expected"]["lock"]==sha(s.SPEC/"lock.json")
    info=stamp["row"]
    if info["origin"]!="stored":raise ValueError("Only a receipt was recorded for this passed task.")
    ref=restore(flow.path(q,"A"),{})[1] if actual!="A" and q["stage"]==s.NEW else {}
    h,t=restore(flow.path(q,actual),ref)
    assert h["expect"]==stamp["expected"] and h["evidence"]==info["file_sha"]
    return plans["A"],plans[m],h,t,info

def range_branch(q,m,dm):
    stamp=load(sweep.cert(q,m,dm))
    info=stamp["row"]
    assert stamp["checksum"]==objhash(info) and stamp["stamp"]["design"]==sha(grid.PLAN)
    originals=sweep.parents(q)
    sc,h,t=originals[m]
    assert stamp["stamp"]["ref"]==h["evidence"]
    if dm!=17:
        if info["origin"]!="stored":raise ValueError("The original passed with receipt only.")
        h,t=restore(sweep.dest(q,m,dm),t)
        assert h["expect"]==stamp["stamp"]
    assert info["file_sha"]==h["evidence"]
    return originals["A"][0],sc,h,t,info

def delay_branch(q,m,ms):
    stamp=load(fifo.OUT/(fifo.label(q,m,ms)+".json"))
    assert stamp["checksum"]==objhash(stamp["row"]) and stamp["spec"]["study"]==sha(fifo.PLAN)
    if stamp["row"]["ok"]:raise ValueError("No trial-level array for this pass")
    plans=fifo.make_plans(q)
    h,t=restore(fifo.BASE/"failures"/fifo.label(q,m,ms),{})
    assert h["expect"]==stamp["spec"] and h["evidence"]==stamp["row"]["file_sha"]
    return plans["A"],plans[m],h,t,stamp["row"]

def unpack(tag):
    study,q,m,param=registry()[tag]
    if study=="delay":base,sc,h,t,b=delay_branch(q,m,param)
    elif study=="range":base,sc,h,t,b=range_branch(q,m,param)
    elif study=="flow":base,sc,h,t,b=flow_branch(q,m)
    else:base,sc,h,t,b=ride_branch(q,m)
    assert objhash(sc)==b["plan_sha"] and physical(t)==b["physical_sha"]
    assert array_sha(t["initial"])==b["initial_sha"] and array_sha(t["ray_units"][0])==b["first_scan"]
    assert array_sha(t["control_pose"],t["tracking"],t["forwarded"])==b["request_sha"]
    assert array_sha(t["wall_log"],t["ray_units"],t["continuity"],t["phase_checks"])==b["public_sha"]
    j=q["job"]
    code=j["method"] if m=="A" else j["method"][0]+"17"+("H" if m=="P" else m)
    if study=="range":
        code="X"+str(param)+m
        j=dict(j,sensor=dict(j["sensor"],range_m=param/10.))
    if study=="delay":j=dict(j,config=dict(j["config"],steering_ms=param))
    z=r.t.d.verify_score(sc,h["row"],t)
    if code.startswith("X"):z,_=r.t.co.score(sc,t,z,j["sensor"],tag)
    for k in ("ok","failure","elapsed_s","released","no_motion_s","max_constraint_deg","dense_rms_m","safe"):
        assert z[k]==b[k],(tag,k)
    fit=mount_roll.fit_for(j["cal_session"])
    row=dict(h["row"],profile_id=q["stage"],profile=j["config"],signal_recipe=j,method=CODES[code],seed=q["seed"],
        external_calibration=dict(angle=fit["calibrated_mount_deg"],session=fit["session"],time=fit["duration_s"]),
        trace_sha=h["evidence"],motion_record=study)
    if code in WHEEL_VARIANTS:
        identical,notes=price_turns(base,code)
        assert objhash(identical)==b["plan_sha"]
        row["wheel_plan"]=notes
    if code in SMOOTH:
        from innovation import check
        row["innovation"]=check(t,"combined")
    if "pivot_motion" in t:
        import pivot_motion
        row["pivot_control"]=pivot_motion.validate(t["pivot_motion"],"joint")
    assert named(q["scene"])["path"]==sc["raw_xy"]
    return sc,row,z,t

if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("trials",nargs="+")
    for tag in p.parse_args().trials:
        sc,row,z,t=unpack(tag)
        print(tag,row["method"],z["failure"],z["elapsed_s"],z["released"],physical(t)[:12],flush=True)
