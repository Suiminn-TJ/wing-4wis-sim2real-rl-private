"""Offline inputs and compact views derived from verified MuJoCo states."""
from __future__ import annotations
import numpy as np
from pathlib import Path
import json, csv, math, os, argparse
from common import load, sha, plain
from v5_task import Y,prior,map_spec
from v5_plan import samples
from v5_control import reference
from metrics import fields

STAGES=("nominal","regression","stress","sensing")
BUILT=("P1","P2","P3","P4","P5","P6","P7","P8","P9","P10_881900","T3B","T6B","T7A","T9C")

def result_file(scene,method,seed,profile="D2",stage="nominal",root=Y/"results"):
    if stage not in STAGES:raise ValueError("unknown stage")
    return root/stage/f"{scene}__{profile}__{seed}__{method}"


def unpack(path):
    path=Path(path)
    data=load(path.with_suffix(".json"))
    interrupted="probe" in data
    if interrupted:
        probe=data["probe"]
        key=probe["scene"]
        from v5_faults import CASES
        if key not in CASES or probe["tag"]!=path.stem:raise ValueError("probe identity mismatch")
        folder="sensed" if probe["baseline"]=="D3" else "scenes"
        scene=load(Y/"protocol"/folder/(key+".json"))
        data["profile_id"]=probe["fault"]
    elif "metrics" in data:
        result=data["metrics"]
        scene=load(Y/"protocol"/data["source"])
    else:
        scene=load(path.parent/"scene.json")
        result=load(path.parent/"metrics.json")
    if sha(path.with_suffix(".npz"))!=data["trace_sha"]:raise ValueError("raw hash mismatch")
    with np.load(path.with_suffix(".npz")) as fp:
        tape={k:fp[k] for k in fp.files if k!="exam_delta_1e7" or interrupted}
    if interrupted:
        from v5_exam import assess
        result=assess(scene,data,tape)
        if (result["ok"]!=data["details"]["ok"] or result["released"]!=data["details"]["confirmed_end"] or
                result["abort_reason"]!=data["details"]["reason"]):raise ValueError("fault status differs")
    return scene,data,result,tape


def compact(sc):
    from v5_advice import guard_warning
    lines=[]
    for e in sc["legs"]:
        poses,_,_,_=samples(e,.045)
        lines.extend(poses[:-1].round(6).tolist())
    lines.append(sc["knots"][-1])
    return dict(id=sc["id"],knots=sc["knots"],path=sc["raw_xy"],arrows=sc["arrows"],poses=lines,warning=guard_warning(sc),
                lengths=[e["L"] for e in sc["legs"]],min_m=sc["min_ref_m"],time=sc["estimated_s"],
                gaps=[e["min_m"] for e in sc["legs"]],worst=[e["closest_m"] for e in sc["legs"]],
                segments=[e["segment"] for e in sc["legs"]],layer=sc.get("prior","surveyed"))


def replay(path,stride=1):
    sc,z,m,tape=unpack(path)
    f=fields(tape)
    n=len(f["time"])
    i=np.unique(np.r_[np.arange(0,n,stride),n-1,np.flatnonzero(np.diff(f["mode"]))+1])
    q=tape["qpos_qvel"][i]
    v=np.hypot(q[:,15],q[:,16])
    # Use the same analytical yaw reference for every comparison. Display actual error for the active leg.
    rows=[]
    for a,k in enumerate(i):
        leg=int(f["public_leg"][k])
        e=sc["legs"][leg]
        pose=(f["x"][k],f["y"][k],f["yaw"][k])
        r,lateral,theta,d=reference(e,pose)
        if e["spin"]:lateral=math.hypot(pose[0]-e["x0"][0],pose[1]-e["x0"][1])
        req=4 if int(f["action"][k])==4 else int(f["requested"][k])
        rows.append([f["time"][k],*pose,theta,lateral,v[a],int(f["mode"][k]),req,f["clearance"][k],
                   e["segment"],*q[a,7:15],*tape["wheels"][k,1],f["pub_yaw"][k],f["age_ms"][k],*q[a,2:7],f["pub_x"][k],f["pub_y"][k],int(f["public_leg"][k]),int(f["leg"][k]),int(f["owner"][k]),int(f["exiting"][k])])
    stats={k:m[k] for k in ("ok","failure","elapsed_s","switches","rapid_return_pairs","no_motion_s",
           "min_clearance_m","dense_rms_m","order_cte_rms_m","max_constraint_deg","arrow_count","arrows_passed",
           "jerk_rms_m_s3","progress","released","angles","turns","truth_period_ms")}
    return dict(stamp=path.stem,scene=sc["id"],method=z["method"],profile=z.get("profile",z.get("profile_id","D2"))
                if isinstance(z.get("profile"),str) else z.get("profile_id","D2"),seed=z["seed"],metrics=stats,
                trace_sha=z["trace_sha"],fault=z.get("details") if "probe" in z else None,
                baseline=z.get("probe",{}).get("baseline"),series=np.array(rows).round(6).tolist())


def jsfile(path,name,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(".part")
    tmp.write_text("window."+name+"="+json.dumps(data,ensure_ascii=False,separators=(",",":"),default=plain,allow_nan=False)+";\n")
    tmp.replace(path)


def build():
    ui=Y/"web"
    choices={}
    examples={}
    for file in sorted((Y/"protocol/tasks").glob("*.json")):
        key=file.stem
        raw=load(file)
        if isinstance(raw["map"],str):
            raw["map"]=map_spec(prior(raw["map"])["world"])
        if key.startswith("P11"):
            
            from v5_advice import explain
            data=dict(error=explain(raw,load(Y/f"protocol/reject/{key}.json")))
        else:data=dict(plan=compact(load(Y/f"protocol/scenes/{key}.json")))
        choices[key]=dict(raw=raw,**data)
        if key in BUILT:
            r=key.startswith("T")
            f=result_file(key,"V5-OMNI",731001 if r else 810001,stage="regression" if r else "nominal")
            if f.with_suffix(".json").exists():
                examples[key]=replay(f,2)
    # Local examples are supplementary. They never enter the sealed trial matrix.
    for key,short,label in (("X1","device_right","设备朝右 · 假设安装角 +25°"),
          ("X2","corner_turn","转角处停转并保持新朝向"),
          ("X3","complete_rotation","顺时针整圈旋转"),
          ("X4","crossing","交叉点的不同经过顺序")):
        base=Y/"audit/examples"/short
        if not (base/"run.npz").is_file():continue
        raw=load(base/"input.json")
        assert raw==load(Y/"examples"/(short+".json"))
        choices[key]=dict(raw=raw,label=label,plan=compact(load(base/"scene.json")))
        examples[key]=replay(base/"run",2)
    jsfile(ui/"catalog.js","CAT",choices)
    jsfile(ui/"examples.js","EXAMPLES",examples)
    print("Catalog",len(choices),"replays",list(examples))


if __name__=="__main__":build()
