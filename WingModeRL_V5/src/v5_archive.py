"""A historical D2 record with identical knots and initial state. For side-by-side views only."""
from types import SimpleNamespace
import numpy as np
from common import ROOT,load,sha
from metrics import evaluate,fields
from v5_task import prior,Y
from v5_control import reference

HISTORICAL="T7A-D2-731001-Omni"
DIGEST="cf9f27b686388e451115cc416682efc6ab5a57af2f5aa5d2ba90753ac9dd2676"

def legacy_trace(proto=Y/"protocol"):
    file=ROOT/"results"/"D2"/HISTORICAL
    raw=load(file.with_suffix(".json"))
    assert raw["trace_sha"]==sha(file.with_suffix(".npz"))==DIGEST
    scene=load(proto/"scenes/T7A.json")
    hist=prior("T7A")
    assert np.array_equal(hist["knots"],scene["knots"]) and hist["world"]==scene["world"]
    with np.load(file.with_suffix(".npz")) as arch:tape=dict(arch)
    m,_=evaluate(raw,tape,hist)
    assert m["failure"]=="timeout" and not m["ok"]
    f=fields(tape)
    rows=[]
    for i,q in enumerate(tape["qpos_qvel"]):
        e=scene["legs"][int(f["public_leg"][i])]
        pose=(f["x"][i],f["y"][i],f["yaw"][i])
        _,lat,ref,_=reference(e,pose)
        req=4 if int(f["action"][i])==4 else int(f["requested"][i])
        rows.append([f["time"][i],*pose,ref,lat,np.linalg.norm(q[15:17]),int(f["mode"][i]),req,
                     f["clearance"][i],e["segment"]])
    m["angles"]=[] # no heading annotations on either T7A task
    meta=dict(seed=raw["seed"],profile="D2",stamp=HISTORICAL,trace_sha=DIGEST,series=np.round(rows,6).tolist())
    return scene,raw,m,tape,meta
