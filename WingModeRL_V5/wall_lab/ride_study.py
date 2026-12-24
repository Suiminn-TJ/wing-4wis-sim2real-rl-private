"""Paired ride study. One worker runs the complete arm set from the same physical start."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from contextlib import nullcontext
import time,argparse,fcntl
import numpy as np
from common import load,write,sha,objhash
from study import array_sha,physical
from station_check import screen,restore,write_branch
from metrics import fields
from servo_audit import measure
from wheel_diagnosis import accounting
from sweep_audit import replay
import innovation
import wheel_study as older
import ride_spec as s
from ride_spec import PRIMARY,OUT,FIXED,HARD,REG,w,t
from phase_study import receiver,ph

FILTERED=("F","G","B")
def tag(q,m):return s.name(q,m)
def file(q,m):return OUT/q["stage"]/tag(q,m)
def receipt(q,m):return file(q,m).with_suffix(".result.json")

def fetch(q,m,sc,ref=None):
    if q["stage"]==FIXED:
        return t.jn.read(q["job"],sha(t.jn.SPEC/"lock.json"))
    r=q["prior"]
    k=sha(w.SPEC/"lock.json")
    return older.acquire(r,int(m=="W"),sc,k,True,*(ref or ()))

def simulate(q,m,sc):
    ctx=innovation.apply("combined") if m in FILTERED else nullcontext(None)
    with ctx as filt:row,_,u=t.simulate(sc,q["job"])
    if filt:u["adjust_clock"]=np.asarray(filt.timeline)
    # Accuracy and task success are always assessed from independent physical recordings.
    h=dict(row=row,stats=t.d.verify_score(sc,row,u),state_sha=physical(u),initial_sha=array_sha(u["initial"]))
    return h,u

def assess(q,m,sc,h,u,replay_public):
    j=q["job"]
    ch=tag(q,m)
    assert h["initial_sha"]==array_sha(u["initial"]) and h["state_sha"]==physical(u)
    z=t.d.verify_score(sc,h["row"],u)
    for k in ("ok","failure","elapsed_s","dense_rms_m","released","no_motion_s"):
        assert z[k]==h["stats"][k],(ch,k)
    axes=[]
    if j["method"].startswith("X"):
        z,axes=t.co.score(sc,u,z,j["sensor"],ch)
        assert all(a["axis_ok"] for a in axes) or not z["ok"]
    cut,_=screen(sc,u)
    flag=h["row"].get("station_alert")
    if flag:assert cut is not None and abs(cut-flag["t"])<1.e-7
    elif cut is not None:assert z["abort_at_s"] is not None and z["abort_at_s"]<=cut+1.e-7
    if replay_public:
        with receiver() as components:replay(sc,dict(j,method="R"),u,None)
        unit,=components
        np.testing.assert_array_equal(ph.tape(unit),u["phase_checks"])
    f=fields(u)
    assert np.isfinite(u["wheels"]).all() and np.isfinite(u["qpos_qvel"]).all()
    assert np.all(u["mask"][np.arange(len(u["mask"])),u["decision"][:,5].astype(int)])
    assert not np.any((f["age_ms"]>200.00001)&(np.abs(np.stack([f["guard_vx"],f["guard_vy"],f["guard_w"]],1)).max(axis=1)>1.e-7))
    servo=measure(ch,u)
    assert not servo["bad"]
    summary,events=accounting(sc,u,z,ch)
    filtered=m in FILTERED
    checks=innovation.check(u,"combined") if filtered else dict(command_shift_mm=None,command_shift_deg=None,replayed=0)
    item={k:v for k,v in z.items() if not isinstance(v,(dict,list,tuple))}
    item.update(summary)
    item.update(checks)
    item.update({"sdk_"+k:v for k,v in servo.items() if k!="tag"})
    item.update(scene=q["scene"],stage=q["stage"],seed=q["seed"],profile=q["stage"],method=m,
        kind=q["kind"],tag=ch,session=j["cal_session"],fit=0,initial_sha=h["initial_sha"],
        first_scan=array_sha(u["ray_units"][0]),physical_sha=h["state_sha"],plan_sha=objhash(sc),
        device_axes=sum(a["axis"]=="device" for a in axes),filtered=filtered,aligned_samples=len(u["wall_log"]),
        turns_auto=sum(bool(e.get("wheel_pivot")) for e in sc["legs"]),
        request_sha=array_sha(u["control_pose"],u["tracking"],u["forwarded"]),
        public_sha=array_sha(u["wall_log"],u["ray_units"],u["continuity"],u["phase_checks"]))
    return item,axes,events

def recording(q,m,scene,ref,key,only,repeat,preview):
    """Full records for the new cohort, challenge and all new failures. Hash receipts for older successes."""
    imported=q["stage"]!=PRIMARY and m in ("A","W")
    dest=file(q,m)
    cert=receipt(q,m)
    expected=dict(study=key,tag=tag(q,m),plan=objhash(scene),filtered=m in FILTERED,
                  baseline=ref[0]["state_sha"] if ref else None)
    base=ref[1] if ref else {}
    before=load(cert) if not preview and cert.exists() else None
    if before:assert before["expected"]==expected
    if imported:
        h,u=fetch(q,m,scene,ref)
        origin="parent"
    elif before and not repeat:
        if before["row"]["origin"]=="receipt":
            assert before["row"]["ok"] and before["row"]["filtered"] and before["verified"]
            assert before["row"]["initial_sha"]==ref[0]["initial_sha"] and before["row"]["first_scan"]==array_sha(base["ray_units"][0])
            return before,None
        h,u=restore(dest,base)
        assert h["expect"]==expected
        origin="stored"
    else:
        if only and not repeat:raise FileNotFoundError(dest)
        h,u=simulate(q,m,scene)
        origin="stored"
    first=before is None and not imported
    info,axes,events=assess(q,m,scene,h,u,first or repeat or preview or only and not imported)
    if ref:
        assert info["initial_sha"]==ref[0]["initial_sha"] and info["first_scan"]==array_sha(base["ray_units"][0])
        np.testing.assert_array_equal(u["wall_log"][:6,:9],base["wall_log"][:6,:9])
    keep=(q["stage"]==PRIMARY or q["scene"]==HARD or not info["ok"])
    if not imported:
        if not keep:origin="receipt"
        elif not preview and not before:
            write_branch(dest,base,expected,h["row"],h["stats"],u)
            check=load(dest.with_suffix(".json"))
            assert check["state_sha"]==h["state_sha"]
            h["evidence"]=check["evidence"]
    info.update(origin=origin,file_sha=(before["row"]["file_sha"] if before and repeat else h.get("evidence")),original=info["tag"])
    result=dict(expected=expected,row=info,axes=axes,events=events,verified=not imported)
    if before:
        for k in ("physical_sha","request_sha","initial_sha","first_scan","public_sha","ok","failure","elapsed_s","released","sdk_changes","plan_sha"):
            assert info[k]==before["row"][k],(tag(q,m),k)
        if not repeat:assert info["file_sha"]==before["row"]["file_sha"]
        result=before
    elif not preview:write(cert,result)
    return result,(h,u)

def process(arg):
    q,key,only,repeat,preview=arg
    scenes,witness=s.compute(q)
    if not preview:assert objhash(witness)==objhash(s.plans()[s.family(q)])
    seen={};rows=[]
    ref=None
    for m in q["methods"]:
        signature=(witness["sha"][m],m in FILTERED)
        if signature in seen:
            prior=seen[signature]
            info=dict(prior,tag=tag(q,m),method=m,origin="identical")
        else:
            doc,record=recording(q,m,scenes[m],ref,key,only,repeat,preview)
            info=doc["row"]
            if m=="A":
                ref=record
                assert ref is not None
            seen[signature]=info
        rows.append(info)
    assert len({r["first_scan"] for r in rows})==len({r["initial_sha"] for r in rows})==1
    return [(r["method"],r["failure"],r["elapsed_s"]) for r in rows]

def run(a):
    if a.preview:
        # Existing controls and the previously diagnosed route only. No outcome from fresh drawings before lock.
        key="preview"
        units=[s.unit(q["job"],q["kind"],q["stage"],q) for q in w.jobs() if q["stage"]==t.FRESH and
               q["profile"]==w.SCAN and q["scene"]==HARD and q["seed"]==t.SEEDS[0]]
        units.extend(s.unit(j,j["scene"],FIXED) for j in t.jn.registered() if j["scene"]=="P1" and
                     j["method"]=="Z17M" and j["seed"]==t.jn.FIXED[0])
        assert len(units)==2
    else:
        key=s.verify()
        units=[q for q in s.jobs() if (not a.stage or q["stage"] in a.stage)
               and (not a.scene or q["scene"] in a.scene) and (not a.seed or q["seed"] in a.seed)]
        assert units
    if a.repeat and len(units)!=1:raise ValueError("Select a single scene and seed for reproduction.")
    print(key,len(units))
    counts=Counter()
    start=time.monotonic()
    with ProcessPoolExecutor(a.workers) as pool:
        for k,data in enumerate(pool.map(process,[(q,key,a.verify,a.repeat,a.preview) for q in units]),1):
            counts.update((m,x) for m,x,v in data)
            if k%10==0 or len(units)<=5:print(k,len(units),units[k-1]["scene"],round(time.monotonic()-start,1),data)
    print(counts)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,11),default=4)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--verify",action="store_true")
    p.add_argument("--stage",nargs="+",choices=(PRIMARY,*REG))
    p.add_argument("--scene",nargs="+")
    p.add_argument("--seed",type=int,nargs="+")
    p.add_argument("--repeat",action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
