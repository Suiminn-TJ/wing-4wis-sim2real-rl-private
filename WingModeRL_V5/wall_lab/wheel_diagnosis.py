"""Diagnose stationary time using the actual steering travel, independent of the optimizer."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import sha,table,write,load
from metrics import fields
import tour_study as s
import mode_study as m

E=s.W/"evidence"/"steering"
WHEELS=("FL","FR","RL","RR")
def episodes(mask):
    idx=np.flatnonzero(mask)
    if not len(idx):return []
    return np.split(idx,1+np.flatnonzero(np.diff(idx)>1))

def accounting(sc,t,stats,tag):
    f=fields(t)
    dt=f["dt"]
    a=t["qpos_qvel"]
    w=t["wheels"]
    assert list(t["wheel_channels"][:5])==["angle_rad","rpm","angle_rate_rad_s","angle_ref_rad","drive_ref_rpm"]
    v=np.linalg.norm(a[:,15:17],axis=1)
    w0=np.abs(a[:,20])
    active=(f["exiting"]==0)&(f["dwell"]==0)
    translating=active&(v>=.018)
    idle=active&~translating&(w0<.035)
    rotating=active&~translating&~idle
    def dur(mask):return float(dt[mask].sum())
    assert abs(dur(idle)-stats["no_motion_s"])<1e-8
    # Partition by signals, not by an assumed single internal actuator cause.
    def quiet(prefix):return (np.hypot(f[prefix+"_vx"],f[prefix+"_vy"])<.018)&(abs(f[prefix+"_w"])<.035)
    low=quiet("want")
    shield=quiet("guard")
    stopped=np.max(abs(w[:,4]),axis=1)<1.
    angle=np.degrees(w[:,0])
    start=f["time"]-dt
    leg=t["tracking"][:,0].astype(int)
    groups=episodes(idle)
    events=[]
    for ids in groups:
        k=int(ids[0]);last=int(ids[-1])
        spread=np.ptp(angle[ids],axis=0)
        ax=int(np.argmax(spread))
        p=sc["legs"][leg[k]]
        ev=dict(tag=tag,leg=int(leg[k]),segment=p["segment"],end_leg=int(leg[last]),start_s=float(start[k]),
            end_s=float(f["time"][last]),span_s=dur(ids),peak_wheel=WHEELS[ax],max_span_deg=float(spread[ax]),
            wheels_ge120=int(np.sum(spread>=120)),drive_under_1_s=dur(ids[stopped[ids]]),
            nonzero_guard_s=dur(ids[~shield[ids]]),peak_yaw_error_deg=float(np.degrees(abs(t["tracking"][ids,4])).max()),
            ref_change_deg=float(np.degrees(p["theta1"]-p["theta0"])),kind="pivot" if p["spin"] else "marked" if p["hard"] else "free")
        for i,label in enumerate(WHEELS):
            ev[label+"_first"]=float(angle[k,i])
            ev[label+"_last"]=float(angle[last,i])
            ev[label+"_span"]=float(spread[i])
        events.append(ev)
    summary=dict(tag=tag,idle_s=dur(idle),rotating_s=dur(rotating),xy_still_s=dur(idle|rotating),
        moving_s=dur(translating),dwell_exit_s=dur(~active),idle_count=len(events),
        pauses_500ms=sum(x["span_s"]>=.5-1.e-8 for x in events),
        longest_s=max((x["span_s"] for x in events),default=0.),drive_under_1_s=dur(idle&stopped),
        low_request_s=dur(idle&low),quiet_after_guard_s=dur(idle&~low&shield),
        guard_active_motor_low_s=dur(idle&~low&~shield&stopped),motor_active_s=dur(idle&~low&~shield&~stopped))
    for threshold in (90,120,150):
        rows=[x for x in events if x["max_span_deg"]>=threshold]
        summary[f"swing_{threshold}_s"]=sum(x["span_s"] for x in rows)
        summary[f"swing_{threshold}_n"]=len(rows)
    assert abs(sum(summary[k] for k in ("low_request_s","quiet_after_guard_s","guard_active_motor_low_s","motor_active_s"))-summary["idle_s"])<1.e-7
    assert abs(summary["xy_still_s"]+summary["moving_s"]+summary["dwell_exit_s"]-stats["elapsed_s"])<1.e-7
    return summary,events

def worker(job):
    j,key=job
    scan,t=s.read(j,key)
    sc=s.scene(j)
    p=m.original(j["scene"],j["seed"])
    out=[]
    for method,tag,record,u,scene in (("X17A",j["tag"],scan,t,sc),(m.OMNI,m.stim(j).name,*p)):
        z=record["stats"]
        q,events=accounting(scene,u,z,tag)
        q.update(scene=j["scene"],seed=j["seed"],method=method,file_sha=record["evidence"],physical_sha=record["state_sha"],
             original_failure=z["failure"],elapsed_s=z["elapsed_s"],switches=z["switches"],
             kind=s.plans()[j["tag"]]["kind"])
        out.append((q,events))
    return out

def aggregate(rows):
    result=dict(n=len(rows),routes=len({x["scene"] for x in rows}))
    for k in ["idle_s","rotating_s","xy_still_s","moving_s","dwell_exit_s","idle_count","pauses_500ms","longest_s",
           "drive_under_1_s","low_request_s","quiet_after_guard_s","guard_active_motor_low_s","motor_active_s",
           "swing_90_s","swing_120_s","swing_150_s","swing_120_n","elapsed_s","switches"]:
        result[k]=float(np.mean([x[k] for x in rows]))
    for k in ["swing_90_s","swing_120_s","swing_150_s","drive_under_1_s","guard_active_motor_low_s"]:
        result[k+"_pct"]=100*result[k]/result["idle_s"] if result["idle_s"] else None
    return result

def study(workers,smoke):
    key=s.verify()
    jobs=[(j,key) for j in s.registered() if j["method"]=="X17A"]
    if smoke:jobs=jobs[:1]
    rows=[];blocks=[]
    with ProcessPoolExecutor(workers) as pool:
        for pair in pool.map(worker,jobs):
            for r,events in pair:rows.append(r);blocks.extend(events)
    sizes=[]
    for method in ("X17A",m.OMNI):
        for kind in ("all",*s.KINDS):
            g=[x for x in rows if x["method"]==method and (kind=="all" or x["kind"]==kind)]
            if not g:continue
            q=aggregate(g)
            sizes.append(dict(method=method,kind=kind,**q))
            print(method,kind,q["n"],*[round(q[k],3) for k in ("idle_s","rotating_s","swing_120_s_pct","guard_active_motor_low_s_pct")])
    if smoke:return
    assert len(rows)==300 and len({x["tag"] for x in rows})==300
    for folder in (s.E,s.DE):
        summary=load(folder/"summary.json")
        assert summary["lock"]==key and summary["files"]["trials.csv"]==sha(folder/"trials.csv")
    table(E/"groups.csv",sizes)
    table(E/"trials.csv",rows)
    table(E/"pauses.csv",blocks)
    write(E/"verification.json",dict(lock=key,parents=[sha(v/"summary.json") for v in (s.E,s.DE)],
          code=sha(__file__),n=len(rows),events=len(blocks),groups=sizes,files={p.name:sha(p) for p in E.glob("*.csv")},
          definition="Reuse original no_motion_s below 18 mm/s and 0.035 rad/s, excluding dwell and exit. Each contiguous interval is a pause; steering span is max minus min of actual unwrapped physical shaft angle for one wheel in that interval. Count the entire interval once if any wheel meets threshold. Diagnostic association only, not the portion causally removable. XY downtime includes low-translation rotation. Guard-active checks the V5 request after the original shield before stream allocation. Motor target threshold is maximum absolute over the four drive references."))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,10),default=4)
    p.add_argument("--smoke",action="store_true")
    a=p.parse_args()
    study(a.workers,a.smoke)
