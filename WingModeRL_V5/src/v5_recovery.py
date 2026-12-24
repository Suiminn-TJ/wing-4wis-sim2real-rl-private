"""Intervene once on a V5-OPT request. Until this piece ends (or loses eligibility)
keep the previous mode; replay everything else, including noise and the safety FSM.
Only retain hashes and summaries by default. An individual branch can be regenerated.
"""
from concurrent.futures import ProcessPoolExecutor,as_completed
import argparse,hashlib,io,os,time
from pathlib import Path
from functools import lru_cache
import numpy as np
from common import MODES,load,write,sha,table
from v5_task import Y
from v5_run import episode
from v5_exam import assess
from v5_prepare import PROTOCOL,verify
from v5_batch import jobs,STAGES,query

KEYS=("ok","failure","outcome","elapsed_s","switches","no_motion_s","jerk_rms_m_s3","steering_total_deg",
      "slip_mean_m_s","min_clearance_m","rapid_return_pairs","dense_rms_m","released","strict_capped_s")
read=lru_cache(maxsize=40)(load)

def decisions(data):
    for d in data["selection"]:
        if d["requested"]==d["before"]:continue
        ev=[a for a in data["events"] if a["before"]==d["before"] and a["after"]==d["requested"] and
            abs(a["decision_s"]-d["t"])<1.e-5]
        yield dict(stage=data["stage"],scene=data["scene"],profile=data["profile"],seed=data["seed"],tag=data["tag"],
             decision=d["decision"],t=d["t"],leg=d["leg"],before=d["before"],requested=d["requested"],
             voluntary=d["feasible_keep"],predicted_gain_s=d["predicted_gain_s"],confirmed=len(ev)>0,
             confirmed_after_s=(ev[0]["sim_s"]-d["t"] if ev else None),
             **{"opt_"+k:data["metrics"][k] for k in KEYS})


class Fork:
    def __init__(self,row):
        self.spec=row
        self.visits=0
        self.i=-1
        self.done=False
        self.last=None
        self.reason="terminated"

    def __call__(self,leg,t,choice,menu,current):
        self.i+=1
        s=self.spec
        if self.done or self.i<s["decision"]:return choice
        if self.i==s["decision"]:
            assert leg==s["leg"] and abs(t-s["t"])<1.e-5 and MODES[choice]==s["requested"]
            assert current in menu and MODES[current]==s["before"]
        if leg!=s["leg"] or current not in menu or MODES[current]!=s["before"]:
            self.done=True
            self.reason="next_leg" if leg!=s["leg"] else "lost_eligibility"
            return choice
        self.visits+=1
        self.last=t
        return current


def fingerprint(*items):
    h=hashlib.sha256()
    for v in items:
        h.update(str((v.shape,v.dtype)).encode())
        h.update(v.tobytes())
    return h.hexdigest()


def run_branch(arg):
    j,s,root,proto,dest,lock,script,archive=arg
    stem=s["tag"]+"__d"+str(s["decision"])
    file=dest/"records"/(stem+".json")
    path=root/j["stage"]/j["tag"]
    original=read(path.with_suffix(".json"))
    key=dict(trace=original["trace_sha"],script=script,protocol=lock)
    if file.exists() and not archive:
        result=load(file)
        if result["key"]!=key:raise ValueError("branch version conflict "+stem)
        return result["summary"]
    scene=read(proto/j["source"])
    profile=read(proto/"profiles.json")[j["profile"]]
    fork=Fork(s)
    row,tape=episode(scene,profile,j["seed"],j["method"],override=fork)
    alt=assess(scene,row,tape)
    assert fork.visits>0 and alt["controller_masked"]==0
    d=s["decision"]
    # All 1 ms truth samples through t; all 20 ms wheel/rigid states, decisions to d-1,
    # and the pre-action public observation plus both masks at the fork itself.
    def prefix(a):
        n=np.count_nonzero(a["trace"][:,0]<=s["t"]+1e-7)
        decision=a["decision"][:d]
        return fingerprint(a["initial"],a["exam_delta_1e7"][:round(s["t"]*1000)],
             a["qpos_qvel"][:n],a["wheels"][:n],a["obs"][:d+1],a["mask"][:d+1],
             a["menu"][:d+1],decision[:,:12],decision[:,15:])
    h=prefix(tape)
    with np.load(path.with_suffix(".npz")) as a:
        if prefix(a)!=h:raise ValueError("unmatched physical or policy prefix: "+stem)
    summary=dict(**s,kept_decisions=fork.visits,keep_last_s=fork.last,keep_end=fork.reason,prefix_sha=h,
        keep_truth_sha=fingerprint(tape["exam_delta_1e7"]),both_pass=int(s["opt_ok"] and alt["ok"]),
        realized_gain_s=alt["elapsed_s"]-s["opt_elapsed_s"] if s["opt_ok"] and alt["ok"] else None,
        capped_gain_s=alt["strict_capped_s"]-s["opt_strict_capped_s"],**{"keep_"+k:alt[k] for k in KEYS})
    if file.exists():
        prev=load(file)
        if prev["key"]!=key or prev["summary"]!=summary:raise ValueError("different branch: "+stem)
    else:write(file,dict(key=key,summary=summary))
    if archive:
        out=archive/stem
        out.mkdir(parents=True,exist_ok=False)
        from run_case import save
        write(out/"scene.json",scene)
        write(out/"metrics.json",alt)
        save(out/"run",row,tape)
    return summary


def process(a):
    lock=verify(a.protocol)
    script=sha(Path(__file__))
    requests=[]
    pending=[]
    for j in jobs(a.protocol):
        if j["method"]!="V5-OPT" or (a.stage!="all" and j["stage"]!=a.stage):continue
        if a.tag and a.tag!=j["tag"]:continue
        path=a.results/j["stage"]/j["tag"]
        data=query(path,lock)
        if not data:
            if a.partial:continue
            raise ValueError("missing "+str(path))
        for s in decisions(data):
            if a.decision is not None and s["decision"]!=a.decision:continue
            requests.append(s)
            if s["voluntary"]:pending.append((j,s,a.results,a.protocol,a.out,lock,script,a.archive))
    if a.limit:pending=pending[:a.limit]
    if a.tag and not requests:raise ValueError("No mode request in selected record")
    tic=time.perf_counter()
    print("requests",len(requests),"branches to check",len(pending),flush=True)
    seen={}
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        for n,f in enumerate(as_completed([pool.submit(run_branch,item) for item in pending]),1):
            row=f.result()
            seen[(row["tag"],row["decision"])]=row
            if n==1 or n%25==0 or n==len(pending):print(n,round(time.perf_counter()-tic,2),"s",flush=True)
    if a.tag:
        for r in seen.values():print(r["tag"],r["decision"],"predicted",r["predicted_gain_s"],"actual",r["realized_gain_s"])
    elif not a.limit:
        for stage in STAGES if a.stage=="all" else (a.stage,):
            rows=[seen.get((r["tag"],r["decision"]),r) for r in requests if r["stage"]==stage]
            if rows:table(a.out/(stage+("_partial" if a.partial else "")+".csv"),rows)
    assert lock==verify(a.protocol) and sha(Path(__file__))==script

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--protocol",type=Path,default=PROTOCOL)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--out",type=Path,default=Y/"counterfactual")
    p.add_argument("--stage",choices=(*STAGES,"all"),default="all")
    p.add_argument("--partial",action="store_true",help="Process completed pairs during the main run")
    p.add_argument("--tag")
    p.add_argument("--decision",type=int)
    p.add_argument("--limit",type=int)
    p.add_argument("--archive",type=Path,help="Optional extra raw replay, e.g. together with --tag and --decision")
    p.add_argument("--workers",type=int,choices=range(1,9),default=2)
    process(p.parse_args())
