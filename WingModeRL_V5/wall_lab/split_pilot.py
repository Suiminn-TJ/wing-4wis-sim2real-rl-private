"""Check adjacent partial turns on development tasks only. Store identical runs once."""
import argparse,fcntl
from concurrent.futures import ProcessPoolExecutor
from statistics import mean
from common import load,sha,objhash,write,table
from trim_pilot import plans,DEV,FIELDS,TIME,checked,measure,accounting,array_sha,physical,write_branch,restore
import split_turn as split
from wheel_spec import W

E=DEV/"split"

def key():
    return dict(parent=sha(DEV/"points/design.json"),code={name:sha(W/name) for name in
        ("split_turn.py","split_pilot.py","trim_pilot.py","wheel_pivot.py","wheel_yaw.py","servo_audit.py")},
        tasks=list(range(9)),profile="same monitor, planning inputs, world, steering delay, device axis, and start as the development wheels trial",
        changes="Reallocate part of an automatic pivot to adjacent, free, turning translations. No changes to the prescribed direction, input constraints, total angular travel, speed limits or safety.")

def one(args):
    index,lock=args
    j,sc,name,kind,base=plans(index,"entry")
    _,prior,_,_,old=plans(index,"wheels")
    alt,notes=split.prepare(sc)
    name=name.removesuffix("_entry")+"_split"
    paired=dict(lock=lock,tag=name,scene=j["scene"],seed=j["seed"],kind=kind,
         plan=objhash(alt),reference=old["physical"],edits=notes)
    dest=E/"trials"/(name+".json")
    assert bool(notes)==(objhash(prior)!=objhash(alt))
    if not notes:h=old
    elif dest.is_file():
        h=load(dest)
        assert h["key"]==paired
        if not h["stats"]["ok"]:
            m,t=restore(E/"failures"/name,{})
            assert m["state_sha"]==h["physical"] and m["expect"]==paired and measure(name,t)==h["servo"]
    else:
        row,z,t=checked(alt,j,"scan",j["seed"])
        assert array_sha(t["initial"])==old["initial"]
        summ,blocks=accounting(alt,t,z,name)
        servo=measure(name,t)
        assert servo["bad"]==0
        h=dict(key=paired,stats=z,initial=old["initial"],physical=physical(t),servo=servo,stops=summ,pauses=blocks)
        if not z["ok"]:write_branch(E/"failures"/name,{},paired,row,z,t)
        write(dest,h)
    assert h["initial"]==old["initial"]==base["initial"]
    return [dict(v["stops"],scene=j["scene"],seed=j["seed"],kind=kind,plan=label,
            changes=len(notes),initial=v["initial"],physical=v["physical"],**{k:v["stats"][k] for k in FIELDS})
            for label,v in zip(("entry","wheels","split"),(base,old,h))]

def run(opt):
    spec=key()
    design=E/"design.json"
    if not opt.smoke:
        if not design.exists():write(design,spec)
        assert load(design)==spec
    tasks=[(k,objhash(spec)) for k in ([0,4,6] if opt.smoke else spec["tasks"])]
    with ProcessPoolExecutor(opt.workers) as pool:
        groups=list(pool.map(one,tasks))
    rows=[r for batch in groups for r in batch]
    summaries=[]
    for i in (0,1):
        subset=[(p[i],p[-1]) for p in groups]
        common=[(x,y) for x,y in subset if x["ok"] and y["ok"]]
        g=dict(reference=subset[0][0]["plan"],n=len(subset),passed=sum(y["ok"] for x,y in subset),both=len(common),
            lost=sum(x["ok"] and not y["ok"] for x,y in subset),gained=sum(y["ok"] and not x["ok"] for x,y in subset),
            unsafe=sum(not y["safe"] or not y["released"] or y["collision"] for x,y in subset))
        for k in TIME:
            if common:g["delta_"+k]=mean(y[k]-x[k] for x,y in common)
        summaries.append(g)
        print(g)
    if opt.smoke:return
    for k,data in (("trials",rows),("groups",summaries),("failures",[r for r in rows if not r["ok"]])):
        table(E/(k+".csv"),data)
    write(E/"summary.json",dict(key=sha(design),files={f.name:sha(f) for f in E.glob("*.csv")},groups=summaries))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",choices=range(1,8),default=2,type=int)
    p.add_argument("--smoke",action="store_true")
    with open(__file__) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(p.parse_args())
