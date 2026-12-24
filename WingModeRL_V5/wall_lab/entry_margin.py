"""Diagnostic only: retain the gate angle in full. Report actual error when motion resumes as an additional trace."""
import numpy as np
from common import sha,load,write,table,objhash
from compare import read
from v5_exam import series,paths,intervals
from v5_task import target
from wing_mj.v3.route import wrap
from station_check import restore
import arrival_direct as a
import drawing_check as d

def detail(scene,tape,summary,tag):
    tt,q=series(tape)
    spans,turns,_,_=paths(scene,tt,q)
    scores=intervals(scene,tt,q,spans)
    np.testing.assert_allclose(summary["max_constraint_deg"],max(x.get("peak_deg",0.) for x in scores),rtol=0,atol=1.e-8)
    events=[]
    for score in scores:
        if score.get("peak_deg",0.)<2.7:continue
        i=score["segment"]
        ar=next(x for x in scene["arrows"] if x["index"]==score["index"])
        entry=score["start_s"]
        turn=next((p for p in turns if abs(p["end_s"]-entry)<.0001),None)
        row=dict(tag=tag,segment=i,arrow=score["index"],start_s=entry,peak_deg=score["peak_deg"],peak_s=score["peak_s"],
           within_ms=int(round(1000*(score["peak_s"]-entry))),at_turn_end=bool(turn),time_to_50mm_s=None,at_50mm_deg=None,
           peak_beyond_50mm_deg=None,exhausted_tol=None,first_miss_ms=None)
        if turn:
            xy=np.array(scene["raw_xy"][i:i+2],float)
            axis=(xy[1]-xy[0])/np.linalg.norm(xy[1]-xy[0])
            pick=(tt>=entry)&(tt<=score["end_s"])
            v=q[pick]
            s=(v[:,:2]-xy[0])@axis
            error=np.abs(np.degrees(wrap(v[:,2]-target(ar,s))))
            assert abs(s[0])<=.05+1.e-9
            assert ar["start"]<=1.e-8
            just_before=q[round(1000*entry)-1]
            row["previous_ms_deg"]=float(abs(np.degrees(wrap(just_before[2]-ar["yaw0"]))))
            row["exhausted_tol"]=int(row["previous_ms_deg"]>ar["tol"] and score["entry_deg"]<=ar["tol"])
            exceed=np.flatnonzero(error>ar["tol"])
            if len(exceed):row["first_miss_ms"]=int(exceed[0])
            crossed=np.flatnonzero((s>=.05)&(s<=ar["end"]+1.e-10))
            if len(crossed):
                row.update(time_to_50mm_s=float(tt[pick][crossed[0]]-entry),
                     at_50mm_deg=float(error[crossed[0]]),peak_beyond_50mm_deg=float(np.max(error[crossed])))
        row.setdefault("previous_ms_deg",None)
        events.append(row)
    return events

def main():
    key=a.verify()
    info=load(a.E/"summary.json")
    assert info["lock"]==key and info["files"]["trials.csv"]==sha(a.E/"trials.csv")
    lookup={v["tag"]:v for v in read(a.E/"trials.csv") if v["method"]==a.NAME}
    jobs=a.tasks()
    events=[]
    n=0
    for j in jobs:
        tag=f'{j["scene"]}__D2__{j["seed"]}__{a.NAME}'
        v=lookup[tag]
        if not v["ok"] or v["max_constraint_deg"]<2.7:continue
        n+=1
        name=j["scene"]
        before,after,note=a.prepare(name)
        t0={}
        if j["stage"]!=a.FRESH:
            _,t0,_=d.previous(j,d.prepared(name)[0],sha(d.SPEC/"lock.json"),True)
        where=(a.OUT if j["stage"]==a.FRESH else d.OUT)/j["stage"]
        m,t=restore(where/tag.replace(a.NAME,d.PLUS),t0)
        if note["edits"]:m,t=restore(a.OUT/j["stage"]/tag,t)
        assert m["evidence"]==v["file_sha"]
        events.extend(detail(after,t,m["stats"],tag))
    assert n==len(set(r["tag"] for r in events))
    folder=d.W/"evidence"/"margin"
    table(folder/"near_limit.csv",events)
    def peak(field):
        values=[e[field] for e in events if e[field] is not None]
        return max(values,default=None)
    z=dict(source=sha(a.E/"trials.csv"),records=sha(folder/"near_limit.csv"),code=sha(d.W/"entry_margin.py"),
      n=len(lookup),passed=sum(v["ok"] for v in lookup.values()),selected_cases=n,
      post_turn=sum(r["at_turn_end"] for r in events),events=len(events),
      previous_outside=sum((r["exhausted_tol"] or 0) for r in events),
      peaks_on_entry=sum(r["within_ms"]==0 for r in events),
      observed_50mm=sum(r["at_50mm_deg"] is not None for r in events),peak_at_50mm_deg=peak("at_50mm_deg"),
      peak_beyond_50mm_deg=peak("peak_beyond_50mm_deg"),latest_50mm_s=peak("time_to_50mm_s"),
      note="Post-hoc diagnostic on passing X/Y/yaw truth tests with at least one 2.7 to 3 degree constraint peak. First forward 50 mm on the same leg, within the original interval. All original verdicts and original full-interval maxima stand.")
    write(folder/"summary.json",z)
    print(z)

if __name__=="__main__":main()
