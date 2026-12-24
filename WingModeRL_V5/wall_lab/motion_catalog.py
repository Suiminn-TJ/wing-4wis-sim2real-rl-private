"""Bundle verified servo, delay and filtered command comparisons for file:// and the local editor."""
import argparse
import json
from common import sha,load
from compare import read,clean
from v5_view import jsfile
from ride_spec import W,E,SPEC,PRIMARY,SEEDS
from delay_review import E as FIFO
from servo_audit import OUT as SERVO

TARGET=W/"motion_data.js"

def manifest(folder,source):
    obj=load(folder/"summary.json")
    assert obj.get("code",obj.get("analysis"))==sha(W/source)
    assert all(sha(folder/k)==v for k,v in obj["files"].items())
    return obj

def delay():
    meta=manifest(FIFO,"delay_review.py")
    assert meta["source"]==sha(FIFO/"source.json")
    groups=read(FIFO/"groups.csv")
    assert len(groups)==49 and sum(r["n"] for r in groups)==meta["n"]
    starts={}
    for r in read(FIFO/"trials.csv"):
        group=starts.setdefault(r["scene"]+"__"+r["method"],{})
        row=group.setdefault(str(r["seed"]),{})
        assert str(r["ms"]) not in row
        row[str(r["ms"])]=[r["failure"],round(r["elapsed_s"],3),round(r["no_motion_s"],3),
                           r["servo_changes"],round(1000*r["min_clearance_m"],3)]
    assert sum(len(z) for z in starts.values())==55
    effects=[clean(r) for r in read(FIFO/"paired.csv") if r["metric"] in ("elapsed_s","no_motion_s","servo_changes")]
    return dict(groups=[clean(g) for g in groups],starts=starts,effects=effects,summary=meta)

def servo():
    meta=load(SERVO/"verified.json")
    assert meta["audit"]==sha(W/"servo_audit.py") and all(sha(SERVO/k)==v for k,v in meta["csv"].items())
    window=[clean(x) for x in read(SERVO/"window.csv")]
    assert len(window)==224 and sum(x["changed_rr"] for x in window)==12
    return dict(rows=window,tag=meta["window"])

def focus(r,available):
    when=r.get("abort_at_s")
    if not available:return None
    if not r.get("ok"):return round(max(0,(when if when is not None else r["elapsed_s"])-1.),2)
    return round(r["elapsed_s"]*.38,2)

def ride(folder=E,source='ride_review.py',primary=PRIMARY):
    data=manifest(folder,source)
    assert data['lock']==sha(folder.parent/'spec'/'lock.json')
    starts={}
    for r in read(folder/"trials.csv"):
        d=starts.setdefault(r["stage"],{}).setdefault(r["scene"],{}).setdefault(str(r["seed"]),{})
        assert r["method"] not in d
        d[r["method"]]=[r["failure"],round(r["elapsed_s"],2),round(r["no_motion_s"],2),
            round(r["jerk_rms_m_s3"],3) if r["jerk_rms_m_s3"] is not None else None,
            r["sdk_changes"],round(1.e3*r["min_clearance_m"],2),
            round(r["max_constraint_deg"],3) if r["max_constraint_deg"] is not None else None,
            r["origin"],focus(r,r["origin"] in ("stored","parent") or r["stage"]==primary or not r["ok"] or r["scene"]=="P10_1213209")]
    assert len(starts[primary])==30 and all(len(g)==len(SEEDS) for g in starts[primary].values())
    n=sum(len(row) for stage in starts.values() for route in stage.values() for row in route.values())
    assert n==(data["n"] if "n" in data else sum(data[k] for k in ("originals","physical","aliases")))
    paired=[clean(x) for x in read(folder/"paired.csv") if x["metric"]=="ok" or x["subset"]=="both"]
    return dict(groups=[clean(g) for g in data["groups"]],starts=starts,paired=paired,gates=data["gates"],
                primary=primary,n=n,checks=data["checks"])

def extended_delays(data,folder):
    check=manifest(folder,"pivot_review.py")
    assert check["design"]==sha(folder.parent/"design.json")
    data["groups"].extend(clean(g) for g in read(folder/"groups.csv"))
    data["effects"].extend(clean(e) for e in read(folder/"paired.csv")
                          if e["metric"] in ("elapsed_s","no_motion_s","servo_changes"))
    starts=data["starts"]
    rows=read(folder/"trials.csv")
    grid=[x for x in rows if x["cohort"]=="queue"]
    assert len(rows)==335 and len(grid)==175
    for r in grid:
        group=starts.setdefault(r["scene"]+"__"+r["method"],{})
        row=group.setdefault(str(r["seed"]),{})
        assert str(r["ms"]) not in row
        row[str(r["ms"])]=[r["failure"],round(r["elapsed_s"],3),round(r["no_motion_s"],3),
                           r["servo_changes"],round(1000*r["min_clearance_m"],3),r["tag"],focus(r,not r["ok"])]
    counts=data["summary"]
    counts["n"]+=len(grid)
    counts["queue_ticks"]+=sum(r["queue_verified"] for r in grid)
    for goal,k in (("failures","ok"),("unreleased","released"),("unsafe","safe")):
        counts[goal]+=sum(not r[k] for r in grid)
    counts["collision"]+=sum(r["collision"] for r in grid)
    counts["reproduced"]=check["reproduced"]
    assert len(data["groups"])==70 and all(len(item)==7 for v in starts.values() for item in v.values())
    crossed={}
    for r in rows:
        if r["cohort"]=="queue":continue
        slug=f'{int(r["pose"])},{int(r["mount"])}'
        start=crossed.setdefault(slug,{}).setdefault(str(r["seed"]),{})
        assert r["method"] not in start
        start[r["method"]]=[r["failure"],round(r["active_s"],2),round(r["exit_s"],2),round(r["reserve_s"],2),
                            round(r["max_constraint_deg"],3),round(r["no_motion_s"],2),r["tag"],focus(r,not r["ok"])]
    return dict(groups=[clean(g) for g in read(folder/"cross.csv")],starts=crossed,
          paired=[clean(x) for x in read(folder/"cross_paired.csv") if x["metric"] in ("ok","no_motion_s")])

def distances(folder):
    check=manifest(folder,"range_review.py")
    assert check["lock"]==sha(folder.parent/"design.json") and check["runner"]==sha(W/"range_trials.py")
    scans=read(folder/"same_history.csv")
    assert len(scans)==check["frames"]
    history={x["tag"]:x for x in scans}
    cases={}
    keys=("t","received","deskewed","chords","sectors","age_ms","reason","updated")
    for r in read(folder/"trials.csv"):
        grid=cases.setdefault(r["stage"],{}).setdefault(r["scene"],{}).setdefault(str(r["seed"]),{})
        old=history.get(r["tag"])
        parts=[old[k] for k in keys] if old else None
        grid[r["method"]]=[r["failure"],round(r["elapsed_s"],2),round(r["no_motion_s"],2),
                          round(1.e3*r["min_clearance_m"],2),parts,focus(r,r["origin"]!="receipt")]
    assert sum(len(w) for stage in cases.values() for case in stage.values() for w in case.values())==check["n"]==720
    return dict(groups=check["groups"],last=check["last"],cases=cases,
        paired=[clean(x) for x in read(folder/"paired.csv") if x["metric"]=="ok" or x["subset"]=="both"])

def catalog(preview=False):
    # Only complete, signed studies belong to the media gallery. Partial arms
    # remain in the archive. The A/F tables are verified separately by verify_omni.
    def pending(path):return not (path/"summary.json").is_file()
    flow=W/"flow_check"/"evidence"
    limits=W/"scan_range"/"evidence"
    pivot=W/"flow_check"/"delay"/"evidence"
    fifo=delay()
    cross=None if pending(pivot) else extended_delays(fifo,pivot)
    return dict(servo=servo(),delay=fifo,cross=cross,preview=preview,
           ride=None if pending(E) else ride(),
           flow=None if pending(flow) else ride(flow,"flow_review.py","fresh_flow"),
           ranges=None if pending(limits) else distances(limits))

def check():
    a=TARGET.read_text().strip()
    assert a.startswith("window.MOTION=") and a.endswith(";")
    stored=json.loads(a[len("window.MOTION="):-1])
    assert not stored["preview"] and stored==catalog()
    return sha(TARGET)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",action="store_true")
    args=p.parse_args()
    data=catalog(args.preview)
    json.dumps(data,allow_nan=False)
    if not args.preview or not TARGET.exists() or '"preview":true' in TARGET.read_text():
        jsfile(TARGET,"MOTION",data)
    print("frames",len(data["servo"]["rows"]),"delays",len(data["delay"]["groups"]),
          "ride",(data["ride"] or {}).get("n"),"preview" if args.preview else check())
