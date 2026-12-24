"""Extract public-only estimator input from a verified archive and check parity."""
import argparse,io
from pathlib import Path
import numpy as np
from common import sha,write,table
from scenes import fixture
from replay_wall import registered,VIRTUAL,unpack,sp,cp
from public_replay import replay,summary,FIELDS
from walls import DEG
from phase_replay import replay as shifted

SAMPLERS=("X17P","Z17P","X17C","Z17C","X17M","Z17M","X34M","Z34M","X17A","X34A")

def extract(tag):
    j=registered()[tag]
    sc,row,z,t=unpack(VIRTUAL/tag)
    if j["method"] not in ("J","JC","K","R","R24","R34","K17","K34","I17","D17","Z17","X17","Z34","X34",*SAMPLERS,"V17","V34","L34","G"):
        raise ValueError("this public capture requires a wall receiver")
    r=t["wall_log"]
    recipe=row["signal_recipe"]
    ex=recipe["extrinsic"]
    ix=np.flatnonzero(r[:,12]>=0)
    units=dict(zip(t["ray_tick"],t["ray_units"]))
    # No target, corrected pose, label, future measurement, scene name or trial identifier.
    q=dict(tick_ms=20*r[:,0].astype(np.int64),pose_ms=20*r[:,1].astype(np.int64),
        pose=r[:,2:5].copy(),twist=r[:,5:8].copy(),valid=r[:,8].astype(bool),
        segments=fixture(sc,walls_only=True).segments.copy(),
        mount=np.array([ex.get("x",0.),ex.get("y",0.),ex.get("yaw",0.)*DEG]),
        first_ms=20*r[ix,12].astype(np.int64),arrival_ms=20*ix.astype(np.int64),
        units=np.asarray([units[int(r[k,12])] for k in ix]),
        direction=np.array(recipe["direction"] if t.get("sweep_coverage") is not None and j["method"] in ("R","R24","R34","K17","K34","I17","D17","Z17","X17","Z34","X34",*SAMPLERS,"V17","V34","L34") else 0))
    stream=io.BytesIO()
    np.savez_compressed(stream,**q)
    stream.seek(0)
    with np.load(stream,allow_pickle=False) as wire:
        assert set(wire.files)==FIELDS
        data=dict(wire)
    pose=shifted(data) if j["method"] in SAMPLERS else replay(data)
    out=np.array([[x["x_m"],x["y_m"],x["yaw_rad"]] for x in pose])
    err=np.max(abs(out-r[:,9:12]))
    assert err<1.e-9,(tag,err)
    assert all(not p["observation_valid"] or b for p,b in zip(pose,r[:,29]))
    return stream.getvalue(),dict(tag=tag,peak_component_error=float(err),source_sha=row["trace_sha"],**summary(data,pose))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("tag",nargs="?")
    p.add_argument("--out",type=Path)
    p.add_argument("--check",action="store_true")
    a=p.parse_args()
    import corner_study as ap, travel_study as travel, interruption as loss
    assert ap.verify() and travel.verify() and loss.verify() and cp.verify()
    if a.check:
        source=(
         "P10_1213206__fresh_tour__1219701__X17A","P10_1213206__fresh_tour__1219701__X17P",
         "P10_1213001__fresh_tour__1219701__X17A","P10_1213101__fresh_tour__1219702__X17P",
         "P10_1213201__fresh_tour__1219703__X34A",
         "P10_1148306__fresh_join__1149701__X17A","P10_1148304__fresh_join__1149701__X34A",
         "P10_1164323__fresh_entry__1166605__X17M","P10_1164323__fresh_entry__1166605__X17A",
         "P10_1129319__fresh_corner__1129701__X17M","P1__fixed_body__1149801__Z17M",
         "P8__fixed_body__1149801__Z34M","DeviceRight__fixed_shared__1149801__X34M",
         "P10_1148306__fresh_join__1149701__X17M","P10_1148304__fresh_join__1149701__X17M",
         "P10_1103400__fresh_common__1105104__X17P","P10_1091213__fresh_service__1092401__Z17P",
         "P10_1114203__fresh_phase__1116104__X17P","P10_1114229__fresh_phase__1116104__X17C",
         "P10_1114229__fresh_phase__1116104__X17P","P10_1129300__fresh_corner__1129701__X17C",
         "DeviceRight__same_m3__1105201__Z17","DeviceRight__same_m3__1105201__X17",
         "P10_1091215__fresh_service__1092401__Z34","P10_1091215__fresh_service__1092401__Z17",
         "P10_1103400__fresh_common__1105101__X17","P10_1103400__fresh_common__1105101__X34",
         "P9__check_p3__1065101__Z17","DeviceRight__blank_40__1065101__V17",
         "P10_1091200__fresh_service__1092401__V17","P10_1091200__fresh_service__1092401__Z17",
         "P9__rolling_mount__1053901__I17","P9__rolling_mount__1053901__V17",
         "T7A__crawl_m3__1078201__D17","T7A__crawl_m3__1078201__V17","P3__crawl_zero__1078201__D17",
         "DeviceRight__rolling_mount__1053901__Z17","P10_1045603__fresh_axis__1046705__V17",
         "P10_1045603__fresh_axis__1046705__V34",
         "DeviceRight__look_right__1046801__V17","DeviceRight__look_right__1046801__L34",
         "P10_1024120__sweep_unknown__1026503__K17","P10_1024120__sweep_unknown__1026503__K34",
         "P10_1024102__sweep_unknown__1026501__R34","P10_1024102__sweep_unknown__1026501__R",
         "P1__rolling__1026301__R","P3__rolling__1026301__G","P9__rolling__1026301__R",
         "P1__sweep_reverse__1026301__R","P3__sweep_map__1026303__R","T7A__sweep_120__1026305__R",
         "P3__sweep_140__1026304__R","P3__unknown_mount__994101__JC","P10_978119__critical__994101__K",
         "P10_1009128__ahead__1010704__K","P10_998000__check_yaw__1000801__J","P10_998000__check_map__1000802__J")
        rows=[]
        evidence=[]
        from direction_replay import evaluate
        for tag in source:
            blob,row=extract(tag)
            rows.append(row)
            j=registered()[tag]
            if j["method"] in SAMPLERS:continue
            if j["profile"] not in ("rolling_mount","crawl_m3","crawl_zero","check_p3","blank_40","fresh_service","same_m3","fresh_common"):continue
            with np.load(io.BytesIO(blob),allow_pickle=False) as z:report,_=evaluate(dict(z))
            sc,meta,metrics,_=unpack(VIRTUAL/tag)
            key={"D17":"distance","I17":"short"}.get(j["method"])
            if key:
                expected=meta.get("direction_check",{}).get("first_alarm")
                assert report[key]["first_alarm"]==expected
                if expected:assert abs(expected["time_s"]-metrics["abort_at_s"])<1.e-8
            evidence.append(dict(tag=tag,checked=key,short_s=(report["short"]["first_alarm"] or {}).get("time_s"),
                 distance_s=(report["distance"]["first_alarm"] or {}).get("time_s"),notes=report["distance"]["interpretation"]))
        table(sp.W/"evidence"/"direction_replay.csv",evidence)
        table(sp.W/"evidence"/"public_replay.csv",rows)
        print(len(rows),sum(x["ticks"] for x in rows),max(x["peak_component_error"] for x in rows))
    elif a.tag and a.out:
        blob,check=extract(a.tag)
        with a.out.open("xb") as f:f.write(blob)
        print(check)
    else:p.error("use TAG --out FILE or --check")
