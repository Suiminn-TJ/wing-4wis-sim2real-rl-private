"""Independent 1 ms swept 2-D distances through release, supplementary to the native shield."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import numpy as np
from common import load,write,sha,table
from compare import read
from geometry import separations
from v5_exam import series

def envelope(sc,t,cut,onset=None):
    tt,q=series(t)
    assert len(tt)==len(t["exam_delta_1e7"])+1
    if onset is None:onset=cut
    start=int(round(onset*1000))
    index=int(round(cut*1000))-start
    assert 0<=start<len(q) and 0<=index<len(q)-start
    pts=q[start:]
    hull,disks=separations(pts,sc["world"])
    # Wheel discs enclose all steering orientations. The independent 2-D hull encloses these discs.
    nearest=np.minimum(hull,disks)*1000
    center=pts[:,:2]-pts[0,:2]
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pts[:,:2],axis=0),axis=1))]
    step=int(nearest.argmin())
    return dict(onset_clearance_mm=nearest[0],trigger_clearance_mm=nearest[index],
       smallest_hull_mm=1000*min(hull),smallest_wheel_envelope_mm=1000*min(disks),
       min_post_onset_mm=nearest[step],min_post_trigger_mm=min(nearest[index:]),time_min_s=tt[start+step],
       clearance_loss_mm=nearest[0]-nearest[step],loss_after_trigger_mm=nearest[index]-min(nearest[index:]),
       max_displacement_mm=1000*max(np.linalg.norm(center,axis=1)),
       max_post_displacement_mm=1000*max(np.linalg.norm(center[index:]-center[index],axis=1)),
       distance_to_trigger_mm=1000*arc[index],total_arc_mm=1000*arc[-1],post_arc_mm=1000*(arc[-1]-arc[index]),
       max_heading_excursion_deg=np.degrees(np.abs(pts[:,2]-pts[0,2]).max()),
       measured_intervals=len(pts)-1)

def one(r):
    from replay_wall import unpack,VIRTUAL
    sc,row,z,t=unpack(VIRTUAL/r["tag"])
    assert z["abort_reason"] and z["abort_at_s"] is not None
    span=envelope(sc,t,z["abort_at_s"])
    assert abs(span["max_post_displacement_mm"]-r["post_trigger_mm"])<.00001
    return dict(tag=r["tag"],profile=r["profile"],scene=r["scene"],method=r["method"],reason=r["reason"],
                stopped=r["confirmed_end"],t_s=z["abort_at_s"],**span)

def main(args):
    from insights import DEST
    ref=load(DEST/"stop_check.json")
    assert sha(DEST/"stops.csv")==ref["sha"]
    rows=read(DEST/"stops.csv")
    with ProcessPoolExecutor(args.workers) as pool:items=list(pool.map(one,rows))
    assert len(items)==ref["all_rows"]
    table(DEST/"envelopes.csv",items)
    stats={"n":len(rows),"sha":sha(DEST/"envelopes.csv"),"scope":"From abort tick through end of record, no claim before abort. Original shield and native geometry remain authoritative."}
    for name,fn in (("min_post_trigger_mm",min),("smallest_wheel_envelope_mm",min),
                    ("loss_after_trigger_mm",max),("max_post_displacement_mm",max),("post_arc_mm",max)):
        x=fn(items,key=lambda row:row[name])
        stats[name]=x
        print(name,x[name],x["tag"])
    write(DEST/"brake_summary.json",stats)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,choices=range(1,9),default=4)
    main(p.parse_args())
