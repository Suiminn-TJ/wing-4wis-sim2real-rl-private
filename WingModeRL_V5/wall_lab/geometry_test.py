"""Trace the wall-direction fit. This analysis never changes the original estimator."""
from collections import Counter
import math
import numpy as np
from common import table
from replay_wall import VIRTUAL,unpack
from walls import BEAM,STEP,LEFT,RIGHT,MID,Parameters,DEG,RAYS
from wall_filter import WHY
from plan_wall import E
P=Parameters()

def chord_profile(units):
    good=units>25
    pts=units*.002*BEAM
    q=good[LEFT]&good[MID]&good[RIGHT]
    d=pts[RIGHT]-pts[LEFT]
    length=np.abs(d)
    h=(pts[MID]-pts[LEFT])*d.conj()
    keep=q&(length>P.chord_min)&(length<P.chord_max)&(abs(h.imag)<P.line_error*length)&(h.real>.04*length**2)&(h.real<.96*length**2)
    ids=np.where(keep)[0]
    if len(ids)==0:return {}
    d=d[ids]
    length=length[ids]
    dirs=d/length
    w=length**2
    avg=w@(dirs**4)/w.sum()
    ang=abs(.25*np.angle((dirs**4)*avg.conjugate()))/DEG
    # Assess every observed intermediate ray against the candidate infinite line.
    ix=np.arange(1,56)[None,:]
    pos=(LEFT[ids,None]+ix)%RAYS
    valid=(ix < ((RIGHT[ids]-LEFT[ids])%RAYS)[:,None])&good[pos]
    err=np.abs(((pts[pos]-pts[LEFT[ids,None]])*dirs[:,None].conj()).imag)
    n=valid.sum(axis=1)
    covered=(valid&(err<=P.line_error)).sum(axis=1)
    robust=(n>=6)&(covered>=.8*n)
    values=(dirs**4)
    a=w[robust]@values[robust]/w[robust].sum() if robust.any() else 0j
    out=(ang*DEG>P.inlier_angle)
    return dict(chords=len(w),cross_reject=int((~robust).sum()),consistency=abs(avg),after=abs(a),
       share_rejected=w[~robust].sum()/w.sum(),outlier_count=int(out.sum()),max_outlier_deg=float(np.max(ang)),
       outlier_rule=int((out&~robust).sum()),inlier_retained=int((~out&robust).sum()),
       max_outlier_residual_mm=1000*np.max(np.where(valid[out],err[out],0.)) if out.any() else None)

if __name__=="__main__":
    rows=[]
    for name in ["P10_957409__blocked__991402__H","P10_957409__blocked__991405__H","P10_936503__blocked__986103__H",
                 "P1__jump__986101__H","P9__typical__994101__H"]:
        _,row,z,t=unpack(VIRTUAL/name)
        report=t["wall_log"]
        for tick,units in zip(t["ray_tick"],t["ray_units"]):
            why=WHY[int(report[tick,14])]
            x=chord_profile(units)
            if not x:continue
            assert abs(x["consistency"]-report[tick,17])<1.e-8
            assert x["chords"]-x["outlier_count"]==int(report[tick,15])
            rows.append(dict(tag=name,time=tick*.02,reason=why,**x))
    table(E/"chords.csv",rows)
    for why,cnt in Counter(x["reason"] for x in rows).items():
        part=[r for r in rows if r["reason"]==why]
        print(why,cnt,"below after",sum(r["after"]<P.concentration for r in part),
            "min pre/post",min(r["consistency"] for r in part),min(r["after"] for r in part))
    for r in rows:
        if r["tag"].startswith("P10_957409__blocked__991402") and 43.69<r["time"]<43.81:print(r)
