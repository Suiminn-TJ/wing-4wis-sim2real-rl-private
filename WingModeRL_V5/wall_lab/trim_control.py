"""Low-speed correction in path coordinates, downstream of the stock public tracker.
Only unconstrained, rotating translations. No changes to mission sampling or the SDK.
"""
from contextlib import contextmanager
import math
from unittest.mock import patch
import numpy as np
import v5_run
from v5_control import Tracker,OMNI,YAW_RATE,YAW_ACC,sat
from walls import DT,DEG

MODES=("side","both")
COLUMNS=("leg","valid","action","body_yaw","previous_w","vx","vy","omega",
         "corrected_vx","corrected_vy","corrected_w","lateral_gain","heading_gain")
def ramp(x):
    a=max(0.,min(1.,x))
    return a*a*(3.-2.*a)

def attenuate(edges,tr,heading,old_w,u,mode):
    """Preserve along speed and yaw feedforward. Return smoothly to full gains outside
    an inner tracking band, above crawling speed, and before a stop or required heading.
    """
    k,r,lat,ref,err,slope=tr
    i=int(k)
    e=edges[i]
    if e["hard"] or e["spin"] or abs(e["theta1"]-e["theta0"])<1.e-8:
        return u,1.,1.
    a=e["tangent"]-heading
    c,s=math.cos(a),math.sin(a)
    vx,vy,w=u
    v=c*vx+s*vy
    side=c*vy-s*vx
    gateway=not e["stop"] and edges[i+1]["hard"]
    left=e["L"]-r
    before=.2 if gateway else .06
    band=ramp((left-before)/.08)*ramp((.15-v)/.12)*ramp(v/.012)
    if band==0.:return u,1.,1.
    # At most 80% attenuation and only for small errors. The lateral correction
    # goes back to 100% by 8 mm, yaw by 1.5 degrees. No memory or integral state.
    ky=1.-.8*band*(1.-ramp(abs(lat)/.008))
    kw=1.-.8*band*(1.-ramp(abs(err)/(1.5*DEG))) if mode=="both" else 1.
    if ky==kw==1.:return u,1.,1.
    side*=ky
    if kw<1.:
        target=sat(v*slope+3.*err*kw,YAW_RATE)
        w=old_w+sat(target-old_w,YAW_ACC*DT)
    return np.array((c*v-s*side,s*v+c*side,w)),ky,kw

@contextmanager
def apply(mode):
    if mode not in MODES:raise ValueError(mode)
    log=[]
    class LowSpeed(Tracker):
        def command(self,public,action):
            old=self.w
            before=super().command(public,action)
            i=self.exe.interval
            a=public.pose[2]
            if action==OMNI and public.valid:
                after,ky,kw=attenuate(self.edges,self.reference_log[-1],a,old,before,mode)
                self.w=after[2]
            else:after,ky,kw=before,1.,1.
            log.append((i,public.valid,action,a,old,*before,*after,ky,kw))
            return after
    with patch.object(v5_run,"Tracker",LowSpeed):yield log

def check(scene,tape,mode):
    """Repeat the complete correction with the logged public inputs and original requests."""
    edges=scene["legs"]
    x=tape["trim_commands"]
    tr=tape["tracking"]
    assert len(x)==len(tr) and x.shape[1]==len(COLUMNS)
    assert np.isfinite(x).all()
    np.testing.assert_array_equal(x[:,0],tr[:,0])
    np.testing.assert_allclose(x[:,3],tape["control_pose"][:,2],atol=1.e-9,rtol=0)
    count=0
    for row,q in zip(x,tr):
        k,valid,action,yaw,old=row[:5]
        u,v=row[5:8],row[8:11]
        if action==OMNI and valid:
            z,ky,kw=attenuate(edges,q,yaw,old,u,mode)
        else:z,ky,kw=u,1.,1.
        assert max(abs(z-v))<1.e-10 and max(abs(row[-2:]-[ky,kw]))<1.e-10
        if ky<1. or kw<1.:
            count+=1
            e=edges[int(k)]
            assert not e["hard"] and not e["spin"] and e["L"]-q[1]>.06
            assert action==OMNI and valid
            assert abs(v[2]-old)<=YAW_ACC*DT+1e-9 and abs(v[2])<=YAW_RATE+1.e-9
            assert math.hypot(*v[:2])<=math.hypot(*u[:2])+1.e-9
            a=e["tangent"]-yaw
            assert abs(math.cos(a)*(v[0]-u[0])+math.sin(a)*(v[1]-u[1]))<1.e-10
    return dict(replayed=len(x),modified=count,delta_xy_mmps=float(1000*np.linalg.norm(x[:,5:7]-x[:,8:10],axis=1).max()),
                delta_w_degps=float(np.degrees(abs(x[:,7]-x[:,10])).max()))
