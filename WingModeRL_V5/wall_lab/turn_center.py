"""Keep the center of an in-place turn on the marked point using public position and yaw.
The angular command, including directed half and full rotations, remains identical.
"""
from contextlib import contextmanager
import math
from unittest.mock import patch
import numpy as np
import v5_control as v

OPTIONS=("auto","all")
APPROACH=.014
RADIUS=.03
RATE=4.              # exponential centering per radian of accumulated turn
MAX_GAIN=2.

def velocity(error,heading,omega):
    # Omit a fixed low-speed correction near the pivot. Its direction can dominate
    # the rotational wheel velocity when the commanded angular rate becomes small.
    dist=math.hypot(*error)
    yaw=abs(omega)
    k=min(MAX_GAIN,RATE*yaw,RADIUS*yaw/max(dist,1.e-12))
    c,s=math.cos(heading),math.sin(heading)
    return np.array([c*error[0]+s*error[1],c*error[1]-s*error[0]])*k

def enabled(leg,mode):
    return leg["spin"] and (mode=="all" or not leg["hard"] and not leg["directed"])

@contextmanager
def apply(mode):
    if mode not in OPTIONS:raise ValueError(mode)
    original=v.Tracker.command
    records=[]
    def command(self,public,action):
        u=original(self,public,action)
        i=self.exe.interval
        e=self.edges[i]
        if action!=v.OMNI or not public.valid or not enabled(e,mode):return u
        delta=np.asarray(e["x1"])-public.pose[:2]
        # Retain full recapture authority if the input is outside normal pivot tracking.
        if math.hypot(*delta)>=APPROACH:return u
        out=u.copy()
        out[:2]=velocity(delta,public.pose[2],u[2])
        records.append((len(self.reference_log)-1,i,*delta,public.pose[2],*u,*out))
        return out
    with patch.object(v.Tracker,"command",command):yield records

def verify(sc,t,mode):
    a=t["turn_xy"]
    assert a.shape[1:]==(11,) and np.all(np.isfinite(a)) and np.all(np.diff(a[:,0])>0)
    if not len(a):return dict(center_ticks=0,center_changed=0,center_mandatory=0)
    ref=a[:,0].astype(int)
    edges=a[:,1].astype(int)
    np.testing.assert_array_equal(t["tracking"][ref,0],edges)
    np.testing.assert_array_equal(a[:,7],a[:,10])
    assert all(enabled(sc["legs"][k],mode) for k in set(edges))
    p=t["control_pose"][ref]
    xy=np.array([e["x1"] for e in sc["legs"]])[edges]-p[:,:2]
    np.testing.assert_allclose(a[:,2:4],xy,rtol=0,atol=1.e-12)
    np.testing.assert_allclose(a[:,4],p[:,2],rtol=0,atol=1.e-12)
    norm=np.linalg.norm(xy,axis=1)
    req=np.linalg.norm(a[:,8:10],axis=1)
    w=abs(a[:,10])
    assert (norm<APPROACH+1.e-10).all() and (req<=RADIUS*w+1.e-10).all()
    np.testing.assert_allclose(req,np.minimum(np.minimum(MAX_GAIN,RATE*w)*norm,RADIUS*w),atol=1.e-10,rtol=0)
    disp=(a[:,8]+1j*a[:,9])*np.exp(1j*p[:,2])
    dot=(xy[:,0]+1j*xy[:,1]).conj()*disp
    assert np.all(abs(dot.imag)<1.e-10) and np.all(dot.real>=-1.e-10)
    required=np.array([not enabled(e,"auto") for e in sc["legs"]])[edges]
    return dict(center_ticks=int(len(ref)),center_changed=int((np.linalg.norm(a[:,5:7]-a[:,8:10],axis=1)>1.e-9).sum()),
                center_mandatory=int(required.sum()))
