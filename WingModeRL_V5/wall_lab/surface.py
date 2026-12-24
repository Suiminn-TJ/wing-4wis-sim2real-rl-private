"""Surface continuity test for a 720-ray local scan. No access to a scene, task or true pose."""
from unittest.mock import patch
import numpy as np
import walls
from walls import LEFT,RIGHT,MID,BEAM,RAYS
from wall_filter import Fusion

DEPTH=np.arange(1,56)[None,:]
SPAN=((RIGHT-LEFT)%RAYS)
MIN_CHECKED=6
FRACTION=.80

def supported(ranges,p):
    r=np.asarray(ranges)
    valid=np.isfinite(r)&(r>.05)
    q=valid[LEFT]&valid[MID]&valid[RIGHT]
    pts=np.where(valid,r,0.)*BEAM
    seg=pts[RIGHT]-pts[LEFT]
    length=abs(seg)
    h=(pts[MID]-pts[LEFT])*seg.conj()
    possible=q&(length>p.chord_min)&(length<p.chord_max)&(abs(h.imag)<p.line_error*length)
    ids=np.flatnonzero(possible&(h.real>.04*length**2)&(h.real<.96*length**2))
    if not len(ids):return ids,0
    span=SPAN[ids,None]
    idx=(LEFT[ids,None]+DEPTH)%RAYS
    # Do not count the midpoint a second time. A gap cannot provide support.
    use=(DEPTH<span)&(2*DEPTH!=span)&valid[idx]
    normal=(seg[ids]/length[ids]).conj()
    normal_error=np.abs(((pts[idx]-pts[LEFT[ids,None]])*normal[:,None]).imag)
    same=(normal_error<=p.line_error)&use
    n=use.sum(axis=1)
    left=(same&(2*DEPTH<span)).sum(axis=1)
    right=same.sum(axis=1)-left
    keep=(n>=MIN_CHECKED)&(left>=2)&(right>=2)&((left+right)>=FRACTION*n)
    return ids[keep],len(ids)

class SurfaceMap:
    """Remove unsupported endpoint pairs before the exact locked orientation and wall fit.

    Scoped beam indices are restored on exit. Like the upstream MuJoCo adapter, one trial
    runs per worker process. Do not share a worker thread across simulations.
    """
    def __init__(self,grid):
        self.grid=grid
        self.p,self.rot=grid.p,grid.rot
        self.total=0
        self.rejected=0
        self.counts=[]

    def infer(self,ranges,xy,yaw,mount_rad=0.,sensor_offset=0j):
        if np.shape(ranges)!=(RAYS,):
            return self.grid.infer(ranges,xy,yaw,mount_rad,sensor_offset)
        ids,n=supported(ranges,self.p)
        self.total+=n
        self.rejected+=n-len(ids)
        self.counts.append([n,len(ids)])
        # Only the original index set is narrowed. All old decision thresholds are still evaluated.
        with patch.multiple(walls,LEFT=LEFT[ids],MID=MID[ids],RIGHT=RIGHT[ids]):
            return self.grid.infer(ranges,xy,yaw,mount_rad,sensor_offset)

class SurfaceFusion(Fusion):
    def __init__(self,grid,variant="hybrid",**kwargs):
        super().__init__(SurfaceMap(grid),variant,**kwargs)

    def step(self,*args,**kwargs):
        before=len(self.map.counts)
        value=super().step(*args,**kwargs)
        if len(self.map.counts)==before:self.map.counts.append([0,0])
        return value
