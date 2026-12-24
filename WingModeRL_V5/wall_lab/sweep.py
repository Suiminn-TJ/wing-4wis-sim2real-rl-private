"""Causal sweep correction. The inputs are quantised ranges, acquisition times,
synchronised body twists and the known rigid sensor transform. No map or reference pose.
"""
from collections import deque
import math
import numpy as np
from walls import RAYS,BEAM,DT
from surface import SurfaceFusion

STEPS=5
TICKS=np.arange(STEPS+1)

def phases(direction):
    if direction not in (1,-1):raise ValueError("scan direction")
    return ((direction*np.arange(RAYS))%RAYS)*(STEPS/RAYS)

def relative_motion(twists):
    """Return displacements of beam origins in the body frame of the first ray."""
    if len(twists)!=STEPS+1:raise ValueError("twist coverage")
    w=np.asarray(twists,float)
    if w.shape!=(STEPS+1,3) or not np.isfinite(w).all():raise ValueError("invalid twists")
    yaw=np.r_[0.,np.cumsum(.5*DT*(w[:-1,2]+w[1:,2]))]
    v=(w[:,0]+1j*w[:,1])*np.exp(1j*yaw)
    return np.r_[0j,np.cumsum(.5*DT*(v[:-1]+v[1:]))],yaw

def corrected_points(units,twists,phase,mount=0.,offset=0j):
    z,a=relative_motion(twists)
    theta=np.interp(phase,TICKS,a)
    turn=np.exp(1j*theta)
    # The scanner centre describes an arc even during a pure body pivot.
    centre=np.interp(phase,TICKS,z)+(turn-1.)*offset
    points=turn*(.002*units)*BEAM+centre*np.exp(-1j*mount)
    return np.where(units>0,points,0j)

def bin_first(points):
    """Keep only the nearest observed return in each polar cell. Do not fill missing cells."""
    cloud=points[points!=0j]
    cells=np.rint(np.angle(cloud)*(RAYS/(2*math.pi))).astype(int)%RAYS
    distance=np.rint(abs(cloud)*500).astype(int)
    admitted=(distance>0)&(distance<65536)
    target=np.full(RAYS,65536,int)
    np.minimum.at(target,cells[admitted],distance[admitted])
    return np.where(target==65536,0,target).astype(np.uint16)

class TimedFusion(SurfaceFusion):
    def __init__(self,*args,deskew=False,direction=1,**kwargs):
        super().__init__(*args,**kwargs)
        self.history=deque(maxlen=11)
        self.phase=phases(direction)
        self.deskew=deskew
        self.coverage=[]

    def step(self,tick,stamp,xy,yaw,v,w,valid,packet=None):
        self.history.append((tick,(v.real,v.imag,w),valid))
        if packet is not None:
            start,raw=packet
            # The frame is always dated by its first ray, even after correction.
            if self.deskew:
                prior=[item for item in self.history if start<=item[0]<=start+STEPS]
                if ([item[0] for item in prior]!=list(range(start,start+STEPS+1)) or
                    any(not item[2] for item in prior) or tick-start>10):
                    packet=None
                else:
                    try:
                        pts=corrected_points(raw,[x[1] for x in prior],self.phase,self.mount,self.offset)
                        packet=(start,bin_first(pts))
                    except ValueError:packet=None
            self.coverage.append([tick,start,np.count_nonzero(raw),np.count_nonzero(packet[1]) if packet else 0])
        return super().step(tick,stamp,xy,yaw,v,w,valid,packet)
