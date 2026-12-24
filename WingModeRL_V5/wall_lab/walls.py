"""Local observations against existing surveyed orthogonal walls. No simulator API."""
from dataclasses import dataclass
import cmath
import math
import numpy as np

DEG=math.pi/180
DT=.020
RAYS=720
BEAM=np.exp(2j*math.pi*np.arange(RAYS)/RAYS)
# Chords of 8, 16 and 28 degrees. Overlapping chords are correlated.
STEP=np.array([16,32,56])[:,None]
LEFT=np.broadcast_to(np.arange(0,RAYS,3)[None,:],(len(STEP),RAYS//3)).ravel()
RIGHT=((LEFT.reshape(len(STEP),-1)+STEP)%RAYS).ravel()
MID=((LEFT.reshape(len(STEP),-1)+STEP//2)%RAYS).ravel()

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def phase4(a):
    return .25*wrap(4*a)

@dataclass(frozen=True)
class Parameters:
    angular_gate:float=9*DEG
    innovation_gate:float=3*DEG
    chord_min:float=.145
    chord_max:float=.91
    line_error:float=.012
    inlier_angle:float=4.5*DEG
    min_support:int=16
    min_coverage:int=3
    concentration:float=.87
    map_radius:float=.085
    residual_gate:float=.018
    yaw_gain:float=.56
    xy_gain:float=.55
    stale:float=.20000001
    frame_min_m:float=.45
    frame_max_rad:float=9*DEG
    field_check_m:float=.065
    max_unmapped_path_m:float=1.20
    max_unmapped_s:float=10.
    max_line_innovation_rad:float=1.*DEG
    overlap_m:float=.030
    common_beams:int=36

@dataclass
class Fix:
    ok:bool=False
    reason:str="insufficient"
    heading:float=0.
    support:int=0
    sectors:int=0
    coherence:float=0.
    spread:float=0.
    nx:int=0
    ny:int=0
    rx:float=0.
    ry:float=0.
    dx:float=0.
    dy:float=0.

class WallMap:
    """Surveyed walls only. No path, target angles, movable obstacles or vehicle poses."""
    def __init__(self,segments,params=Parameters()):
        self.p=params
        segments=np.array(segments,dtype=float,copy=True)
        if segments.ndim!=3 or segments.shape[1:]!=(2,2) or not np.isfinite(segments).all():
            raise ValueError("invalid surveyed wall segments")
        z=segments[:,:,0]+1j*segments[:,:,1]
        e=z[:,1]-z[:,0]
        if not len(e) or np.any(abs(e)<1e-7):raise ValueError("empty or degenerate wall")
        axes=np.sum(abs(e)*(e/abs(e))**4)
        if abs(axes)<.995*np.sum(abs(e)):raise ValueError("survey has no consistent orthogonal grid")
        self.axis=cmath.phase(axes)/4
        self.rot=cmath.rect(1.,-self.axis)
        walls=z*self.rot
        e*=self.rot
        self.groups=[]
        for x,y,f in [(walls.real,walls.imag,abs(e.real)<1e-6),(walls.imag,walls.real,abs(e.imag)<1e-6)]:
            self.groups.append((x[f,0],np.min(y[f],axis=1),np.max(y[f],axis=1)))
        if sum(len(g[0]) for g in self.groups)!=len(z):raise ValueError("walls not on grid")

    def offset(self,points,coords):
        """Translation residual on an observable normal, bounded by finite wall segments."""
        wall,lo,hi=coords
        if not len(wall) or len(points)<5:return 0.,0.,0
        a=points.real[:,None]
        b=points.imag[:,None]
        residual=wall-a
        valid=(b>=lo-.004)&(b<=hi+.004)
        idx=np.argmin(np.where(valid,abs(residual),1e6),axis=1)
        ii=np.arange(len(idx))
        sample=residual[ii,idx]
        use=valid[ii,idx]&(abs(sample)<self.p.map_radius)
        sample=sample[use]
        if len(sample)<5:return 0.,0.,0
        center=np.median(sample)
        selected=abs(sample-center)<self.p.residual_gate
        if selected.sum()<5 or np.ptp(points.imag[use][selected])<.095:return 0.,0.,0
        sample=sample[selected]
        return float(np.median(sample)),float(np.std(sample)),len(sample)

    def infer(self,ranges,xy,yaw,mount_rad=0.,sensor_offset=0j):
        """Estimate heading modulo 90 degrees and compare midpoints to known wall faces."""
        p=self.p
        if np.shape(ranges)!=(RAYS,) or not all(math.isfinite(v) for v in (xy.real,xy.imag,yaw,mount_rad)):
            return Fix(reason="invalid")
        use=np.isfinite(ranges)&(ranges>.05)
        q=use[LEFT]&use[MID]&use[RIGHT]
        if q.sum()<p.min_support:return Fix(reason="missing")
        pts=np.where(use,ranges,0.)*BEAM
        a=pts[LEFT[q]]
        b=pts[RIGHT[q]]
        m=pts[MID[q]]
        d=b-a
        length=abs(d)
        h=(m-a)*d.conj()
        keep=((length>p.chord_min)&(length<p.chord_max)&(abs(h.imag)<p.line_error*length)&
              (h.real>.04*length**2)&(h.real<.96*length**2))
        if keep.sum()<p.min_support:return Fix(reason="short")
        length=length[keep]
        dirs=d[keep]/length
        fourth=dirs**4
        weights=length**2
        avg=weights@fourth/weights.sum()
        err=.25*np.angle(fourth*avg.conjugate())
        good=abs(err)<p.inlier_angle
        out=Fix(support=int(good.sum()),coherence=float(abs(avg)),
                sectors=int(len(np.unique(MID[q][keep][good]//60))))
        if out.support<p.min_support or out.sectors<p.min_coverage or out.coherence<p.concentration:
            out.reason="ambiguous"
            return out
        weights=weights[good]
        avg=weights@fourth[good]/weights.sum()
        out.spread=math.sqrt(float(weights@(.25*np.angle(fourth[good]*avg.conjugate()))**2/weights.sum()))
        out.heading=wrap(yaw+phase4(self.axis-.25*cmath.phase(avg)-mount_rad-yaw))
        if abs(wrap(out.heading-yaw))>p.angular_gate:
            out.reason="wrong_axis"
            return out
        sensor=cmath.rect(1.,out.heading+mount_rad)*self.rot
        origin=(xy+sensor_offset*cmath.rect(1.,out.heading))*self.rot
        mid=origin+sensor*m[keep][good]
        normals=dirs[good]*sensor
        vertical=abs(normals.real)<abs(normals.imag)
        out.dx,out.rx,out.nx=self.offset(mid[vertical],self.groups[0])
        swapped=mid[~vertical]
        out.dy,out.ry,out.ny=self.offset(swapped.imag+1j*swapped.real,self.groups[1])
        if out.nx+out.ny<8:
            out.reason="no_wall"
            return out
        out.ok=True
        out.reason="valid"
        return out


def overlap(previous,old_xy,old_psi,current,xy,psi,settings):
    """Count occupied angular cells common to consecutive scans after odometry compensation.

    One previous frame is kept. A return must correspond in bearing and range in the new
    laser frame. Duplicate projections into the same angular cell count only once.
    """
    use=previous>0
    q=old_xy+cmath.rect(1.,old_psi)*(.002*previous[use])*BEAM[use]
    body=(q-xy)*cmath.rect(1.,-psi)
    b=np.rint(np.angle(body)*RAYS/(2*math.pi)).astype(int)%RAYS
    ok=(current[b]>0)&(np.abs(np.abs(body)-current[b]*.002)<settings.overlap_m)
    matched=np.unique(b[ok])
    return len(matched),len(np.unique(matched//60))
