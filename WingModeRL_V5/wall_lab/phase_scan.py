"""Availability-only sampling of measured chords. No map, target, predicted angle or truth in the sampler."""
import numpy as np
from unittest.mock import patch
import walls
import surface
from walls import RAYS, LEFT, MID, RIGHT
from surface import SurfaceMap

# Group the three possible starting beams around each of the original 240 starts.
# Each of 3 fixed angular spans retains at most one chord per group.
SLOTS=np.stack([LEFT,MID,RIGHT])
NEIGHBORS=tuple((SLOTS+d)%RAYS for d in (1,-1))

def choose(ranges):
    """Preserve every complete triple. Shift a missing triple together by one real bin, at most once."""
    live=np.isfinite(ranges)&(ranges>.05)
    out=SLOTS.copy()
    todo=~live[SLOTS].all(axis=0)
    for alt in NEIGHBORS:
        take=todo&live[alt].all(axis=0)&(alt[1]//60==MID//60)
        out[:,take]=alt[:,take]
        todo[take]=False
    return out

def scarce(fit,p):
    return fit.reason=="missing" or (
        fit.reason=="ambiguous" and fit.coherence>=p.concentration and
        (fit.support<p.min_support or fit.sectors<p.min_coverage))

class PhaseMap(SurfaceMap):
    """Use an alternate only on scarce evidence and only if it directly matches surveyed walls."""
    def __init__(self,grid):
        super().__init__(grid)
        self.tests=[]

    def infer(self,ranges,xy,yaw,mount_rad=0.,sensor_offset=0j):
        original=super().infer(ranges,xy,yaw,mount_rad,sensor_offset)
        if not scarce(original,self.p):return original
        left,mid,right=choose(ranges)
        shifted=left!=LEFT
        # Preserve the exact line-continuity, dispersion, residual, angular and map gates.
        # The phase shift does not change angular span. Restore all module indices on exit.
        with patch.multiple(surface,LEFT=left,MID=mid,RIGHT=right):
            ids,total=surface.supported(ranges,self.p)
        added=int(shifted[ids].sum())
        before=self.counts[-1][1]
        assert len(ids)==before+added
        with patch.multiple(walls,LEFT=left[ids],MID=mid[ids],RIGHT=right[ids]):
            revised=self.grid.infer(ranges,xy,yaw,mount_rad,sensor_offset)
        take=bool(added and revised.ok and revised.reason=="valid")
        self.tests.append([len(self.counts)-1,before,int(shifted.sum()),added,
            int(original.reason=="ambiguous"),revised.support,revised.sectors,revised.nx+revised.ny,int(take)])
        if not take:return original
        assert revised.support>=self.p.min_support and revised.sectors>=self.p.min_coverage
        old,kept=self.counts[-1]
        self.total+=total-old
        self.rejected+=total-len(ids)-(old-kept)
        self.counts[-1]=[total,len(ids)]
        return revised

COLUMNS=("tick","kept_base","shifted","kept_extra","ambiguous","support","sectors","on_map","resampled")

def tape(grid):
    return np.asarray(grid.tests,dtype=np.int32).reshape((-1,len(COLUMNS)))
