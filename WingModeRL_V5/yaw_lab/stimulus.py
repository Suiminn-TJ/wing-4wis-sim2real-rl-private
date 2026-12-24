"""Isolated changes to the simulated *sensor* only. The adapters in drive.py cannot see this module."""
from contextlib import contextmanager
from dataclasses import replace
from unittest.mock import patch
import math
import numpy as np
from sensing import Reports
from wing_mj.v3.route import wrap

@contextmanager
def inject(stim):
    """External yaw mounting error, slow varying bias, independent slip-like or common-frame errors."""
    if not stim:
        yield
        return
    measure=Reports.measurement
    def observe(device,env,row,original):
        p=measure(device,env,row,original)
        dt=row.t-env.clock_origin
        angle=math.radians(stim["deg"])
        kind=stim["kind"]
        if kind=="decay":
            angle*=max(0.,1.-max(0.,dt-6.)/10.)
        elif kind=="jump":
            angle*=1. if dt<9. else -1.
        pos=p.pose.copy()
        if kind=="rotated_map":
            # A common error of the whole pose frame. Not identifiable by comparing
            # map displacement and wheel-derived direction. Rotation about start vertex.
            r=env.fixture.knots[0,:2]
            c,s=math.cos(angle),math.sin(angle)
            pos[:2]=r+np.array([[c,-s],[s,c]])@(pos[:2]-r)
        if kind not in ("constant","decay","jump","rotated_map"):
            raise ValueError("Unknown stimulus")
        pos[2]=wrap(pos[2]+angle)
        return replace(p,pose=pos)
    with patch.object(Reports,"measurement",observe):yield
