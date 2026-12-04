"""Stateful online SE(2) policy interface independent of fixture and waypoint labels."""

import numpy as np

from wing_mj.v3.route import body, wrap

from .control import CRUISE, HOLD, OMNI, TURN_RADIUS, action_mask, legal_action, narrow_turn_exits, terminal_corridor, twist
from .observation import ADVANCE_M, advance_leg, observation
from .route import Fixture
from .shield import PredictiveShield, SensorReceipt, narrow_entry


class ChassisPolicyABI:
    def __init__(self, reference, deck, obstacles=(), *, center_terminal=True):
        knots = np.array(reference, dtype=float, copy=True)
        if knots.ndim != 2 or knots.shape[1] != 3 or len(knots) < 2 or not np.isfinite(knots).all():
            raise ValueError("expected a finite sequence of SE(2) samples")
        knots[:, 2] = np.unwrap(knots[:, 2])
        distinct = np.r_[True, np.max(np.abs(np.diff(knots, axis=0)), axis=1) > 1.e-10]
        knots = knots[distinct]
        if len(knots) < 2:
            raise ValueError("reference cannot be a stationary duplicate")
        edges = np.array(deck, dtype=float, copy=True)
        polygons = tuple(np.array(p, dtype=float, copy=True) for p in obstacles)
        if (edges.ndim != 3 or edges.shape[1:] != (2, 2) or len(edges) < 3 or
                not np.isfinite(edges).all() or any(p.ndim != 2 or p.shape[1] != 2 or
                len(p) < 3 or not np.isfinite(p).all() for p in polygons)):
            raise ValueError("a finite support envelope and closed obstacle polygons are required")
        # Fixture's numerical geometry helpers use neither field as a control input.
        self.route = Fixture("", 0, knots, edges, polygons)
        self.interval = 0
        self.terminal_margin = terminal_corridor(self.route) if center_terminal else None
        self.turn_exit_margins = narrow_turn_exits(self.route)
        self.shield = PredictiveShield(self.clearance,
                                       refine_close=narrow_entry(self.route) or bool(self.turn_exit_margins))

    @property
    def terminal(self):
        return self.interval == len(self.route.deltas) - 1

    @property
    def centering_margin(self):
        return self.terminal_margin if self.terminal else self.turn_exit_margins.get(self.interval)

    @property
    def centering(self):
        return self.centering_margin is not None

    def update(self, public):
        if public.valid and np.isfinite(public.pose).all():
            active=self.interval
            tolerance=ADVANCE_M
            if not self.terminal and self.route.travel[active] and self.route.travel[active+1]:
                end=self.route.knots[active+1]
                lateral=body(public.pose[:2]-end[:2],self.route.tangent[active])[1]
                if abs(lateral)<=.016 and abs(wrap(public.pose[2]-end[2]))<=.045:
                    tolerance=.041
            self.interval=advance_leg(self.route,public.pose,active,tolerance=tolerance)

    def actor(self, public, history):
        return observation(self.route, public, self.interval, history)

    def mask(self, public):
        return action_mask(self.route, public, self.interval, corridor_margin=self.centering_margin)

    def authorize(self, public, action, *, hold_if_masked=False, planned_cruise=False):
        mask = self.mask(public)
        if self.centering and mask[OMNI]:
            return OMNI
        if (action == CRUISE and planned_cruise and public.valid
                and np.isfinite(np.r_[public.pose,public.twist,public.angles,public.rpm]).all()
                and self.clearance(public.pose) >= self.shield.gap):
            return CRUISE
        if hold_if_masked and not mask[action]:
            return HOLD
        return legal_action(mask, action)

    def bound_maneuver(self, command):
        # Mode 1 can follow a reversible steering arc when direct reference
        # tracking is geometrically unavailable. The caller still owes the
        # same stopping sweep as every other velocity source.
        vx,vy,yaw = command
        if not np.isfinite(command).all() or abs(vy)>1.e-8:
            return np.zeros(3)
        limit = abs(vx)/TURN_RADIUS
        return np.array((vx,0.,np.clip(yaw,-limit,limit)))

    @staticmethod
    def _inside(point, edges):
        a,b = edges[:,0],edges[:,1]
        crossing = (a[:,1] > point[1]) != (b[:,1] > point[1])
        a,b = a[crossing],b[crossing]
        right = a[:,0]+(point[1]-a[:,1])*(b[:,0]-a[:,0])/(b[:,1]-a[:,1]) > point[0]
        return bool(np.count_nonzero(right)%2)

    def clearance(self, pose):
        if not self._inside(pose[:2],self.route.deck):
            return -1.
        if any(self._inside(pose[:2],np.stack((p,np.roll(p,-1,axis=0)),axis=1))
               for p in self.route.obstacles):
            return -1.
        return self.route.clearance(pose)

    def command(self, public, action, *, observed_s, now, gap_m=None, maneuver=None):
        route = self.route
        if action == HOLD or not public.valid or not np.isfinite(public.pose).all():
            return np.zeros(3)
        if maneuver is not None and action == CRUISE and not self.centering:
            desired = self.bound_maneuver(maneuver(route, public, self.interval))
        else:
            desired = twist(route, public, self.interval, action, corridor_margin=self.centering_margin)
        gap = self.clearance(public.pose) if gap_m is None else gap_m
        return self.limit_twist(public, desired, observed_s=observed_s, now=now, gap_m=gap)

    def limit_twist(self, public, desired, *, observed_s, now, gap_m=None):
        gap = self.clearance(public.pose) if gap_m is None else gap_m
        return self.shield.limit(public,desired,SensorReceipt(observed_s,now,gap))
