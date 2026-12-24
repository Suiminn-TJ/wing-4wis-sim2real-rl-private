"""Sensor evidence and estimates only. No route, simulator, controller or actuator interface."""
from itertools import groupby
import math

import numpy as np
from walls import BEAM, LEFT, RIGHT, MID
from phase_scan import PhaseMap
from surface import supported
from wall_filter import Fusion, WHY
from sources import STEP, LIMIT
from timebase import scans, at_time, paired_correction


def angular_counts(units, p):
    """Extend the readout below the early exit at 16. Never passed to Fusion."""
    r = units.astype(float)*.002
    ids, total = supported(r, p)
    if not len(ids):
        return total, 0, 0, 0
    points = r*BEAM
    line = points[RIGHT[ids]]-points[LEFT[ids]]
    length = abs(line)
    direction = (line/length)**4
    weights = length**2
    average = weights@direction/weights.sum()
    good = abs(.25*np.angle(direction*average.conjugate())) < p.inlier_angle
    return total, len(ids), int(good.sum()), len(np.unique(MID[ids][good]//60))


def geometry(u, params):
    total, supported_n, chords, sectors = angular_counts(u, params)
    return dict(nonempty_bins=int((u != 0).sum()), candidates=total, continuous=supported_n,
                base_chords=chords, base_sectors=sectors, support_source="base_only",
                **gates(chords, sectors, params))


def gates(n, s, p):
    return dict(chords=n, sectors=s, coverage_pct=s*100/12, below_16=int(n < p.min_support),
                below_3=int(s < p.min_coverage), scarce=int(n < p.min_support or s < p.min_coverage))


class ObservedMap(PhaseMap):
    """Log the exact tested rule. Early exits have no published inlier counts."""
    def infer(self, *args, **kwargs):
        previous = len(self.tests)
        fix = super().infer(*args, **kwargs)
        trial = self.tests[-1] if len(self.tests) > previous else None
        self.observation = dict(wall_result=fix.reason, coherent=fix.coherence,
                                on_map_chords=fix.nx+fix.ny, neighbor_tried=int(trial is not None),
                                neighbor_taken=int(trial[-1]) if trial else 0,
                                proposed_extra=trial[3] if trial else None,
                                proposed_chords=trial[5] if trial else None,
                                proposed_sectors=trial[6] if trial else None)
        if fix.reason not in ("missing", "invalid", "short"):
            self.observation.update(gates(fix.support, fix.sectors, self.p),
                                    support_source="neighbor" if trial and trial[-1] else "base_tested")
        else:
            self.observation.update(support_source="early_exit_diagnostic")
        return fix


def measurement(clock, scan, mount, arm, params):
    k, i = clock.bins(scan)
    row = dict(first_ns=scan.stamp, recv_ns=scan.recv, first_tick=k, received_tick=i, n_input=scan.count,
               n_slice=len(scan.points), delay_ms=(scan.recv-scan.stamp)/1e6,
               observed_span_ms=(scan.end-scan.stamp)/1e6, decision_age_ms=(i-k)*STEP/1e6,
               quantization_ms=((i-k)*STEP-(scan.recv-scan.stamp))/1e6,
               submitted=0, used=0, signal=None, neighbor_tried=None, neighbor_taken=None)
    u, state = at_time(clock, scan, mount, arm)
    row["transform"] = state
    row["status"] = state
    if u is not None:
        row.update(geometry(u, params))
    if (i-k)*STEP > LIMIT and u is not None:
        row["status"] = "stale_scan"
        return row, None
    return row, u


def arriving(clock, stream, mount, arm, params, ledger):
    """One packet per control tick, newest acquisition wins. Preserve all other rows."""
    newest = -1
    for i, frames in groupby(stream, key=lambda f: clock.bins(f)[1]):
        winner = None
        for scan in frames:
            row, u = measurement(clock, scan, mount, arm, params)
            ledger.append(row)
            if u is None:
                continue
            k = row["first_tick"]
            if k <= newest:
                row["status"] = "duplicate_or_late"
                continue
            newest = k
            if winner:
                winner[0]["status"] = "superseded"
            winner = row, (k, u)
        if winner:
            yield i, *winner


def tick_row(clock, i):
    return dict(tick_ns=int(clock.ticks[i]), stamp_ns=int(clock.stamp[i]),
                raw_x_m=clock.pose[i, 0], raw_y_m=clock.pose[i, 1], raw_yaw_rad=clock.pose[i, 2],
                body_vx_mps=clock.twist[i, 0], body_vy_mps=clock.twist[i, 1], imu_wz_rad_s=clock.twist[i, 2],
                dlio_age_ms=(int(clock.ticks[i])-int(clock.stamp[i]))/1e6,
                imu_age_ms=clock.imu_age[i]/1e6,
                wheel_age_ms=clock.wheel_age[i]/1e6 if clock.wheel_age[i] >= 0 else None,
                wheel_spread_ms=clock.wheel_spread[i]/1e6 if clock.wheel_spread[i] >= 0 else None,
                wheel_residual_mps=float(clock.residual[i]) if clock.motion_ok[i] else None,
                fresh_pose=int(clock.pose_ok[i]), fresh_motion=int(clock.motion_ok[i]),
                new_pose=int(i == 0 or clock.stamp[i] != clock.stamp[i-1]),
                ready=0, wall_age_ms=None, dx_mm=None, dy_mm=None, dyaw_deg=None, norm_mm=None,
                corrected_x_m=None, corrected_y_m=None, corrected_yaw_rad=None)


def estimate(path, cfg, window, clock, wall, mount, arm, prior):
    grid = ObservedMap(wall)
    if grid.p.min_support != 16 or grid.p.min_coverage != 3 or round(grid.p.stale*1e9/1e6) != 200:
        raise RuntimeError("unexpected estimator gates")
    tracker = None if mount is None else Fusion(grid, "hybrid", mount_rad=mount, offset=arm)
    ledger, ticks = [], []
    incoming = arriving(clock, scans(path, cfg, window), prior if mount is None else mount, arm, grid.p, ledger)
    pending = next(incoming, None)
    fault = "no_qualified_mount" if tracker is None else ""
    for i in range(len(clock.ticks)):
        row = tick_row(clock, i)
        obs = packet = None
        if pending is not None and pending[0] == i:
            _, obs, packet = pending
            pending = next(incoming, None)
        if not fault:
            if not clock.pose_ok[i]:
                fault = "stale_pose" if row["dlio_age_ms"] > 200 else "invalid_pose"
            elif not clock.motion_ok[i]:
                fault = "invalid_motion"
        if fault:
            if obs is not None:
                obs["status"] = "geometry_only"
        else:
            stamp = (int(clock.stamp[i])-clock.start)//STEP
            # Pre-origin pose only initializes state. The sentinel skips absolute()
            # with no cache for that pose. Raw stamp and age stay in the outer guard.
            stamp = max(-1, stamp)
            x, y, yaw = clock.pose[i]
            vx, vy, wz = clock.twist[i]
            grid.observation = None
            output = tracker.step(i, stamp, complex(x, y), yaw, complex(vx, vy), wz, True, packet)
            reason = WHY[int(tracker.log[-1][14])]
            if tracker.wall_stamp >= 0:
                row["wall_age_ms"] = (i-tracker.wall_stamp)*STEP/1e6
            fault = tracker.abort
            if obs is not None:
                if grid.observation:
                    obs.update(grid.observation)
                used = bool(tracker.wall_stamp == packet[0] and tracker.ready)
                obs.update(status="processed", submitted=1, signal=reason, used=int(used))
            if tracker.ready and not fault:
                if row["wall_age_ms"] is None or row["wall_age_ms"] > 200:
                    raise RuntimeError("estimator produced stale usable output")
                dx, dy, angle = paired_correction(tracker.cache, clock, i)
                row.update(ready=1, corrected_x_m=output[0], corrected_y_m=output[1], corrected_yaw_rad=output[2],
                           dx_mm=dx, dy_mm=dy, dyaw_deg=angle,
                           norm_mm=None if dx is None else math.hypot(dx, dy))
        row["fault"] = fault
        ticks.append(row)
    if pending is not None:
        raise RuntimeError("undrained packets")
    if not ledger:
        raise ValueError("no scans in requested time interval")
    for row in ledger:
        row["source_first_ns"] = row["first_ns"] - cfg["stamp_to_recv_ns"]["scan"]
    return ledger, ticks
