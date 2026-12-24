"""Independent survey windows. No task path, no control outputs, no tuning on the evaluation interval."""
from collections import Counter
import math
import numpy as np

from registration import calibrate
from sources import STEP, LIMIT
from timebase import at_time, bracket, scans


def denied(reason, **extra):
    return dict(qualified=False, reason=reason, **extra)


def windows(n):
    # A prefix is a convergence diagnostic, not a separate independent trial.
    prefix = sorted({max(1, math.ceil(n*i/10)) for i in range(1, 10)})
    for end in prefix:
        if end < n:
            yield "prefix", 0, end
    for i in range(3):
        a, b = n*i//3, n*(i+1)//3
        if b > a:
            yield "third", a, b
    yield "full", 0, n


def fit_once(clock, wall, frames, prior, arm):
    if not frames:
        return denied("no_scans")
    ticks = np.asarray([clock.bins(s)[0] for s in frames], dtype=np.int64)
    if np.any(np.diff(ticks) <= 0):
        return denied("acquisition_order")
    if any((s.recv-s.stamp > LIMIT or (clock.bins(s)[1]-k)*STEP > LIMIT)
           for s, k in zip(frames, ticks)):
        return denied("stale_scan")
    begin, final = int(ticks[0]), int(ticks[-1])
    end = max(clock.bins(s)[1] for s in frames) + 1
    if begin < 0 or end > len(clock.ticks):
        return denied("outside_grid")
    if not clock.motion_ok[begin:end].all():
        return denied("invalid_motion")
    if not clock.pose_ok[begin:end].all():
        return denied("invalid_pose")
    # For the isolated survey only. Actual message time must bracket each time we use.
    poses, ok = bracket(clock.pose_messages, clock.ticks[begin:final+1])
    if not np.all(ok):
        return denied("unaligned_pose")
    public = np.column_stack((poses, clock.twist[begin:final+1, :2]))

    def fit(deskew_yaw):
        polar = []
        for scan in frames:
            u, state = at_time(clock, scan, deskew_yaw, arm)
            if u is None:
                return denied(state)
            polar.append(u)
        try:
            # Exactly the same gate and solver used by mount_fit.fit. Always use the original prior.
            return calibrate(wall, public, ticks-begin, np.stack(polar), mount=prior, arm=arm)
        except ValueError as exc:
            if "insufficient excitation" not in str(exc):
                raise
            return denied("insufficient_excitation")

    result = fit(prior)
    if not result["qualified"]:
        return result
    # Repeat only the motion transform using the first estimate (irregular OS1 per-point times).
    again = fit(math.radians(result["calibrated_mount_deg"]))
    again["first_fit_deg"] = result["calibrated_mount_deg"]
    if again["qualified"] and abs(again["first_fit_deg"] - again["calibrated_mount_deg"]) > .5:
        again.update(qualified=False, reason="inconsistent_deskew")
        again.pop("calibrated_mount_deg")
    return again


def survey(path, cfg, window, clock, wall, prior, arm):
    frames, discarded = [], Counter()
    for f in scans(path, cfg, window):
        a, b = clock.bins(f)
        # Cold-start and end effects are reported, never counted as usable measurements.
        if a < 0:
            discarded["warmup"] += 1
        elif b >= len(clock.ticks):
            discarded["end"] += 1
        else:
            frames.append(f)
    results = []
    for kind, a, b in windows(len(frames)):
        part = frames[a:b]
        outcome = fit_once(clock, wall, part, prior, arm)
        results.append(dict(window=kind, start_index=a, stop_index=b, scans=b-a,
                            start_ns=part[0].stamp if part else None,
                            end_ns=part[-1].end if part else None, prior_deg=math.degrees(prior), **outcome))
    full = results[-1]
    # No selection among prefixes/thirds, no evaluation samples or fallback to a fitted subset.
    accepted = math.radians(full["calibrated_mount_deg"]) if full["qualified"] else None
    return accepted, results, dict(discarded)
