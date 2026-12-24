"""Keep arrival and measurement clocks distinct. Only calibration may use future bracketing poses."""
from dataclasses import dataclass
import math
import numpy as np

from sources import STEP, LIMIT, AXLES, NAMES, read
from sweep import bin_first
from walls import DT, wrap


def ceil_tick(relative_ns):
    return -(-int(relative_ns) // STEP)


def timeline(rows, start):
    """Record every message, even an out-of-order one. Never refresh a sample by receipt time."""
    accepted, stats = [], []
    prev = None
    for r in rows:
        state = "used"
        if r.stamp < start or (r.sensors is not None and ((r.sensors >= 0) & (r.sensors < start)).any()):
            state = "pre_window"
        elif accepted and r.stamp < accepted[-1].stamp:
            state = "late"
        elif accepted and r.stamp == accepted[-1].stamp:
            state = "duplicate"
        if state == "used":
            accepted.append(r)
        delay = (r.recv - r.stamp) / 1e6
        info = dict(stamp_ns=r.stamp, recv_ns=r.recv, delay_ms=delay, valid=int(r.valid), status=state,
                    recv_interval_ms=None, sample_interval_ms=None, delta_delay_ms=None)
        if r.sensors is not None:
            info.update({w+"_"+k+"_ns": int(r.sensors[j, i]) for i, w in enumerate(NAMES)
                         for j, k in enumerate(("steer", "drive"))})
            info.update(oldest_feedback_ns=int(r.sensors.min()) if r.valid else None,
                        newest_feedback_ns=int(r.sensors.max()) if r.valid else None)
        if prev is not None:
            info.update(recv_interval_ms=(r.recv-prev.recv)/1e6, sample_interval_ms=(r.stamp-prev.stamp)/1e6,
                        delta_delay_ms=((r.recv-r.stamp)-(prev.recv-prev.stamp))/1e6)
        stats.append(info)
        prev = r
    if not accepted:
        raise ValueError("no sample acquired and received in the requested time window")
    return accepted, stats


def wheel_twist(angles, speeds, omega):
    """Each wheel yields one candidate centre velocity under the no-lateral-slip assumption."""
    wheel = speeds * np.exp(1j*angles)
    centre = wheel - 1j*np.asarray(omega)[..., None]*AXLES
    mean = centre.mean(axis=-1)
    residual = np.sqrt(np.mean(abs(centre-mean[..., None])**2, axis=-1))
    return mean, residual


@dataclass
class Clock:
    ticks: np.ndarray
    pose: np.ndarray
    stamp: np.ndarray
    twist: np.ndarray
    residual: np.ndarray
    wheel_age: np.ndarray
    wheel_spread: np.ndarray
    imu_age: np.ndarray
    motion_ok: np.ndarray
    pose_ok: np.ndarray
    pose_messages: list
    times: dict

    @property
    def start(self):
        return int(self.ticks[0])

    def bins(self, scan):
        return ((scan.stamp-self.start)//STEP, ceil_tick(scan.recv-self.start))


def make_clock(records, window):
    """A 20 ms decision uses only samples delivered by that time."""
    channels, timings = {}, {}
    for key, samples in records.items():
        channels[key], timings[key] = timeline(samples, window[0])
    origin = max(r[0].recv for r in channels.values())
    end = window[1]
    if end-origin < STEP or end-origin > 24*3600*10**9:
        raise ValueError("no common time base, or window exceeds 24 h, choose an interval")
    ticks = np.arange(origin, end, STEP, dtype=np.int64)

    def select(key):
        a = channels[key]
        idx = np.searchsorted(np.array([s.recv for s in a]), ticks, side="right")-1
        if idx.min() < 0:
            raise ValueError("unavailable sample at start")
        value = np.stack([s.value for s in a])[idx]
        valid = np.array([s.valid for s in a], bool)[idx]
        stamp = np.array([s.stamp for s in a], np.int64)[idx]
        return value, stamp, valid & (stamp <= ticks) & (ticks-stamp <= LIMIT), idx

    pose, stamp, p_ok, _ = select("pose")
    imu, imu_stamp, i_ok, _ = select("imu")
    wheel, _, w_ok, idx = select("wheel")
    stamps = np.stack([s.sensors for s in channels["wheel"]])[idx].reshape(len(idx), -1)
    known = (stamps >= 0).all(axis=1)
    age = np.where(known, ticks-stamps.min(axis=1), -1)
    spread = np.where(known, np.ptp(stamps, axis=1), -1)
    w_ok &= known & (age <= LIMIT) & (age >= 0)
    w = imu[:, 0]
    with np.errstate(invalid="ignore"):
        v, residual = wheel_twist(wheel[:, 0], wheel[:, 1], w)
    twist = np.column_stack((v.real, v.imag, w))
    usable = i_ok & w_ok & np.isfinite(twist).all(axis=1)
    return Clock(ticks, pose, stamp, twist, residual, age, spread, ticks-imu_stamp, usable, p_ok,
                 channels["pose"], timings)


def load_clock(path, cfg, window):
    streams = {k: [] for k in ("pose", "imu", "wheel")}
    for key, item in read(path, cfg, tuple(streams), window):
        streams[key].append(item)
    clock = make_clock(streams, window)
    for channel, rows in clock.times.items():
        for row in rows:
            row["source_stamp_ns"] = row["stamp_ns"] - cfg["stamp_to_recv_ns"][channel]
    return clock


def scans(path, cfg, window):
    for _, sweep in read(path, cfg, ("scan",), window):
        yield sweep


def at_time(clock, scan, mount, arm):
    """Deskew to the tick immediately before the first measured ray, never to reception."""
    begin, received = clock.bins(scan)
    last = ceil_tick(scan.end-clock.start)
    if begin < 0 or scan.stamp < clock.start:
        return None, "warmup"
    if received >= len(clock.ticks):
        return None, "outside_grid"
    if last > received or last < begin:
        raise ValueError("scan samples not available at decision time")
    if not len(scan.points):
        return np.zeros(720, np.uint16), "empty"
    if last > begin and not clock.motion_ok[begin:last+1].all():
        return None, "invalid_motion"
    if last == begin:
        return bin_first(scan.points), "ok"
    twist = clock.twist[begin:last+1]
    heading = np.r_[0., np.cumsum(.5*DT*(twist[1:, 2]+twist[:-1, 2]))]
    velocity = (twist[:, 0]+1j*twist[:, 1])*np.exp(1j*heading)
    distance = np.r_[0j, np.cumsum(.5*DT*(velocity[1:]+velocity[:-1]))]
    q = (scan.offsets + (scan.stamp-int(clock.ticks[begin]))) / STEP
    grid = np.arange(len(heading))
    rot = np.exp(1j*np.interp(q, grid, heading))
    shift = np.interp(q, grid, distance)+(rot-1.)*arm
    return bin_first(rot*scan.points + shift*np.exp(-1j*mount)), "ok"


def bracket(samples, targets):
    """Offline survey only. No extrapolation, interpolation across invalid samples, or filling gaps."""
    times = np.array([s.stamp for s in samples], np.int64)
    idx = np.searchsorted(times, targets)
    high = np.minimum(idx, len(times)-1)
    low = np.where(times[high] == targets, high, np.maximum(0, idx-1))
    span = times[high]-times[low]
    valid = np.array([s.valid and s.recv-s.stamp <= LIMIT for s in samples])
    ok = (valid[low] & valid[high] & (span <= LIMIT) & (times[low] <= targets) & (times[high] >= targets))
    values = np.stack([s.value for s in samples])
    a = values[low].copy()
    delta = values[high]-a
    delta[:, 2] = np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2]))
    a += ((targets-times[low])/np.maximum(1, span))[:, None]*delta
    return a, ok


def paired_correction(cache, clock, i):
    """Fused estimate minus raw measurement at its own timestamp, including sub-tick interpolation."""
    r = int(clock.stamp[i])-clock.start
    k, extra = divmod(r, STEP)
    if k not in cache or (extra and k+1 not in cache) or not clock.pose_ok[i]:
        return None, None, None
    pt, ang = cache[k]
    if extra:
        b, z = cache[k+1]
        pt += (b-pt)*(extra/STEP)
        ang += wrap(z-ang)*(extra/STEP)
    x, y, yaw = clock.pose[i]
    return 1000*(pt.real-x), 1000*(pt.imag-y), math.degrees(wrap(ang-yaw))
