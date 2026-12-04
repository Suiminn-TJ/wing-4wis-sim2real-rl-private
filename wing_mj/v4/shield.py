"""Public-only braking envelope. The independent examiner is outside this interface."""

from dataclasses import dataclass
import math

import numpy as np

from .route import FOOTPRINT_RADIUS

GRAVITY = 9.81
GAP = .069
MAX_LINK_S = .080
MAX_PUBLIC_AGE_S = .200
# The command path must also be able to realize the assumed tire deceleration.
# Use an effective bound below the model friction floor and actuator limit.
DECEL_MPS2 = .85
ANGULAR_DECEL = .85
ORDINARY_SWEEP_STEP_M = .010
NARROW_SWEEP_STEP_M = .00075
ENTRY_RESERVE_M = .080


def narrow_entry(route):
    return route.clearance(route.knots[0]) < ENTRY_RESERVE_M


def braking_distance(speed, latency, mu_hat):
    if not all(map(math.isfinite, (speed, latency, mu_hat))) or speed < 0 or latency < 0 or mu_hat <= 0:
        raise ValueError("braking needs finite nonnegative speed/time and positive effective friction")
    return speed * latency + speed * speed / (2 * mu_hat * GRAVITY)


@dataclass(frozen=True)
class SensorReceipt:
    """A dated pose/clearance publication and the current control clock, in seconds."""

    observed_s: float
    control_s: float
    gap_m: float

    @property
    def age_s(self):
        if not all(map(math.isfinite, (self.observed_s, self.control_s, self.gap_m))):
            return math.inf
        age = self.control_s - self.observed_s
        return age if age >= -1.e-8 else math.inf


class PredictiveShield:
    def __init__(self, clearance, *, gap=GAP, command_delay_s=MAX_LINK_S,
                 observation_delay_s=MAX_LINK_S, decel_mps2=DECEL_MPS2, refine_close=False):
        if not all(map(math.isfinite,(gap,command_delay_s,observation_delay_s,decel_mps2))):
            raise ValueError("invalid shield configuration")
        if gap < .050 or min(command_delay_s,observation_delay_s) < 0 or decel_mps2 <= 0:
            raise ValueError("invalid shield bounds")
        self.clearance = clearance
        self.gap = gap
        self.command_delay_s = command_delay_s
        self.observation_delay_s = observation_delay_s
        self.mu_hat = min(.28, decel_mps2 / GRAVITY)
        self.refine_close = refine_close

    def _profile(self, pose, twist, reaction_s):
        from .control import integrate

        speed = math.hypot(*twist[:2])
        w = abs(twist[2])
        span = speed + FOOTPRINT_RADIUS * w
        if span <= 1.e-10:
            return
        decel = self.mu_hat * GRAVITY
        translation = reaction_s + speed / decel
        rotation = reaction_s + w / ANGULAR_DECEL
        duration = max(translation, rotation)
        # Keep the continuous-sweep padding, but refine it when the
        # surveyed entry or turn exit cannot absorb the ordinary sample span.
        precise = self.refine_close and self.clearance(pose) < self.gap + .015
        step = NARROW_SWEEP_STEP_M if precise else ORDINARY_SWEEP_STEP_M
        count = max(1, math.ceil(duration * span / step))
        dt = duration / count
        cushion = .5 * dt * span
        for i in range(count):
            after_reaction = max(0., (i + .5) * dt - reaction_s)
            scale = max(0., 1 - after_reaction * decel / max(speed, 1.e-10))
            omega = math.copysign(max(0., w - after_reaction * ANGULAR_DECEL), twist[2])
            pose = integrate(pose, (* (twist[:2] * scale), omega), dt)
            yield pose, cushion

    def limit(self, public, desired, receipt):
        pose = np.asarray(public.pose, dtype=float)
        measured = np.asarray(public.twist, dtype=float)
        desired = np.asarray(desired, dtype=float)
        if (not public.valid or not np.isfinite(np.r_[pose, measured, desired]).all() or
                receipt.age_s > MAX_PUBLIC_AGE_S or receipt.gap_m < self.gap):
            return np.zeros(3)
        if not np.any(desired):
            return desired
        from .control import integrate

        # The receipt age already includes observation transport. Floor it at
        # the configured bound so a fresh packet never reduces that allowance.
        age = max(0.,receipt.age_s,self.observation_delay_s)
        latency = age+self.command_delay_s
        speed = math.hypot(*measured[:2])
        gap = min(receipt.gap_m, self.clearance(pose))
        if gap < self.gap:
            return np.zeros(3)
        coast_distance = braking_distance(speed, latency, self.mu_hat)
        angular = abs(measured[2])
        turning = FOOTPRINT_RADIUS * (angular * latency + angular**2 / (2 * ANGULAR_DECEL))

        def admissible(initial, twist, reaction):
            distance = braking_distance(math.hypot(*twist[:2]), reaction, self.mu_hat)
            rate = abs(twist[2])
            arc = FOOTPRINT_RADIUS * (rate * reaction + rate**2 / (2 * ANGULAR_DECEL))
            here = min(gap, self.clearance(initial))
            if here >= self.gap + distance + arc:
                return True
            return all(self.clearance(p) >= self.gap + pad
                       for p,pad in self._profile(initial, twist, reaction))

        # Check continuation of measured momentum independently from the new
        # command. Candidate slowing cannot cancel motion already in transit.
        if gap < self.gap + coast_distance + turning and not admissible(pose, measured, latency):
            return np.zeros(3)
        delayed_pose = integrate(pose, measured, latency)
        for scale in (1., .72, .48, .25):
            command = scale * desired
            if admissible(delayed_pose, command, latency):
                return command
        return np.zeros(3)


def outside_surveyed_obstacle(pose, obstacle):
    """A partially observed probe needs room for the inflated chassis."""
    return math.dist(pose[:2],obstacle[:2]) > FOOTPRINT_RADIUS + obstacle[2] + GAP + .025


def scan_command(grid, now, pose, requested, measured, pivot, *, entry_prior=None, surveyed_gap=None,
                 allow_probe=True):
    """Conservative stopping sweep on a dated public wing scan grid."""
    from gate_b.motion_guard import partial_witness
    from .control import integrate

    requested = np.asarray(requested,dtype=float)
    measured = np.asarray(measured,dtype=float)
    source = grid.last
    receipt = SensorReceipt(source,now,GAP)
    no_motion = np.zeros(3)
    if (not np.isfinite(np.r_[pose,requested,measured]).all()
            or receipt.age_s > MAX_PUBLIC_AGE_S or not np.any(requested)):
        return no_motion
    mu = DECEL_MPS2 / GRAVITY
    latency = max(MAX_LINK_S,receipt.age_s)+MAX_LINK_S

    def observable(command, center):
        speed = math.hypot(*command[:2])
        omega = abs(command[2])
        if speed+omega < 1.e-9:
            return True
        distance=braking_distance(speed,latency,mu)
        coast_yaw=omega*latency+omega**2/(2*ANGULAR_DECEL)
        fraction=distance/max(speed,1.e-12) if speed else 0.
        check=grid.sweep(now,pose,center,math.copysign(coast_yaw,command[2]),
                         dx=command[0]*fraction,dy=command[1]*fraction,
                         min_obstacle_m=GAP,surveyed_entry=entry_prior)
        if check["authorized"] and check["observable"]:
            return True
        if tuple(center)!=(0,0) or not partial_witness(check):
            return False
        # A surveyed support corridor can complete a fresh partial scan. Keep
        # both sources separate and retain a localization/resolution reserve.
        if surveyed_gap is not None:
            scaled = (* (command[:2] * fraction), math.copysign(coast_yaw,command[2]))
            rim = distance + FOOTPRINT_RADIUS*coast_yaw
            here = surveyed_gap(pose)
            if here >= GAP + .025 + rim:
                return True
            count = max(1,math.ceil(rim/.020))
            if all(surveyed_gap(integrate(pose,scaled,j/count))>=GAP+.025+.5*rim/count
                   for j in range(count+1)):
                return True
        return allow_probe and speed<=.060 and omega<=.10

    if not observable(measured,(0,0)):
        return no_motion
    crawl=min(.12,.060/max(1.e-12,math.hypot(*requested[:2])),
              .10/max(1.e-12,abs(requested[2])))
    for scale in (1.,.72,.48,.25,crawl):
        candidate=scale*requested
        if observable(candidate,pivot):
            return candidate
    return no_motion
