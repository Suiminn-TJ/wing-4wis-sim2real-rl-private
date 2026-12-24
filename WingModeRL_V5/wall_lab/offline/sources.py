"""Sensor contracts shared by a finalized SQLite bag and an equivalent CSV/NPZ export."""
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
import ros2_reader

SECOND = 1_000_000_000
STEP = 20_000_000
LIMIT = 200_000_000
NAMES = ("FL", "FR", "RL", "RR")
# chassis.rk3588.yaml 26929fc494be3b67f0f5c00315f1e916ea827056a9308c3e017118533c2c7572
# State contains motor-side feedback. Steering IDs, drive controller/channel and signs in FL FR RL RR.
IDS = (2, 1, 3, 4)
DRIVE = ((1, 1), (1, 0), (0, 0), (0, 1))
SIGNS = np.array([-1, 1, -1, 1])
AXLES = np.array([.185+.130j, .185-.130j, -.185+.130j, -.185-.130j])
FILES = {"pose": "pose.csv", "wheel": "wheel.csv", "imu": "imu.csv", "scan": "scans.csv"}


def config(path, template=False):
    c = json.loads(path.read_text(encoding="utf-8-sig"))
    if c["schema"] != "wing-corridor-log/1" or set(c["topics"]) != set(FILES):
        raise ValueError("unknown interface or incomplete topic map")
    if set(c["frames"]) != {"map", "pose", "child", "scan", "imu"} or set(c["stamp_to_recv_ns"]) != set(FILES):
        raise ValueError("frame or clock map incomplete")
    for value in [*c["topics"].values(), *c["frames"].values()]:
        if not isinstance(value, str) or not value.strip():
            raise ValueError("every frame and topic must have an explicit name")
    if len(set(c["topics"].values())) != len(FILES):
        raise ValueError("each channel must have its own topic")
    missing = []
    for key, offset in c["stamp_to_recv_ns"].items():
        if offset is None:
            missing.append("stamp_to_recv_ns." + key)
        elif type(offset) is not int:
            raise ValueError("clock offsets must be integer nanoseconds")
    cloud = c["cloud"]
    for key, n in (("map_from_pose_xy_deg", 3), ("body_from_child_xy_deg", 3),
                   ("scanner_in_body_xy_prior_deg", 3), ("body_from_imu_rpy_deg", 3),
                   ("level_roll_pitch_deg", 2), ("z_slice_m", 2), ("wheel_radius_m", 4)):
        x = (cloud if key in ("level_roll_pitch_deg", "z_slice_m") else c)[key]
        if x is None:
            missing.append(key)
        elif (not isinstance(x, list) or len(x) != n or
              any(type(v) not in (int, float) or not math.isfinite(v) for v in x)):
            raise ValueError("invalid numeric field " + key)
    if c["wheel_radius_m"] and min(c["wheel_radius_m"]) <= 0:
        raise ValueError("wheel radius must be positive")
    if cloud["z_slice_m"] and cloud["z_slice_m"][0] >= cloud["z_slice_m"][1]:
        raise ValueError("empty height slice")
    if c.get("timestamp_basis") != "header_first_ray":
        raise ValueError("only scan timestamps at first acquisition are supported")
    if type(cloud["deskewed_to_first"]) is not bool or not isinstance(cloud["time_field_ns"], str):
        raise ValueError("scan timing must be explicit")
    if not cloud["deskewed_to_first"] and not cloud["time_field_ns"]:
        raise ValueError("raw points require per-point times")
    # Planar exports and LaserScan already describe level rays and have no height axis.
    needed = [x for x in missing if x not in ("level_roll_pitch_deg", "z_slice_m")]
    if needed and not template:
        raise ValueError("missing measured or confirmed configuration: " + ", ".join(needed))
    return c, missing


def ns(v):
    if isinstance(v, str) and v.isascii() and v.isdigit():
        v = int(v)
    if type(v) is not int or not 0 <= v < 2**63:
        raise ValueError("timestamps must be nonnegative int64 nanoseconds")
    return v


def flag(v):
    if v not in ("0", "1"):
        raise ValueError("expected 0/1 validity")
    return v == "1"


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as fh:
        src = csv.DictReader(fh)
        if not src.fieldnames or len(src.fieldnames) != len(set(src.fieldnames)):
            raise ValueError("empty or repeated column in " + path.name)
        for row in src:
            if None in row or None in row.values():
                raise ValueError(f"{path.name} malformed row {src.line_num}")
            yield row


def walls(path, frame):
    rows = []
    for row in csv_rows(path):
        if row["frame_id"] != frame:
            raise ValueError("wall map frame differs from configuration")
        rows.append([[float(row["x1_m"]), float(row["y1_m"])],
                     [float(row["x2_m"]), float(row["y2_m"])]])
    return np.asarray(rows, float)


def rotation(rpy):
    roll, pitch, yaw = np.deg2rad(rpy)
    a, b, c = np.cos([roll, pitch, yaw])
    d, e, f = np.sin([roll, pitch, yaw])
    return (np.array([[c, -f, 0], [f, c, 0], [0, 0, 1]]) @
            np.array([[b, 0, e], [0, 1, 0], [-e, 0, b]]) @
            np.array([[1, 0, 0], [0, a, -d], [0, d, a]]))


def body_pose(data, cfg):
    if data.get("child") is not None and data["child"] != cfg["frames"]["child"]:
        raise ValueError("unexpected odometry child frame")
    if "quaternion" in data:
        q = data["quaternion"]
        size = np.linalg.norm(q)
        if not np.isfinite(size) or abs(size - 1) > .01:
            return np.full(3, np.nan)
        x, y, z, w = q / size
        yaw = math.atan2(2*(x*y + z*w), 1-2*(y*y + z*z))
    else:
        yaw = data["yaw"]
    a, b, am = cfg["map_from_pose_xy_deg"]
    cx, cy, ac = cfg["body_from_child_xy_deg"]
    theta = yaw + math.radians(am - ac)
    pt = (complex(a, b) + complex(*data["position"][:2]) * np.exp(1j*math.radians(am))
          - complex(cx, cy)*np.exp(1j*theta))
    return np.array([pt.real, pt.imag, math.atan2(math.sin(theta), math.cos(theta))])


def age_stamp(published, age):
    if not math.isfinite(age) or age < 0 or age > published / SECOND:
        return -1
    return published - round(age * SECOND)


def wheel_state(raw, published, cfg):
    if set(raw["steer"]) != set(IDS) or set(raw["drive"]) != set(DRIVE):
        return np.full((2, 4), np.nan), np.full((2, 4), -1, dtype=np.int64), False
    steer = [raw["steer"][i] for i in IDS]
    drive = [raw["drive"][i] for i in DRIVE]
    # Zeroed angles in State are motor signs. Mechanical RPM, direct hub drive.
    values = np.array([[-v[0] for v in steer],
                       np.array([v[0] for v in drive])*SIGNS*math.tau/60*cfg["wheel_radius_m"]])
    samples = np.array([[age_stamp(published, v[1]) for v in row] for row in (steer, drive)], dtype=np.int64)
    valid = not raw["fault"] and all(v[2] for v in steer+drive) and np.all(samples >= 0)
    return values, samples, bool(valid)


@dataclass
class Sample:
    stamp: int
    recv: int
    value: np.ndarray
    valid: bool
    sensors: np.ndarray = None


@dataclass
class Sweep:
    stamp: int
    recv: int
    points: np.ndarray
    offsets: np.ndarray
    count: int
    end: int


def flatten(data, cfg, stamp, recv):
    setting = cfg["cloud"]
    if "range_m" in data:
        r, theta = np.asarray(data["range_m"], float), np.asarray(data["angle_rad"], float)
        if r.shape != theta.shape or r.ndim != 1:
            raise ValueError("invalid polar scan")
        good = (r > .05) & np.isfinite(r) & np.isfinite(theta)
        p = r[good] * np.exp(1j*theta[good])
    else:
        if setting["level_roll_pitch_deg"] is None or setting["z_slice_m"] is None:
            raise ValueError("3D clouds need level_roll_pitch_deg and z_slice_m")
        x, y, z = [np.asarray(data[k], float) for k in ("x", "y", "z")]
        if x.ndim != 1 or x.shape != y.shape or y.shape != z.shape:
            raise ValueError("invalid point fields")
        good = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        xyz = rotation([*setting["level_roll_pitch_deg"], 0]) @ np.array([x[good], y[good], z[good]])
        lo, hi = setting["z_slice_m"]
        p = xyz[0] + 1j*xyz[1]
        use = (lo <= xyz[2]) & (xyz[2] < hi) & (abs(p) > .05)
        good[good] = use
        p = p[use]
    if setting["deskewed_to_first"]:
        if data.get("dt_ns") is not None and np.any(data["dt_ns"]):
            raise ValueError("deskewed export must omit or zero dt_ns")
        dt, end = np.zeros(len(p), np.int64), stamp
    else:
        offsets = data.get("dt_ns")
        if offsets is None or offsets.shape != good.shape or offsets.dtype.kind not in "iu":
            raise ValueError("raw scans require one integer ns offset per input return")
        if len(offsets) and (int(offsets.min()) < 0 or int(offsets.max()) > recv-stamp):
            raise ValueError("point time after receipt or before scan start, check clock and units")
        if len(offsets) > 1 and not np.any(offsets):
            raise ValueError("all raw point times are zero, confirm timestamp semantics or deskew externally")
        dt = offsets[good].astype(np.int64)
        end = stamp + (int(offsets.max()) if len(offsets) else 0)
    return Sweep(stamp, recv, p, dt, len(good), end)


def exported(path, cfg, keys, window):
    for key in keys:
        for row in csv_rows(path / FILES[key]):
            recv = ns(row["recv_ns"])
            if not window[0] <= recv < window[1]:
                continue
            stamp = ns(row["published_ns" if key == "wheel" else "stamp_ns"])
            if key == "scan":
                part = (path / row["file"]).resolve()
                if not part.is_relative_to(path.resolve()) or part.suffix != ".npz":
                    raise ValueError("scan file must be an NPZ under the export root")
                with np.load(part, allow_pickle=False) as src:
                    fields = {"range_m", "angle_rad"} if "range_m" in src else {"x", "y", "z"}
                    data = {k: src[k] for k in fields | ({"dt_ns"} & set(src.files))}
            elif key == "wheel":
                # Export already in logical wheel coordinates. Never apply motor signs twice.
                values = np.array([[float(row[w + suffix]) for w in NAMES]
                                   for suffix in ("_rad", "_mps")])
                times = np.array([[ns(row[w + suffix]) if row[w + suffix] != "-1" else -1 for w in NAMES]
                                  for suffix in ("_steer_ns", "_drive_ns")], dtype=np.int64)
                if (times > stamp).any():
                    raise ValueError("future wheel feedback in export")
                data = dict(values=values, times=times, valid=flag(row["valid"]) and times.min() >= 0)
            elif key == "imu":
                data = dict(omega=np.array([float(row[i + "_rad_s"]) for i in ("wx", "wy", "wz")]),
                            valid=flag(row["valid"]))
            else:
                data = dict(position=[float(row["x_m"]), float(row["y_m"])],
                            yaw=float(row["yaw_rad"]), valid=flag(row["valid"]), child=row["child_frame_id"])
            if key != "wheel":
                data["frame"] = row["frame_id"]
            yield key, recv, stamp, data


def is_export(path):
    return path.is_dir() and (path / FILES["scan"]).is_file()


def inventory(path):
    if not is_export(path):
        return ros2_reader.inventory(path)
    result = []
    for key, name in FILES.items():
        n = 0
        lo = hi = None
        for item in csv_rows(path / name):
            v = ns(item["recv_ns"])
            n += 1
            lo = v if lo is None else min(v, lo)
            hi = v if hi is None else max(v, hi)
        result.append(dict(file=name, channel=key, n=n, first_recv_ns=lo, last_recv_ns=hi))
    return result


def read(path, cfg, keys, window):
    last = dict.fromkeys(keys, -1)
    gyro = rotation(cfg["body_from_imu_rpy_deg"])[2]
    source = exported if is_export(path) else ros2_reader.messages
    for key, recv, raw, data in source(path, cfg, keys, window):
        ns(recv)
        shift = cfg["stamp_to_recv_ns"][key]
        stamp = ns(raw + shift)
        if recv < last[key] or stamp > recv:
            raise ValueError(f"noncausal {key} at {recv}, check time bases and receive ordering")
        last[key] = recv
        if key != "wheel" and data["frame"] != cfg["frames"][key]:
            raise ValueError(f"{key} frame mismatch: {data['frame']!r}")
        if key == "scan":
            yield key, flatten(data, cfg, stamp, recv)
            continue
        valid = data.get("valid", True)
        sensors = None
        if key == "wheel":
            if "values" in data:
                v = data["values"]
                sensors = data["times"].copy()
                mark = sensors >= 0
                sensors[mark] += shift
                if ((sensors < 0) & mark).any() or (sensors > stamp).any():
                    raise ValueError("invalid adjusted wheel timestamp")
            else:
                v, sensors, valid = wheel_state(data, stamp, cfg)
        elif key == "pose":
            v = body_pose(data, cfg)
        else:
            v = np.array([gyro @ data["omega"]])
        yield key, Sample(stamp, recv, v, bool(valid and np.isfinite(v).all()), sensors)
