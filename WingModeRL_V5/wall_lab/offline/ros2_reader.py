"""Read finalized rosbag2 SQLite files without ROS, user code, or a device.
CDR1 encapsulation only. Message layouts are intentionally explicit and checked.
"""
from contextlib import closing
from pathlib import Path
import sqlite3
import struct

import numpy as np

TYPES = {
    "pose": {"nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped",
             "geometry_msgs/msg/PoseWithCovarianceStamped"},
    "imu": {"sensor_msgs/msg/Imu"},
    "wheel": {"chassis_ros/msg/State"},
    "scan": {"sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/LaserScan"},
}
POINT = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


class Reader:
    def __init__(self, blob):
        if len(blob) < 4 or blob[:2] not in (b"\0\0", b"\0\1"):
            raise ValueError("expected uncompressed CDR1")
        self.endian = "<" if blob[1] else ">"
        self.data = memoryview(blob)[4:]
        self.pos = 0

    def block(self, size, align=1):
        start = (self.pos + align - 1) & -align
        self.pos = start + size
        if size < 0 or self.pos > len(self.data):
            raise ValueError("truncated CDR field")
        return self.data[start:self.pos]

    def read(self, code):
        width = struct.calcsize(self.endian + code)
        return struct.unpack(self.endian + code, self.block(width, width))[0]

    def boolean(self):
        n = self.read("B")
        if n > 1:
            raise ValueError("invalid CDR boolean")
        return bool(n)

    def count(self, limit):
        n = self.read("I")
        if n > limit:
            raise ValueError("unexpected message length")
        return n

    def string(self):
        s = self.block(self.count(1 << 20))
        if not len(s) or s[-1]:
            raise ValueError("invalid CDR string")
        return bytes(s[:-1]).decode("utf-8")

    def stamp(self):
        sec, ns = self.read("i"), self.read("I")
        if sec < 0 or ns >= 10**9:
            raise ValueError("invalid ROS time")
        return sec * 10**9 + ns

    def vector(self, n, code="f8"):
        fmt = np.dtype(self.endian + code)
        return np.frombuffer(self.block(n * fmt.itemsize, fmt.itemsize), fmt)

    def finish(self):
        if len(self.data) - self.pos > 3:
            raise ValueError("unexpected trailing fields, check .msg version")


def cloud(r, time_key):
    h, w = r.read("I"), r.read("I")
    fields = {}
    for _ in range(r.count(512)):
        key, off, kind, count = r.string(), r.read("I"), r.read("B"), r.read("I")
        if key in fields:
            raise ValueError("ambiguous PointCloud2 field " + key)
        fields[key] = off, kind, count
    order = ">" if r.boolean() else "<"
    point_step, row_step = r.read("I"), r.read("I")
    raw = r.block(r.read("I"))
    r.boolean()  # is_dense does not replace finite checks.
    if row_step < w * point_step or len(raw) != h * row_step or point_step < 12:
        raise ValueError("invalid row or point stride")

    def field(key):
        if key not in fields:
            raise ValueError("missing PointCloud2 field " + key)
        off, kind, count = fields[key]
        if kind not in POINT or count != 1:
            raise ValueError("expected scalar " + key)
        dtype = np.dtype(order + POINT[kind])
        if off + dtype.itemsize > point_step:
            raise ValueError("invalid offset for " + key)
        if not h * w:
            return np.empty(0, dtype=dtype)
        return np.ndarray((h, w), dtype, raw, off, (row_step, point_step)).reshape(-1)
    return dict(x=field("x"), y=field("y"), z=field("z"),
                dt_ns=field(time_key) if time_key else None)


def state(r):
    # chassis_sdk_release/chassis_ros/src/chassis_ros/msg/{State,SteeringFeedback,DriveFeedback}.msg
    r.read("B")  # phase
    r.read("B")  # mode
    steer, drive = {}, {}
    for _ in range(4):
        key = r.read("I")
        r.read("d")  # absolute_deg
        angle, calibrated = r.read("d"), r.boolean()
        r.boolean()  # enabled
        fault, valid, age = r.read("I"), r.boolean(), r.read("d")
        if key in steer:
            raise ValueError("duplicate steering id")
        steer[key] = angle, age, calibrated and valid and not fault
    for _ in range(r.count(16)):
        key = r.read("I"), r.read("B")
        rpm = r.read("d")
        r.boolean()
        fault, valid, age = r.read("I"), r.boolean(), r.read("d")
        if key in drive:
            raise ValueError("duplicate drive channel")
        drive[key] = rpm, age, valid and not fault
    r.boolean()
    r.boolean()
    fault = r.boolean()
    r.string()
    r.string()
    r.read("Q")
    return dict(steer=steer, drive=drive, fault=fault)


def decode(kind, blob, time_key):
    r = Reader(blob)
    stamp = r.stamp()
    if kind == "chassis_ros/msg/State":
        result = state(r)
    else:
        frame = r.string()
        if kind in TYPES["pose"]:
            child = r.string() if kind == "nav_msgs/msg/Odometry" else None
            result = dict(position=r.vector(3), quaternion=r.vector(4), child=child)
            if kind != "geometry_msgs/msg/PoseStamped":
                r.vector(36)
            if kind == "nav_msgs/msg/Odometry":
                r.vector(42)
        elif kind == "sensor_msgs/msg/Imu":
            r.vector(13)
            result = dict(omega=r.vector(3), valid=r.vector(9)[0] != -1)
            r.vector(12)
        elif kind == "sensor_msgs/msg/PointCloud2":
            result = cloud(r, time_key)
        elif kind == "sensor_msgs/msg/LaserScan":
            lo, _, step, dt, _, rmin, rmax = r.vector(7, "f4").astype(float)
            ranges = r.vector(r.count(1 << 22), "f4")
            r.vector(r.count(1 << 22), "f4")
            if not np.isfinite([lo, step, dt, rmin, rmax]).all() or step == 0 or rmin >= rmax:
                raise ValueError("bad LaserScan geometry")
            idx = np.arange(len(ranges))
            result = dict(angle_rad=lo + idx * step,
                          range_m=np.where((ranges >= rmin) & (ranges <= rmax), ranges, np.nan),
                          dt_ns=np.rint(idx * dt * 1e9).astype(np.int64) if dt > 0 else None)
        else:
            raise ValueError("unsupported type " + kind)
        result["frame"] = frame
    r.finish()
    return stamp, result


def connection(path):
    if any(Path(str(path) + suffix).exists() for suffix in ("-wal", "-journal")):
        raise ValueError("input is not a finalized, standalone SQLite file")
    db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    db.execute("PRAGMA query_only=ON")
    db.execute("PRAGMA trusted_schema=OFF")
    return db


def database_files(path):
    files = [path] if path.is_file() else sorted(path.glob("*.db3"))
    if not files or any(p.suffix != ".db3" for p in files):
        raise ValueError("expected uncompressed .db3 file(s) or the documented export folder")
    return files


def inventory(path):
    out = []
    for p in database_files(path):
        with closing(connection(p)) as db:
            for name, kind, fmt, n, start, end in db.execute(
                "SELECT t.name,t.type,t.serialization_format,count(*),min(m.timestamp),max(m.timestamp) "
                "FROM topics t JOIN messages m ON m.topic_id=t.id GROUP BY t.id ORDER BY t.name"):
                out.append(dict(file=p.name, topic=name, type=kind, format=fmt,
                                n=n, first_recv_ns=start, last_recv_ns=end))
    return out


def messages(path, cfg, keys, window):
    """Stream messages by receive time. Split bags must form one acquisition."""
    topics = {cfg["topics"][k]: k for k in keys}
    parts = []
    all_keys = set()
    for part in database_files(path):
        with closing(connection(part)) as db:
            selected = {}
            for i, name, kind, fmt in db.execute("SELECT id,name,type,serialization_format FROM topics"):
                if name not in topics:
                    continue
                key = topics[name]
                if fmt != "cdr" or kind not in TYPES[key]:
                    raise ValueError(f"unsupported topic layout {name} {kind} {fmt}")
                selected[i] = (key, kind)
                all_keys.add(key)
            if selected:
                low, high = db.execute("SELECT min(timestamp),max(timestamp) FROM messages").fetchone()
                if low is not None:
                    parts.append((low, high, part, selected))
    if all_keys != set(keys):
        raise ValueError(f"missing topics for {set(keys) - all_keys}, inspect the mappings")
    last = -1
    for low, high, part, selected in sorted(parts, key=lambda x: (x[0], x[2])):
        if low < last:
            raise ValueError("overlapping bag shards, choose one recording")
        last = high
        if high < window[0] or low >= window[1]:
            continue
        marks = ",".join("?" for _ in selected)
        sql = ("SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (" + marks +
               ") AND timestamp>=? AND timestamp<? ORDER BY timestamp,id")
        time_key = None if cfg["cloud"]["deskewed_to_first"] else cfg["cloud"]["time_field_ns"]
        with closing(connection(part)) as db:
            for i, recv, blob in db.execute(sql, (*selected, *window)):
                name, kind = selected[i]
                try:
                    stamp, value = decode(kind, blob, time_key)
                except (ValueError, struct.error) as exc:
                    raise ValueError(f"{part.name} {name} recv_ns={recv}: {exc}") from exc
                yield name, recv, stamp, value
