"""Contract-only fixtures. No user bag, trajectory replay, simulation, or online node."""
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
import tempfile
import unittest

import numpy as np
import diagnose
from sources import (STEP, LIMIT, AXLES, Sample, Sweep, config, age_stamp, wheel_state, read,
                     body_pose, ns, flatten, rotation)
from ros2_reader import decode, messages, inventory
import timebase
import evidence
from walls import Parameters
from survey import windows, fit_once
import diagnostics

START = 1_790_000_000_123_456_789


def fixture():
    cfg = json.loads((diagnose.HERE / "config.example.json").read_text())
    cfg["stamp_to_recv_ns"] = dict.fromkeys(cfg["topics"], 0)
    for k in ("map_from_pose_xy_deg", "body_from_child_xy_deg", "scanner_in_body_xy_prior_deg",
              "body_from_imu_rpy_deg"):
        cfg[k] = [0, 0, 0]
    cfg["cloud"].update(level_roll_pitch_deg=[0, 0], z_slice_m=[-.2, .2])
    return cfg


class CDR:
    """Write primitive CDR1 fields only in memory for schema tests."""
    def __init__(self, stamp=START, frame=None):
        self.b = bytearray()
        self.put("i", stamp // 10**9)
        self.put("I", stamp % 10**9)
        if frame:
            self.text(frame)

    def put(self, kind, *v):
        self.b += bytes((-len(self.b)) % struct.calcsize("<"+kind))
        self.b += struct.pack("<"+kind*len(v), *v)

    def text(self, text):
        b = text.encode()+b"\0"
        self.put("I", len(b))
        self.b += b

    def bytes(self):
        return b"\0\1\0\0" + bytes(self.b)


def imu():
    a = CDR(frame="os_imu")
    a.put("d", *([0.]*13 + [.2, .3, -.44] + [0.]*21))
    return a.bytes()


class SourcesTest(unittest.TestCase):
    def test_no_simulation_or_ros(self):
        self.assertFalse(set(sys.modules) & {"mujoco", "rclpy", "torch", "wing_mj"})
        p = diagnose.HERE / "config.example.json"
        self.assertTrue(config(p, template=True)[1])
        with self.assertRaises(ValueError):
            config(p)
        for v in (1.2, "1e18", -1, 2**63):
            with self.assertRaises(ValueError):
                ns(v)
        self.assertEqual(ns(str(START)), START)

    def test_cdr_imu_and_readonly_sql(self):
        # One fabricated IMU message. The table is only a decoder fixture.
        with tempfile.TemporaryDirectory() as directory:
            p = Path(directory)/"fixture.db3"
            db = sqlite3.connect(p)
            db.executescript("create table topics(id,name,type,serialization_format);"
                             "create table messages(id,topic_id,timestamp,data);")
            db.execute("insert into topics values(1,'/ouster/imu','sensor_msgs/msg/Imu','cdr')")
            db.execute("insert into messages values(1,1,?,?)", (START+11, imu()))
            db.commit()
            db.close()
            sha = diagnose.digest(p)
            self.assertEqual(inventory(p)[0]["n"], 1)
            item, = messages(p, fixture(), ["imu"], (START, START+12))
            self.assertEqual(item[:3], ("imu", START+11, START))
            self.assertAlmostEqual(item[3]["omega"][2], -.44)
            self.assertEqual(diagnose.digest(p), sha)
        with self.assertRaises(ValueError):
            decode("sensor_msgs/msg/Imu", imu()[:-1], None)

    def test_odometry_lever(self):
        a = CDR(frame="odom")
        a.text("base_link")
        a.put("d", 1, 2, 0, 0, 0, 0, 1, *([0.]*78))
        _, msg = decode("nav_msgs/msg/Odometry", a.bytes(), None)
        cfg = fixture()
        cfg.update(map_from_pose_xy_deg=[1, 0, 90], body_from_child_xy_deg=[.1, 0, 0])
        np.testing.assert_allclose(body_pose(msg, cfg), [-1, .9, math.pi/2])
        np.testing.assert_allclose(rotation([180, 0, 0]) @ [0, 0, 1], [0, 0, -1], atol=1e-9)

    def test_pointcloud_padding_and_endian(self):
        a = CDR(frame="os_lidar")
        a.put("I", 2, 1, 4)
        for i, name in enumerate(("x", "y", "z", "t")):
            a.text(name)
            a.put("I", i*4)
            a.put("B", 6 if name=="t" else 7)
            a.put("I", 1)
        a.put("B", 1)
        a.put("I", 16, 20, 40)
        a.b += struct.pack(">fffI4xfffI4x", 2, 0, 0, 5, 0, 7, .5, 10)
        a.put("B", 1)
        t, d = decode("sensor_msgs/msg/PointCloud2", a.bytes(), "t")
        s = flatten(d, fixture(), t, START+10)
        self.assertEqual(s.count, 2)
        self.assertEqual(s.end, START+10)
        np.testing.assert_array_equal(s.offsets, [5])
        np.testing.assert_allclose(s.points, [2+0j])
        with self.assertRaises(ValueError):
            flatten(d, fixture(), t, START+9)
        with self.assertRaises(ValueError):
            decode("sensor_msgs/msg/PointCloud2", a.bytes(), "unknown")

    def test_laser_and_deskew_flag(self):
        a = CDR(frame="os_lidar")
        a.put("f", 0, 1, .5, .001, .1, .05, 10)
        a.put("I", 3)
        a.put("f", 1, math.inf, 11)
        a.put("I", 0)
        t, d = decode("sensor_msgs/msg/LaserScan", a.bytes(), None)
        s = flatten(d, fixture(), t, START+3_000_000)
        self.assertEqual(len(s.points), 1)
        self.assertEqual(s.end, START+2_000_000)
        d["dt_ns"] = None
        with self.assertRaises(ValueError):
            flatten(d, fixture(), t, START+1)
        cfg = fixture()
        cfg["cloud"]["deskewed_to_first"] = True
        self.assertEqual(flatten(d, cfg, t, START+1).end, START)

    def test_cdr_state_and_wheel_signs(self):
        a = CDR()
        a.put("B", 0, 5)
        for i in (4, 2, 3, 1):
            a.put("I", i)
            a.put("d", 17, -i*.1)
            a.put("B", 1, 1)
            a.put("I", 0)
            a.put("B", 1)
            a.put("d", .011)
        a.put("I", 4)
        for ctl, channel, rpm in [(1, 0, 60), (0, 0, -90), (1, 1, -30), (0, 1, 120)]:
            a.put("I", ctl)
            a.put("B", channel)
            a.put("d", rpm)
            a.put("B", 1)
            a.put("I", 0)
            a.put("B", 1)
            a.put("d", .027)
        a.put("B", 0, 1, 0)
        a.text("")
        a.text("fixture")
        a.put("Q", 7)
        published, data = decode("chassis_ros/msg/State", a.bytes(), None)
        values, stamps, ok = wheel_state(data, published, fixture())
        self.assertTrue(ok)
        np.testing.assert_allclose(values[0], [.2, .1, .3, .4])
        np.testing.assert_allclose(values[1], np.pi*.0535*np.arange(1, 5))
        self.assertEqual(stamps.min(), START-27_000_000)
        self.assertEqual(stamps.max(), START-11_000_000)
        self.assertEqual(age_stamp(START, -1), -1)
        del data["drive"][(1, 0)]
        self.assertFalse(wheel_state(data, published, fixture())[2])

    def test_export_timestamps_and_frame_check(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            cfg = fixture()
            (p/"scans.csv").write_text("stamp_ns,recv_ns,frame_id,file\n")
            (p/"imu.csv").write_text("stamp_ns,recv_ns,frame_id,wx_rad_s,wy_rad_s,wz_rad_s,valid\n"
                                    f"{START},{START+15},os_imu,0,0,.18,1\n")
            def value():
                return next(read(p, cfg, ("imu",), (START, START+20)))[1]
            self.assertEqual(value().recv-value().stamp, 15)
            cfg["stamp_to_recv_ns"]["imu"] = 16
            with self.assertRaises(ValueError):
                value()
            cfg["stamp_to_recv_ns"]["imu"] = 5
            self.assertEqual(value().recv-value().stamp, 10)
            cfg["frames"]["imu"] = "wrong"
            with self.assertRaises(ValueError):
                value()


def measurements():
    return dict(
        imu=[Sample(START, START, np.zeros(1), True)],
        wheel=[Sample(START, START, np.array([[0.]*4, [.2]*4]), True, np.full((2, 4), START, np.int64))],
        pose=[Sample(START, START, np.array([0., 0., 0.]), True),
              Sample(START+25_000_000, START+37_000_000, np.array([.005, 0., 0.]), True)])


class GeometryAndClock(unittest.TestCase):
    def setUp(self):
        self.g = timebase.make_clock(measurements(), (START, START+12*STEP))

    def test_exact_ages_and_no_future(self):
        self.assertEqual(self.g.stamp[1], START)
        self.assertEqual(self.g.stamp[2], START+25_000_000)
        self.assertEqual(int(self.g.wheel_age[10]), LIMIT)
        self.assertTrue(self.g.motion_ok[10])
        self.assertFalse(self.g.motion_ok[11])
        np.testing.assert_allclose(self.g.twist[1], [.2, 0, 0])
        self.assertEqual(timebase.ceil_tick(STEP+1), 2)
        raw = measurements()["pose"]
        chosen, table = timebase.timeline(raw+[raw[1], Sample(START, START+39_000_000, np.zeros(3), True)], START)
        self.assertEqual(len(chosen), 2)
        self.assertEqual([r["status"] for r in table], ["used", "used", "duplicate", "late"])
        self.assertEqual(table[1]["delta_delay_ms"], 12.)

    def test_motion_and_lever(self):
        omega = .25
        v = 1j*AXLES*omega
        body, spread = timebase.wheel_twist(np.angle(v), abs(v), omega)
        self.assertAlmostEqual(abs(body), 0.)
        self.assertAlmostEqual(spread, 0.)
        scan = Sweep(START+5_000_000, START+2*STEP, np.array([1.+0j]),
                     np.array([25_000_000]), 1, START+30_000_000)
        u, _ = timebase.at_time(self.g, scan, 0., 0j)
        self.assertEqual(u[0], 503)  # 0.2 m/s times 30 ms, plus the one-metre return.
        self.assertEqual(np.count_nonzero(u), 1)
        self.assertEqual(self.g.bins(scan), (0, 2))

    def test_aligned_corrections(self):
        self.assertEqual(timebase.paired_correction({}, self.g, 2), (None, None, None))
        dx, dy, angle = timebase.paired_correction({1: (.004+0j, 0.), 2: (.008+0j, 0.)}, self.g, 2)
        np.testing.assert_allclose([dx, dy, angle], [0, 0, 0], atol=1e-10)
        items = [Sample(0, 0, np.array([0, 0, math.radians(179.)]), True),
                 Sample(STEP, STEP, np.array([0, 0, math.radians(-179.)]), True)]
        vec, ok = timebase.bracket(items, np.array([STEP//2, STEP+1]))
        self.assertAlmostEqual(abs(vec[0, 2]), math.pi)
        np.testing.assert_array_equal(ok, [True, False])

    def test_gates_and_empty(self):
        p = Parameters()
        self.assertEqual(evidence.gates(16, 3, p)["scarce"], 0)
        self.assertEqual(evidence.gates(15, 4, p)["scarce"], 1)
        self.assertEqual(evidence.gates(17, 2, p)["scarce"], 1)
        row = evidence.geometry(np.zeros(720, np.uint16), p)
        self.assertEqual((row["chords"], row["sectors"]), (0, 0))
        self.assertEqual(evidence.gates(16, 3, p)["coverage_pct"], 25)
        # One echo per bin on two perpendicular planes. Counts only, not a tracking sequence.
        angles = np.pi*np.arange(720)/360
        units = np.rint(500/np.maximum(abs(np.cos(angles)), abs(np.sin(angles)))).astype(np.uint16)
        wall = diagnose.WallMap([[[1., -1.], [1., 1.]], [[-1., 1.], [1., 1.]]])
        n, s = evidence.angular_counts(units, p)[2:]
        obs = evidence.ObservedMap(wall).infer(units*.002, 0j, 0.)
        self.assertEqual((obs.support, obs.sectors), (n, s))
        self.assertTrue(obs.ok and n >= 16 and s >= 3)

    def test_bins_and_no_survey_leak(self):
        diagnose.windows_distinct((5, 10), (10, 15))
        with self.assertRaises(ValueError):
            diagnose.windows_distinct((5, 11), (10, 15))
        self.assertEqual(fit_once(None, None, [], 0, 0j)["reason"], "no_scans")
        self.assertEqual(list(windows(31))[-1], ("full", 0, 31))
        groups = [range(a, b) for k, a, b in windows(31) if k=="third"]
        self.assertEqual(sum((list(x) for x in groups), []), list(range(31)))
        def frame(i, receive):
            return Sweep(START+i*STEP, START+receive*STEP, np.zeros(0, complex), np.array([], np.int64),
                         0, START+i*STEP)
        rows = []
        packets = list(evidence.arriving(self.g, [frame(0, 2), frame(1, 2), frame(1, 3), frame(0, 11)],
                                         0, 0j, Parameters(), rows))
        self.assertEqual(len(packets), 1)
        self.assertEqual([x["status"] for x in rows], ["superseded", "empty", "duplicate_or_late", "stale_scan"])

    def test_callback_timing_is_separate_and_exact(self):
        rows = [dict(stamp_ns=str(START-7), callback_ns=str(START+55_000_000),
                     publish_ns=str(START+21_000_000)),
                dict(stamp_ns=str(START+25_000_000-7), callback_ns=str(START+95_000_000)),
                dict(stamp_ns=str(START+13-7), callback_ns=str(START+96_000_000))]
        paired = diagnostics.receiver_timing(rows, self.g.times["pose"], 7)
        self.assertEqual([r["status"] for r in paired], ["matched", "matched", "unmatched"])
        self.assertEqual(paired[0]["bag_delay_ms"], 0)
        self.assertEqual(paired[0]["callback_delay_ms"], 55)
        self.assertEqual(paired[0]["delivery_ms"], 34)
        self.assertEqual(paired[1]["delta_delay_ms"], 15)
        self.assertEqual(diagnostics.callback_summary(paired, 2)["matched"], 2)
        self.assertEqual(diagnostics.receiver_timing(rows*2, self.g.times["pose"], 7)[0]["status"], "ambiguous")
        self.assertFalse(diagnostics.callback_summary([], 2)["available"])

    def test_export_scan_and_body_channels(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            cfg = fixture()
            (p/"scans.csv").write_text("stamp_ns,recv_ns,frame_id,file\n"+f"{START},{START+9},os_lidar,u.npz\n")
            np.savez(p/"u.npz", angle_rad=[0., 1.], range_m=[2., 0.], dt_ns=[0, 9])
            (p/"pose.csv").write_text("stamp_ns,recv_ns,frame_id,child_frame_id,x_m,y_m,yaw_rad,valid\n"+
                                      f"{START},{START},odom,base_link,2,1,0.1,1\n")
            hdr = ["published_ns", "recv_ns", "valid"]
            val = [START, START+1, 1]
            for name in ("FL", "FR", "RL", "RR"):
                hdr.extend(name+k for k in ("_rad", "_mps", "_steer_ns", "_drive_ns"))
                val.extend([.1, .2, START-5, START-9])
            (p/"wheel.csv").write_text(",".join(hdr)+"\n"+",".join(map(str, val))+"\n")
            packet = dict(read(p, cfg, ("pose", "wheel", "scan"), (START, START+100)))
            self.assertTrue(packet["wheel"].valid)
            self.assertEqual(packet["wheel"].sensors.min(), START-9)
            np.testing.assert_allclose(packet["wheel"].value[1], .2)
            np.testing.assert_allclose(packet["pose"].value, [2, 1, .1])
            np.testing.assert_allclose(packet["scan"].points, [2.+0j])
            self.assertEqual(packet["scan"].end, START+9)

    def test_tables_and_plot_contract(self):
        # Synthetic summary rows, never a recording or end-to-end replay.
        from PIL import Image
        for present in (False, True):
            rows = [dict(window="none", reason="no_survey", qualified=False)]
            if present:
                rows = [dict(window="full", qualified=True, reason="accepted", scans=40,
                             start_ns=START, end_ns=START+4_000_000_000, fit_deg=1, prior_deg=25,
                             calibrated_mount_deg=26., split_deg=.12, rms_mm=3.5)]
            obs = dict(recv_ns=START, status="fixture", submitted=0, used=0)
            tick = evidence.tick_row(self.g, 0)
            tick["fault"] = "no_qualified_mount" if not present else ""
            if present:
                obs.update(evidence.gates(18, 3, Parameters()), neighbor_taken=0)
                tick.update(dx_mm=2., dy_mm=1., norm_mm=math.sqrt(5), dyaw_deg=.3, ready=1)
            result = diagnostics.summary(rows, [obs], [tick], self.g.times)
            self.assertEqual(result["estimation"]["updates_with_aligned_pose"], int(present))
            self.assertEqual(result["wall"]["all_scans"]["measured"], int(present))
            with tempfile.TemporaryDirectory() as folder:
                p = Path(folder)
                diagnostics.dump(p/"summary.json", result)
                diagnostics.csv_file(p/"t.csv", [tick])
                diagnostics.figures(p, rows, [obs], [tick], self.g.times["pose"])
                self.assertEqual(len(list(p.glob("*.png"))), 3)
                for file in p.glob("*.png"):
                    with Image.open(file) as im:
                        self.assertGreater(min(im.size), 1000)
                        im.verify()


if __name__ == "__main__":
    unittest.main()
