"""Static, local-only diagnostics for recorded data. No ROS node or output command path."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import sys

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
sys.path.insert(0, str(LAB))

import numpy as np
from walls import WallMap
from sources import config, walls, inventory, is_export, csv_rows, ns
from timebase import load_clock
from evidence import estimate
from survey import survey
from diagnostics import summary, csv_file, dump, figures, receiver_timing, callback_summary


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for data in iter(lambda: f.read(1024*1024), b""):
            h.update(data)
    return h.hexdigest()


def sources():
    keys = ("walls", "wall_filter", "phase_scan", "sweep", "surface", "registration",
            "public_replay", "mount_fit")
    paths = list(HERE.glob("*.py"))+[LAB/(k+".py") for k in keys]
    return {p.relative_to(LAB).as_posix(): digest(p) for p in sorted(paths)}


def interval(source, bounds, cfg):
    if bounds:
        a, b = map(ns, bounds)
        if b <= a:
            raise ValueError("interval must have positive duration")
        return a, b
    rows = inventory(source)
    relevant = [r for r in rows if r["n"] and
                (is_export(source) or r["topic"] in cfg["topics"].values())]
    if not relevant:
        raise ValueError("none of the requested channels found")
    return min(r["first_recv_ns"] for r in relevant), max(r["last_recv_ns"] for r in relevant)+1


def windows_distinct(cal, run):
    # Read times are not interchangeable with acquisition times. timeline() also
    # excludes streams carrying pre-window samples, including individual wheel ages.
    if cal[1] > run[0]:
        raise ValueError("finish the separate calibration before the evaluation window")


def manifest(folder):
    files = sorted(f for f in folder.iterdir() if f.is_file() and f.name != "SHA256SUMS")
    text = "".join(f"{digest(f)}  {f.name}\n" for f in files)
    (folder/"SHA256SUMS").write_text(text, encoding="utf-8")


def diagnose(args):
    cfg, _ = config(args.config)
    source = args.input.resolve(strict=True)
    wallfile = args.walls.resolve(strict=True)
    destination = args.out.resolve()
    if destination.exists():
        raise ValueError("output must be a new folder")
    calpath = args.calibration.resolve(strict=True) if args.calibration else None
    if args.cal_ns and not calpath:
        calpath = source
    if any(folder and folder.is_dir() and destination.is_relative_to(folder)
           for folder in (source, calpath)):
        raise ValueError("keep output separate from recorded data")
    for root in (LAB/"frozen", HERE):
        if destination.is_relative_to(root):
            raise ValueError("keep output outside frozen data and offline code")
    window = interval(source, args.eval_ns, cfg)
    target = WallMap(walls(wallfile, cfg["frames"]["map"]))
    x, y, prior_deg = cfg["scanner_in_body_xy_prior_deg"]
    prior, arm = math.radians(prior_deg), complex(x, y)
    audit = dict(input=str(source), eval_ns=list(window), configuration=cfg, sources=sources(),
                 wall_map=wallfile.name, wall_sha256=digest(wallfile), python=sys.version, numpy=np.__version__)
    if calpath:
        cal_window = interval(calpath, args.cal_ns, cfg)
        windows_distinct(cal_window, window)
        cal_clock = load_clock(calpath, cfg, cal_window)
        mount, rows, discarded = survey(calpath, cfg, cal_window, cal_clock, target, prior, arm)
        audit.update(calibration=str(calpath), cal_ns=list(cal_window), survey_edge_counts=discarded)
        cal_times = cal_clock.times
        del cal_clock
    elif args.known_mount:
        note = cfg.get("mount_reference")
        if not isinstance(note, str) or not note.strip():
            raise ValueError("--known-mount requires a measured, documented mount_reference")
        mount = prior
        rows = [dict(window="external", reason="external_not_fitted", qualified=False, prior_deg=prior_deg)]
        cal_times = {}
    else:
        mount = None
        rows = [dict(window="none", reason="no_survey", qualified=False, prior_deg=prior_deg)]
        cal_times = {}
    audit["mount_used_deg"] = math.degrees(mount) if mount is not None else None
    audit["mount_source"] = "external" if args.known_mount else ("survey" if mount is not None else "unavailable")
    clock = load_clock(source, cfg, window)
    ledger, ticks = estimate(source, cfg, window, clock, target, mount, arm, prior)
    report = summary(rows, ledger, ticks, clock.times)
    callbacks = []
    if args.callbacks:
        callbacks = receiver_timing(list(csv_rows(args.callbacks)), clock.times["pose"], cfg["stamp_to_recv_ns"]["pose"])
        audit["callbacks_sha256"] = digest(args.callbacks)
    report["consumer"] = callback_summary(callbacks, len(clock.times["pose"]))
    report["mount_used_deg"] = audit["mount_used_deg"]
    report["mount_source"] = audit["mount_source"]
    if audit["sources"] != sources() or digest(wallfile) != audit["wall_sha256"]:
        raise ValueError("source or wall file changed during analysis")
    destination.mkdir(parents=True, exist_ok=False)
    for name, entries in (("calibration", rows), ("scans", ledger), ("estimates", ticks),
                          *clock.times.items(), *(("cal_"+k, v) for k, v in cal_times.items())):
        csv_file(destination/(name+".csv"), entries)
    dump(destination/"run.json", audit)
    dump(destination/"summary.json", report)
    if callbacks:
        csv_file(destination/"callbacks.csv", callbacks)
    onset = report["estimation"]["first_fault_ns"]
    if onset is not None and mount is not None:
        # Keep scan and decision clocks independent. Never fill a missing sweep.
        for file, trace, key in (("fault_ticks", ticks, "tick_ns"), ("fault_scans", ledger, "recv_ns")):
            near = [r for r in trace if onset-1_000_000_000 <= r[key] <= onset+200_000_000]
            if near:
                csv_file(destination/(file+".csv"), near)
    figures(destination, rows, ledger, ticks, clock.times["pose"], callbacks)
    manifest(destination)
    print(json.dumps(dict(out=str(destination), mount_source=audit["mount_source"],
                          scans=len(ledger), ticks=len(ticks), first_fault=report["estimation"]["first_fault"],
                          ready=report["estimation"]["ready_ticks"]), ensure_ascii=False))
    return 0 if report["estimation"]["ready_ticks"] and not report["estimation"]["first_fault"] else 3


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="operation", required=True)
    check = sub.add_parser("check", help="Validate configuration structure without reading any recordings.")
    check.add_argument("config", type=Path, nargs="?", default=HERE/"config.example.json")
    info = sub.add_parser("inventory", help="Topic and receive-time metadata only.")
    info.add_argument("input", type=Path)
    run = sub.add_parser("analyze", help="Read a specified completed recording and write diagnostics only.")
    run.add_argument("input", type=Path)
    for k in ("config", "walls", "out"):
        run.add_argument("--"+k, type=Path, required=True)
    run.add_argument("--callbacks", type=Path, help="Optional timestamp sidecar from the actual DLIO consumer")
    run.add_argument("--calibration", type=Path, help="Separate earlier bag or export")
    run.add_argument("--cal-ns", type=int, nargs=2, metavar=("START", "END"), help="Independent survey [start,end)")
    run.add_argument("--eval-ns", type=int, nargs=2, metavar=("START", "END"), help="Evaluation [start,end)")
    run.add_argument("--known-mount", action="store_true", help="Use a separate documented measurement only")
    a = p.parse_args(argv)
    if any(m in sys.modules for m in ("mujoco", "rclpy", "rospy", "torch", "wing_mj")):
        raise RuntimeError("unexpected simulation/ROS/training dependency in offline process")
    if a.operation == "check":
        cfg, missing = config(a.config, template=True)
        print(json.dumps(dict(interface=cfg["schema"], unresolved=missing, inputs_opened=0,
                              simulator=False, ros_node=False, output_commands=False), ensure_ascii=False))
        return 0
    if a.operation == "inventory":
        print(json.dumps(inventory(a.input), ensure_ascii=False, indent=2))
        return 0
    if a.known_mount and (a.calibration or a.cal_ns):
        p.error("choose one mounting source, no fallback after rejection")
    return diagnose(a)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, TypeError, KeyError, OSError, sqlite3.Error, csv.Error) as e:
        print(f"Input or output error: {e}", file=sys.stderr)
        raise SystemExit(2)
