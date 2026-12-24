"""Check three local manifests, frozen outcomes, startup policy and evidence links.
Python standard library only. No write, simulation, sensor input or network access.
"""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import hashlib
import json
from pathlib import Path, PurePosixPath
import re

LAB = Path(__file__).resolve().parent
V5 = LAB.parent
SEALED = LAB/"frozen"


def checked(test, where):
    if not test:
        raise ValueError(f"integrity check failed: {where}")


def sha(path):
    with path.open("rb") as f:
        size = 0
        digest = hashlib.sha256()
        for block in iter(lambda: f.read(1024*1024), b""):
            digest.update(block)
            size += len(block)
    return digest.hexdigest(), size


def load(p):
    return json.loads(p.read_text(encoding="utf-8"))


def entries(base):
    pairs = {}
    for line in (base/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, name = line.split("  ", 1)
        p = PurePosixPath(name)
        checked(re.fullmatch("[0-9a-f]{64}", digest) and p.as_posix() == name
                and not p.is_absolute() and "\\" not in name and ":" not in name
                and ".." not in p.parts and name not in pairs, line)
        pairs[name] = digest
    return pairs


def verify_one(item):
    base, name, expected = item
    p = base/name
    actual, size = sha(p)
    checked(actual == expected, p)
    return size


def verify_records(cfg):
    summary = load(SEALED/"summary.json")
    checked(summary["trials"] == 680 and summary["boot"] == 10000, "denominator")
    for k, v in cfg["smoothing_reversals"].items():
        checked(summary[k] == v, k)
    for name, digest in summary["files"].items():
        checked(sha(SEALED/name)[0] == digest, name)
    for stage, directory in (("fresh_ride", "ride_check"), ("fresh_flow", "flow_check")):
        checked(sha(LAB/directory/"spec/lock.json")[0] == cfg["registrations"][stage] == summary["locks"][stage], stage)
    with (SEALED/"trials.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    by_key = {(r["stage"], r["scene"], r["seed"], r["method"]): r for r in rows}
    checked(len(by_key) == len(rows) == 680, "paired rows")
    for row in rows:
        tag = row["tag"]
        checked(row["method"] in ("A", "F") and row["filtered"] == str(row["method"] == "F"), tag)
        checked(row["safe"] == "1" and row["released"] == "True" and float(row["min_clearance_m"]) >= .069, tag)
        checked(all(float(row[k]) == 0 for k in ("active_switches", "stale_nonzero", "sdk_bad",
                                                 "clearance_lt69_s", "collision", "owner_end")), tag)
        checked(int(row["selected_OMNI"])+int(row["selected_HOLD"]) == int(row["decisions"]), tag)
        checked((LAB/row["receipt"]).is_file(), tag)
        if row["ok"] == "0" or row["stage"] != "core":
            checked(row["trace"] and (LAB/row["trace"]).is_file(), tag)
        if row["method"] == "F":
            other = by_key[row["stage"], row["scene"], row["seed"], "A"]
            checked(all(row[k] == other[k] for k in ("initial_sha", "plan_sha", "first_scan", "session")), tag)
    default = [r for r in rows if r["method"] == "F"]
    checked(Counter(r["failure"] for r in default if r["ok"]=="0") == {"wall_lost": 10}, "failure list")
    for stage, counts in cfg["frozen_counts"].items():
        z = [r for r in default if r["stage"] == stage]
        checked([sum(int(r["ok"]) for r in z), len(z)] == counts, stage)
    checked(load(SEALED/"retained.json")["restored_failure_records"] == 136, "recovered records")
    ui = load(SEALED/"ui_check.json")
    checked(ui["matched_state_sha"] == next(r["physical_sha"] for r in default if r["tag"] == ui["tag"]), "UI")
    checked(ui["full_plan_equal_after_json_number_normalization"] and ui["submitted_task_equal"], "UI plan")
    for p in (LAB/"冻结清单.md", LAB/"offline/接口说明.md"):
        for link in re.findall(r"\]\(([^)]+)\)", p.read_text(encoding="utf-8")):
            if ":" not in link:
                checked((p.parent/link).is_file(), link)


def verify(quick=False):
    cfg = load(SEALED/"default.json")
    for name, base in (("v5", V5), ("yaw_lab", V5/"yaw_lab")):
        checked(sha(base/"SHA256SUMS")[0] == cfg["manifest_sha256"][name], base)
    old = (V5/"SHA256SUMS").read_bytes()
    for k in ("README.md", "启动仿真.cmd"):
        current = sha(V5/k)[0]
        before = sha(SEALED/"original"/k)[0]
        old = old.replace((current+"  "+k).encode(), (before+"  "+k).encode())
    checked(hashlib.sha256(old).hexdigest() == cfg["manifest_sha256"]["v5_before_launcher_readme"],
            "only the V5 README and launcher entries may differ")
    verify_records(cfg)
    print("Validated 340 A/F pairs and both registration locks.", flush=True)
    total = size = 0
    with ThreadPoolExecutor(4) as pool:
        for folder in (V5, V5/"yaw_lab", LAB):
            catalog = entries(folder)
            if quick:
                catalog = {name: h for name, h in catalog.items()
                           if name.endswith((".py", ".sh", ".cmd")) or name.startswith("frozen/")}
            count = sum(pool.map(verify_one, ((folder, name, h) for name, h in catalog.items())))
            total += len(catalog)
            size += count
            print(folder.name, len(catalog), "entries", count, "bytes", flush=True)
    print("PASS", "quick" if quick else "all", total, "files", size, "bytes")
    print("wall_lab/SHA256SUMS", sha(LAB/"SHA256SUMS")[0])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true", help="Check sources and frozen decisions only")
    verify(parser.parse_args().quick)
