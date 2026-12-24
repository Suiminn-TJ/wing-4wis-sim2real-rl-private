"""How early would a hypothetical independent stop request have to arrive?
Retrospective diagnostic only. The original cutoff is deliberately used to time the input.
There is no causal detector here. Each fork is a separate failed mission, never a pass.
"""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from common import sha, load, write, table
from metrics import fields
from v5_batch import query, read, jobs
from v5_exam import assess
from v5_faults import digest, details
from v5_prepare import verify, PROTOCOL
from v5_task import Y
from v5_watchdog import Watch, branch

LEADS_MS = (20, 200, 1000, 2000)
REASON = "retrospective_stop"


def sources():
    return {f: sha(Y/"src"/f) for f in ("v5_lead.py", "v5_watchdog.py", "v5_faults.py")}


def run(work):
    job, lead_ms, args, lock, code = work
    path = args.results / job["stage"] / job["tag"]
    original = query(path, lock)
    prev = original["metrics"]
    assert not prev["released"] and not prev["ok"]
    end_ms = round(prev["elapsed_s"] * 1000)
    # Last complete public control tick no later than the requested lead.
    cut_ms = ((end_ms - lead_ms) // 20) * 20
    cut = cut_ms / 1000.
    assert cut > 0
    scene = read(args.protocol / job["source"])
    cfg = read(args.protocol / "profiles.json")[job["profile"]]
    with np.load(path.with_suffix(".npz")) as base:
        prefix = digest(base, cut)
        n = cut_ms // 20
        q = base["qpos_qvel"][n-1]
        assert abs(base["trace"][n-1, 0] - cut) < 1e-7
    key = dict(tag=job["tag"], lead_ms=lead_ms, actual_lead_ms=end_ms-cut_ms,
               cause=prev["failure"], original_end_ms=end_ms, cut_ms=cut_ms, prefix_sha=prefix,
               base_sha=original["trace_sha"], code=code, protocol=lock)
    target = args.out / "tails" / (job["tag"] + "__" + str(lead_ms))
    meta, npz = target.with_suffix(".json"), target.with_suffix(".npz")
    if not meta.is_file():
        if args.check:
            raise FileNotFoundError(meta)

        def trigger(self, now, *args):
            if now >= cut - 1e-8:
                return REASON

        with patch.object(Watch, "check", trigger):
            raw, t = branch(scene, cfg, job["seed"], job["method"])
        score = assess(scene, raw, t)
        detail = details(score, t, scene, cut, REASON)
        assert not score["ok"] and score["abort_reason"] == REASON
        assert abs(detail["trigger_s"] - cut) < 1e-7
        assert detail["prefix_sha"] == prefix and np.array_equal(q, t["qpos_qvel"][n-1])
        target.parent.mkdir(exist_ok=True, parents=True)
        # The common prefix resides in the unchanged registered NPZ.
        tail = {k: t[k][n:] for k in ("trace", "wheels", "phase", "qpos_qvel", "tracking")}
        np.savez_compressed(npz, **tail, trace_columns=t["trace_columns"], wheel_channels=t["wheel_channels"],
                            exam_delta_1e7=t["exam_delta_1e7"][cut_ms:])
        write(meta, dict(identity=key, detail=detail, tail_sha=sha(npz)))
    item = load(meta)
    assert item["identity"] == key and sha(npz) == item["tail_sha"]
    detail = item["detail"]
    with np.load(npz) as t:
        f = fields(t)
        assert f["time"][0] > cut and abs(f["time"][-1] - detail["elapsed_s"]) < 1e-7
        assert len(t["exam_delta_1e7"]) == round(detail["elapsed_s"] * 1000) - cut_ms
        assert bool(f["owner"][-1] == 0 and t["phase"][-1] == "idle") == detail["confirmed_end"]
        issued = abs(f["guard_vx"]) + abs(f["guard_vy"]) + abs(f["guard_w"])
        assert np.count_nonzero(issued > 1e-7) == detail["nonzero_after_abort"]
        assert np.isclose(np.linalg.norm(t["qpos_qvel"][-1, 15:17]), detail["final_speed_mps"])
    return dict(scene=job["scene"], profile=job["profile"], seed=job["seed"], method=job["method"],
                **{k:v for k,v in key.items() if k not in ("prefix_sha", "protocol", "code")},
                **detail, tail_sha=item["tail_sha"])


def main(args):
    lock, code = verify(args.protocol), sources()
    screen = args.screen
    summary = load(screen/"all.json")
    assert summary["protocol"] == lock and summary["script"] == code["v5_watchdog.py"]
    all_jobs = {j["tag"]:j for j in jobs(args.protocol) if j["method"].startswith("V5-")}
    with (screen/"all.csv").open(encoding="utf-8-sig") as f:
        cases = list(csv.DictReader(f))
    assert len(cases) == len(all_jobs) and {k["tag"] for k in cases} == set(all_jobs)
    missing = [all_jobs[r["tag"]] for r in cases if not r["trigger"] and r["original_released"] == "False"]
    assert len(missing) == summary["original_idle_missed"]
    work = [(j, lead, args, lock, code) for j in missing for lead in LEADS_MS]
    if args.limit:
        work = work[:args.limit]
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for i,v in enumerate(pool.map(run, work), 1):
            rows.append(v)
            if i % 10 == 0 or i == len(work):
                print(i, "/", len(work), v["tag"], v["lead_ms"], v["native_exit"], flush=True)
    assert verify(args.protocol) == lock and code == sources()
    if args.limit:
        return
    result = []
    for cause in ["all", *sorted({r["cause"] for r in rows})]:
        for lead in LEADS_MS:
            s = [r for r in rows if r["lead_ms"] == lead and (cause == "all" or r["cause"] == cause)]
            released = [r for r in s if r["confirmed_end"]]
            entry = dict(cause=cause, lead_ms=lead, forks=len(s), confirmed=len(released),
                         safe_and_released=sum(r["safe"] for r in released),
                         safety_stop=sum(not r["safe"] for r in s),
                         residual_ticks=sum(r["nonzero_after_abort"] for r in s),
                         min_clearance_mm=1000*min(r["floor_m"] for r in s),
                         max_drift_mm=max(r["drift_mm"] for r in s),
                         latest_release_s=max([r["release_s"] for r in released], default=None))
            result.append(entry)
            print(cause, lead, len(released), "/", len(s), entry["residual_ticks"])
    table(args.out/"forks.csv", rows)
    table(args.out/"summary.csv", result)
    write(args.out/"identity.json", dict(protocol=lock, sources=code, selection=sha(screen/"all.csv"),
          leads_ms=LEADS_MS, retrospective=True, parent_runs=len(missing), branches=len(rows)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, choices=range(1,9), default=3)
    p.add_argument("--protocol", type=Path, default=PROTOCOL)
    p.add_argument("--results", type=Path, default=Y/"results")
    p.add_argument("--screen", type=Path, default=Y/"watchdog")
    p.add_argument("--out", type=Path, default=Y/"lead")
    p.add_argument("--check", action="store_true")
    p.add_argument("--limit", type=int)
    main(p.parse_args())
