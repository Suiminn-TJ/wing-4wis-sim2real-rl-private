"""Read-only verification of sealed A vs F trials. No rollouts or sensor replay."""
import argparse
import hashlib
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
import pandas as pd
from common import sha, write
from close_omni import ARMS, LOCKS, OUT, versions, cohorts, modules, ride, flow
from station_check import restore
from metrics import fields
from study import array_sha
import ride_review
import flow_review
import innovation
import v5_stats as stats


def check(q):
    mod, lab = modules(q)
    key = LOCKS[q["stage"]]
    if mod is ride:
        rows = ride_review.verify_trial((dict(q, methods=list(ARMS)), key))
        path = lab.file
    else:
        # Only the registered A/F contrast. Do not require or complete other arms.
        with patch.object(flow, "arms", return_value=ARMS):
            rows = flow_review.check((q, key))
        path = lab.path
    assert [r["method"] for r in rows] == list(ARMS)
    ref = {}
    for r in rows:
        method = r["method"]
        for col in ("scene", "stage", "seed", "session", "plan_sha", "first_scan", "initial_sha"):
            assert rows[0][col] == r[col]
        assert bool(r["filtered"]) == (method == "F") and not r.get("servo", False)
        assert r["active_switches"] == r["ordinary_switches"] == 0
        assert r["selected_CRUISE"] == r["selected_CRAB"] == r["selected_SPIN"] == 0
        assert r["selected_OMNI"] + r["selected_HOLD"] == r["decisions"]
        assert r["sdk_bad"] == r["stale_nonzero"] == 0 and r["released"] and r["owner_end"] == 0
        assert r["safe"] and not r["collision"] and r["clearance_lt69_s"] == 0
        r["receipt"] = lab.receipt(q, method).relative_to(ride.W).as_posix()
        r["trace"] = ""
        if r["origin"] == "stored":
            src = path(q, method)
            r["trace"] = src.with_suffix(".npz").relative_to(ride.W).as_posix()
            meta, tape = restore(src, ref)
            assert array_sha(tape["initial"]) == r["initial_sha"]
            assert array_sha(tape["ray_units"][0]) == r["first_scan"]
            assert meta["state_sha"] == r["physical_sha"]
            assert np.isin(tape["decision"][:, 5], [2, 4]).all()
            assert np.isfinite(tape["wheels"]).all() and np.isfinite(tape["qpos_qvel"]).all()
            f = fields(tape)
            speeds = np.column_stack([f[x] for x in ("guard_vx", "guard_vy", "guard_w")])
            assert not ((f["age_ms"] > 200.00001) & (abs(speeds).max(axis=1) > 1e-7)).any()
            if method == "A":
                ref = tape
            else:
                # Command stream consistency only, with the logged public clock.
                for k, v in innovation.check(tape, "combined").items():
                    assert abs(r[k] - v) < 1e-8
        else:
            assert q["stage"] == ride.FIXED and r["ok"]
            if method == "A":
                h, ref = lab.fetch(q, method, None)
                assert h["state_sha"] == r["physical_sha"]
        assert r["ok"] or r["trace"]
    return rows


def verify(workers, save):
    assert __debug__ and stats.N_BOOT == 10000
    keys = versions()
    print("verified registrations", keys, flush=True)
    cases = cohorts()
    with ProcessPoolExecutor(workers) as pool:
        trials = []
        for i, rows in enumerate(pool.map(check, cases), 1):
            trials.extend(rows)
            if i % 50 == 0:
                print("verified pairs", i, flush=True)
    df = pd.DataFrame(trials)
    assert len(df) == 680 and not df.duplicated(["stage", "scene", "seed", "method"]).any()
    groups, paired, routes = [], [], []
    for stage, g in df.groupby("stage", sort=False):
        for method, z in g.groupby("method"):
            row = dict(stage=stage, method=method, **ride_review.summarize(z))
            row.update(active_switches=int(z.active_switches.sum()), traces=int((z.trace != "").sum()))
            print(stage, method, row["passed"], "/", row["n"], row["failures"], flush=True)
            groups.append(row)
            for scene, h in z.groupby("scene"):
                routes.append(dict(stage=stage, method=method, scene=scene, passed=int(h.ok.sum()), n=len(h)))
        paired.extend(ride_review.contrast(stage, g, "F", "A"))
    cols = ["stage", "scene", "seed", "session", "method", "ok", "failure", "abort_reason",
            "abort_at_s", "elapsed_s", "min_clearance_m", "released", "trace", "receipt"]
    changed = df.groupby(["stage", "scene", "seed"]).ok.transform("nunique") > 1
    assert versions() == keys
    files = {"trials": df, "paired": pd.DataFrame(paired), "routes": pd.DataFrame(routes),
             "failures": df.loc[df.ok == 0, cols], "changed": df.loc[changed, cols], "groups": pd.DataFrame(groups)}
    hashes = {}
    if save:
        OUT.mkdir(exist_ok=True)
    for k, v in files.items():
        path = OUT / (k + ".csv")
        data = v.to_csv(index=False, lineterminator="\n").encode()
        hashes[path.name] = hashlib.sha256(data).hexdigest()
        if save:
            path.write_bytes(data)
        else:
            assert sha(path) == hashes[path.name], path
    summary = dict(locks=LOCKS, pairs=len(cases), trials=len(df), boot=stats.N_BOOT, contrasts=["F", "A"],
                   stored=int((df.trace != "").sum()), losses=int((changed & (df.method == "F") & (df.ok == 0)).sum()),
                   wins=int((changed & (df.method == "F") & (df.ok == 1)).sum()), files=hashes)
    if save:
        write(OUT / "summary.json", summary)
    else:
        import json
        assert summary == json.loads((OUT / "summary.json").read_text())
    print(summary)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, choices=range(1, 9), default=4)
    p.add_argument("--save", action="store_true", help="Rebuild frozen summaries, never edit a raw trial")
    a = p.parse_args()
    verify(a.workers, a.save)
