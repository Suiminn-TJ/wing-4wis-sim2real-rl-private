"""Inventory the interrupted designs without simulating or adding missing arms.
Reassemble the stored failure arrays including every parent and shared prefix.
"""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import argparse
import json
from common import load, sha, objhash, write
from study import physical, array_sha
import replay_motion as archive

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT/"frozen"/"retained.json"
LOCATIONS = {"ride": "ride_check/runs/*/*.result.json", "flow": "flow_check/runs/*/*.result.json",
             "range": "scan_range/cases/*/*.json", "delay": "flow_check/delay/cases/*.json"}


def verify(path):
    path = Path(path)
    h = load(path)
    r = h["row"]
    tag = r["tag"]
    study, q, method, param = archive.registry()[tag]
    assert path.name in {tag+".json", tag+".result.json"}
    assert path.match(LOCATIONS[study])
    if study in ("range", "delay"):
        assert h["checksum"] == objhash(r)
        if study == "range":
            assert h["stamp"]["design"] == sha(archive.grid.PLAN)
        else:
            assert h["spec"]["study"] == sha(archive.fifo.PLAN)
    elif study == "flow":
        assert h["expected"]["lock"] == sha(archive.s.SPEC/"lock.json")
    else:
        assert h["expected"]["study"] == sha(archive.r.SPEC/"lock.json")
    if r["origin"] == "stored":
        if study == "range":
            p = archive.sweep.dest(q, method, param)
        elif study == "delay":
            p = archive.fifo.BASE/"failures"/tag
        else:
            p = path.with_name(tag)
        assert sha(p.with_suffix(".npz")) == r["file_sha"] == load(p.with_suffix(".json"))["evidence"]
    if not r["ok"]:
        if study in ("ride", "flow"):
            get = archive.ride_branch if study == "ride" else archive.flow_branch
            _, scene, meta, tape, saved = get(q, method)
        else:
            get = archive.range_branch if study == "range" else archive.delay_branch
            _, scene, meta, tape, saved = get(q, method, param)
        assert objhash(scene) == r["plan_sha"]
        assert meta["evidence"] == r["file_sha"]
        assert saved["physical_sha"] == r["physical_sha"] == physical(tape)
        assert array_sha(tape["initial"]) == r["initial_sha"]
        assert array_sha(tape["ray_units"][0]) == r["first_scan"]
        assert array_sha(tape["wall_log"], tape["ray_units"], tape["continuity"], tape["phase_checks"]) == r["public_sha"]
        assert array_sha(tape["control_pose"], tape["tracking"], tape["forwarded"]) == r["request_sha"]
    return study, str(path.parent.relative_to(ROOT)), r["origin"], r["failure"] if not r["ok"] else None


def main(a):
    assert __debug__
    archive.registry()
    paths = sorted(p for pattern in LOCATIONS.values() for p in ROOT.glob(pattern))
    assert paths and len(set(paths)) == len(paths)
    counts, failures, storage = Counter(), Counter(), Counter()
    with ProcessPoolExecutor(a.workers) as pool:
        for study, folder, origin, reason in pool.map(verify, paths, chunksize=5):
            counts[folder] += 1
            storage[origin] += 1
            if reason:
                failures[study+"/"+reason] += 1
    result = dict(receipts=len(paths), by_folder=dict(counts), origins=dict(storage),
                  restored_failure_records=sum(failures.values()), reasons=dict(failures),
                  scope="Includes referenced parent runs and unfinished comparison arms. Not a success denominator.")
    if a.save:
        write(OUTPUT, result)
    else:
        assert load(OUTPUT) == result
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--save", action="store_true")
    p.add_argument("--workers", type=int, choices=range(1, 9), default=4)
    main(p.parse_args())
